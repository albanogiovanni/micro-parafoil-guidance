#!/usr/bin/env python3
"""Captura la salida del banco de pruebas y la separa en CSV.

    python3 tools/capture.py /dev/ttyUSB0 --reset   # ESP32: lo resetea al abrir el puerto
    python3 tools/capture.py /dev/ttyACM0 --start   # RP2350: arranca el banco al abrir el puerto
    python3 tools/capture.py /dev/ttyUSB0           # adaptador serie (STM32 en PA9)
    ./build/host/banco | python3 tools/capture.py - # PC, o un log ya guardado

Muestra todo por pantalla, se detiene en la línea "FIN" y escribe en el
directorio --out (por defecto logs/<fecha>/):
    log.txt      la salida completa
    plat.csv     plataforma (placa, CPU, MHz, compilador...)
    cpu.csv      potencia de cálculo (microbenchmarks)
    mem.csv      memoria
    iters.csv    iteraciones de los planes en frío
    traj.csv     trayectorias de los planes en frío
    cold.csv     resumen de cada plan en frío
    runs.csv     una fila por vuelo simulado
    summary.csv  una fila por escenario de vuelo
    trace.csv    telemetría de cada fix (solo con TRACE=1)
Con --plot y matplotlib instalado, dibuja las trayectorias de trace.csv.
"""
import argparse
import datetime
import os
import sys
import time

FILES = {
    "PLAT": ("plat.csv", "clave,valor"),
    "CPU": ("cpu.csv", "prueba,valor,unidad"),
    "MEM": ("mem.csv", "clave,bytes"),
    "ITER": ("iters.csv", "escenario,iter,etapa,costo,qoco_it,t_us"),
    "TRAJ": ("traj.csv", "escenario,k,t,n,e,un,ue,v,turn_rate"),
    "COLD": ("cold.csv", "escenario,N,estado,iter,etapa2_desde,solver_it_total,t_med_ms,"
                         "t_min_ms,t_max_ms,land_n,land_e,dist_m,rumbo_err_deg,eps,"
                         "max_turn_ratio,t_vuelo_s,dt_s"),
    "RUN": ("runs.csv", None),  # la cabecera la manda el banco
    "SUM": ("summary.csv", "escenario,corridas,dist_media_m,dist_min_m,dist_max_m,lejos"),
    "TRK": ("trace.csv", "escenario,corrida,t,n,e,alt,rumbo_deg,ref_n,ref_e,asym,sym,"
                         "calculo_ms,fase"),
}


def lines_from(source, baud, reset, start, timeout):
    if source == "-":
        yield from sys.stdin
        return
    import serial  # pip install pyserial

    with serial.Serial(source, baud, timeout=1) as port:
        if reset:
            # DevKit del ESP32: RTS va a EN (reset) y DTR a GPIO0 (boot).
            port.dtr = False
            port.rts = True
            time.sleep(0.1)
            port.rts = False
        elif not start:
            print(f"esperando datos en {source} (pulsar RESET si no arranca)...", file=sys.stderr)
        buf = b""
        last = time.monotonic()
        got_data = False
        while True:
            if start and not got_data:
                port.write(b"\n")  # la RP2350 espera un byte para arrancar
            chunk = port.read(256)
            if chunk:
                last = time.monotonic()
                got_data = True
            elif timeout and time.monotonic() - last > timeout:
                print(f"\n{timeout:.0f} s sin datos: se corta", file=sys.stderr)
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                yield line.decode("utf-8", errors="replace")


def plot(trace_path, out_dir):
    import csv

    import matplotlib.pyplot as plt

    runs = {}
    with open(trace_path) as fh:
        for row in csv.DictReader(fh):
            runs.setdefault((row["escenario"], row["corrida"]), []).append(row)
    for (scen, run), rows in runs.items():
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot([float(r["e"]) for r in rows], [float(r["n"]) for r in rows], label="real")
        track = [r for r in rows if r["ref_n"] not in ("nan", "-nan")]
        ax.plot([float(r["ref_e"]) for r in track], [float(r["ref_n"]) for r in track], "--",
                label="referencia")
        ax.plot(0, 0, "rx", markersize=10, label="blanco")
        ax.set_xlabel("Este [m]")
        ax.set_ylabel("Norte [m]")
        ax.set_aspect("equal")
        ax.legend()
        ax.set_title(f"escenario {scen}, corrida {run}")
        fig.savefig(os.path.join(out_dir, f"trace_{scen}_{run}.png"), dpi=120)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("source", help="puerto serie (/dev/ttyACM0, /dev/ttyUSB0) o - para stdin")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default=None)
    ap.add_argument("--reset", action="store_true", help="resetear un ESP32 al abrir el puerto")
    ap.add_argument("--start", action="store_true",
                    help="mandar un byte al abrir el puerto (la RP2350 lo espera para arrancar)")
    ap.add_argument("--timeout", type=float, default=0,
                    help="cortar si pasan tantos segundos sin datos (0 = nunca)")
    ap.add_argument("--quiet", action="store_true", help="no repetir la salida por pantalla")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    out_dir = args.out or os.path.join("logs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out_dir, exist_ok=True)
    files = {}
    log = open(os.path.join(out_dir, "log.txt"), "w")
    started = finished = False
    try:
        for raw in lines_from(args.source, args.baud, args.reset, args.start, args.timeout):
            line = raw.rstrip("\r\n")
            if "=== micro-parafoil-guidance" in line:
                started = True  # se descarta lo que hubiera antes de un reset
            if not started:
                continue
            if not args.quiet:
                print(line, flush=True)
            log.write(line + "\n")
            tag, _, rest = line.partition(",")
            if tag in FILES and rest:
                name, header = FILES[tag]
                if tag not in files:
                    files[tag] = open(os.path.join(out_dir, name), "w")
                    if header:
                        files[tag].write(header + "\n")
                files[tag].write(rest + "\n")
            if line.strip() == "FIN":
                finished = True
                break
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        for fh in files.values():
            fh.close()

    print(f"\nguardado en {out_dir}/", file=sys.stderr)
    if args.plot and "TRK" in files:
        plot(os.path.join(out_dir, "trace.csv"), out_dir)
        print("graficos: trace_*.png", file=sys.stderr)
    sys.exit(0 if finished else 1)


if __name__ == "__main__":
    main()

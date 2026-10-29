#!/usr/bin/env python3
"""Captura la salida del banco de pruebas y la separa en CSV.

    python3 tools/capture.py /dev/ttyACM0          # placa (necesita pyserial)
    ./build/host/stm32test | python3 tools/capture.py -   # PC

Muestra todo por pantalla, se detiene en la línea "FIN" y escribe en el
directorio --out (por defecto logs/<fecha>/):
    log.txt      la salida completa
    plan.csv     iteraciones del plan en frío
    runs.csv     una fila por vuelo simulado
    summary.csv  una fila por escenario
    trace.csv    telemetría de cada fix (solo con make TRACE=1)
Con --plot y matplotlib instalado, dibuja las trayectorias de trace.csv.
"""
import argparse
import datetime
import os
import sys

HEADERS = {
    "PLAN": "iter,etapa,costo,qoco_it,t_us",
    "SUM": "escenario,corridas,dist_media_m,dist_min_m,dist_max_m,lejos",
    "TRK": "escenario,corrida,t,n,e,alt,rumbo_deg,ref_n,ref_e,asym,sym,calculo_ms,fase",
}


def lines_from(source, baud):
    if source == "-":
        yield from sys.stdin
        return
    import serial  # pip install pyserial

    with serial.Serial(source, baud, timeout=1) as port:
        print(f"esperando datos en {source} (pulsar RESET en la placa)...", file=sys.stderr)
        buf = b""
        while True:
            buf += port.read(256)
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
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    out_dir = args.out or os.path.join("logs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out_dir, exist_ok=True)
    files = {}
    log = open(os.path.join(out_dir, "log.txt"), "w")
    names = {"PLAN": "plan.csv", "RUN": "runs.csv", "SUM": "summary.csv", "TRK": "trace.csv"}
    started = False
    try:
        for raw in lines_from(args.source, args.baud):
            line = raw.rstrip("\r\n")
            if "=== micro-parafoil-guidance" in line:
                started = True  # se descarta lo que hubiera antes de un reset
            if not started:
                continue
            print(line)
            log.write(line + "\n")
            tag, _, rest = line.partition(",")
            if tag in names and rest:
                if tag not in files:
                    files[tag] = open(os.path.join(out_dir, names[tag]), "w")
                    if tag in HEADERS:
                        files[tag].write(HEADERS[tag] + "\n")
                if tag == "RUN" and rest.startswith("escenario,"):
                    files[tag].write(rest + "\n")  # la cabecera la manda la placa
                    continue
                files[tag].write(rest + "\n")
            if line.strip() == "FIN":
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


if __name__ == "__main__":
    main()

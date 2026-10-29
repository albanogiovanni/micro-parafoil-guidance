#!/usr/bin/env python3
"""
Gráficos y tablas del informe de PG_N en sistemas embebidos (informe_pg_n.md).

    python make_report.py datos/ img/

Lee datos/<placa>/N<n>/ (lo que deja banco/tools/run_board.sh) para las placas que
encuentre (stm32f411, esp32, rp2350) y escribe los PNG en img/ y las tablas en
img/tablas_plataformas.md, de donde salen los números del informe.

Colores: paleta de referencia de la skill de dataviz; cada placa tiene un slot
categórico fijo, así el color sigue a la placa en todos los gráficos.
"""
import csv
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402

SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK2 = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
BASE = "#c3c2b7"
LINE = "#2a78d6"
CRITICAL = "#d03b3b"

PLATFORMS = [  # orden fijo: el color sigue a la placa
    ("stm32f411", "STM32F411", "#eb6834"),
    ("esp32", "ESP32", "#1baf7a"),
    ("rp2350", "RP2350", "#eda100"),
]

CPU_TESTS = [  # (prueba, etiqueta, True si más alto es mejor)
    ("float_mul_suma", "float mul+suma", True),
    ("double_mul_suma", "double mul+suma", True),
    ("float_div", "float división", False),
    ("float_sqrt", "float raíz", False),
    ("int32_mul_suma", "int32 mul+suma", True),
    ("memcpy", "memcpy", True),
    ("lectura_dispersa", "lectura dispersa", False),
]

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "font.family": "sans-serif", "font.size": 10,
    "text.color": INK, "axes.labelcolor": INK2, "axes.titlecolor": INK,
    "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "axes.edgecolor": BASE, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "xtick.color": MUTED, "ytick.color": MUTED, "xtick.labelcolor": INK2,
    "ytick.labelcolor": INK2, "legend.frameon": False, "lines.linewidth": 2,
})


# --- Datos ------------------------------------------------------------------------
def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path) as fh:
        return list(csv.DictReader(fh))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def col(rows, key):
    return [num(r[key]) for r in rows]


def n_dirs(d):
    return sorted((int(p.rsplit("N", 1)[1]), p) for p in glob.glob(os.path.join(d, "N*")))


def load_board(d):
    """datos/<placa>/N<n>/ -> {n: entrada}. Si la guía no entró en la RAM no hay
    plan en frío y la entrada queda con ok = False. Si QOCO falló a mitad del plan
    (ERROR_SOLVER), los tiempos valen igual y queda marcado en fallo_solver."""
    out = {}
    for n, nd in n_dirs(d):
        paper = next((r for r in read_csv(os.path.join(nd, "cold.csv"))
                      if r["escenario"] == "paper"), None)
        out[n] = {
            "plat": {r["clave"]: r["valor"] for r in read_csv(os.path.join(nd, "plat.csv"))},
            "mem": {r["clave"]: r["bytes"] for r in read_csv(os.path.join(nd, "mem.csv"))},
            "cpu": {r["prueba"]: (num(r["valor"]), r["unidad"])
                    for r in read_csv(os.path.join(nd, "cpu.csv"))},
            "runs": read_csv(os.path.join(nd, "runs.csv")),
            "paper": paper,
            "traj": [r for r in read_csv(os.path.join(nd, "traj.csv"))
                     if r["escenario"] == "paper"],
            "ok": paper is not None and num(paper["iter"]) > 0,
            "fallo_solver": paper is not None and paper["estado"] == "ERROR_SOLVER",
        }
    return out


def load(data):
    P = {}
    for key, _, _ in PLATFORMS:
        d = os.path.join(data, key)
        if n_dirs(d):
            P[key] = load_board(d)
    return P


def plats(P):
    return [(k, lab, c) for k, lab, c in PLATFORMS if k in P]


def ok_ns(E):
    return [n for n in sorted(E) if E[n]["ok"]]


def per_iter_ms(e):
    return num(e["paper"]["t_med_ms"]) / num(e["paper"]["iter"])


def ram_needed_kb(e):
    return (num(e["mem"].get("sizeof_guidance")) + num(e["mem"].get("heap_qoco"))) / 1024


def cpu_of(E):
    for n in sorted(E):
        if E[n]["cpu"]:
            return E[n]["cpu"]
    return {}


def mean(rows, key):
    v = col(rows, key)
    return sum(v) / len(v)


def save(fig, img, name):
    fig.savefig(os.path.join(img, name), dpi=150, bbox_inches="tight")
    plt.close(fig)


def legend_below(fig, ax, ncol):
    h, lab = ax.get_legend_handles_labels()
    fig.legend(h, lab, loc="upper center", bbox_to_anchor=(0.5, 0.0), ncol=ncol, fontsize=8)


# --- Gráficos ---------------------------------------------------------------------
def fig_nodos(E, img):
    """El mismo plan con el N más chico y el más grande: cada punto es un nodo."""
    fig, axes = plt.subplots(1, 2, figsize=(9, 4.2))
    for ax, n in zip(axes, (min(E), max(E))):
        e, nn = col(E[n]["traj"], "e"), col(E[n]["traj"], "n")
        ax.plot(e, nn, color=LINE, lw=1.5, zorder=2)
        ax.plot(e, nn, "o", ms=6, color=LINE, mec=SURFACE, mew=1.5, zorder=3)
        ax.plot(e[0], nn[0], "s", ms=8, color=INK2, mec=SURFACE, zorder=4)
        ax.plot(0, 0, "X", ms=10, color=CRITICAL, mec=SURFACE, zorder=4)
        ax.annotate("liberación", (e[0], nn[0]), xytext=(6, 6), textcoords="offset points",
                    fontsize=8, color=INK2)
        ax.annotate("blanco", (0, 0), xytext=(6, -12), textcoords="offset points",
                    fontsize=8, color=INK2)
        ax.set_title(f"PG_N = {n}: {n} nodos, uno cada {num(E[n]['paper']['dt_s']):.1f} s")
        ax.set_xlabel("Este [m]")
        ax.set_aspect("equal", adjustable="datalim")
    axes[0].set_ylabel("Norte [m]")
    t_vuelo = num(E[min(E)]["paper"]["t_vuelo_s"])
    fig.suptitle(f"Cada punto es un nodo del plan (escenario del paper, {t_vuelo:.0f} s de vuelo)",
                 x=0.01, ha="left", fontsize=10, color=INK2)
    save(fig, img, "nodos.png")


def fig_tiempo(P, img):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for k, lab, c in plats(P):
        ns = ok_ns(P[k])
        axes[0].semilogy(ns, [per_iter_ms(P[k][n]) for n in ns], "o-", color=c, ms=6,
                         mec=SURFACE, mew=1.5, label=lab)
        axes[1].semilogy(ns, [num(P[k][n]["paper"]["t_med_ms"]) for n in ns], "o-",
                         color=c, ms=6, mec=SURFACE, mew=1.5, label=lab)
    for ax, title in ((axes[0], "Una iteración SCP (escenario del paper)"),
                      (axes[1], "Plan completo (escenario del paper)")):
        ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
        ax.yaxis.set_minor_formatter(
            FuncFormatter(lambda v, _: f"{v:g}" if f"{v:g}"[0] in "235" else ""))
        ax.set_xlabel("PG_N")
        ax.set_ylabel("tiempo [ms], escala log")
        ax.set_title(title)
    legend_below(fig, axes[0], len(plats(P)))
    fig.suptitle("Velocidad: cuánto tarda la guía en cada placa (mediana)",
                 x=0.01, ha="left", fontsize=10, color=INK2)
    save(fig, img, "plataformas_tiempo.png")


def fig_memoria(P, img):
    fig, ax = plt.subplots(figsize=(7.5, 4))
    for k, lab, c in plats(P):
        E = P[k]
        ns = ok_ns(E)
        ax.plot(ns, [ram_needed_kb(E[n]) for n in ns], "o-", color=c, ms=6, mec=SURFACE,
                mew=1.5, label=f"{lab}: RAM que usa la guía")
        bad = [n for n in sorted(E) if not E[n]["ok"]]
        if bad:  # lo que pide en otra placa (acá solo llegó a pedir una parte)
            need = [max([ram_needed_kb(P[o][n]) for o in P
                         if o != k and n in P[o] and P[o][n]["ok"]] or [ram_needed_kb(E[n])])
                    for n in bad]
            ax.plot(bad, need, "X", color=c, ms=10, mec=SURFACE, label=f"{lab}: no entró")
        if ns:  # RAM libre para la guía = heap libre + lo que ya usa
            avail = max(ram_needed_kb(E[n]) + num(E[n]["mem"].get("heap_libre")) / 1024
                        for n in ns)
            ax.axhline(avail, color=c, lw=1, ls="--")
            ax.text(0.99, avail, f"{lab}: disponible {avail:.0f} KB",
                    transform=ax.get_yaxis_transform(), ha="right", va="bottom", fontsize=8,
                    color=INK2)
    ax.set_xlabel("PG_N")
    ax.set_ylabel("RAM [KB]")
    ax.set_title("Memoria: RAM que pide la guía y RAM libre en cada placa")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncol=2, fontsize=8)
    save(fig, img, "plataformas_memoria.png")


def slowdown(P, k):
    """Veces más lenta que la placa más rápida en cada prueba (1 = la más rápida), y en
    una iteración SCP del escenario del paper (con N=16 si está en todas)."""
    cpus = {o: cpu_of(P[o]) for o in P}
    out = {}
    for t, _, higher in CPU_TESTS:
        vals = [c[t][0] for c in cpus.values() if t in c]
        if t in cpus[k] and vals:
            me = cpus[k][t][0]
            out[t] = max(vals) / me if higher else me / min(vals)
    common = sorted(set.intersection(*(set(ok_ns(P[o])) for o in P)))
    if common:
        n = 16 if 16 in common else common[len(common) // 2]
        out["guia"] = per_iter_ms(P[k][n]) / min(per_iter_ms(P[o][n]) for o in P)
    return out


def fig_cpu(P, img):
    XMAX = 5.0  # una barra más larga (memcpy del F411) se recorta y lo dice
    boards = plats(P)
    tests = CPU_TESTS + [("guia", "la guía (1 iteración SCP)", True)]
    fig, ax = plt.subplots(figsize=(9, 0.55 * len(tests) * len(boards) + 1.2))
    h = 0.8 / len(boards)
    for i, (k, lab, c) in enumerate(boards):
        sd = slowdown(P, k)
        ys = [j + (i - (len(boards) - 1) / 2) * h for j in range(len(tests))]
        vals = [sd.get(t, float("nan")) for t, _, _ in tests]
        bars = ax.barh(ys, [min(v, XMAX) for v in vals], h, color=c, label=lab,
                       edgecolor=SURFACE, linewidth=2)
        for b, v in zip(bars, vals):
            if v == v:
                ax.annotate(f"{v:.1f}×" + (" (fuera de escala)" if v > XMAX else ""),
                            (min(v, XMAX), b.get_y() + b.get_height() / 2), xytext=(3, 0),
                            textcoords="offset points", va="center", fontsize=7, color=INK2)
    ax.set_xlim(0, XMAX * 1.25)
    ax.axvline(1, color=MUTED, lw=1, ls="--")
    ax.set_yticks(range(len(tests)), [lab for _, lab, _ in tests])
    ax.invert_yaxis()
    ax.set_xlabel("veces más lenta que la placa más rápida en esa prueba (1× = la más rápida)")
    ax.set_title("Potencia de cálculo: cada operación, comparada entre placas")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=len(boards), fontsize=8)
    save(fig, img, "plataformas_cpu.png")


def fig_vuelo(P, img):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for k, lab, c in plats(P):
        ns = [n for n in ok_ns(P[k]) if P[k][n]["runs"]]
        for ax, key in ((axes[0], "dist_m"), (axes[1], "ctrl_perdidos")):
            ax.plot(ns, [mean(P[k][n]["runs"], key) for n in ns], "o-", color=c, ms=6,
                    mec=SURFACE, mew=1.5, label=lab)
    axes[0].set_ylabel("distancia media al blanco [m]")
    axes[0].set_title("Precisión del aterrizaje")
    axes[1].set_ylabel("ciclos de control perdidos por vuelo")
    axes[1].set_title("Ciclos del controlador (50 ms) perdidos calculando")
    for ax in axes:
        ax.set_xlabel("PG_N")
        ax.set_ylim(bottom=0)
    legend_below(fig, axes[0], len(plats(P)))
    fig.suptitle("Efecto en el vuelo simulado (el tiempo de cálculo se descuenta del vuelo)",
                 x=0.01, ha="left", fontsize=10, color=INK2)
    save(fig, img, "plataformas_vuelo.png")


# --- Tablas -----------------------------------------------------------------------
def tablas(P, img):
    pl = plats(P)
    first = {k: P[k][min(P[k])] for k, _, _ in pl}
    head = "| | " + " | ".join(lab for _, lab, _ in pl) + " |"
    sep = "|---|" + "---|" * len(pl)
    L = [head, sep]
    for key, name in (("placa", "placa"), ("cpu", "CPU"), ("mhz", "reloj [MHz]"),
                      ("ram_kb", "SRAM del chip [KB]"), ("compilador", "compilador (GCC)")):
        L.append(f"| {name} | " + " | ".join(first[k]["plat"].get(key, "-") for k, _, _ in pl)
                 + " |")

    L += ["", "Potencia de cálculo (valor medido):", "", head, sep]
    for t, name, _ in CPU_TESTS:
        cells = []
        for k, _, _ in pl:
            v = cpu_of(P[k]).get(t)
            cells.append(f"{v[0]:g} {v[1]}" if v else "-")
        L.append(f"| {name} | " + " | ".join(cells) + " |")
    cells = []
    for k, _, _ in pl:
        v, mhz = cpu_of(P[k]).get("float_mul_suma"), num(first[k]["plat"].get("mhz"))
        cells.append(f"{v[0] / mhz:.2f}" if v and mhz else "-")
    L.append("| float mul+suma por ciclo de reloj | " + " | ".join(cells) + " |")

    L += ["", "Veces más lenta que la placa más rápida en esa prueba:", "", head, sep]
    sds = {k: slowdown(P, k) for k, _, _ in pl}
    for t, name, _ in CPU_TESTS + [("guia", "la guía: 1 iteración SCP", True)]:
        L.append(f"| {name} | " + " | ".join(f"{sds[k][t]:.1f}×" if t in sds[k] else "-"
                                             for k, _, _ in pl) + " |")

    def runs(f):
        return lambda e: f(e["runs"]) if e["runs"] else "-"

    star = lambda e: "*" if e["fallo_solver"] else ""  # noqa: E731
    ns = sorted({n for k, _, _ in pl for n in P[k]})
    for title, f in (
        ("RAM que usa la guía [KB] (✗ = no entró)",
         lambda e: f"{ram_needed_kb(e):.0f}" + ("" if e["ok"] else " ✗")),
        ("Heap libre después de iniciar la guía [KB]",
         lambda e: f"{num(e['mem'].get('heap_libre')) / 1024:.0f}"),
        ("Plan completo, escenario del paper [ms] (* = QOCO falló a mitad del plan)",
         lambda e: f"{num(e['paper']['t_med_ms']):.0f}{star(e)}" if e["ok"] else "-"),
        ("Una iteración SCP, escenario del paper [ms] (* = QOCO falló a mitad del plan)",
         lambda e: f"{per_iter_ms(e):.2f}{star(e)}" if e["ok"] else "-"),
        ("Peor re-plan en vuelo [ms]", runs(lambda r: f"{max(col(r, 'replan_ms_max')):.0f}")),
        ("Distancia media al blanco, vuelos simulados [m]",
         runs(lambda r: f"{mean(r, 'dist_m'):.1f}")),
        ("Tiempo con los frenos congelados por vuelo [s]",
         runs(lambda r: f"{mean(r, 'bloqueo_total_s'):.1f}")),
        ("Ciclos de control perdidos por vuelo (media)",
         runs(lambda r: f"{mean(r, 'ctrl_perdidos'):.0f}")),
        ("Re-plans rechazados por ε ≥ 1 m/s",
         runs(lambda r: f"{sum(col(r, 'replans_eps')):.0f} de {sum(col(r, 'replans')):.0f}")),
        ("Re-plans con falla del solver",
         runs(lambda r: f"{sum(col(r, 'replans_err')):.0f} de {sum(col(r, 'replans')):.0f}")),
        ("Pila máxima usada [B]", lambda e: e["mem"].get("pila_max", "-")),
    ):
        L += ["", f"{title}:", "",
              "| placa | " + " | ".join(f"PG_N={n}" for n in ns) + " |",
              "|---|" + "---|" * len(ns)]
        for k, lab, _ in pl:
            L.append(f"| {lab} | " + " | ".join(f(P[k][n]) if n in P[k] else "-" for n in ns)
                     + " |")
    with open(os.path.join(img, "tablas_plataformas.md"), "w") as fh:
        fh.write("\n".join(L) + "\n")


def main():
    data, img = sys.argv[1], sys.argv[2]
    os.makedirs(img, exist_ok=True)
    P = load(data)
    if not P:
        sys.exit(f"no hay datos de placas en {data}")
    # Nodos: la primera placa que tenga el N más chico y el más grande.
    E = next(P[k] for k, _, _ in plats(P) if P[k][min(P[k])]["ok"] and P[k][max(P[k])]["ok"])
    fig_nodos(E if "esp32" not in P else P["esp32"], img)
    if len(P) > 1:
        for f in (fig_tiempo, fig_memoria, fig_cpu, fig_vuelo):
            f(P, img)
    tablas(P, img)


if __name__ == "__main__":
    main()

"""Figures of the scalability study, drawn from the raw result files.

    python scripts/plot_scalability.py            # results/hpc/raw/*.json -> docs/figures/performance/*.png and *.svg

Every point is a median of the repeats stored in the raw file; bars show the smallest and largest repeat.
A figure whose input file is missing is skipped. Colours: one fixed colour per workload or device.
"""
import json, os, sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAW, OUT = os.path.join(ROOT, "results", "hpc", "raw"), os.path.join(ROOT, "docs", "figures", "performance")
BLUE, ORANGE, AQUA, INK, MUTED, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e3e3e3"
SEQ = ["#a9cdf5", "#6fa9ec", "#257de0", "#1659ad", "#0b3570"]          # one hue, light to dark: number of active parts
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "text.color": INK,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True, "legend.frameon": False, "figure.dpi": 100, "savefig.dpi": 200,
                     "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left", "svg.fonttype": "none"})
WORKLOAD = {"manipulation": ("Robot manipulation (plan, pick and place 4 tubes)", BLUE), "area_127": ("Work area physics (127 loose parts)", ORANGE)}
made = []


def raw(name):
    p = os.path.join(RAW, name + ".json")
    return json.load(open(p)) if os.path.exists(p) else None


def save(fig, name):
    os.makedirs(OUT, exist_ok=True)
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(os.path.join(OUT, f"{name}.{ext}"), bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    made.append(name)


def core_bands(ax, hw, top):
    """Which kind of logical CPU the workers beyond a count run on."""
    p, e = len(hw["performance_cores_first_thread"]), len(hw["efficiency_cores"])
    for i, (x0, x1, label) in enumerate(((0.5, p + 0.5, f"{p} performance\ncores"), (p + 0.5, p + e + 0.5, f"+ {e} efficiency\ncores"), (p + e + 0.5, hw["logical_cpus"] + 0.5, "+ second\nthreads"))):
        ax.axvspan(x0, x1, color="#f4f4f4" if i == 1 else "white", zorder=0, lw=0)
        ax.text((x0 + x1) / 2, top * 0.985, label, ha="center", va="top", fontsize=8, color=MUTED, linespacing=1.1)


def strong():
    data = {k: raw(f"strong_{k}") for k in WORKLOAD}
    data = {k: v for k, v in data.items() if v}
    if not data:
        return
    hw = next(iter(data.values()))["hardware"]
    n = hw["logical_cpus"]
    # 1. speedup
    fig, ax = plt.subplots(figsize=(7.2, 4.6))
    ax.plot([1, n], [1, n], color=MUTED, lw=1.2, ls=(0, (4, 3)), label="Ideal (linear)")
    ends = []
    for k, d in data.items():
        rows = d["rows"]; t1 = rows[0]["execution_s_median"]
        p = [r["workers"] for r in rows]; s = [t1 / r["execution_s_median"] for r in rows]
        err = [[t1 / r["execution_s_median"] - t1 / r["execution_s_max"] for r in rows], [t1 / r["execution_s_min"] - t1 / r["execution_s_median"] for r in rows]]
        ax.errorbar(p, s, yerr=err, color=WORKLOAD[k][1], lw=2, marker="o", ms=6, capsize=3, label=WORKLOAD[k][0])
        ends.append((s[-1], p[-1]))
    for j, (v, x) in enumerate(sorted(ends, reverse=True)):
        ax.annotate(f"{v:.1f}x", (x, v), textcoords="offset points", xytext=(7, 3 if j == 0 else -9), fontsize=9)
    core_bands(ax, hw, n * 1.0)
    ax.set(xlabel="Parallel worker processes", ylabel="Speedup S(p) = T(1) / T(p)", xlim=(0.5, n + 1.8), ylim=(0, n + 1), xticks=[r["workers"] for r in rows])
    ax.set_title("CPU strong scaling: speedup on one workstation")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 0.88))
    save(fig, "cpu_strong_speedup")
    # 2. efficiency
    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    ax.axhline(1.0, color=MUTED, lw=1.2, ls=(0, (4, 3)), label="Ideal")
    ends = []
    for k, d in data.items():
        rows = d["rows"]; t1 = rows[0]["execution_s_median"]
        p = np.array([r["workers"] for r in rows]); e = np.array([t1 / r["execution_s_median"] for r in rows]) / p
        lo = e - np.array([t1 / r["execution_s_max"] for r in rows]) / p; hi = np.array([t1 / r["execution_s_min"] for r in rows]) / p - e
        ax.errorbar(p, e, yerr=[lo, hi], color=WORKLOAD[k][1], lw=2, marker="o", ms=6, capsize=3, label=WORKLOAD[k][0])
        ends.append((e[-1], p[-1]))
    for j, (v, x) in enumerate(sorted(ends, reverse=True)):
        ax.annotate(f"{v:.2f}", (x, v), textcoords="offset points", xytext=(7, 3 if j == 0 else -9), fontsize=9)
    core_bands(ax, hw, 1.18)
    ax.set(xlabel="Parallel worker processes", ylabel="Parallel efficiency E(p) = S(p) / p", xlim=(0.5, n + 1.8), ylim=(0, 1.2), xticks=list(p))
    ax.set_title("CPU strong scaling: parallel efficiency")
    ax.legend(loc="lower left")
    save(fig, "cpu_parallel_efficiency")
    # 3. execution time
    fig, ax = plt.subplots(figsize=(7.2, 4.4))
    for k, d in data.items():
        rows = d["rows"]; t1 = rows[0]["execution_s_median"]
        p = [r["workers"] for r in rows]; t = [r["execution_s_median"] for r in rows]
        err = [[r["execution_s_median"] - r["execution_s_min"] for r in rows], [r["execution_s_max"] - r["execution_s_median"] for r in rows]]
        ax.plot(p, [t1 / x for x in p], color=WORKLOAD[k][1], lw=1, ls=(0, (4, 3)), alpha=0.7)
        ax.errorbar(p, t, yerr=err, color=WORKLOAD[k][1], lw=2, marker="o", ms=6, capsize=3, label=f"{WORKLOAD[k][0]}: {d['fixed_tasks']} scenarios")
        ax.annotate(f"{t[0]:.0f} s", (p[0], t[0]), textcoords="offset points", xytext=(8, 2), fontsize=9)
        ax.annotate(f"{t[-1]:.1f} s", (p[-1], t[-1]), textcoords="offset points", xytext=(-4, 8), fontsize=9, ha="right")
    ax.plot([], [], color=MUTED, lw=1, ls=(0, (4, 3)), label="Ideal T(1) / p")
    ax.set_xscale("log", base=2); ax.set_yscale("log")
    ax.set(xlabel="Parallel worker processes (log scale)", ylabel="Execution time T(p), seconds (log scale)", xticks=p, xticklabels=[str(x) for x in p])
    ax.set_title("CPU strong scaling: time to finish a fixed workload")
    ax.legend(loc="lower left")
    save(fig, "cpu_strong_time")


def weak():
    data = {k: raw(f"weak_{k}") for k in WORKLOAD}
    data = {k: v for k, v in data.items() if v}
    if not data:
        return
    hw = next(iter(data.values()))["hardware"]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10.5, 4.6))
    handles = []
    for k, d in data.items():
        rows = d["rows"]; p = [r["workers"] for r in rows]; c = WORKLOAD[k][1]
        t = [r["execution_s_median"] for r in rows]
        err = [[r["execution_s_median"] - r["execution_s_min"] for r in rows], [r["execution_s_max"] - r["execution_s_median"] for r in rows]]
        a1.errorbar(p, t, yerr=err, color=c, lw=2, marker="o", ms=6, capsize=3)
        a1.axhline(t[0], color=c, lw=1, ls=(0, (4, 3)), alpha=0.7)
        thr = [r["tasks_per_s_median"] for r in rows]
        a2.plot(p, [thr[0] * x for x in p], color=c, lw=1, ls=(0, (4, 3)), alpha=0.7)
        handles.append(a2.plot(p, thr, color=c, lw=2, marker="o", ms=6, label=f"{WORKLOAD[k][0]}: {d['tasks_per_worker']} scenarios per worker")[0])
        a2.annotate(f"{thr[-1]:.1f}", (p[-1], thr[-1]), textcoords="offset points", xytext=(6, -3), fontsize=9)
    handles.append(a1.plot([], [], color=MUTED, lw=1, ls=(0, (4, 3)), label="Ideal: constant time, linear throughput")[0])
    top1, top2 = a1.get_ylim()[1] * 1.12, a2.get_ylim()[1] * 1.08
    core_bands(a1, hw, top1); core_bands(a2, hw, top2)
    a1.set(xlabel="Parallel worker processes", ylabel="Execution time (slowest worker), seconds", xticks=p, ylim=(0, top1), xlim=(0.5, 24.8)); a1.set_title("CPU weak scaling: execution time")
    a2.set(xlabel="Parallel worker processes", ylabel="Scenarios finished per second", xticks=p, ylim=(0, top2), xlim=(0.5, 26.5)); a2.set_title("Aggregate throughput")
    fig.tight_layout()
    fig.legend(handles=handles, loc="upper center", ncol=1, bbox_to_anchor=(0.5, 0.0))
    save(fig, "cpu_weak_scaling")


def gpu():
    parts = [27, 77, 127, 227, 427]
    data = {n: raw(f"gpu_batch_area_{n}") for n in parts}
    data = {n: v for n, v in data.items() if v and v["gpu"]}
    man = raw("manipulation_replay")
    if not data:
        return
    # 5. throughput against the number of environments
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10.5, 4.5))
    for i, (n, d) in enumerate(data.items()):
        g = d["gpu"]; w = [r["worlds"] for r in g]; c = SEQ[parts.index(n)]
        y = [r["world_steps_per_s_median"] for r in g]
        err = [[r["world_steps_per_s_median"] - r["world_steps_per_s_min"] for r in g], [r["world_steps_per_s_max"] - r["world_steps_per_s_median"] for r in g]]
        a1.errorbar(w, y, yerr=err, color=c, lw=2, marker="o", ms=5, capsize=2, label=f"Work area, {n} loose parts")
        a2.plot(w, [r["steps_per_s_per_world"] for r in g], color=c, lw=2, marker="o", ms=5)
    if man and man["gpu"]:
        g = man["gpu"]; w = [r["worlds"] for r in g]
        a1.errorbar(w, [r["world_steps_per_s_median"] for r in g], yerr=[[r["world_steps_per_s_median"] - r["world_steps_per_s_min"] for r in g], [r["world_steps_per_s_max"] - r["world_steps_per_s_median"] for r in g]],
                    color=ORANGE, lw=2, marker="s", ms=5, capsize=2, label="Robot manipulation replay (4 tubes)")
        a2.plot(w, [r["steps_per_s_per_world"] for r in g], color=ORANGE, lw=2, marker="s", ms=5)
    for ax in (a1, a2):
        ax.set_xscale("log", base=2); ax.set_yscale("log")
        ax.set_xticks([32, 64, 128, 256, 512, 1024, 2048, 4096]); ax.set_xticklabels(["32", "64", "128", "256", "512", "1024", "2048", "4096"])
        ax.set_xlabel("Parallel environments on one GPU (log scale)")
    a1.set_ylabel("Environment steps per second, all environments (log scale)"); a1.set_title("GPU batching (MuJoCo Warp, RTX 4090): throughput")
    a2.set_ylabel("Steps per second of one environment (log scale)"); a2.set_title("Rate of each environment")
    fig.legend(*a1.get_legend_handles_labels(), loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.12))
    save(fig, "gpu_batch_throughput")
    # 6. CPU against GPU by scene complexity
    fig, ax = plt.subplots(figsize=(7.4, 4.6))
    ns = list(data)
    cpu = lambda d, p: next((r["steps_per_s_median"] for r in d["cpu"] if r["workers"] == p), None)
    series = [("MuJoCo, 1 CPU core", [cpu(data[n], 1) for n in ns], MUTED, "o"), ("MuJoCo, 8 performance cores", [cpu(data[n], 8) for n in ns], AQUA, "o"),
              ("MuJoCo, all 24 logical CPUs", [cpu(data[n], 24) for n in ns], BLUE, "o"),
              ("MuJoCo Warp, 1 GPU, best batch size", [max(r["world_steps_per_s_median"] for r in data[n]["gpu"]) for n in ns], ORANGE, "s")]
    for label, y, c, mk in series:
        if all(v is not None for v in y):
            ax.plot(ns, y, color=c, lw=2, marker=mk, ms=6, label=label)
    for n in ns:
        best = max(data[n]["gpu"], key=lambda r: r["world_steps_per_s_median"])
        top = best["world_steps_per_s_median"] > max(r["steps_per_s_median"] for r in data[n]["cpu"])
        ax.annotate(f"{best['worlds']:,} env.", (n, best["world_steps_per_s_median"]), textcoords="offset points", xytext=(0, 8 if top else -19), fontsize=8, ha="center", color=MUTED)
    ax.set_xscale("log"); ax.set_yscale("log")
    ax.set_xticks(ns); ax.set_xticklabels([str(n) for n in ns]); ax.minorticks_off()
    ax.set(xlabel="Active loose parts in the work area (log scale)", ylabel="Environment steps per second (log scale)")
    ax.set_title("CPU against GPU for work areas of growing size")
    ax.legend(loc="lower left")
    save(fig, "cpu_vs_gpu_scene_complexity")


def manipulation():
    man = raw("manipulation_replay")
    if not man or not man["gpu"]:
        return
    fig, ax = plt.subplots(figsize=(7.6, 4.8))
    g = man["gpu"]; w = [r["worlds"] for r in g]; y = [r["episodes_per_s"] for r in g]
    xr = w[-1] * 1.12
    styles = {1: (MUTED, "1 CPU core"), 8: (AQUA, "8 performance cores"), 24: (BLUE, "all 24 logical CPUs")}
    for r in man["cpu"]:
        c, lab = styles.get(r["workers"], (INK, f"{r['workers']} workers"))
        v = r["episodes_per_s_median"]
        ax.axhline(v, color=c, lw=2, label=f"MuJoCo, {lab}: recorded run replayed, {v:.1f} per second")
    cl = raw("strong_manipulation")
    if cl:
        v = cl["rows"][-1]["tasks_per_s_median"]
        ax.axhline(v, color=BLUE, lw=1.5, ls=(0, (4, 3)), label=f"MuJoCo, {cl['rows'][-1]['workers']} logical CPUs: closed loop with planner and controller, {v:.1f} per second")
    ax.plot(w, y, color=ORANGE, lw=2, marker="s", ms=6, label=f"MuJoCo Warp, 1 GPU: recorded run replayed, up to {y[-1]:.1f} per second")
    ax.text(xr, y[-1], f"{y[-1]:.1f}", fontsize=9, va="center")
    ax.set_xscale("log", base=2); ax.set_yscale("log")
    ax.set_xticks(w); ax.set_xticklabels([f"{x:,}" for x in w]); ax.set_xlim(w[0] * 0.8, w[-1] * 1.5)
    ax.set(xlabel="Parallel environments on the GPU (log scale)", ylabel="Rehearsals of one batch per second (log scale)")
    ax.set_title("Active robotic manipulation: CPU against GPU")
    fig.tight_layout()
    fig.legend(*ax.get_legend_handles_labels(), loc="upper center", ncol=1, bbox_to_anchor=(0.5, 0.0), fontsize=9)
    save(fig, "cpu_vs_gpu_manipulation")


def cores():
    for wk in ("manipulation", "area"):
        files = {pol: raw(f"cores_{wk}_{pol}") for pol in ("p_e_smt", "e_only", "p_smt")}
        if not all(files.values()):
            continue
        row = lambda pol, p: next(r for r in files[pol]["rows"] if r["workers"] == p)
        bars = [("1 performance core", row("p_e_smt", 1)), ("1 efficiency core", row("e_only", 1)), ("1 performance core, both threads", row("p_smt", 2)),
                ("8 performance cores", row("p_e_smt", 8)), ("8 efficiency cores", row("e_only", 8)), ("4 performance cores, both threads", row("p_smt", 8)),
                ("8 performance + 8 efficiency cores", row("p_e_smt", 16)), ("8 performance cores, both threads", row("p_smt", 16)), ("All 24 logical CPUs", row("p_e_smt", 24))]
        fig, ax = plt.subplots(figsize=(7.6, 4.4))
        y = np.arange(len(bars))[::-1]
        v = [b[1]["tasks_per_s_median"] for b in bars]
        ax.barh(y, v, height=0.62, color=BLUE)
        for yi, vi, b in zip(y, v, bars):
            ax.text(vi + max(v) * 0.01, yi, f"{vi:.1f}", va="center", fontsize=9)
        ax.set_yticks(y); ax.set_yticklabels([b[0] for b in bars]); ax.tick_params(axis="y", colors=INK)
        ax.grid(axis="y", visible=False)
        ax.set(xlabel="Scenarios finished per second", xlim=(0, max(v) * 1.1))
        ax.set_title(f"Kinds of CPU core: {'robot manipulation' if wk == 'manipulation' else 'work area physics'} workload")
        save(fig, f"cpu_core_kinds_{wk}")


if __name__ == "__main__":
    for f in (strong, weak, gpu, manipulation, cores):
        f()
    print("figures:", ", ".join(made) if made else "none (no raw files)")

"""CPU strong and weak scaling of independent simulation scenarios on one machine.

    python scripts/bench_cpu_scaling.py --workload manipulation --mode strong --tasks 480 --workers 1,2,4,8,12,16,24 --out results/hpc/raw/strong_manipulation.json
    python scripts/bench_cpu_scaling.py --workload manipulation --mode weak --tasks-per-worker 20 --workers 1,2,4,8,12,16,24 --out ...
    python scripts/bench_cpu_scaling.py --workload area --mode strong --tasks 96 --policy p_smt --workers 2,8,16 --out ...

Each worker is a separate process pinned to one logical CPU (--policy gives the order in which logical CPUs
are used). A worker first initialises (imports, model compilation, one warm-up task); this is timed
separately. All workers then start together.
  strong  a fixed list of tasks is shared: workers take the next task from a common queue until it is empty.
  weak    every worker runs the same number of its own tasks.
The execution time T is the time from the common start to the end of the last task. Each configuration is
repeated (--repeats) and every repeat is stored. Nothing here uses more than one machine.
"""
import argparse, json, os, sys, time
from multiprocessing import get_context

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import workloads as WL


def worker(k, cpu, wl_name, wl_kw, tasks, q, ready, start, results):
    os.sched_setaffinity(0, {cpu})
    t0 = time.perf_counter()
    wl = WL.make(wl_name, **wl_kw)
    wl.init()
    init_s = time.perf_counter() - t0
    ready.put((k, init_s, wl.describe))
    start.wait()
    done, c0 = [], time.process_time()
    while True:
        i = q.get() if tasks is None else (tasks.pop(0) if tasks else None)
        if i is None:
            break
        t = time.perf_counter()
        r = wl.run(i)
        done.append({"task": i, "wall_s": time.perf_counter() - t, **r})
    results.put({"worker": k, "cpu": cpu, "init_s": init_s, "end": time.perf_counter(), "cpu_s": time.process_time() - c0, "max_rss_mb": WL.max_rss_mb(), "tasks": done})


def run_once(p, cpus, wl_name, wl_kw, mode, n_tasks, per_worker):
    ctx = get_context("fork")
    q, ready, results, start = ctx.Queue(), ctx.Queue(), ctx.Queue(), ctx.Event()
    if mode == "strong":
        for i in range(n_tasks):
            q.put(i)
        for _ in range(p):
            q.put(None)
        lists = [None] * p
    else:
        lists = [list(range(k * per_worker, (k + 1) * per_worker)) for k in range(p)]
    ps = [ctx.Process(target=worker, args=(k, cpus[k], wl_name, wl_kw, lists[k], q, ready, start, results)) for k in range(p)]
    t_launch = time.perf_counter()
    [x.start() for x in ps]
    inits = WL.collect(ready, ps, what="worker initialisation")
    init_wall = time.perf_counter() - t_launch
    t0 = time.perf_counter()
    start.set()
    res = WL.collect(results, ps, what="worker results")
    [x.join() for x in ps]
    tasks = [t for r in res for t in r["tasks"]]
    T = max(r["end"] for r in res) - t0
    return {"workers": p, "cpus": cpus[:p], "execution_s": T, "initialisation_wall_s": init_wall, "initialisation_per_worker_s": float(np.median([i[1] for i in inits])),
            "tasks": len(tasks), "steps": int(sum(t["steps"] for t in tasks)), "simulated_s": float(sum(t["sim_s"] for t in tasks)),
            "tasks_per_s": len(tasks) / T, "steps_per_s": sum(t["steps"] for t in tasks) / T, "simulated_s_per_wall_s": sum(t["sim_s"] for t in tasks) / T,
            "items_ok": int(sum(t["ok"] for t in tasks)), "items": int(sum(t["items"] for t in tasks)), "all_finite": all(t["finite"] for t in tasks),
            "cpu_s_total": float(sum(r["cpu_s"] for r in res)), "max_rss_mb_per_worker": float(np.median([r["max_rss_mb"] for r in res])), "max_rss_mb_sum": float(sum(r["max_rss_mb"] for r in res)),
            "tasks_by_worker": {str(r["cpu"]): len(r["tasks"]) for r in res}, "task_wall_s_median_by_cpu": {str(r["cpu"]): float(np.median([t["wall_s"] for t in r["tasks"]])) for r in res if r["tasks"]},
            "worker_end_spread_s": float(max(r["end"] for r in res) - min(r["end"] for r in res))}, inits[0][2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workload", choices=("manipulation", "area"), default="manipulation")
    ap.add_argument("--mode", choices=("strong", "weak"), default="strong")
    ap.add_argument("--workers", default="1,2,4,8,12,16,24")
    ap.add_argument("--policy", default="p_e_smt", choices=("p_e_smt", "p_smt", "p_smt_e", "e_only"))
    ap.add_argument("--tasks", type=int, default=480); ap.add_argument("--tasks-per-worker", type=int, default=20)
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--batch", default=None); ap.add_argument("--xml", default=None)
    ap.add_argument("--out", required=True); ap.add_argument("--label", default="")
    a = ap.parse_args()
    kw = {"batch": a.batch} if a.workload == "manipulation" else {"xml": a.xml}
    topo = WL.cpu_topology()
    order = WL.affinity_order(a.policy, topo)
    out = {"label": a.label, "mode": a.mode, "policy": a.policy, "logical_cpu_order": order, "hardware": WL.hardware(),
           "fixed_tasks": a.tasks if a.mode == "strong" else None, "tasks_per_worker": a.tasks_per_worker if a.mode == "weak" else None, "repeats": a.repeats, "rows": []}
    for p in [int(x) for x in a.workers.split(",")]:
        if p > len(order):
            continue
        runs = []
        for _ in range(a.repeats):
            r, desc = run_once(p, order, a.workload, kw, a.mode, a.tasks, a.tasks_per_worker)
            runs.append(r)
            out["workload"] = desc
        T = [r["execution_s"] for r in runs]
        row = {"workers": p, "cpus": order[:p], "execution_s_median": float(np.median(T)), "execution_s_min": min(T), "execution_s_max": max(T),
               "steps_per_s_median": float(np.median([r["steps_per_s"] for r in runs])), "tasks_per_s_median": float(np.median([r["tasks_per_s"] for r in runs])),
               "max_rss_mb_sum_median": float(np.median([r["max_rss_mb_sum"] for r in runs])), "runs": runs}
        out["rows"].append(row)
        print(f"[{a.mode}] {a.workload} {a.policy} p={p}: T median {row['execution_s_median']:.2f} s [{min(T):.2f}-{max(T):.2f}], {row['steps_per_s_median']:.0f} steps/s, "
              f"{row['tasks_per_s_median']:.2f} tasks/s, RSS sum {row['max_rss_mb_sum_median']:.0f} MB", flush=True)
    base = out["rows"][0]
    for row in out["rows"]:                       # relative to the first row of this file (normally one worker)
        if a.mode == "strong":
            row["speedup_vs_first_row"] = base["execution_s_median"] / row["execution_s_median"]
            row["efficiency_vs_first_row"] = row["speedup_vs_first_row"] * base["workers"] / row["workers"]
        else:
            row["weak_efficiency"] = base["execution_s_median"] / row["execution_s_median"]
            row["throughput_scaling"] = row["tasks_per_s_median"] / base["tasks_per_s_median"]
    path = os.path.join(WL.ROOT, a.out)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(out, open(path, "w"), indent=1)
    print("wrote", a.out)


if __name__ == "__main__":
    main()

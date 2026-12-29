"""Run a range of independent scenarios of one workload and write one result file. The unit of distributed execution.

    python scripts/run_scenarios.py --workload manipulation --first 0 --count 64 --out results/hpc/runs/demo/chunk_0000.json
    python scripts/run_scenarios.py --workload manipulation --chunk 7 --chunk-size 64 --workers 8 --out-dir results/hpc/runs/demo
    python scripts/run_scenarios.py --merge results/hpc/runs/demo

A scenario is identified by its index (the perturbation seed). A chunk is a contiguous range of indices; chunk k
covers k*chunk_size .. (k+1)*chunk_size-1. Chunks do not share anything: a batch system can start any number of
them on any nodes, in any order, and repeat a failed one. --workers starts that many pinned processes inside
this call (one per core given to the job). --merge collects the chunk files of a directory.

With Slurm: hpc/slurm/scenarios_array.sbatch sets --chunk from SLURM_ARRAY_TASK_ID and --workers from
SLURM_CPUS_PER_TASK. Nothing in this file needs a GPU, Isaac Sim or a display.
"""
import argparse, glob, json, os, sys, time
from multiprocessing import get_context

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import workloads as WL


def worker(cpu, name, kw, tasks, results):
    if cpu is not None:
        os.sched_setaffinity(0, {cpu})
    t0 = time.perf_counter()
    wl = WL.make(name, **kw)
    wl.init()
    init_s = time.perf_counter() - t0
    out = []
    for i in tasks:
        t = time.perf_counter()
        r = wl.run(i)
        out.append({"scenario": i, "wall_s": time.perf_counter() - t, **r})
    results.put({"cpu": cpu, "init_s": init_s, "max_rss_mb": WL.max_rss_mb(), "scenarios": out, "workload": wl.describe})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workload", choices=("manipulation", "area"), default="manipulation")
    ap.add_argument("--batch", default=None); ap.add_argument("--xml", default=None)
    ap.add_argument("--first", type=int, default=0); ap.add_argument("--count", type=int, default=16)
    ap.add_argument("--chunk", type=int, default=None); ap.add_argument("--chunk-size", type=int, default=64)
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--out", default=""); ap.add_argument("--out-dir", default="")
    ap.add_argument("--merge", default="")
    a = ap.parse_args()
    if a.merge:
        files = sorted(glob.glob(os.path.join(a.merge, "chunk_*.json")))
        rows = [json.load(open(f)) for f in files]
        sc = [s for r in rows for s in r["scenarios"]]
        print(json.dumps({"chunks": len(rows), "scenarios": len(sc), "distinct_scenarios": len({s["scenario"] for s in sc}),
                          "items_ok": sum(s["ok"] for s in sc), "items": sum(s["items"] for s in sc), "physics_steps": sum(s["steps"] for s in sc),
                          "simulated_s": round(sum(s["sim_s"] for s in sc), 1), "execution_s_sum_over_chunks": round(sum(r["execution_s"] for r in rows), 2),
                          "core_seconds": round(sum(r["execution_s"] * r["workers"] for r in rows), 1), "hosts": sorted({r["host"] for r in rows})}, indent=1))
        return
    first = a.first if a.chunk is None else a.chunk * a.chunk_size
    count = a.count if a.chunk is None else a.chunk_size
    kw = {"batch": a.batch} if a.workload == "manipulation" else {"xml": a.xml}
    cpus = sorted(os.sched_getaffinity(0))                 # the CPUs the batch system gave this job
    w = max(1, min(a.workers, count))
    lists = [list(range(first + k, first + count, w)) for k in range(w)]
    ctx = get_context("fork")
    results = ctx.Queue()
    t0 = time.perf_counter()
    ps = [ctx.Process(target=worker, args=(cpus[k % len(cpus)] if w > 1 else None, a.workload, kw, lists[k], results)) for k in range(w)]
    [p.start() for p in ps]
    res = WL.collect(results, ps, what="worker results")
    [p.join() for p in ps]
    T = time.perf_counter() - t0
    sc = sorted((s for r in res for s in r["scenarios"]), key=lambda s: s["scenario"])
    out = {"workload": res[0]["workload"], "first": first, "count": count, "workers": w, "host": os.uname().nodename, "cpus_available": len(cpus),
           "job": {k: os.environ.get(k) for k in ("SLURM_JOB_ID", "SLURM_ARRAY_JOB_ID", "SLURM_ARRAY_TASK_ID", "SLURM_CPUS_PER_TASK") if os.environ.get(k)},
           "execution_s": T, "initialisation_s_per_worker": max(r["init_s"] for r in res), "max_rss_mb_sum": sum(r["max_rss_mb"] for r in res),
           "scenarios_per_s": len(sc) / T, "items_ok": sum(s["ok"] for s in sc), "items": sum(s["items"] for s in sc), "scenarios": sc}
    path = a.out or os.path.join(a.out_dir or "results/hpc/runs/local", f"chunk_{(a.chunk if a.chunk is not None else first):04d}.json")
    path = path if os.path.isabs(path) else os.path.join(WL.ROOT, path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(out, open(path, "w"), indent=1)
    print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in out.items() if k not in ("scenarios", "workload")}))


if __name__ == "__main__":
    main()

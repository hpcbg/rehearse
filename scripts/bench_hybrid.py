"""CPU and GPU at the same time on one machine: does running both add up?

    WARP_CACHE_PATH=... $NEWTON_PY scripts/bench_hybrid.py --xml local_assets/bench/npp_036_add100.xml --worlds 4096 --out results/hpc/raw/hybrid_area_127.json

Three phases of equal length on the same area model, repeated: (1) CPU only: one MuJoCo process on every
logical CPU except the one reserved for the GPU process; (2) GPU only: W worlds in MuJoCo Warp, its process
pinned to the reserved CPU; (3) both together. One step of one CPU instance and one step of one GPU world
count the same, so the rates can be added.
"""
import argparse, json, os, sys, time
from multiprocessing import get_context

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import workloads as WL

ap = argparse.ArgumentParser()
ap.add_argument("--xml", required=True); ap.add_argument("--worlds", type=int, default=4096)
ap.add_argument("--dt", type=float, default=1 / 240); ap.add_argument("--settle-seconds", type=float, default=3.0)
ap.add_argument("--seconds", type=float, default=8.0); ap.add_argument("--repeats", type=int, default=3)
ap.add_argument("--out", required=True)
a = ap.parse_args()
CHUNK = 60


def load():
    m = mujoco.MjModel.from_xml_path(os.path.join(WL.ROOT, a.xml))
    m.geom_gap[:] = 0.0; m.opt.timestep = a.dt
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d, int(round(a.settle_seconds / a.dt)))
    return m, d


def cpu_worker(cpu, run, quit_, counter, ready):
    os.sched_setaffinity(0, {cpu})
    m, d = load()
    ready.put(1)
    while not quit_.is_set():
        if run.wait(0.05):
            mujoco.mj_step(m, d, CHUNK)
            with counter.get_lock():
                counter.value += CHUNK


def main():
    order = WL.affinity_order("p_e_smt")
    gpu_cpu, cpus = order[0], order[1:]
    ctx = get_context("fork")
    run, quit_, ready = ctx.Event(), ctx.Event(), ctx.Queue()
    counters = [ctx.Value("q", 0) for _ in cpus]
    ps = [ctx.Process(target=cpu_worker, args=(c, run, quit_, counters[k], ready)) for k, c in enumerate(cpus)]
    [p.start() for p in ps]; WL.collect(ready, ps, what="worker initialisation")
    os.sched_setaffinity(0, {gpu_cpu})
    m, d = load()
    import warp as wp
    import mujoco_warp as mjw
    wp.config.quiet = True
    W = a.worlds
    out = {"xml": a.xml, "hardware": WL.hardware(), "mujoco": mujoco.__version__, "mujoco_warp": getattr(mjw, "__version__", ""), "warp": wp.__version__, "timestep_s": a.dt,
           "free_bodies": int(sum(m.jnt_type == 0)), "worlds": W, "cpu_workers": len(cpus), "cpu_worker_cpus": cpus, "gpu_process_cpu": gpu_cpu, "phase_seconds": a.seconds, "repeats": []}
    with wp.ScopedDevice("cuda:0"):
        wm = mjw.put_model(m); wd = mjw.put_data(m, d, nworld=W, nconmax=max(64, 3 * int(d.ncon)), njmax=max(256, 3 * int(d.nefc)))
        for _ in range(20):
            mjw.step(wm, wd)
        wp.synchronize()

        def phase(cpu_on, gpu_on):
            c0 = sum(c.value for c in counters)
            (run.set() if cpu_on else run.clear())
            time.sleep(0.3)
            c0, t0, g = sum(c.value for c in counters), time.perf_counter(), 0
            while time.perf_counter() - t0 < a.seconds:
                if gpu_on:
                    for _ in range(20):
                        mjw.step(wm, wd)
                    wp.synchronize(); g += 20 * W
                else:
                    time.sleep(0.05)
            T = time.perf_counter() - t0
            c1 = sum(c.value for c in counters)
            run.clear(); time.sleep(0.3)
            return (c1 - c0) / T, g / T

        for _ in range(a.repeats):
            cpu_only, _ = phase(True, False)
            _, gpu_only = phase(False, True)
            cpu_both, gpu_both = phase(True, True)
            row = {"cpu_only_steps_per_s": cpu_only, "gpu_only_world_steps_per_s": gpu_only, "together_cpu_steps_per_s": cpu_both, "together_gpu_world_steps_per_s": gpu_both,
                   "together_total": cpu_both + gpu_both, "sum_of_separate": cpu_only + gpu_only, "together_over_sum_of_separate": (cpu_both + gpu_both) / (cpu_only + gpu_only),
                   "together_over_best_single": (cpu_both + gpu_both) / max(cpu_only, gpu_only)}
            out["repeats"].append(row); print("[hybrid]", json.dumps({k: round(v, 3) for k, v in row.items()}), flush=True)
    quit_.set(); run.set(); [p.join(timeout=5) for p in ps]; [p.terminate() for p in ps if p.is_alive()]
    out["median"] = {k: float(np.median([r[k] for r in out["repeats"]])) for k in out["repeats"][0]}
    path = os.path.join(WL.ROOT, a.out)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(out, open(path, "w"), indent=1)
    print("wrote", a.out)


if __name__ == "__main__":
    main()

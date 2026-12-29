"""GPU batching with MuJoCo Warp against MuJoCo on CPU cores: one area model, many parallel environments.

    WARP_CACHE_PATH=... $NEWTON_PY scripts/bench_gpu_batch.py --xml local_assets/bench/npp_036_add100.xml \
        --worlds 32,64,128,256,512,1024,2048,4096 --cpu-workers 1,8,24 --out results/hpc/raw/gpu_batch_area_127.json

The model is the converted collision model of a work area with its detached parts as free bodies, settled.
CPU: P pinned MuJoCo processes step it at the same time (P = 1 is the one-core reference). GPU: one process
steps W worlds with MuJoCo Warp. Same MuJoCo model, time step and solver options on both sides; MuJoCo and
MuJoCo Warp are the versions of one environment. Physics only, no rendering, no controller: for a workload
with a robot see scripts/bench_manipulation_replay.py.
Timed separately: initialisation (model and data on the device), the first step (kernel compilation or
cache load), and the execution blocks (--repeats blocks of --steps steps, GPU synchronised before each
clock reading). GPU memory and utilisation are sampled with nvidia-smi during the blocks.
"""
import argparse, json, os, sys, time
from multiprocessing import get_context

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import workloads as WL

ap = argparse.ArgumentParser()
ap.add_argument("--xml", required=True)
ap.add_argument("--worlds", default="32,64,128,256,512,1024,2048,4096")
ap.add_argument("--cpu-workers", default="1,8,24")
ap.add_argument("--dt", type=float, default=1 / 240); ap.add_argument("--settle-seconds", type=float, default=3.0)
ap.add_argument("--steps", type=int, default=200); ap.add_argument("--cpu-seconds", type=float, default=4.0)
ap.add_argument("--repeats", type=int, default=3)
ap.add_argument("--out", required=True)
a = ap.parse_args()


def load():
    m = mujoco.MjModel.from_xml_path(os.path.join(WL.ROOT, a.xml))
    m.geom_gap[:] = 0.0
    m.opt.timestep = a.dt
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d, int(round(a.settle_seconds / a.dt)))
    return m, d


def cpu_worker(cpu, ready, start, q):
    os.sched_setaffinity(0, {cpu})
    m, d = load()
    n = int(round(a.cpu_seconds / a.dt))
    ready.put(1); start.wait()
    mujoco.mj_step(m, d, n)
    q.put((time.perf_counter(), n, bool(np.isfinite(d.qpos).all())))


def cpu_bench(p, order):
    ctx = get_context("fork")
    ready, q, start = ctx.Queue(), ctx.Queue(), ctx.Event()
    ps = [ctx.Process(target=cpu_worker, args=(order[k], ready, start, q)) for k in range(p)]
    [x.start() for x in ps]; WL.collect(ready, ps, what="worker initialisation")
    t0 = time.perf_counter(); start.set()
    res = WL.collect(q, ps, what="worker results"); [x.join() for x in ps]
    return sum(r[1] for r in res) / (max(r[0] for r in res) - t0)


def gpu_memory_mb():
    import subprocess
    return float(subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout.split()[0])


def main():
    m, d = load()
    order = WL.affinity_order("p_e_smt")
    out = {"xml": a.xml, "hardware": WL.hardware(), "mujoco": mujoco.__version__, "timestep_s": a.dt, "free_bodies": int(sum(m.jnt_type == 0)), "geoms": int(m.ngeom), "dof": int(m.nv),
           "contacts_after_settling": int(d.ncon), "constraint_rows_after_settling": int(d.nefc),
           "solver": {"integrator": int(m.opt.integrator), "solver": int(m.opt.solver), "iterations": int(m.opt.iterations), "ls_iterations": int(m.opt.ls_iterations),
                      "tolerance": float(m.opt.tolerance), "cone": int(m.opt.cone)},
           "steps_per_block": a.steps, "repeats": a.repeats, "cpu": [], "gpu": [], "errors": []}
    for p in [int(x) for x in a.cpu_workers.split(",") if x]:
        rates = [cpu_bench(p, order) for _ in range(a.repeats)]
        row = {"workers": p, "steps_per_s_median": float(np.median(rates)), "steps_per_s_min": min(rates), "steps_per_s_max": max(rates)}
        out["cpu"].append(row); print("[cpu]", json.dumps(row), flush=True)
    one = out["cpu"][0]["steps_per_s_median"] / out["cpu"][0]["workers"]
    best_cpu = max(r["steps_per_s_median"] for r in out["cpu"])

    import warp as wp
    import mujoco_warp as mjw
    wp.config.quiet = True
    out["warp"], out["mujoco_warp"], out["gpu_device"] = wp.__version__, getattr(mjw, "__version__", ""), str(wp.get_device("cuda:0"))
    nconmax, njmax = max(64, 3 * int(d.ncon)), max(256, 3 * int(d.nefc))
    out["nconmax_per_world"], out["njmax_per_world"] = nconmax, njmax
    q0 = d.qpos.copy()
    wp.synchronize()
    for W in [int(x) for x in a.worlds.split(",") if x]:
        try:
            with wp.ScopedDevice("cuda:0"):
                base_mb = gpu_memory_mb()
                t = time.perf_counter()
                wm = mjw.put_model(m); wd = mjw.put_data(m, d, nworld=W, nconmax=nconmax, njmax=njmax)
                wp.synchronize(); init_s = time.perf_counter() - t
                t = time.perf_counter(); mjw.step(wm, wd); wp.synchronize(); first_s = time.perf_counter() - t
                for _ in range(20):
                    mjw.step(wm, wd)
                wp.synchronize()
                smp = WL.GpuSampler(); smp.start()
                times = []
                for _ in range(a.repeats):
                    t = time.perf_counter()
                    for _ in range(a.steps):
                        mjw.step(wm, wd)
                    wp.synchronize()
                    times.append(time.perf_counter() - t)
                util = smp.result()
                rates = [W * a.steps / x for x in times]
                nacon, nefc, qpos = int(wd.nacon.numpy()[0]), wd.nefc.numpy(), wd.qpos.numpy()
                row = {"worlds": W, "initialisation_s": init_s, "first_step_with_kernel_compilation_s": first_s, "block_s": times,
                       "world_steps_per_s_median": float(np.median(rates)), "world_steps_per_s_min": min(rates), "world_steps_per_s_max": max(rates),
                       "steps_per_s_per_world": float(np.median(rates)) / W, "batch_step_ms": 1000 * float(np.median(times)) / a.steps,
                       "real_time_factor_per_world": float(np.median(rates)) / W * a.dt,
                       "vs_one_cpu_core": float(np.median(rates)) / one, "vs_best_cpu_configuration": float(np.median(rates)) / best_cpu,
                       "gpu_memory_mb_above_start": util["gpu_memory_used_mb_max"] - base_mb, **util,
                       "contacts_per_world": nacon / W, "contact_overflow": bool(nacon >= nconmax * W), "max_constraint_rows": int(nefc.max()), "constraint_overflow": bool(nefc.max() >= njmax),
                       "finite": bool(np.all(np.isfinite(qpos))), "max_position_change_m": float(np.max(np.abs(qpos - q0[None, :]))),
                       "simulated_s": (a.repeats * a.steps + 21) * a.dt}
                out["gpu"].append(row)
                print("[gpu]", json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items() if k != "block_s"}), flush=True)
                del wm, wd
        except Exception as e:  # noqa: BLE001
            out["errors"].append({"worlds": W, "error": f"{type(e).__name__}: {e}"[:1500]})
            print("[gpu] FAILED", W, f"{type(e).__name__}: {str(e)[:400]}", flush=True)
    path = os.path.join(WL.ROOT, a.out)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(out, open(path, "w"), indent=1)
    print("wrote", a.out)


if __name__ == "__main__":
    main()

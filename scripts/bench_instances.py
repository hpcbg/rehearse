"""Independent simulation instances of one converted area model.

    python scripts/bench_instances.py --xml local_assets/bench/npp_036_n127.xml --procs 1,2,4,8,16,24 --out results/npp/raw/x.json
    WARP_CACHE_PATH=... python scripts/bench_instances.py --xml ... --procs 1 --warp-worlds 1,16,64,256,1024 --out ...

CPU: P separate MuJoCo processes, each pinned to its own logical CPU (one per physical core first, second
hardware threads last), step the same model at the same time; the result is the sum of their step rates. GPU (optional, needs mujoco_warp): one process steps W worlds with
MuJoCo Warp; the first call compiles the kernels and is timed separately. Physics only: no rendering, no
controller, the detached parts lie where they came to rest. One world step = one step of one instance.
"""
import argparse, json, os, sys, time
from multiprocessing import Barrier, Process, Queue

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--xml", required=True)
ap.add_argument("--procs", default="1,2,4,8,16,24")
ap.add_argument("--dt", type=float, default=1 / 240)
ap.add_argument("--settle-seconds", type=float, default=3.0)
ap.add_argument("--sim-seconds", type=float, default=5.0)
ap.add_argument("--warp-worlds", default="")
ap.add_argument("--warp-steps", type=int, default=100)
ap.add_argument("--out", default="")
ap.add_argument("--label", default="")
a = ap.parse_args()
XML = os.path.join(ROOT, a.xml)


def cpu_order():
    """Logical CPUs, one per physical core first."""
    first, rest = [], []
    for c in sorted(os.sched_getaffinity(0)):
        try:
            sib = open(f"/sys/devices/system/cpu/cpu{c}/topology/thread_siblings_list").read().strip().replace("-", ",").split(",")
        except OSError:
            sib = [str(c)]
        (first if int(sib[0]) == c else rest).append(c)
    return first + rest


def load():
    import mujoco
    m = mujoco.MjModel.from_xml_path(XML)
    m.geom_gap[:] = 0.0
    m.opt.timestep = a.dt
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d, int(round(a.settle_seconds / a.dt)))
    return mujoco, m, d


def worker(core, barrier, q):
    os.sched_setaffinity(0, {core})
    mujoco, m, d = load()
    n = int(round(a.sim_seconds / a.dt))
    barrier.wait()
    t = time.perf_counter(); mujoco.mj_step(m, d, n); dt = time.perf_counter() - t
    q.put((n / dt, bool(np.isfinite(d.qpos).all())))


if __name__ == "__main__":
    mujoco, m, d = load()
    out = {"label": a.label, "xml": a.xml, "mujoco": mujoco.__version__, "timestep_s": a.dt, "free_bodies": int(sum(m.jnt_type == 0)), "geoms": int(m.ngeom),
           "dof": int(m.nv), "contacts_after_settling": int(d.ncon), "constraint_rows_after_settling": int(d.nefc), "cpu_cores_available": os.cpu_count(),
           "cpu_instances": [], "gpu_worlds": [], "errors": []}
    order = cpu_order()
    out["logical_cpu_order"] = order
    for P in [int(v) for v in a.procs.split(",") if v]:
        barrier, q = Barrier(P), Queue()
        ps = [Process(target=worker, args=(order[k], barrier, q)) for k in range(P)]
        [p.start() for p in ps]
        res = [q.get() for _ in ps]
        [p.join() for p in ps]
        rates = [r for r, _ in res]
        row = {"instances": P, "steps_per_s_total": round(sum(rates), 1), "steps_per_s_per_instance_median": round(float(np.median(rates)), 1),
               "simulated_s_per_wall_s_total": round(sum(rates) * a.dt, 2), "all_finite": all(f for _, f in res)}
        if out["cpu_instances"]:
            row["scaling_vs_one_instance"] = round(sum(rates) / out["cpu_instances"][0]["steps_per_s_total"], 2)
        out["cpu_instances"].append(row)
        print("[cpu]", json.dumps(row), flush=True)
    if a.warp_worlds:
        import warp as wp
        import mujoco_warp as mjw
        wp.config.quiet = True
        out["warp"], out["mujoco_warp"], out["gpu_device"] = wp.__version__, getattr(mjw, "__version__", ""), str(wp.get_device("cuda:0"))
        nconmax, njmax = max(64, 3 * int(d.ncon)), max(256, 3 * int(d.nefc))
        out["nconmax_per_world"], out["njmax_per_world"] = nconmax, njmax
        q0 = d.qpos.copy()
        for W in [int(v) for v in a.warp_worlds.split(",")]:
            try:
                with wp.ScopedDevice("cuda:0"):
                    wm = mjw.put_model(m)
                    wd = mjw.put_data(m, d, nworld=W, nconmax=nconmax, njmax=njmax)
                    t = time.perf_counter(); mjw.step(wm, wd); wp.synchronize(); first = time.perf_counter() - t
                    for _ in range(10):
                        mjw.step(wm, wd)
                    wp.synchronize()
                    rates = []
                    for _ in range(3):
                        t = time.perf_counter()
                        for _ in range(a.warp_steps):
                            mjw.step(wm, wd)
                        wp.synchronize()
                        rates.append(W * a.warp_steps / (time.perf_counter() - t))
                    nacon, nefc, qpos = int(wd.nacon.numpy()[0]), wd.nefc.numpy(), wd.qpos.numpy()
                    row = {"worlds": W, "first_call_s_excluded": round(first, 2), "world_steps_per_s_median": round(float(np.median(rates)), 1),
                           "world_steps_per_s_min": round(min(rates), 1), "world_steps_per_s_max": round(max(rates), 1),
                           "vs_one_cpu_instance": round(float(np.median(rates)) / out["cpu_instances"][0]["steps_per_s_total"], 2),
                           "contacts_per_world": round(nacon / W, 1), "contact_overflow": bool(nacon >= nconmax * W),
                           "max_constraint_rows": int(nefc.max()), "constraint_overflow": bool(nefc.max() >= njmax),
                           "finite": bool(np.all(np.isfinite(qpos))), "max_position_change_m": round(float(np.max(np.abs(qpos - q0[None, :]))), 4),
                           "simulated_s": round((3 * a.warp_steps + 11) * a.dt, 2)}
                    out["gpu_worlds"].append(row)
                    print("[gpu]", json.dumps(row), flush=True)
                    del wm, wd
            except Exception as e:  # noqa: BLE001
                out["errors"].append({"worlds": W, "error": f"{type(e).__name__}: {e}"[:1500]})
                print("[gpu] FAILED", W, f"{type(e).__name__}: {str(e)[:400]}", flush=True)
    if a.out:
        os.makedirs(os.path.dirname(os.path.join(ROOT, a.out)), exist_ok=True)
        json.dump(out, open(os.path.join(ROOT, a.out), "w"), indent=1)

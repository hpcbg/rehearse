"""Physics-only step rate of a converted area in MuJoCo (CPU, one thread, no rendering).

    python scripts/bench_mujoco.py --xml local_assets/bench/area_022_n762.xml [--dt 0.004167] [--sim-seconds 10] [--out x.json]

The MJCF comes from the Phase 0 route (Newton). It is not edited: the one correction this benchmark needs,
removing the converter's 0.1 m contact gap (Phase 0 correction 2), is applied to the loaded model in memory.
"""
import argparse, json, os, time

import mujoco
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--xml", required=True)
ap.add_argument("--dt", type=float, default=1 / 240)
ap.add_argument("--settle-seconds", type=float, default=4.0)
ap.add_argument("--sim-seconds", type=float, default=10.0)
ap.add_argument("--keep-gap", action="store_true")
ap.add_argument("--out", default="")
ap.add_argument("--label", default="")
a = ap.parse_args()

t = time.perf_counter()
m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, a.xml))
t_load = time.perf_counter() - t
if not a.keep_gap:
    m.geom_gap[:] = 0.0
m.opt.timestep = a.dt
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
adr = np.array([m.jnt_qposadr[j] for j in free], dtype=int)
start = np.array([d.qpos[k:k + 3] for k in adr]) if len(adr) else np.zeros((0, 3))
n_settle, n = int(round(a.settle_seconds / a.dt)), int(round(a.sim_seconds / a.dt))
t = time.perf_counter(); mujoco.mj_step(m, d, n_settle); t_settle = time.perf_counter() - t
ncon = []
t = time.perf_counter()
for _ in range(10):
    mujoco.mj_step(m, d, n // 10); ncon.append(int(d.ncon))
dt = time.perf_counter() - t
end = np.array([d.qpos[k:k + 3] for k in adr]) if len(adr) else np.zeros((0, 3))
move = np.linalg.norm(end - start, axis=1) if len(adr) else np.zeros(0)
out = {"label": a.label, "xml": a.xml, "mujoco": mujoco.__version__, "threads": 1, "load_s": round(t_load, 3), "bodies": m.nbody - 1, "free_bodies": len(free),
       "geoms": m.ngeom, "dof": m.nv, "timestep_s": a.dt, "contact_gap_removed": not a.keep_gap,
       "settle_steps_per_s": round(n_settle / t_settle, 1), "steps_per_s": round((n // 10) * 10 / dt, 1),
       "real_time_factor": round((n // 10) * 10 * a.dt / dt, 3), "contacts_mean": round(float(np.mean(ncon)), 1),
       "finite": bool(np.isfinite(d.qpos).all())}
if len(adr):
    out.update({"displacement_after_run_m_median": round(float(np.median(move)), 4), "displacement_after_run_m_max": round(float(move.max()), 3),
                "bodies_moved_more_than_0.2m": int((move > 0.2).sum()), "bodies_below_floor": int((end[:, 2] < -0.5).sum())})
print("[bench]", json.dumps(out))
if a.out:
    os.makedirs(os.path.dirname(os.path.join(ROOT, a.out)), exist_ok=True)
    json.dump(out, open(os.path.join(ROOT, a.out), "w"), indent=1)

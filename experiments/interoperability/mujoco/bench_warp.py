"""Step 6c: MuJoCo Warp on the GPU against MuJoCo on one CPU core, same scene.

    WARP_CACHE_PATH=.envs/.warp-cache .envs/newton/bin/python mujoco/bench_warp.py --n 10

Scene: local_assets/<robot>/bench_N<n>.xml (mujoco/export_bench_scene.py): the
converted cell, the arm holding its home pose, 4 + n pipes lying settled.
Physics only, no rendering, no controller. For each number of worlds the first
call (kernel compilation) is run and discarded, then `repeats` timed blocks of
`steps` steps follow; the GPU is synchronised before each clock reading.
Contact and constraint buffers are set explicitly and overflow is checked.
Writes results/raw/bench_warp_N<n>.json.
"""
import argparse, json, os, sys, time
import mujoco
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--robot", default="panda"); ap.add_argument("--n", type=int, default=10)
ap.add_argument("--worlds", default="1,4,16,64,256,1024,4096")
ap.add_argument("--steps", type=int, default=200); ap.add_argument("--repeats", type=int, default=5)
ap.add_argument("--nconmax", type=int, default=0); ap.add_argument("--njmax", type=int, default=0)
a = ap.parse_args()
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
xml = os.path.join(EXP, "local_assets", a.robot, f"bench_N{a.n}.xml")
st = np.load(xml[:-4] + "_state.npy", allow_pickle=True).item()
mjm = mujoco.MjModel.from_xml_path(xml)
mjm.dof_damping[:] = st["dof_damping"]
mjd = mujoco.MjData(mjm)
mjd.qpos[:] = st["qpos"]; mjd.ctrl[:] = st["ctrl"]
mujoco.mj_forward(mjm, mjd)
res = {"scene": os.path.relpath(xml, EXP), "mujoco_for_cpu_baseline": mujoco.__version__, "timestep_s": float(mjm.opt.timestep),
       "nv": int(mjm.nv), "ngeom": int(mjm.ngeom), "settled_contacts_cpu": int(mjd.ncon), "constraint_rows_cpu": int(mjd.nefc),
       "steps_per_block": a.steps, "repeats": a.repeats, "gpu": [], "errors": []}

free = [int(mjm.jnt_qposadr[j]) for j in range(mjm.njnt) if mjm.jnt_type[j] == 0]
hinge = [int(mjm.jnt_qposadr[j]) for j in range(mjm.njnt) if mjm.jnt_type[j] == 3]
# CPU baseline, one core, same model and state
os.sched_setaffinity(0, {0})
cpu = []
mujoco.mj_step(mjm, mjd, 200)
for _ in range(a.repeats):
    t = time.perf_counter(); mujoco.mj_step(mjm, mjd, a.steps * 5); cpu.append(a.steps * 5 / (time.perf_counter() - t))
res["cpu_one_core_steps_per_s"] = {"median": float(np.median(cpu)), "min": float(min(cpu)), "max": float(max(cpu))}
res["cpu_drift_check"] = {"max_qpos_change": float(np.max(np.abs(mjd.qpos - st["qpos"]))),
                          "max_pipe_position_change_mm": float(1000 * max(np.linalg.norm(mjd.qpos[q0:q0 + 3] - st["qpos"][q0:q0 + 3]) for q0 in free)),
                          "simulated_s": float((200 + a.steps * 5 * a.repeats) * mjm.opt.timestep)}
print(f"CPU, one core: {np.median(cpu):.0f} steps/s [{min(cpu):.0f}-{max(cpu):.0f}], {mjd.ncon} contacts", flush=True)
os.sched_setaffinity(0, set(range(os.cpu_count())))

import warp as wp
import mujoco_warp as mjw
wp.config.quiet = True
res["warp"], res["mujoco_warp"] = wp.__version__, getattr(mjw, "__version__", "4.1.0")
res["device"] = str(wp.get_device("cuda:0"))
nconmax = a.nconmax or max(64, 3 * int(st["ncon"]))
njmax = a.njmax or max(256, 3 * int(st["nefc"]))
res["nconmax_per_world"], res["njmax_per_world"] = nconmax, njmax
mjd0 = mujoco.MjData(mjm); mjd0.qpos[:] = st["qpos"]; mjd0.ctrl[:] = st["ctrl"]; mujoco.mj_forward(mjm, mjd0)
for nworld in [int(x) for x in a.worlds.split(",")]:
    try:
        with wp.ScopedDevice("cuda:0"):
            m = mjw.put_model(mjm)
            d = mjw.put_data(mjm, mjd0, nworld=nworld, nconmax=nconmax, njmax=njmax)
            t = time.perf_counter()
            mjw.step(m, d); wp.synchronize()                 # first call compiles the kernels: timed separately, excluded
            compile_s = time.perf_counter() - t
            for _ in range(20):
                mjw.step(m, d)
            wp.synchronize()
            rates = []
            for _ in range(a.repeats):
                t = time.perf_counter()
                for _ in range(a.steps):
                    mjw.step(m, d)
                wp.synchronize()
                rates.append(nworld * a.steps / (time.perf_counter() - t))
            nacon = int(d.nacon.numpy()[0])
            nefc = d.nefc.numpy()
            qpos = d.qpos.numpy()
            row = {"nworld": nworld, "first_call_s_excluded": compile_s,
                   "world_steps_per_s": {"median": float(np.median(rates)), "min": float(min(rates)), "max": float(max(rates))},
                   "speedup_vs_one_cpu_core": float(np.median(rates) / np.median(cpu)),
                   "contacts_per_world": nacon / nworld, "contact_buffer": nconmax * nworld,
                   "contact_overflow": bool(nacon >= nconmax * nworld),
                   "max_constraint_rows": int(nefc.max()), "constraint_overflow": bool(nefc.max() >= njmax),
                   "finite": bool(np.all(np.isfinite(qpos))),
                   "max_qpos_change_vs_start": float(np.max(np.abs(qpos - st["qpos"][None, :]))),
                   "max_pipe_position_change_mm": float(1000 * max(np.max(np.linalg.norm(qpos[:, q0:q0 + 3] - st["qpos"][None, q0:q0 + 3], axis=1)) for q0 in free)),
                   "max_arm_joint_change_rad": float(np.max(np.abs(qpos[:, hinge] - st["qpos"][None, hinge]))),
                   "simulated_s": float((a.steps * a.repeats + 21) * mjm.opt.timestep)}
            res["gpu"].append(row)
            print(f"{nworld:5d} worlds: {row['world_steps_per_s']['median']:.0f} world-steps/s [{row['world_steps_per_s']['min']:.0f}-{row['world_steps_per_s']['max']:.0f}] "
                  f"= {row['speedup_vs_one_cpu_core']:.2f} x one core; {row['contacts_per_world']:.1f} contacts/world, rows {row['max_constraint_rows']}/{njmax}, "
                  f"overflow {row['contact_overflow'] or row['constraint_overflow']}, finite {row['finite']}, a pipe moved {row['max_pipe_position_change_mm']:.1f} mm in {row['simulated_s']:.1f} s; first call {compile_s:.1f} s", flush=True)
            del m, d
    except Exception as e:  # noqa: BLE001
        res["errors"].append({"nworld": nworld, "error": f"{type(e).__name__}: {e}"[:2000]})
        print(f"{nworld} worlds FAILED: {type(e).__name__}: {str(e)[:600]}", flush=True)
json.dump(res, open(os.path.join(EXP, "results", "raw", f"bench_warp_N{a.n}.json"), "w"), indent=1)

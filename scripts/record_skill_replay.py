"""Record one controlled pick-and-place run of a skill scene so that it can be replayed without the controller.

    python scripts/record_skill_replay.py [--batch scenes/npp/.../skill/wp_npp_036_002/batch_1] [--out local_assets/hpc/replay_batch_1]

The WISEPACK controller runs once on the unperturbed scene in MuJoCo (closed loop). Stored per 60 Hz frame:
the actuator targets it commanded and which part the weld grasp held. Also stored: the compiled model as
MJCF (the converted scene plus the weld constraints that mujoco/wisepack_mj.py adds at load time), the start
state and the container box used by the success rule. scripts/bench_manipulation_replay.py replays this in
MuJoCo and in MuJoCo Warp, where many worlds run the same commands on differently perturbed parts.
A replay is open loop: the controller does not react to what happens in a world.
"""
import argparse, json, os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import workloads as WL

ap = argparse.ArgumentParser()
ap.add_argument("--batch", default=WL.DEFAULT_BATCH); ap.add_argument("--out", default="local_assets/hpc/replay_batch_1")
a = ap.parse_args()
wl = WL.Manipulation(a.batch)
wl.init()
W, cell = wl.W, wl.cell
ids = sorted(cell.item_id)
frames = {"ctrl": [], "held": []}


def hook(cell_, seq, adapter, k):
    frames["ctrl"].append(cell_.d.ctrl.copy())
    frames["held"].append(ids.index(adapter.holding) if adapter.holding else -1)


r = W.run_episode(cell=cell, grip="weld", count=wl.n, parts=wl.batch + ".json", perturb_seed=None, frame_hook=hook)
# start state as run_episode makes it: reset, arm at home, actuators holding home
cell.reset()
ad = W.MjAdapter(cell)
ad.command_home()
motion = W.MotionConfig()
scenario, cmds = W.smoke_commands(cell, "isaac_cylinders_smoke", 42, wl.n, __import__("parts_scenario").scenario_from_parts(wl.batch + ".json"))
ox, oy, oz = cell.layout.container_origin_for(cmds[0].container_id)
ix, iy, iz = (W.mm_to_m(float(cmds[0].container_inner_mm[k])) for k in ("x", "y", "z"))
out = os.path.join(WL.ROOT, a.out)
os.makedirs(os.path.dirname(out), exist_ok=True)
open(out + ".xml", "w").write(cell.spec.to_xml())
np.savez_compressed(out + ".npz", ctrl=np.array(frames["ctrl"]), held=np.array(frames["held"]), qpos0=cell.d.qpos.copy(), ctrl0=cell.d.ctrl.copy(),
                    dof_damping=cell.m.dof_damping.copy(), item_ids=np.array(ids), item_body=np.array([cell.m.body(cell.item_bodies[i]).name for i in ids]),
                    hand_body=np.array(cell.hand_body), weld=np.array([f"weld_{i}" for i in ids]),
                    container_box=np.array([[ox, oy, oz], [ox + ix, oy + iy, oz + iz]]),
                    rest_thresholds=np.array([motion.linear_velocity_threshold, motion.angular_velocity_threshold]),
                    substeps=cell.substeps, timestep=cell.dt, settle_frames=120, planned=np.array([c.item_id for c in cmds]))
json.dump({"skill_scene": a.batch, "frames": len(frames["ctrl"]), "physics_steps": (len(frames["ctrl"]) + 120) * cell.substeps, "simulated_s": (len(frames["ctrl"]) + 120) / 60.0,
           "closed_loop_result": {it["item_id"]: bool(it["success"]) for it in r["items"]}, "mujoco": __import__("mujoco").__version__}, open(out + ".json", "w"), indent=1)
print(open(out + ".json").read())

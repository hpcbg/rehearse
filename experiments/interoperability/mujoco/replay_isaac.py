"""Step 5 variant 1: replay the joint targets recorded in Isaac Sim in MuJoCo.

    .envs/mujoco/bin/python mujoco/replay_isaac.py [--robot panda]

Input: results/raw/isaac_manip_<robot>_weld_4pipes_physics_trajectory.npz
(isaac/run_manipulation.py --record). Per 1/60 s frame the recorded arm and
finger targets are written to MuJoCo's actuators and the weld is switched as it
was in Isaac Sim. No controller runs: the differences are physics and model.
Writes results/raw/replay_isaac_<robot>.json.
"""
import argparse, json, os, sys
import mujoco
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wisepack_mj as W

ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); ap.add_argument("--substeps", type=int, default=8)
a = ap.parse_args()
base = os.path.join(W.EXP, "results", "raw", f"isaac_manip_{a.robot}_weld_4pipes_physics")
T = np.load(base + "_trajectory.npz", allow_pickle=False)
J = json.load(open(base + ".json"))["nominal"]
dof = [str(x) for x in T["dof_names"]]
ids = [str(x) for x in T["item_ids"]]
cell = W.Cell(a.robot, substeps=a.substeps)
m, d = cell.m, cell.d
ad, sc = W.MjAdapter(cell, grip="weld"), W.MjScene(cell)
jn = lambda n: next(k for k, v in cell.name_map["joints"].items() if v.endswith("/" + n))
act_of = {m.joint(int(m.actuator_trnid[k][0])).name: k for k in range(m.nu)}
cols = [(i, act_of[jn(n)]) for i, n in enumerate(dof) if jn(n) in act_of]
qadr = [int(m.jnt_qposadr[m.joint(jn(n)).id]) for n in dof]
ad.command_home()
for _ in range(120):
    cell.step_frame()
order = [it["item_id"] for it in J["items"]]
weld, k, held = T["weld"], -1, None
qerr, herr, ierr = [], [], []
for f in range(len(T["targets"])):
    for i, act in cols:
        d.ctrl[act] = T["targets"][f, i]
    if weld[f] > 0.5 and held is None:
        k += 1
        held = order[k]
        p, q = sc.item_world_pose(held)
        ad.attach_object("", held, p, q)
    elif weld[f] < 0.5 and held is not None:
        ad.release_object(); held = None
    cell.step_frame()
    qerr.append(d.qpos[qadr] - T["q"][f])
    herr.append(d.xpos[cell.hand_id] - T["hand"][f, :3])
    ierr.append([np.linalg.norm(sc.item_world_pose(i)[0] - T["items"][f, 7 * n:7 * n + 3]) for n, i in enumerate(ids)])
for _ in range(360):
    cell.step_frame()
qerr, herr, ierr = np.array(qerr), np.linalg.norm(np.array(herr), axis=1), np.array(ierr)
motion = W.MotionConfig()
final = {}
scenario, cmds = W.smoke_commands(cell, "isaac_cylinders_smoke", 42, 4)
for cmd in cmds:
    s = W.strict_success(cell, cmd.item_id, cmd.container_id, cmd.container_inner_mm, motion, sc)
    iz = next(x for x in J["items"] if x["item_id"] == cmd.item_id)
    final[cmd.item_id] = {"mujoco_success": s["success"], "isaac_success": iz["success"],
                          "final_position_difference_mm": 1000 * float(np.linalg.norm(np.array(s["position_m"]) - np.array(iz["position_m"]))),
                          "final_axis_difference_deg": float(np.degrees(np.arccos(min(1.0, abs(float(np.dot(
                              W.q_rot(s["quat_wxyz"], [0, 0, 1]), W.q_rot(iz["quat_wxyz"], [0, 0, 1]))))))))}
arm = [i for i, n in enumerate(dof) if n in cell.profile.arm_joint_names]
out = {"frames": int(len(qerr)), "timestep_s": cell.dt,
       "arm_joint_error_rad": {"rms": float(np.sqrt(np.mean(qerr[:, arm] ** 2))), "p95": float(np.percentile(np.abs(qerr[:, arm]), 95)), "max": float(np.max(np.abs(qerr[:, arm])))},
       "hand_position_error_mm": {"median": 1000 * float(np.median(herr)), "p95": 1000 * float(np.percentile(herr, 95)), "max": 1000 * float(np.max(herr))},
       "item_position_error_during_run_mm": {i: {"median": 1000 * float(np.median(ierr[:, n])), "max": 1000 * float(np.max(ierr[:, n]))} for n, i in enumerate(ids)},
       "final": final, "mujoco_success_pipes": int(sum(v["mujoco_success"] for v in final.values())),
       "isaac_success_pipes": int(sum(v["isaac_success"] for v in final.values()))}
json.dump(out, open(os.path.join(W.EXP, "results", "raw", f"replay_isaac_{a.robot}.json"), "w"), indent=1)
print(json.dumps(out, indent=1))

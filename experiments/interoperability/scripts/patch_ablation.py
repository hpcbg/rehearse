"""Why each correction in scripts/patch_mjcf.py is needed: remove one at a time.

    .envs/mujoco/bin/python scripts/patch_ablation.py

Each case undoes ONE correction on the loaded model (the MJCF file is not
touched) and repeats two tests: 5 s at rest, and WISEPACK's four-pipe
pick-carry-place with the weld grip for 6 starts (nominal + seeds 0-4).
Patch 3 (collision excludes) and 6 (camera) are compile-time and not ablated.
Writes results/raw/patch_ablation.json.
"""
import json, os, sys
import mujoco
import numpy as np
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(EXP, "mujoco"))
import wisepack_mj as W


def undo(cell, what):
    m = cell.m
    pipes = [i for i in range(m.ngeom) if m.geom_bodyid[i] in cell.item_id.values()]
    robot = [i for i in range(m.ngeom) if m.geom_bodyid[i] in cell.robot_bodies]
    if what == "1 multiccd":
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_MULTICCD
    elif what == "2 gap":
        m.geom_gap[:] = 0.1
    elif what == "4 robot friction":
        m.geom_friction[robot, 0] = 1.0
    elif what == "8 armature":
        m.dof_armature[cell.arm_v] = 0.0
        m.dof_armature[[int(m.jnt_dofadr[j]) for j in cell.grip_j]] = 0.0
    elif what == "9 velocity limit":
        cell.arm_vmax[:] = np.inf
    elif what == "10 rolling resistance":
        m.geom_condim[pipes] = 3
        cell.set_angular_damping(0.0)
    elif what == "all (converter output + harness)":
        for w in ("1 multiccd", "2 gap", "4 robot friction", "8 armature", "9 velocity limit", "10 rolling resistance"):
            undo(cell, w)


rows = []
for what in ("none (patched model)", "1 multiccd", "2 gap", "4 robot friction", "8 armature", "9 velocity limit",
             "10 rolling resistance", "all (converter output + harness)"):
    cell = W.Cell("panda"); undo(cell, what)
    ad, sc = W.MjAdapter(cell), W.MjScene(cell)
    ad.command_home()
    p0 = {i: sc.item_world_pose(i)[0] for i in sc.items}
    nan = False
    for _ in range(300):
        cell.step_frame()
        nan |= not np.all(np.isfinite(cell.d.qpos))
    sink = max(1000 * (p0[i][2] - sc.item_world_pose(i)[0][2]) for i in p0) if not nan else float("nan")
    drift = max(1000 * np.linalg.norm(p0[i][:2] - sc.item_world_pose(i)[0][:2]) for i in p0) if not nan else float("nan")
    herr = float(np.max(np.abs(cell.d.qpos[cell.arm_q] - np.asarray(cell.profile.home_joint_positions))))
    ok = tot = nans = 0
    for seed in (None, 0, 1, 2, 3, 4):
        cell = W.Cell("panda"); undo(cell, what)
        r = W.run_episode(cell=cell, grip="weld", count=4, perturb_seed=seed)
        ok += r["n_success"]; tot += 4; nans += int(r["nan"])
    rows.append({"removed": what, "rest_sink_mm": float(sink), "rest_drift_mm": float(drift), "home_joint_error_rad": herr,
                 "rest_nan": bool(nan), "weld_pipes_ok": ok, "weld_pipes_tried": tot, "runs_with_nan": nans})
    print(f"{what:34s} sink {sink:8.3f} mm  drift {drift:8.3f} mm  home error {herr:7.4f} rad  weld {ok}/{tot}  nan runs {nans}", flush=True)
json.dump({"mujoco": mujoco.__version__, "rows": rows}, open(os.path.join(EXP, "results", "raw", "patch_ablation.json"), "w"), indent=1)

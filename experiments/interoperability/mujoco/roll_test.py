"""Calibration: rolling resistance of a pipe on the table, MuJoCo against Isaac Sim.

    .envs/mujoco/bin/python mujoco/roll_test.py

Reads results/raw/roll_test_isaac_v0.03.json (isaac/roll_test.py), repeats the
same test in MuJoCo for a range of rolling friction coefficients, and writes
results/raw/roll_calibration.json. Only the frames before PhysX puts the pipe
to sleep are compared.
"""
import json, os, sys
import mujoco
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wisepack_mj as W

EXP = W.EXP
ref = json.load(open(os.path.join(EXP, "results", "raw", "roll_test_isaac_v0.03.json")))
L = np.array(ref["log"])
asleep = int(np.argmax(L[:, 3] < 1e-4))            # first frame PhysX reports zero speed
v0, r = ref["v0_mps"], 0.025


def run(mu_r, ang_damp, frames=600, raw=False):
    cell = W.Cell("panda", raw=raw)
    m, d = cell.m, cell.d
    g = [i for i in range(m.ngeom) if m.geom_bodyid[i] in cell.item_id.values()]
    if mu_r is not None:
        m.geom_condim[g] = 6 if mu_r > 0 else 3
        m.geom_friction[g, 2] = mu_r
    if ang_damp is not None:
        cell.set_angular_damping(ang_damp)
    ad = W.MjAdapter(cell); ad.command_home()
    for _ in range(120):
        cell.step_frame()
    a = cell.item_vadr["item-001"]
    y0 = float(d.xpos[cell.item_id["item-001"]][1])
    d.qvel[a:a + 6] = [0, v0, 0, -v0 / r, 0, 0]     # pipe axis is world X and body Z; qvel angular part is in the body frame
    R = d.xmat[cell.item_id["item-001"]].reshape(3, 3)
    d.qvel[a + 3:a + 6] = R.T @ np.array([-v0 / r, 0, 0])
    sp = []
    for _ in range(frames):
        cell.step_frame()
        sp.append(float(np.linalg.norm(d.qvel[a:a + 3])))
    return np.array(sp), 1000 * (float(d.xpos[cell.item_id["item-001"]][1]) - y0)


rows = []
for label, mu_r, damp, raw in [("converted model, no correction", 0.0, 0.0, True)] + \
        [(f"angular damping 0.05 /s, rolling friction {x:g} m", x, 0.05, True) for x in (0.0, 1e-4, 2e-4, 3e-4, 4e-4, 5e-4, 6e-4, 8e-4, 1e-3)] + \
        [("patched model as shipped", None, None, False)]:
    sp, dist = run(mu_r, damp, raw=raw)
    rms = float(np.sqrt(np.mean((sp[:asleep - 1] - L[:asleep - 1, 3]) ** 2)))
    stop = next((i + 1 for i, s in enumerate(sp) if s < 1e-3), None)
    rows.append({"case": label, "rolling_friction_m": mu_r, "angular_damping_per_s": damp,
                 "speed_rms_error_mps_before_sleep": rms, "speed_at_1s_mps": float(sp[59]), "speed_at_10s_mps": float(sp[-1]),
                 "distance_10s_mm": dist, "frame_below_1mm_per_s": stop})
    print(f"{label:58s} rms {rms:.5f} m/s  v(1 s) {sp[59]:.4f}  v(10 s) {sp[-1]:.4f}  rolled {dist:7.1f} mm  stops at frame {stop}")
fit = [x for x in rows if x["rolling_friction_m"] is not None]
best = min(fit, key=lambda x: x["speed_rms_error_mps_before_sleep"])
out = {"isaac": {"v0_mps": v0, "speed_at_1s_mps": float(L[59, 3]), "asleep_at_frame": asleep,
                 "distance_10s_mm": 1000 * (L[-1, 1] - ref["rest_after_120_frames_m"]["item-001"][1]),
                 "physx_default_angular_damping": 0.05},
       "mujoco": rows, "best_fit_rolling_friction_m": best["rolling_friction_m"], "mujoco_version": mujoco.__version__}
json.dump(out, open(os.path.join(EXP, "results", "raw", "roll_calibration.json"), "w"), indent=1)
print(f"Isaac Sim: v(1 s) {L[59,3]:.4f} m/s, asleep at frame {asleep}, rolled {out['isaac']['distance_10s_mm']:.1f} mm. Best fit: {best['rolling_friction_m']:g} m")

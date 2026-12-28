"""Calibration test: how does a pipe that is nudged on the table come to rest?

Run with Isaac Sim's python.sh. One pipe (item-001, lying along world X) is
given a rolling velocity of 0.03 m/s along +Y; the others are left alone.
600 frames of 1/60 s are logged. The MuJoCo counterpart is mujoco/roll_test.py.
"""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as C
app = C.start()
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
ctx = C.build(app, with_robot=False)
scene = ctx["scene"]
app_utils.play(); app.update()
for _ in range(120):
    app.update()
ids = sorted(scene.items)
rest = {i: scene.item_world_pose(i)[0].tolist() for i in ids}
r = 0.025
v = float(os.environ.get("ROLL_V", "0.03"))
scene.items["item-001"].set_velocities(np.array([[0.0, v, 0.0]]), np.array([[-v / r, 0.0, 0.0]]))
log = []
for f in range(600):
    app.update()
    p, _ = scene.item_world_pose("item-001")
    lin, ang = scene.item_velocities("item-001")
    log.append([f + 1, float(p[1]), float(p[2]), float(np.linalg.norm(lin)), float(np.linalg.norm(ang))])
out = {"simulator": "Isaac Sim 6.0.1, CPU PhysX, 1/60 s", "v0_mps": v,
       "rest_after_120_frames_m": rest,
       "initial_spawn_z_m": {i["item_id"]: None for i in []},
       "columns": ["frame", "y_m", "z_m", "speed_mps", "spin_radps"], "log": log,
       "others_final_m": {i: scene.item_world_pose(i)[0].tolist() for i in ids}}
path = os.path.join(C.EXP, "results", "raw", f"roll_test_isaac_v{v:g}.json")
json.dump(out, open(path, "w"))
y = [l[1] for l in log]
print(f"[roll] rolled {1000*(y[-1]-rest['item-001'][1]):.1f} mm in 10 s; speed at 1/2/5/10 s: "
      f"{log[59][3]:.4f} {log[119][3]:.4f} {log[299][3]:.4f} {log[599][3]:.4f} m/s; rest z {rest['item-001'][2]:.5f}")
app.close()

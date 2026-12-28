"""MuJoCo demonstration that needs no restricted asset: the one-container reference cell without the robot.

    MUJOCO_GL=egl python scripts/demo_mujoco_cell.py [--seconds 2] [--shot docs/screenshots/workcell-one-container-mujoco.png]

Loads experiments/interoperability/models/panda_1bin/cell_only.xml (made from the USD by Newton, never edited by hand),
simulates the four pipes resting on the table, reports how far they moved, and renders one picture from the camera
that came across from the USD. Display colours and the headlight are set for the picture only.
"""
import argparse, json, os, time
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--xml", default="experiments/interoperability/models/panda_1bin/cell_only.xml")
ap.add_argument("--seconds", type=float, default=2.0)
ap.add_argument("--shot", default="")
a = ap.parse_args()
m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, a.xml))
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
items = [b for b in range(m.nbody) if "item" in m.body(b).name.lower()]
start = d.xpos[items].copy()
n = int(round(a.seconds / m.opt.timestep))
t = time.perf_counter(); mujoco.mj_step(m, d, n); wall = time.perf_counter() - t
move = np.linalg.norm(d.xpos[items] - start, axis=1)
out = {"model": a.xml, "mujoco": mujoco.__version__, "bodies": m.nbody - 1, "geoms": m.ngeom, "pipes": len(items),
       "containers": len({n.split("/Containers/")[1].split("/")[0] for n in (m.geom(g).name for g in range(m.ngeom)) if "/Containers/" in n}),
       "simulated_s": a.seconds, "wall_s": round(wall, 4), "pipe_displacement_mm_max": round(float(move.max()) * 1000, 2)}
if a.shot:
    m.vis.headlight.ambient[:] = 0.45; m.vis.headlight.diffuse[:] = 0.75; m.vis.headlight.specular[:] = 0.1
    for g in range(m.ngeom):
        name = m.geom(g).name
        m.geom_rgba[g] = ([0.1, 0.8, 0.8, 1] if "CNT" in name else [0.93, 0.75, 0.1, 1] if "item" in name.lower()
                          else [0.75, 0.75, 0.78, 1] if "Table" in name else [0.92, 0.92, 0.92, 1])
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    r = mujoco.Renderer(m, 720, 1280)
    r.update_scene(d, camera="DemoCamera")
    shot = os.path.join(ROOT, a.shot); os.makedirs(os.path.dirname(shot), exist_ok=True)
    Image.fromarray(r.render()).save(shot)
    out["shot"] = a.shot
print("[demo]", json.dumps(out))

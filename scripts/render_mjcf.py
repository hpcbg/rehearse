"""Render one picture of a converted model with MuJoCo's own renderer (offscreen).

    MUJOCO_GL=egl python scripts/render_mjcf.py --xml local_assets/bench/npp_036_add0.xml --eye 153.6,61.2,3.6 --target 147.2,67.2,0.9 \\
        --settle 2 --out docs/screenshots/npp/intervention-area-mujoco.png

The converted area models hold collision geometry only (boxes), so this is what the physics backend sees,
not the visual model. Dynamic bodies are coloured, static geometry is grey.
"""
import argparse, math, os

import mujoco
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--xml", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--eye", required=True); ap.add_argument("--target", required=True)
ap.add_argument("--fovy", type=float, default=58.0); ap.add_argument("--res", default="1920x1080")
ap.add_argument("--settle", type=float, default=2.0, help="seconds simulated before the picture")
a = ap.parse_args()
W, H = (int(v) for v in a.res.split("x"))
m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, a.xml))
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
m.vis.global_.fovy = a.fovy
m.vis.headlight.ambient[:] = 0.45; m.vis.headlight.diffuse[:] = 0.6
m.vis.map.zfar = 400.0 / max(m.stat.extent, 1e-6)
for g in range(m.ngeom):
    dyn = m.body_weldid[m.geom_bodyid[g]] != 0
    m.geom_rgba[g] = (0.93, 0.62, 0.12, 1.0) if dyn else (0.72, 0.74, 0.76, 1.0)
d = mujoco.MjData(m)
m.geom_gap[:] = 0.0
mujoco.mj_step(m, d, int(a.settle / m.opt.timestep))
eye, tgt = np.array([float(v) for v in a.eye.split(",")]), np.array([float(v) for v in a.target.split(",")])
v = tgt - eye
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = tgt; cam.distance = float(np.linalg.norm(v))
cam.azimuth = math.degrees(math.atan2(v[1], v[0])); cam.elevation = math.degrees(math.asin(v[2] / np.linalg.norm(v)))
r = mujoco.Renderer(m, H, W)
r.update_scene(d, cam)
os.makedirs(os.path.dirname(os.path.join(ROOT, a.out)), exist_ok=True)
Image.fromarray(r.render()).save(os.path.join(ROOT, a.out))
print("saved", a.out, {"bodies": int(m.nbody - 1), "geoms": int(m.ngeom), "simulated_s": a.settle})

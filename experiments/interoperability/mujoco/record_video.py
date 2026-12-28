"""Recorded demonstration in MuJoCo: the nominal four-pipe run, rendered off-screen.

    MUJOCO_GL=egl .envs/mujoco/bin/python mujoco/record_video.py [--grip weld|friction]
Writes results/recordings/mujoco_<robot>_<grip>.mp4 (needs ffmpeg) and three
still frames in results/screenshots/. Rendering is not part of any timing.
"""
import argparse, os, subprocess, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wisepack_mj as W

ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); ap.add_argument("--grip", default="weld")
ap.add_argument("--collision", action="store_true", help="draw the collision hulls instead of the visual meshes")
a = ap.parse_args()
cell = W.Cell(a.robot)
cell.m.vis.global_.offwidth, cell.m.vis.global_.offheight = 1280, 720
# Display only: the converted model carries no visual materials or lights (see the conversion matrix),
# so the recording sets a headlight and one colour per kind of object. Physics is not touched.
m = cell.m
m.vis.headlight.ambient[:] = 0.45; m.vis.headlight.diffuse[:] = 0.75; m.vis.headlight.specular[:] = 0.1
for g in range(m.ngeom):
    n, b = m.geom(g).name, m.geom_bodyid[g]
    if b in cell.robot_bodies:
        m.geom_rgba[g] = [0.92, 0.92, 0.92, 1]
    elif b in cell.item_id.values():
        m.geom_rgba[g] = [0.75, 0.75, 0.78, 1]
    elif "/Containers/" in n:
        m.geom_rgba[g] = [0.1, 0.8, 0.8, 1]
    elif "Table" in n:
        m.geom_rgba[g] = [0.85, 0.85, 0.85, 1]
    else:
        m.geom_rgba[g] = [0.45, 0.65, 0.8, 1]
r = mujoco.Renderer(cell.m, 720, 1280)
opt = mujoco.MjvOption()
if a.collision:
    opt.flags[mujoco.mjtVisFlag.mjVIS_CONVEXHULL] = 1
out = os.path.join(W.EXP, "results", "recordings"); os.makedirs(out, exist_ok=True)
name = f"mujoco_{a.robot}_{a.grip}" + ("_collision" if a.collision else "")
ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", "30", "-i", "-",
                       "-pix_fmt", "yuv420p", "-crf", "23", os.path.join(out, name + ".mp4")], stdin=subprocess.PIPE)
stills = {}


def hook(cell, seq, ad, frame):
    if frame % 2:
        return
    r.update_scene(cell.d, camera="DemoCamera", scene_option=opt)
    img = r.render()
    ff.stdin.write(img.tobytes())
    st = seq.state.value
    if st in ("LIFT", "PLACE_ORIENTATION", "WAIT_FOR_SETTLE") and (st, seq.item_id if hasattr(seq, "item_id") else "") not in stills and len(stills) < 3 and st not in [k[0] for k in stills]:
        stills[(st, "")] = img.copy()


res = W.run_episode(cell=cell, grip=a.grip, count=4, frame_hook=hook)
ff.stdin.close(); ff.wait()
for (st, _), img in stills.items():
    Image.fromarray(img).save(os.path.join(W.EXP, "results", "screenshots", f"{name}_{st.lower()}.png"))
r.update_scene(cell.d, camera="DemoCamera", scene_option=opt)
Image.fromarray(r.render()).save(os.path.join(W.EXP, "results", "screenshots", f"{name}_final.png"))
print(f"{name}.mp4: {res['n_success']}/4 pipes placed, {res['frames']} frames")

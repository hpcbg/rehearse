"""Render the predefined camera views of a REHEARSE scene with Isaac Sim (headless).

    /path/to/isaac-sim/python.sh scripts/render_facility.py [--view cutaway] [--cameras a,b] [--out docs/screenshots]
                                                           [--no-robot] [--stats results/raw/render_stats.json]

Run it with Isaac Sim's python.sh. Nothing is installed into Isaac Sim.
The WISEPACK cell's robot (Franka Panda, Apache 2.0) is loaded by default; --no-robot leaves it out.
"""
import argparse, json, os, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--stage", default=os.path.join(ROOT, "scenes", "facility", "facility.usda"))
ap.add_argument("--view", default="auto", help="full | cutaway | section | auto (the view the camera names, otherwise cutaway)")
ap.add_argument("--cameras", default="", help="comma separated camera names; default all under <root>/Cameras")
ap.add_argument("--out", default=os.path.join(ROOT, "docs", "screenshots"))
ap.add_argument("--res", default="1920x1080")
ap.add_argument("--warmup", type=int, default=60, help="frames rendered before each picture is taken")
ap.add_argument("--no-robot", action="store_true", help="leave the workcell robot payload unloaded")
ap.add_argument("--suffix", default="")
ap.add_argument("--stats", default="")
ap.add_argument("--fps-frames", type=int, default=0, help="if >0, time this many rendered frames per camera")
a = ap.parse_args()
a.stage = os.path.abspath(a.stage)                # a relative stage path breaks "../" references inside Isaac Sim
W, H = (int(v) for v in a.res.split("x"))

t0 = time.perf_counter()
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "renderer": "RaytracedLighting", "width": W, "height": H})
t_app = time.perf_counter() - t0

import numpy as np
import omni.usd
import omni.replicator.core as rep
from PIL import Image
from pxr import Usd, UsdGeom

import carb, omni.timeline
ctx = omni.usd.get_context()
EXTERIOR = ("facility_overview_exterior",)


def open_stage(view):
    """Open the stage and select the view before anything is drawn. Isaac Sim 6.0.1 stopped drawing the
    instanced models when the view was switched after a first picture, so every view gets a fresh stage."""
    t1 = time.perf_counter()
    if ctx.get_stage():
        omni.timeline.get_timeline_interface().stop()
        ctx.close_stage()
    ctx.open_stage(a.stage)
    stage = ctx.get_stage()
    root = stage.GetDefaultPrim()
    if view and root.HasVariantSets() and "view" in root.GetVariantSets().GetNames():
        root.GetVariantSet("view").SetVariantSelection(view)
    for _ in range(10):
        app.update()
    while ctx.get_stage_loading_status()[2] > 0:
        app.update()
    for p in stage.Traverse():                       # robot payloads
        if p.GetName() == "Robot" and p.HasPayload():
            p.Unload() if a.no_robot else p.Load()
    # Annotators deliver frames only while the timeline plays; physics is switched off so nothing moves.
    carb.settings.get_settings().set("/app/player/playSimulations", False)
    omni.timeline.get_timeline_interface().play()
    return stage, root.GetPath().pathString, time.perf_counter() - t1


stage, rp, t_load = open_stage(None)
print("stage open", round(t_load, 2), "s; prims", len(list(stage.Traverse())), flush=True)
cams = [c for c in a.cameras.split(",") if c] or [p.GetName() for p in stage.GetPrimAtPath(rp + "/Cameras").GetChildren()]
os.makedirs(a.out, exist_ok=True)
stats = {"stage": os.path.relpath(a.stage, ROOT), "resolution": [W, H], "isaac_start_s": round(t_app, 2), "stage_load_s": round(t_load, 2),
         "robot_loaded": not a.no_robot, "views": {}}


def view_of(name):
    cam = stage.GetPrimAtPath(f"{rp}/Cameras/{name}")
    if not cam:
        sys.exit(f"no camera {name} in {a.stage}")
    own = cam.GetAttribute("rehearse:view")          # a camera may name its own view
    return a.view if a.view != "auto" else (own.Get() if own and own.Get() else ("full" if name in EXTERIOR else "cutaway"))


plan = [(name, view_of(name)) for name in cams]
current = None
for name, view in sorted(plan, key=lambda nv: [v for _, v in plan].index(nv[1])):       # grouped by view, first use first
    if view != current:
        stage, rp, _ = open_stage(view)
        current = view
    r = rep.create.render_product(f"{rp}/Cameras/{name}", (W, H))
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach([r])
    for _ in range(a.warmup):
        app.update()
    entry = {"view": view}
    if a.fps_frames:
        t = time.perf_counter()
        for _ in range(a.fps_frames):
            app.update()
        dt = time.perf_counter() - t
        entry["rendered_frames_per_s"] = round(a.fps_frames / dt, 2)
    data = np.asarray(ann.get_data())
    tries = 0
    while data.ndim != 3 and tries < 600:           # first frames of a large stage can be empty
        app.update(); data = np.asarray(ann.get_data()); tries += 1
    fn = os.path.join(a.out, name.replace("_", "-") + a.suffix + ".png")
    Image.fromarray(data[:, :, :3].astype("uint8")).save(fn)
    entry["file"] = os.path.relpath(fn, ROOT); entry["mean_pixel"] = round(float(data[:, :, :3].mean()), 1)
    stats["views"][name] = entry
    print("saved", fn, entry, flush=True)
    ann.detach(); r.destroy()
if a.stats:
    import subprocess, resource
    stats["process_peak_rss_mb"] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024)
    try:
        out = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout
        stats["gpu_memory_mb"] = next((int(l.split(",")[1]) for l in out.splitlines() if int(l.split(",")[0]) == os.getpid()), None)
    except Exception as e:
        stats["gpu_memory_mb"] = None
    os.makedirs(os.path.dirname(a.stats), exist_ok=True)
    json.dump(stats, open(a.stats, "w"), indent=1)
app.close()

"""Record a camera flight through the facility with Isaac Sim (headless) -> MP4, and optionally a short GIF.

    /path/to/isaac-sim/python.sh scripts/record_walkthrough.py [--out docs/videos/facility-walkthrough.mp4] [--gif docs/gifs/facility-walkthrough.gif]

Needs ffmpeg on PATH. The camera path is the list KEYS below (time s, eye, target), or the list "walkthrough"
of a facility description given with --keys. The roof is hidden (view = cutaway) unless --view says otherwise.
--no-robot leaves the robots that are loaded as payloads out.

    python.sh scripts/record_walkthrough.py --stage scenes/npp/stage_2_primary_circuit/facility.usda --keys configs/npp.yaml --view full \
        --out docs/videos/npp-walkthrough.mp4 --gif docs/gifs/npp-walkthrough.gif --gif-window 33,43
"""
import argparse, os, subprocess, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--stage", default=os.path.join(ROOT, "scenes", "facility", "facility.usda"))
ap.add_argument("--out", default=os.path.join(ROOT, "docs", "videos", "facility-walkthrough.mp4"))
ap.add_argument("--gif", default="")
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--res", default="1280x720")
ap.add_argument("--no-robot", action="store_true", help="leave the workcell robot payload unloaded")
ap.add_argument("--subframes", type=int, default=2)
ap.add_argument("--keys", default="", help="facility description (YAML) with a list 'walkthrough' of [time, eye, target]")
ap.add_argument("--view", default="cutaway")
ap.add_argument("--gif-window", default="11.5,19.5", help="start,end in seconds of the part that becomes the GIF")
a = ap.parse_args()
a.stage = os.path.abspath(a.stage)
W, H = (int(v) for v in a.res.split("x"))

KEYS = [
    (0.0, (-62, -62, 62), (60, 40, 0)),          # site from the south-west
    (6.0, (-24, 40.5, 4.0), (30, 40, 3)),        # towards the open west door of hall A
    (9.0, (-1, 40.5, 3.8), (30, 40, 3)),         # through the door
    (12.0, (14, 40.5, 8.5), (44, 40, 2)),        # hall A: vessels, heat exchangers, pipe racks
    (16.0, (48, 39, 6.8), (66, 40, 1.5)),        # passage into hall B: dismantling bays
    (22.0, (70, 37, 7), (90, 40, 1)),            # robotic cells, towards staging
    (27.0, (98, 37, 5.5), (113, 33.5, 0.8)),     # sorting, towards the packaging cells
    (31.0, (110.5, 29.8, 2.6), (114, 33, 0.8)),  # the WISEPACK reference cell
    (35.0, (114, 49, 3.4), (113.5, 66, 1.5)),    # over the packaging cells to the hall door
    (37.5, (114, 59.5, 3.0), (113, 74, 1.2)),    # across the north corridor into the container store
    (41.0, (114, 64, 6.8), (113.5, 80, 0.5)),    # container store
    (43.5, (116, 58, 19), (100, 44, 0)),         # up and out (the roof is hidden)
    (49.0, (190, -62, 80), (72, 40, 2)),         # site from the south-east
]

if a.keys:
    import yaml
    KEYS = [(float(t), tuple(e), tuple(g)) for t, e, g in yaml.safe_load(open(a.keys))["walkthrough"]]

from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "renderer": "RaytracedLighting", "width": W, "height": H})
import carb, numpy as np, omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Gf, Sdf, Usd, UsdGeom

ctx = omni.usd.get_context(); ctx.open_stage(a.stage); stage = ctx.get_stage()
for _ in range(10):
    app.update()
root = stage.GetDefaultPrim()
for p in stage.Traverse():
    if p.GetName() == "Robot" and p.HasPayload():
        p.Unload() if a.no_robot else p.Load()
if "view" in root.GetVariantSets().GetNames():
    root.GetVariantSet("view").SetVariantSelection(a.view)
stage.SetEditTarget(stage.GetSessionLayer())           # the flight camera is not saved into the facility file
cam = UsdGeom.Camera.Define(stage, "/FlightCamera")
cam.CreateFocalLengthAttr(18.0); cam.CreateHorizontalApertureAttr(36.0); cam.CreateVerticalApertureAttr(20.25)
cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 2000.0))
op = UsdGeom.Xformable(cam).AddTransformOp()


T = np.array([k[0] for k in KEYS]); E = np.array([k[1] for k in KEYS], float); G = np.array([k[2] for k in KEYS], float)
from scipy.interpolate import PchipInterpolator      # monotone: the path never overshoots a key (no dips into objects)
EYE, TGT = PchipInterpolator(T, E, axis=0), PchipInterpolator(T, G, axis=0)


def at(t):
    return EYE(t), TGT(t)


def set_pose(t):
    e, g = at(t)
    op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*e), Gf.Vec3d(*g), Gf.Vec3d(0, 0, 1)).GetInverse())


carb.settings.get_settings().set("/app/player/playSimulations", False)
omni.timeline.get_timeline_interface().play()
set_pose(0.0)
rp = rep.create.render_product("/FlightCamera", (W, H))
ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach([rp])
for _ in range(90):
    app.update()
os.makedirs(os.path.dirname(a.out), exist_ok=True)
ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(a.fps), "-i", "-",
                       "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
n = int(T[-1] * a.fps)
t0 = time.perf_counter()
for f in range(n):
    set_pose(f / a.fps)
    for _ in range(a.subframes):
        app.update()
    d = np.asarray(ann.get_data())
    if d.ndim == 3:
        ff.stdin.write(np.ascontiguousarray(d[:, :, :3]).astype("uint8").tobytes())
ff.stdin.close(); ff.wait()
print(f"[walkthrough] {n} frames, {T[-1]:.0f} s of video, rendered in {time.perf_counter() - t0:.1f} s -> {a.out}", flush=True)
if a.gif:
    os.makedirs(os.path.dirname(a.gif), exist_ok=True)
    pal = a.gif + ".palette.png"
    g0, g1 = a.gif_window.split(",")
    vf = f"select='between(t,{g0},{g1})',setpts=PTS-STARTPTS,fps=8,scale=480:-1:flags=lanczos"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", a.out, "-vf", vf + ",palettegen=max_colors=96", pal], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", a.out, "-i", pal, "-lavfi", vf + "[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4", a.gif], check=True)
    os.remove(pal)
    print(f"[walkthrough] gif -> {a.gif} ({os.path.getsize(a.gif) / 1e6:.1f} MB)", flush=True)
app.close()

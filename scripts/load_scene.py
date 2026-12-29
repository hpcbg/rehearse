"""Open the facility, one area or the WISEPACK workcell in Isaac Sim and report what was loaded.

    /path/to/isaac-sim/python.sh scripts/load_scene.py --scene facility            # whole facility
    /path/to/isaac-sim/python.sh scripts/load_scene.py --scene area_022            # one area
    /path/to/isaac-sim/python.sh scripts/load_scene.py --scene workcell            # WISEPACK reference cell
    options: --camera NAME (facility cameras; saves one picture with --shot FILE), --view full|cutaway,
             --no-robot (leave the Franka Panda out of the workcell), --gui (window; needs a display, stays open)
"""
import argparse, json, os, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--scene", default="facility")
ap.add_argument("--camera", default="")
ap.add_argument("--shot", default="")
ap.add_argument("--view", default="full")
ap.add_argument("--no-robot", action="store_true", help="leave the workcell robot payload unloaded")
ap.add_argument("--gui", action="store_true")
a = ap.parse_args()
path = {"facility": "scenes/facility/facility.usda", "workcell": "scenes/workcells/wisepack_cell.usda"}.get(a.scene)
if path is None:
    path = a.scene if a.scene.endswith((".usd", ".usda")) else f"scenes/areas/{a.scene}.usda"
path = os.path.join(ROOT, path)
if not os.path.exists(path):
    sys.exit(f"not found: {path}  (run scripts/build_assets.py and scripts/build_facility.py first)")

t0 = time.perf_counter()
from isaacsim import SimulationApp
app = SimulationApp({"headless": not a.gui, "renderer": "RaytracedLighting"})
t_app = time.perf_counter() - t0
import numpy as np, omni.usd
from pxr import Usd, UsdGeom, UsdPhysics

t1 = time.perf_counter()
ctx = omni.usd.get_context(); ctx.open_stage(path); stage = ctx.get_stage()
for _ in range(10):
    app.update()
t_load = time.perf_counter() - t1
root = stage.GetDefaultPrim()
for p in stage.Traverse():
    if p.GetName() == "Robot" and p.HasPayload():
        p.Unload() if a.no_robot else p.Load()
if root.HasVariantSets() and "view" in root.GetVariantSets().GetNames():
    root.GetVariantSet("view").SetVariantSelection(a.view)
prims = list(stage.Traverse())
cams = [p.GetName() for p in prims if p.IsA(UsdGeom.Camera)]
info = {"scene": os.path.relpath(path, ROOT), "isaac_start_s": round(t_app, 2), "stage_open_s": round(t_load, 2), "prims": len(prims),
        "instances": sum(1 for p in prims if p.IsInstance()), "rigid_bodies": sum(1 for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)),
        "articulation_links": sum(1 for p in prims if p.GetName().startswith("panda_") and p.HasAPI(UsdPhysics.RigidBodyAPI)),
        "areas": sum(1 for p in prims if p.GetAttribute("rehearse:areaType").IsValid() and p.GetAttribute("rehearse:areaType").Get() != "building"),
        "buildings": sum(1 for p in prims if p.GetAttribute("rehearse:areaType").IsValid() and p.GetAttribute("rehearse:areaType").Get() == "building"), "cameras": cams, "view": a.view, "robot_loaded": not a.no_robot}
if a.camera:
    import carb, omni.timeline, omni.replicator.core as rep
    from PIL import Image
    cam = next((p for p in prims if p.IsA(UsdGeom.Camera) and p.GetName() == a.camera), None)
    if cam is None:
        sys.exit(f"camera {a.camera} not in {cams}")
    carb.settings.get_settings().set("/app/player/playSimulations", False)
    omni.timeline.get_timeline_interface().play()
    rp = rep.create.render_product(cam.GetPath().pathString, (1280, 720))
    ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach([rp])
    for _ in range(60):
        app.update()
    d = np.asarray(ann.get_data())
    shot = a.shot or os.path.join(ROOT, "local_assets", "shots", f"{a.scene}-{a.camera}.png")
    os.makedirs(os.path.dirname(shot), exist_ok=True)
    Image.fromarray(d[:, :, :3].astype("uint8")).save(shot)
    info["camera"] = a.camera; info["shot"] = os.path.relpath(shot, ROOT)
print("[load]", json.dumps(info), flush=True)
while a.gui and app.is_running():
    app.update()
app.close()

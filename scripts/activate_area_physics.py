"""Two-level fidelity: give the movable objects of one area rigid bodies, in a separate layer.

    python scripts/activate_area_physics.py --area area_022 [--limit 500] [--out scenes/areas/area_022_physics.usda]

The area file itself is not changed. The new layer references it and adds, for each chosen object,
UsdPhysics RigidBodyAPI and MassAPI (mass from the bounding box and a density per asset category).
Everything else in the area stays a static collider. A ground-level physics scene is included.
"""
import argparse, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from usdkit import ROOT, new_stage, set_meta

# Effective density of the bounding box, kg/m3 (assumed, order of magnitude only): tubes and plates are hollow or thin.
DENSITY = {"components": 1500.0, "containers": 150.0, "equipment": 300.0, "robots": 400.0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--area", default="area_022")
    ap.add_argument("--limit", type=int, default=0, help="at most this many dynamic bodies (0 = all movable objects)")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    catalog = {c["name"]: c for c in json.load(open(os.path.join(ROOT, "assets", "catalog.json")))["assets"]}
    src = os.path.join(ROOT, "scenes", "areas", f"{a.area}.usda")
    out = a.out or os.path.join(ROOT, "scenes", "areas", f"{a.area}_physics.usda")
    stage, root = new_stage(out, "Area", kind="group")
    root.GetReferences().AddReference("./" + os.path.relpath(src, os.path.dirname(out)))
    scene = UsdPhysics.Scene.Define(stage, "/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)
    n = 0
    # loose parts first: with a limit, the holders they lie in stay static and keep supporting them
    prims = [p for p in Usd.PrimRange(root) if p.GetAttribute("rehearse:mobility").IsValid() and p.GetAttribute("rehearse:mobility").Get() == "movable"]
    prims.sort(key=lambda p: (p.GetAttribute("rehearse:assetType").Get() not in ("cut_tube", "steel_pipe", "small_parts_box", "steel_plate"), p.GetName()))
    for p in prims:
        if a.limit and n >= a.limit:
            break
        c = catalog[p.GetAttribute("rehearse:assetName").Get()]
        sx, sy, sz = c["size_m"]
        UsdPhysics.RigidBodyAPI.Apply(p)
        UsdPhysics.MassAPI.Apply(p).CreateMassAttr(max(0.05, round(sx * sy * sz * DENSITY[c["category"]], 3)))
        n += 1
    set_meta(root, physicsActive=True, dynamicBodies=n)
    stage.GetRootLayer().Save()
    print(json.dumps({"area": a.area, "file": os.path.relpath(out, ROOT), "movable_objects": len(prims), "dynamic_bodies": n}))


if __name__ == "__main__":
    main()

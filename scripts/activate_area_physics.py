"""Two-level fidelity: give the movable objects of one area rigid bodies, in a separate layer.

    python scripts/activate_area_physics.py --area area_022 [--limit 500] [--out scenes/areas/area_022_physics.usda]
    python scripts/activate_area_physics.py --areas-dir scenes/npp/stage_2_primary_circuit/areas --area npp_036 \
        --handling compact_arm [--add-parts 100 --drop 147.5,61,154,62.6,0.3] --out local_assets/bench/npp_036_n100.usda

The area file itself is not changed. The new layer references it and adds, for each chosen object,
UsdPhysics RigidBodyAPI and MassAPI (mass estimated from the bounding box, usdkit.estimated_mass_kg).
Everything else in the area stays a static collider. A ground-level physics scene is included.
--handling limits the choice to objects of one handling class (for example the detached parts a compact arm
can lift). --add-parts adds further detached parts above a floor region as a load for measurements: they are
marked origin "benchmark", belong to this layer only and are not part of the facility inventory.
"""
import argparse, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from usdkit import ROOT, estimated_mass_kg, new_stage, set_meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--area", default="area_022")
    ap.add_argument("--limit", type=int, default=0, help="at most this many dynamic bodies (0 = all movable objects)")
    ap.add_argument("--out", default="")
    ap.add_argument("--areas-dir", default=os.path.join("scenes", "areas"))
    ap.add_argument("--handling", default="", help="only objects with this rehearse:handling value")
    ap.add_argument("--add-parts", type=int, default=0, help="additional detached parts for load measurements")
    ap.add_argument("--drop", default="", help="x0,y0,x1,y1,z of the floor region for the additional parts")
    a = ap.parse_args()
    catalog = {c["name"]: c for c in json.load(open(os.path.join(ROOT, "assets", "catalog.json")))["assets"]}
    src = os.path.join(ROOT, a.areas_dir, f"{a.area}.usda")
    out = os.path.join(ROOT, a.out) if a.out else os.path.join(ROOT, a.areas_dir, f"{a.area}_physics.usda")
    stage, root = new_stage(out, "Area", kind="group")
    root.GetReferences().AddReference("./" + os.path.relpath(src, os.path.dirname(out)))
    scene = UsdPhysics.Scene.Define(stage, "/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)
    n = 0
    # loose parts first: with a limit, the holders they lie in stay static and keep supporting them
    prims = [p for p in Usd.PrimRange(root) if p.GetAttribute("rehearse:mobility").IsValid() and p.GetAttribute("rehearse:mobility").Get() == "movable"]
    if a.handling:
        prims = [p for p in prims if p.GetAttribute("rehearse:handling").IsValid() and p.GetAttribute("rehearse:handling").Get() == a.handling]
    prims.sort(key=lambda p: (p.GetAttribute("rehearse:assetType").Get() not in ("cut_tube", "steel_pipe", "small_parts_box", "steel_plate"), p.GetName()))
    for p in prims:
        if a.limit and n >= a.limit:
            break
        c = catalog[p.GetAttribute("rehearse:assetName").Get()]
        UsdPhysics.RigidBodyAPI.Apply(p)
        UsdPhysics.MassAPI.Apply(p).CreateMassAttr(estimated_mass_kg(c))
        n += 1
    added = 0
    if a.add_parts:
        x0, y0, x1, y1, z = (float(v) for v in a.drop.split(","))
        names = ("tube_cut_d34_l200", "tube_cut_d48_l250", "tube_cut_d21_l200", "tube_cut_d34_l300", "ibeam_cut_l200", "sheet_bracket_cut", "support_bracket_cut")
        nx, ny = int((x1 - x0) / 0.36), int((y1 - y0) / 0.16)
        UsdGeom.Scope.Define(stage, "/Area/BenchmarkLoad")
        for i in range(a.add_parts):
            name = names[i % len(names)]
            c = catalog[name]
            p = UsdGeom.Xform.Define(stage, f"/Area/BenchmarkLoad/part_{i:04d}").GetPrim()
            p.GetReferences().AddReference(os.path.relpath(os.path.join(ROOT, c["file"]), os.path.dirname(out)))
            p.SetInstanceable(True)
            UsdGeom.Xformable(p).AddTranslateOp().Set(Gf.Vec3d(x0 + 0.18 + 0.36 * (i % nx), y0 + 0.08 + 0.16 * ((i // nx) % ny), z + 0.14 * (i // (nx * ny))))
            set_meta(p, id=f"benchmark_part_{i:04d}", assetName=name, assetType=c["asset_type"], mobility="movable", origin="benchmark")
            UsdPhysics.RigidBodyAPI.Apply(p)
            UsdPhysics.MassAPI.Apply(p).CreateMassAttr(estimated_mass_kg(c))
            added += 1
    n += added
    set_meta(root, physicsActive=True, dynamicBodies=n)
    stage.GetRootLayer().Save()
    print(json.dumps({"area": a.area, "file": os.path.relpath(out, ROOT), "movable_objects": len(prims), "benchmark_parts_added": added, "dynamic_bodies": n}))


if __name__ == "__main__":
    main()

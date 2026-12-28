"""USD -> USD: write the collision model of an area as a flat, instance-free stage.

    python scripts/export_area_flat.py --stage scenes/areas/area_022_physics.usda --out local_assets/bench/area_022_flat.usda

The facility uses instanceable references. Converters that do not follow USD instancing (Newton's importer,
used for the MuJoCo route) need explicit prims, so this step expands every instance into its collision boxes:
one Xform with RigidBodyAPI and MassAPI per dynamic object, plain static cubes for everything else.
Only collision geometry is written; this file is for physics backends, not for display.
"""
import argparse, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from usdkit import ROOT


def trs(xf, m):
    """Write a matrix as translate, orient, scale ops."""
    f = Gf.Transform(m)
    q = f.GetRotation().GetQuat()
    xf.AddTranslateOp().Set(Gf.Vec3d(f.GetTranslation()))
    xf.AddOrientOp().Set(Gf.Quatf(float(q.GetReal()), Gf.Vec3f(q.GetImaginary())))
    xf.AddScaleOp().Set(Gf.Vec3f(f.GetScale()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    src = Usd.Stage.Open(os.path.join(ROOT, a.stage))
    out_path = os.path.join(ROOT, a.out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    dst = Usd.Stage.CreateNew(out_path) if not os.path.exists(out_path) else Usd.Stage.Open(out_path)
    dst.GetRootLayer().Clear()
    UsdGeom.SetStageUpAxis(dst, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(dst, 1.0)
    world = UsdGeom.Xform.Define(dst, "/World").GetPrim(); dst.SetDefaultPrim(world)
    scene = UsdPhysics.Scene.Define(dst, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)
    cache = UsdGeom.XformCache()
    nb = ns = 0

    def cube(path, m):
        c = UsdGeom.Cube.Define(dst, path); c.CreateSizeAttr(1.0)
        trs(UsdGeom.Xformable(c), m); UsdPhysics.CollisionAPI.Apply(c.GetPrim())

    for p in Usd.PrimRange(src.GetDefaultPrim()):
        if p.IsInstance():
            boxes = [q for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()) if q.IsA(UsdGeom.Cube) and q.HasAPI(UsdPhysics.CollisionAPI)]
            wm = cache.GetLocalToWorldTransform(p)
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                body = UsdGeom.Xform.Define(dst, f"/World/Dynamic/{p.GetName()}")
                trs(body, wm)
                UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
                UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(UsdPhysics.MassAPI(p).GetMassAttr().Get())
                for k, q in enumerate(boxes):
                    cube(f"/World/Dynamic/{p.GetName()}/box_{k:02d}", cache.GetLocalToWorldTransform(q) * wm.GetInverse())
                nb += 1
            else:
                for k, q in enumerate(boxes):
                    cube(f"/World/Static/{p.GetName()}_box_{k:02d}", cache.GetLocalToWorldTransform(q)); ns += 1
        elif p.IsA(UsdGeom.Cube) and p.HasAPI(UsdPhysics.CollisionAPI):
            cube(f"/World/Static/shell_{ns:04d}", cache.GetLocalToWorldTransform(p)); ns += 1
    dst.GetRootLayer().Save()
    print(json.dumps({"out": a.out, "dynamic_bodies": nb, "static_boxes": ns}))


if __name__ == "__main__":
    main()

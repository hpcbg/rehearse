"""Facts that patch_mjcf.py needs from the USD, written as JSON.

    .envs/mujoco/bin/python scripts/usd_sidecar.py IN.usda OUT.json

The patch step must not contain numbers typed by hand: whatever it corrects in
the MJCF comes from the USD through this file (prim paths for the name map,
the articulation's self-collision switch, which colliders have no physics
material, the camera).
"""
import json, math, sys
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from compare_routes import api_tokens, world_pose  # noqa: E402

src, dst = sys.argv[1], sys.argv[2]
stage = Usd.Stage.Open(src)
prims = list(stage.Traverse())
out = {"source": src, "bodies": [], "joints": [], "colliders": {}, "materials": {}, "cameras": {}, "articulations": [], "body_attrs": {}}
body_paths = [p.GetPath() for p in prims if "PhysicsRigidBodyAPI" in api_tokens(p)]
for p in prims:
    toks, ps = api_tokens(p), str(p.GetPath())
    if "PhysicsRigidBodyAPI" in toks:
        out["bodies"].append(ps)
        out["body_attrs"][ps] = {k: (p.GetAttribute(f"physxRigidBody:{k}").Get() if p.HasAttribute(f"physxRigidBody:{k}") else None)
                                 for k in ("angularDamping", "linearDamping", "sleepThreshold", "maxAngularVelocity")}
    if p.IsA(UsdPhysics.Joint):
        j = UsdPhysics.Joint(p)
        mv = p.GetAttribute("physxJoint:maxJointVelocity").Get() if p.HasAttribute("physxJoint:maxJointVelocity") else None
        if mv is not None and p.GetTypeName() == "PhysicsRevoluteJoint":
            mv = math.radians(mv)          # USD angular velocity is in degrees per second
        out["joints"].append({"path": ps, "type": p.GetTypeName(), "maxJointVelocity": mv,
                              "body0": [str(t) for t in j.GetBody0Rel().GetTargets()],
                              "body1": [str(t) for t in j.GetBody1Rel().GetTargets()]})
    if "PhysicsMaterialAPI" in toks:
        out["materials"][ps] = {k: p.GetAttribute(f"physics:{k}").Get() for k in ("staticFriction", "dynamicFriction", "restitution")}
    if "PhysicsCollisionAPI" in toks:
        mat = None
        for purpose in ("physics", ""):
            m, _ = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial(purpose)
            if m and "PhysicsMaterialAPI" in api_tokens(m.GetPrim()):
                mat = str(m.GetPath()); break
        owner = next((str(b) for b in body_paths if p.GetPath().HasPrefix(b)), None)
        out["colliders"][ps] = {"type": p.GetTypeName(), "material": mat, "body": owner,
                                "contactOffset": p.GetAttribute("physxCollision:contactOffset").Get() if p.HasAttribute("physxCollision:contactOffset") else None}
    if p.GetTypeName() == "Camera":
        t, R, _ = world_pose(p)
        cam = UsdGeom.Camera(p)
        f, va = cam.GetFocalLengthAttr().Get(), cam.GetVerticalApertureAttr().Get()
        # rotation matrix -> quaternion (w, x, y, z); USD and MuJoCo cameras both look along -Z with +Y up
        q = Gf.Matrix3d(*R.T.flatten().tolist()).ExtractRotation().GetQuat()
        out["cameras"][ps] = {"pos": t.tolist(), "quat_wxyz": [q.GetReal(), *q.GetImaginary()],
                              "fovy_deg": math.degrees(2 * math.atan(va / (2 * f)))}
    if p.HasAttribute("physxArticulation:enabledSelfCollisions") or "PhysicsArticulationRootAPI" in toks:
        root = p
        while root.GetParent().GetPath().pathString not in ("/World", "/"):
            root = root.GetParent()
        rec = next((a for a in out["articulations"] if a["robot_root"] == str(root.GetPath())), None)
        if rec is None:
            rec = {"robot_root": str(root.GetPath()), "enabledSelfCollisions": None}
            out["articulations"].append(rec)
        if p.HasAttribute("physxArticulation:enabledSelfCollisions"):
            rec["enabledSelfCollisions"] = bool(p.GetAttribute("physxArticulation:enabledSelfCollisions").Get())
for a in out["articulations"]:
    a["bodies"] = [b for b in out["bodies"] if b.startswith(a["robot_root"] + "/")]
json.dump(out, open(dst, "w"), indent=1)
print(f"[sidecar] {dst}: {len(out['bodies'])} bodies, {len(out['joints'])} joints, {len(out['colliders'])} colliders, {len(out['cameras'])} camera(s)")

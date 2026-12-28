"""Step 1.3: derive the simulator-neutral USD from the flattened Isaac export.

    .envs/mujoco/bin/python scripts/prepare_usd.py \
        local_assets/panda/workcell_flat.usda local_assets/panda/workcell_neutral.usda

Every change to the exported stage is made here, is numbered, and is written
to a JSON change log next to the output. Options produce the per-route
variants; the default output is the file meant for all simulators.

    --articulation-root {keep,base-link,none}
        where PhysicsArticulationRootAPI sits (loaders disagree on this)
    --primitives-as-meshes
        Route A only: turn Cube/Cylinder colliders into Mesh prims
    --no-robot
        drop the robot subtree (the cell alone carries no NVIDIA asset and may
        be committed)
"""
from __future__ import annotations

import argparse
import json
import math
import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

LOG = []


def log(n, what, detail):
    LOG.append({"change": n, "what": what, "detail": detail})
    print(f"[prepare] {n}. {what}: {detail}")


def api_tokens(prim):
    out = []
    for spec in prim.GetPrimStack():
        if not spec.HasInfo("apiSchemas"):
            continue
        op = spec.GetInfo("apiSchemas")
        for lst in (op.prependedItems, op.appendedItems, op.explicitItems, op.addedItems):
            out += [t for t in lst if t not in out]
    return out


def _triangulate(pts, faces):
    """Fan-triangulate polygons; return points, counts, indices, faceVarying normals."""
    counts, idx, normals = [], [], []
    for f in faces:
        for k in range(1, len(f) - 1):
            tri = (f[0], f[k], f[k + 1])
            p0, p1, p2 = (Gf.Vec3d(*pts[i]) for i in tri)
            n = Gf.Cross(p1 - p0, p2 - p0)
            n = n.GetNormalized() if n.GetLength() > 0 else Gf.Vec3d(0, 0, 1)
            counts.append(3)
            idx += list(tri)
            normals += [Gf.Vec3f(*n)] * 3
    return pts, counts, idx, normals


def cylinder_mesh(radius, height, segments=48):
    """Closed, outward-facing triangle mesh of a Z-axis cylinder, centred."""
    pts = [Gf.Vec3f(radius * math.cos(2 * math.pi * k / segments),
                    radius * math.sin(2 * math.pi * k / segments), z)
           for z in (-height / 2, height / 2) for k in range(segments)]
    faces = [(k, (k + 1) % segments, segments + (k + 1) % segments, segments + k)
             for k in range(segments)]
    faces.append(tuple(range(segments - 1, -1, -1)))
    faces.append(tuple(range(segments, 2 * segments)))
    return _triangulate(pts, faces)


def cube_mesh(size):
    h = size / 2.0
    pts = [Gf.Vec3f(x, y, z) for z in (-h, h) for y in (-h, h) for x in (-h, h)]
    faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    return _triangulate(pts, faces)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--articulation-root", choices=("keep", "base-link", "root-joint", "none"), default="base-link")
    ap.add_argument("--world-joint", choices=("keep", "body1", "remove"), default="body1",
                    help="world-anchored joints: keep as exported (body0=link, body1 empty), "
                         "rewrite so that the link is body1, or remove the joint")
    ap.add_argument("--primitives-as-meshes", action="store_true")
    ap.add_argument("--no-robot", action="store_true")
    ap.add_argument("--robot-root", default="", help="robot root prim; found by ArticulationRootAPI if empty")
    ap.add_argument("--keep-visual-materials", action="store_true")
    args = ap.parse_args()

    # Work on an in-memory copy of the flattened layer; the source is not touched.
    src_layer = Sdf.Layer.FindOrOpen(args.src)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.TransferContent(src_layer)
    stage = Usd.Stage.Open(layer)

    # 1. Kit/renderer bookkeeping that no simulator needs.
    removed = []
    for path in ("/Render", "/OmniverseKit_Persp", "/OmniverseKit_Front",
                 "/OmniverseKit_Top", "/OmniverseKit_Right"):
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(path)
            removed.append(path)
    cld = layer.customLayerData
    if cld:
        layer.customLayerData = {}
    log(1, "removed Kit render settings and editor cameras", removed + ["customLayerData"])

    # 2. Debug markers (BasisCurves frames; no physics).
    if stage.GetPrimAtPath("/World/FrameMarkers"):
        n = len(list(Usd.PrimRange(stage.GetPrimAtPath("/World/FrameMarkers"))))
        stage.RemovePrim("/World/FrameMarkers")
        log(2, "removed debug frame markers", f"/World/FrameMarkers ({n} prims)")

    # 3. /World becomes a typed Xform and the default prim.
    world = stage.GetPrimAtPath("/World")
    if not world.GetTypeName():
        world.SetTypeName("Xform")
    world.GetPrimStack()[0].specifier = Sdf.SpecifierDef
    typed = []
    for c in world.GetAllChildren():
        if not c.GetTypeName():
            # grouping prims the export leaves untyped (`def "Items"`)
            c.SetTypeName("Scope" if c.GetName() in ("PhysicsMaterials", "Looks") else "Xform")
            typed.append(f"{c.GetPath()} -> {c.GetTypeName()}")
    stage.SetDefaultPrim(world)
    log(3.1, "typed the untyped grouping prims under /World", typed)
    log(3, "typed /World as Xform and set it as defaultPrim", "the export leaves /World untyped and no defaultPrim")

    # 4. Explicit physics scene: gravity is otherwise implicit in Kit.
    if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        log(4, "added /World/PhysicsScene", "gravity (0,0,-1) x 9.81 m/s^2; Isaac Sim creates its scene only at play")
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

    # 5. Ground plane: keep the collision Plane, drop the zero-volume visual quad.
    g = stage.GetPrimAtPath("/World/GroundPlane/geom")
    if g:
        stage.RemovePrim(g.GetPath())
        for extra in ("/World/GroundPlane/visualMaterial",):
            if stage.GetPrimAtPath(extra):
                stage.RemovePrim(extra)
        log(5, "removed the ground plane's visual quad", "zero-volume Mesh; MuJoCo's loader rejects it ('mesh volume is too small'); the collision Plane stays")

    # 6. Instances -> plain prims.
    inst = [p for p in Usd.PrimRange(stage.GetPseudoRoot()) if p.IsInstanceable()]
    for p in inst:
        p.SetInstanceable(False)
    # Stage.Flatten() keeps instancing: the shared geometry sits in root-level
    # `over "Flattened_Prototype_N"` prims that the instances reference
    # internally. Flattening again with instancing switched off inlines the
    # geometry under each link, after which the prototypes are dead weight
    # (and would otherwise leave NVIDIA meshes in the robot-free cell file).
    layer = stage.Flatten()
    stage = Usd.Stage.Open(layer)
    protos = [p.GetPath() for p in stage.GetPseudoRoot().GetAllChildren()
              if p.GetName().startswith("Flattened_Prototype_")]
    for path in protos:
        stage.RemovePrim(path)
    log(6, "made instanceable prims plain and inlined their prototypes",
        f"{len(inst)} instances, {len(protos)} prototype prims removed")
    left = [(str(p.GetPath()), n) for p in stage.Traverse() for n in p.GetVariantSets().GetNames()]
    log(6.1, "variant sets left after flattening", left or "none")

    # robot root
    roots = [p for p in stage.Traverse() if "PhysicsArticulationRootAPI" in api_tokens(p)]
    robot_root = stage.GetPrimAtPath(args.robot_root) if args.robot_root else None
    if robot_root is None and roots:
        r = roots[0]
        # an articulation root on a joint (xArm) -> the robot is its grandparent-level Xform
        robot_root = r
        while robot_root.GetParent().GetPath() != Sdf.Path("/World"):
            robot_root = robot_root.GetParent()

    if args.no_robot and robot_root:
        stage.RemovePrim(robot_root.GetPath())
        for p in list(stage.Traverse()):
            if p.GetPath().pathString.startswith("/World/Looks"):
                pass
        log(7, "removed the robot subtree", str(robot_root.GetPath()))
        roots = []

    # 7. Articulation root placement.
    if roots and args.articulation_root != "keep":
        for r in roots:
            r.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            # PhysX's companion API is meaningless without it
            lst = r.GetPrimStack()[0].GetInfo("apiSchemas")
        where = "removed"
        if args.articulation_root == "root-joint":
            base = next(p for p in Usd.PrimRange(robot_root) if p.IsA(UsdPhysics.Joint)
                        and bool(UsdPhysics.Joint(p).GetBody0Rel().GetTargets())
                        != bool(UsdPhysics.Joint(p).GetBody1Rel().GetTargets()))
            UsdPhysics.ArticulationRootAPI.Apply(base)
            where = f"moved to {base.GetPath()}"
        if args.articulation_root == "base-link":
            # the body that the world-anchoring joint fixes
            base = None
            for p in Usd.PrimRange(robot_root):
                if p.IsA(UsdPhysics.Joint):
                    j = UsdPhysics.Joint(p)
                    b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
                    if bool(b0) != bool(b1):
                        base = stage.GetPrimAtPath((b0 or b1)[0])
                        break
            if base is None:
                raise SystemExit("no world-anchored joint found; cannot place the articulation root")
            UsdPhysics.ArticulationRootAPI.Apply(base)
            where = f"moved to {base.GetPath()}"
        log(7, "PhysicsArticulationRootAPI", f"{[str(r.GetPath()) for r in roots]} -> {where}")
    elif roots:
        log(7, "PhysicsArticulationRootAPI", f"kept on {[str(r.GetPath()) for r in roots]}")

    # 7b. World-anchored joints. Isaac's assets write body0=<link>, body1=<none>.
    #     UsdPhysics allows either side to be the world, but two of the three
    #     converters read only body1.
    if args.world_joint != "keep" and not args.no_robot:
        done = []
        for p in list(stage.Traverse()):
            if not p.IsA(UsdPhysics.Joint):
                continue
            j = UsdPhysics.Joint(p)
            b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
            if b0 and not b1:
                if args.world_joint == "remove":
                    stage.RemovePrim(p.GetPath())
                else:
                    j.GetBody1Rel().SetTargets(b0)
                    j.GetBody0Rel().ClearTargets(True)
                    for a, b in (("physics:localPos0", "physics:localPos1"), ("physics:localRot0", "physics:localRot1")):
                        va, vb = p.GetAttribute(a).Get(), p.GetAttribute(b).Get()
                        if va is not None and vb is not None:
                            p.GetAttribute(a).Set(vb)
                            p.GetAttribute(b).Set(va)
                done.append(str(p.GetPath()))
        log(7.2, f"world-anchored joints: {args.world_joint}", done)

    # 7d. Robot links in kinematic order (base first). Child order carries no
    #     meaning in USD, but Multiverse Parser imports bodies in traversal
    #     order and asserts "Body ... already imported" when a child link
    #     (Isaac's Panda lists panda_hand first) precedes its parent.
    if robot_root and not args.no_robot and stage.GetPrimAtPath(robot_root.GetPath()):
        robot_root = stage.GetPrimAtPath(robot_root.GetPath())
        edges, anchored = {}, []
        for p in Usd.PrimRange(robot_root):
            if p.IsA(UsdPhysics.Joint):
                j = UsdPhysics.Joint(p)
                b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
                if b0 and b1:
                    edges.setdefault(b0[0], []).append(b1[0])
                elif b0 or b1:
                    anchored.append((b0 or b1)[0])
        order, queue = [], list(anchored)
        while queue:
            b = queue.pop(0)
            if b in order:
                continue
            order.append(b)
            queue += edges.get(b, [])
        names = [b.name for b in order if b.GetParentPath() == robot_root.GetPath()]
        rest = [c.GetName() for c in robot_root.GetAllChildren() if c.GetName() not in names]
        before = [c.GetName() for c in robot_root.GetAllChildren()]
        robot_root.SetChildrenReorder(names + rest)
        log(7.4, "robot links reordered base-first", {"before": before, "after": names + rest})

    # 7c. xformOpOrder entries whose attribute is missing (left by flattening
    #     an asset whose instance prototype carried the ops).
    fixed = []
    for p in stage.Traverse():
        a = p.GetAttribute("xformOpOrder")
        if a and a.Get():
            good = [o for o in a.Get() if p.GetAttribute(o.replace("!invert!", ""))]
            if len(good) != len(a.Get()):
                a.Set(good)
                fixed.append(str(p.GetPath()))
    log(7.3, "dropped xformOpOrder entries without an attribute", fixed)

    # 8. Explicit mass properties for bodies whose collider is a primitive on
    #    the body prim itself (the WISEPACK items). WISEPACK authors only the
    #    mass; PhysX derives the inertia of the SOLID cylinder with that mass.
    #    The same closed form is written here so every simulator gets it.
    made = []
    for p in stage.Traverse():
        if "PhysicsRigidBodyAPI" not in api_tokens(p) or p.GetTypeName() != "Cylinder":
            continue
        m = UsdPhysics.MassAPI(p)
        mass = m.GetMassAttr().Get()
        r = p.GetAttribute("radius").Get()
        h = p.GetAttribute("height").Get()
        ixx = mass * (3 * r * r + h * h) / 12.0
        izz = mass * r * r / 2.0
        m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(ixx, ixx, izz))
        m.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
        made.append({"prim": str(p.GetPath()), "mass": mass, "diagonalInertia": [ixx, ixx, izz]})
    log(8, "authored centre of mass and inertia of the solid-cylinder items", made)

    # 9. Visual materials: MDL shaders cannot be read outside Kit. Unbind and
    #    remove them unless asked to keep; displayColor stays as the look.
    if not args.keep_visual_materials:
        n = 0
        for p in list(stage.Traverse()):
            if not p:
                continue
            if p.GetTypeName() == "Material" and "PhysicsMaterialAPI" not in api_tokens(p):
                stage.RemovePrim(p.GetPath())
                n += 1
        for p in stage.Traverse():
            rel = p.GetRelationship("material:binding")
            if rel and not any(stage.GetPrimAtPath(t) for t in rel.GetTargets()):
                p.RemoveProperty("material:binding")
        for path in ("/World/Looks",):
            q = stage.GetPrimAtPath(path)
            if q and not q.GetChildren():
                stage.RemovePrim(path)
        log(9, "removed MDL visual materials", f"{n} Material prims; physics materials and displayColor are kept")

    # 10. Route A variant: primitives as meshes.
    if args.primitives_as_meshes:
        conv = []
        for p in list(stage.Traverse()):
            t = p.GetTypeName()
            if t not in ("Cube", "Cylinder"):
                continue
            if t == "Cube":
                pts, counts, idx, nrm = cube_mesh(p.GetAttribute("size").Get())
            else:
                if p.GetAttribute("axis").Get() != "Z":
                    raise SystemExit(f"{p.GetPath()}: only Z cylinders are generated by WISEPACK")
                pts, counts, idx, nrm = cylinder_mesh(p.GetAttribute("radius").Get(), p.GetAttribute("height").Get())
            for a in ("size", "radius", "height", "axis", "extent"):
                if p.HasAttribute(a):
                    p.RemoveProperty(a)
            p.SetTypeName("Mesh")
            mesh = UsdGeom.Mesh(p)
            mesh.CreatePointsAttr(pts)
            mesh.CreateFaceVertexCountsAttr(counts)
            mesh.CreateFaceVertexIndicesAttr(idx)
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.CreateNormalsAttr(nrm)   # Multiverse Parser asserts that normals exist
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
            if "PhysicsCollisionAPI" in api_tokens(p):
                UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr("convexHull")
            conv.append(f"{p.GetPath()} ({t})")
        log(10, "primitives turned into meshes (Route A variant)", conv)

    os.makedirs(os.path.dirname(os.path.abspath(args.dst)), exist_ok=True)
    stage.GetRootLayer().Export(args.dst)
    json.dump({"source": args.src, "output": args.dst, "options": vars(args), "changes": LOG},
              open(os.path.splitext(args.dst)[0] + ".changes.json", "w"), indent=1, default=str)
    print(f"[prepare] wrote {args.dst} ({os.path.getsize(args.dst)/1e6:.1f} MB)")


if __name__ == "__main__":
    main()

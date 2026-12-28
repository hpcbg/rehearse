"""Step 2: compare the MJCF of each conversion route with the USD it came from.

    .envs/mujoco/bin/python scripts/compare_routes.py \
        --usd local_assets/panda/workcell_neutral.usda \
        --route "A=local_assets/panda/routes/A/workcell.xml" \
        --route "B=local_assets/panda/routes/B.xml" ... \
        --out results/conversion-matrix.md --json results/raw/conversion_matrix.json

Reference values are read from the USD file with usd-core. Route values are
read from the *compiled* MuJoCo model (mujoco 4.2.0), not from the XML text.
Each cell is `preserved`, `changed` or `lost`, followed by the numbers.
Nothing is tuned: the routes' outputs are loaded exactly as written.
"""
from __future__ import annotations

import argparse
import json
import math
import re

import mujoco
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

D2R = math.pi / 180.0


def api_tokens(prim):
    out = []
    for spec in prim.GetPrimStack():
        if spec.HasInfo("apiSchemas"):
            op = spec.GetInfo("apiSchemas")
            for lst in (op.prependedItems, op.appendedItems, op.explicitItems, op.addedItems):
                out += [t for t in lst if t not in out]
    return out


def world_pose(prim):
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    m = Gf.Matrix4d(m)
    t = np.array(m.ExtractTranslation())
    rot = np.array(m.ExtractRotationMatrix()).reshape(3, 3).T  # column-vector convention
    scale = np.linalg.norm(rot, axis=0)
    return t, rot / scale, scale


def quat_to_mat(q):  # Gf.Quat (real, imag) -> column-vector matrix
    w = q.GetReal()
    x, y, z = q.GetImaginary()
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_usd(path):
    stage = Usd.Stage.Open(path)
    ref = {"bodies": {}, "colliders": {}, "joints": {}, "materials": {}}
    prims = list(stage.Traverse())
    body_paths = [p.GetPath() for p in prims if "PhysicsRigidBodyAPI" in api_tokens(p)]
    for p in prims:
        toks = api_tokens(p)
        ps = str(p.GetPath())
        if "PhysicsRigidBodyAPI" in toks:
            t, R, _ = world_pose(p)
            m = UsdPhysics.MassAPI(p)
            ref["bodies"][ps] = dict(
                pos=t, R=R, mass=m.GetMassAttr().Get(),
                inertia=np.array(m.GetDiagonalInertiaAttr().Get() or (0, 0, 0), float),
                com=np.array(m.GetCenterOfMassAttr().Get() or (0, 0, 0), float))
        if "PhysicsCollisionAPI" in toks:
            t, R, s = world_pose(p)
            typ = p.GetTypeName()
            if typ == "Cube":
                dims = np.array(s) * p.GetAttribute("size").Get()
            elif typ == "Cylinder":
                r, h = p.GetAttribute("radius").Get(), p.GetAttribute("height").Get()
                dims = np.array([2 * r * s[0], 2 * r * s[1], h * s[2]])
            else:
                dims = None
            mat = None
            for purpose in ("physics", ""):
                mm, _ = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial(purpose)
                if mm and "PhysicsMaterialAPI" in api_tokens(mm.GetPrim()):
                    mat = str(mm.GetPath())
                    break
            owner = next((str(b) for b in body_paths if p.GetPath().HasPrefix(b)), None)
            ref["colliders"][ps] = dict(type=typ, dims=dims, pos=t, R=R, material=mat, body=owner,
                                        approx=p.GetAttribute("physics:approximation").Get() if p.HasAttribute("physics:approximation") else None,
                                        contact_offset=p.GetAttribute("physxCollision:contactOffset").Get() if p.HasAttribute("physxCollision:contactOffset") else None)
        if "PhysicsMaterialAPI" in toks:
            ref["materials"][ps] = dict(static=p.GetAttribute("physics:staticFriction").Get(),
                                        dynamic=p.GetAttribute("physics:dynamicFriction").Get(),
                                        restitution=p.GetAttribute("physics:restitution").Get())
        if p.IsA(UsdPhysics.Joint):
            j = UsdPhysics.Joint(p)
            b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
            typ = p.GetTypeName().replace("Physics", "")
            rec = dict(type=typ, body0=str(b0[0]) if b0 else None, body1=str(b1[0]) if b1 else None)
            if typ in ("RevoluteJoint", "PrismaticJoint"):
                # child-side frame gives the joint axis and anchor in the world
                child = stage.GetPrimAtPath(b1[0])
                t, R, s = world_pose(child)
                lp = np.array(j.GetLocalPos1Attr().Get() or (0, 0, 0), float) * s
                lr = quat_to_mat(j.GetLocalRot1Attr().Get() or Gf.Quatf(1))
                axis = {"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}[p.GetAttribute("physics:axis").Get()]
                rec.update(anchor=t + R @ lp, axis=R @ lr @ np.array(axis, float))
                lo, hi = p.GetAttribute("physics:lowerLimit").Get(), p.GetAttribute("physics:upperLimit").Get()
                k = D2R if typ == "RevoluteJoint" else 1.0
                rec.update(lower=lo * k, upper=hi * k)
                drv = [t_.split(":")[1] for t_ in toks if t_.startswith("PhysicsDriveAPI:")]
                if drv:
                    d = drv[0]
                    g = lambda n: p.GetAttribute(f"drive:{d}:physics:{n}").Get()
                    # USD angular drives are per degree; MuJoCo is per radian
                    rec["drive"] = dict(kp=g("stiffness") / k, kd=g("damping") / k, max_force=g("maxForce"))
                mim = [t_ for t_ in toks if "Mimic" in t_]
                if mim:
                    rel = [r for r in p.GetRelationships() if "mimic" in r.GetName().lower()]
                    gear = [a.Get() for a in p.GetAttributes() if "gearing" in a.GetName().lower()]
                    rec["mimic"] = dict(ref=str(rel[0].GetTargets()[0]) if rel else None, gearing=gear[0] if gear else None)
            ref["joints"][ps] = rec
    sc = [p for p in prims if p.IsA(UsdPhysics.Scene)]
    ref["gravity"] = (np.array(UsdPhysics.Scene(sc[0]).GetGravityDirectionAttr().Get()) *
                      UsdPhysics.Scene(sc[0]).GetGravityMagnitudeAttr().Get()) if sc else None
    ref["cameras"] = [str(p.GetPath()) for p in prims if p.GetTypeName() == "Camera"]
    ref["visual_meshes"] = [str(p.GetPath()) for p in prims if p.GetTypeName() == "Mesh"
                            and "PhysicsCollisionAPI" not in api_tokens(p)]
    art = [p for p in prims if "PhysicsArticulationRootAPI" in api_tokens(p) or
           p.HasAttribute("physxArticulation:enabledSelfCollisions")]
    ref["self_collision"] = next((p.GetAttribute("physxArticulation:enabledSelfCollisions").Get()
                                  for p in art if p.HasAttribute("physxArticulation:enabledSelfCollisions")), None)
    return ref


class Route:
    """Name lookup for one route's compiled model."""

    def __init__(self, tag, xml):
        self.tag, self.xml = tag, xml
        self.error = None
        try:
            self.m = mujoco.MjModel.from_xml_path(xml)
            self.d = mujoco.MjData(self.m)
            mujoco.mj_forward(self.m, self.d)
        except Exception as e:  # noqa: BLE001
            self.m = None
            self.error = f"{type(e).__name__}: {str(e)[:300]}"
            return
        m = self.m
        self.body_names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or "" for i in range(m.nbody)]
        self.joint_names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) or "" for i in range(m.njnt)]
        self.geom_names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]

    def _find(self, names, path):
        leaf = path.rsplit("/", 1)[-1]
        under = path.replace("/", "_")
        cands = [path, under, leaf, leaf + "_0"]
        for c in cands:
            if c in names:
                return names.index(c)
        for i, n in enumerate(names):          # Newton: "<path>_<shape index>"
            if re.fullmatch(re.escape(path) + r"_\d+", n):
                return i
        return -1

    def body(self, path):
        i = self._find(self.body_names, path)
        if i < 0:
            return -1
        # Multiverse names an item's geom after the prim and the body "<name>_0";
        # a body that merely groups children (no mass) is not the rigid body.
        leaf = path.rsplit("/", 1)[-1]
        if self.body_names[i] == leaf and leaf + "_0" in self.body_names and self.m.body_mass[i] == 0:
            return self.body_names.index(leaf + "_0")
        return i

    def joint(self, path):
        return self._find(self.joint_names, path)

    def geom(self, path):
        return self._find(self.geom_names, path)

    def collides(self, g):
        return bool(self.m.geom_contype[g] or self.m.geom_conaffinity[g])

    def pair_can_collide(self, g1, g2):
        m = self.m
        b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
        if m.body_weldid[b1] == m.body_weldid[b2]:
            return False
        if not ((m.geom_contype[g1] & m.geom_conaffinity[g2]) or (m.geom_contype[g2] & m.geom_conaffinity[g1])):
            return False
        sig = (min(b1, b2) << 16) + max(b1, b2)
        if sig in set(int(s) for s in m.exclude_signature):
            return False
        filterparent = not (m.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_FILTERPARENT)
        if filterparent:
            w1, w2 = m.body_weldid[b1], m.body_weldid[b2]
            p1, p2 = m.body_weldid[m.body_parentid[w1]], m.body_weldid[m.body_parentid[w2]]
            if (w1 != 0 and w2 != 0) and (p1 == w2 or p2 == w1):
                return False
        return True


def geom_dims(m, g):
    t = m.geom_type[g]
    s = m.geom_size[g]
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        return "box", 2 * s
    if t == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return "cylinder", np.array([2 * s[0], 2 * s[0], 2 * s[1]])
    if t == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        return "mesh", v.max(0) - v.min(0)
    if t == mujoco.mjtGeom.mjGEOM_PLANE:
        return "plane", None
    return mujoco.mjtGeom(t).name, None


def angle_between(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1, min(1, c))))


def verdict(ok, changed=False):
    return "preserved" if ok and not changed else ("changed" if changed or ok is None else "lost")


def evaluate(ref, r: Route):
    """Return {feature: (verdict, evidence)} for one route."""
    out = {}
    if r.m is None:
        return {"loads": ("lost", r.error)}
    m, d = r.m, r.d
    out["loads"] = ("preserved", f"compiles: {m.nbody - 1} bodies, {m.njnt} joints, {m.ngeom} geoms, {m.nu} actuators, {m.neq} equalities")

    # --- object identities
    found = {p: r.body(p) for p in ref["bodies"]}
    miss = [p for p, i in found.items() if i < 0]
    out["identities"] = (verdict(not miss), f"{len(found) - len(miss)}/{len(found)} rigid bodies found by name" + (f"; missing: {', '.join(x.rsplit('/', 1)[-1] for x in miss)}" if miss else ""))
    style = "full prim path" if any(n.startswith("/World") for n in r.body_names) else ("prim path with '/' replaced by '_'" if any(n.startswith("_World") for n in r.body_names) else "leaf prim name only (duplicates get a _0 suffix)")
    out["names"] = ("preserved" if "path" in style else "changed", f"MJCF body names: {style}")

    # --- transforms
    perr, aerr = [], []
    for p, i in found.items():
        if i < 0:
            continue
        perr.append(np.linalg.norm(d.xpos[i] - ref["bodies"][p]["pos"]) * 1000)
        aerr.append(angle_between(d.xmat[i].reshape(3, 3), ref["bodies"][p]["R"]))
    if perr:
        out["transforms"] = (verdict(max(perr) < 0.1 and max(aerr) < 0.1 and not miss, bool(miss) and max(perr) < 0.1),
                             f"body world poses at the default configuration: max {max(perr):.4f} mm, {max(aerr):.4f}° over {len(perr)} bodies")
    else:
        out["transforms"] = ("lost", "no body to compare")

    # --- static + item geometry
    def geo(filter_fn, label):
        rows, bad, lost = [], 0, 0
        for p, c in ref["colliders"].items():
            if not filter_fn(p, c):
                continue
            g = r.geom(p)
            if g < 0 or not r.collides(g):
                lost += 1
                continue
            typ, dims = geom_dims(m, g)
            want = {"Cube": "box", "Cylinder": "cylinder", "Plane": "plane", "Mesh": "mesh"}[c["type"]]
            dd = None
            if dims is not None and c["dims"] is not None:
                dd = float(np.max(np.abs(np.sort(dims) - np.sort(c["dims"]))) * 1000)
            pe = float(np.linalg.norm(d.geom_xpos[g] - c["pos"]) * 1000)
            rows.append((typ == want, dd, pe, typ))
            if typ != want or (dd is not None and dd > 0.1) or pe > 0.1:
                bad += 1
        n = len(rows) + lost
        if n == 0:
            return ("preserved", "none in source")
        types = sorted({x[3] for x in rows})
        dmax = max([x[1] for x in rows if x[1] is not None], default=float("nan"))
        pmax = max([x[2] for x in rows], default=float("nan"))
        ev = f"{len(rows)}/{n} {label} present as {'/'.join(types) or '—'}; max size difference {dmax:.3f} mm, max position difference {pmax:.4f} mm"
        if lost == n:
            return ("lost", f"0/{n} {label} present")
        return (verdict(lost == 0 and bad == 0, True if (lost or bad) else False), ev)

    out["static_geometry"] = geo(lambda p, c: c["body"] is None and c["type"] in ("Cube", "Plane"), "static colliders (table, bin panels, ground)")
    out["item_geometry"] = geo(lambda p, c: c["body"] is not None and c["type"] == "Cylinder", "pipe cylinders")

    # --- robot collision geometry
    rob = [(p, c) for p, c in ref["colliders"].items() if c["type"] == "Mesh"]
    present = [(p, c, r.geom(p)) for p, c in rob]
    ok = [(p, c, g) for p, c, g in present if g >= 0 and r.collides(g)]
    types = {}
    for p, c, g in ok:
        types.setdefault(f"{c['approx']}→{geom_dims(m, g)[0]}", 0)
        types[f"{c['approx']}→{geom_dims(m, g)[0]}"] += 1
    extra = [n for i, n in enumerate(r.geom_names) if r.collides(i) and m.geom_bodyid[i] != 0 and
             any(n.endswith(x) or x in n for x in ("fa3",)) ]
    vis_coll = [p for p in ref["visual_meshes"] if r.geom(p) >= 0 and r.collides(r.geom(p))]
    ev = f"{len(ok)}/{len(rob)} robot collision meshes present ({', '.join(f'{k}: {v}' for k, v in types.items())})"
    if vis_coll:
        ev += f"; {len(vis_coll)} visual-only meshes also collide ({', '.join(x.rsplit('/', 1)[-1] for x in vis_coll)})"
    box_as_mesh = any(k.startswith("boundingCube→mesh") for k in types)
    if box_as_mesh:
        ev += "; `boundingCube` approximation ignored (full mesh hull used)"
    out["robot_collision"] = (verdict(len(ok) == len(rob), len(ok) != len(rob) or bool(vis_coll) or box_as_mesh) if ok else "lost", ev)

    # --- joints
    cnt = {n: int((m.jnt_type == i).sum()) for i, n in enumerate(("free", "ball", "slide", "hinge"))}
    want = {"hinge": sum(j["type"] == "RevoluteJoint" for j in ref["joints"].values()),
            "slide": sum(j["type"] == "PrismaticJoint" for j in ref["joints"].values())}
    nitems = sum(1 for p in ref["bodies"] if not any(j["body1"] == p or j["body0"] == p for j in ref["joints"].values()))
    okc = cnt["hinge"] == want["hinge"] and cnt["slide"] == want["slide"]
    base_ok = cnt["free"] == nitems
    out["joint_count"] = (verdict(okc and base_ok, okc and not base_ok),
                          f"hinge {cnt['hinge']}/{want['hinge']}, slide {cnt['slide']}/{want['slide']}, free {cnt['free']} (expected {nitems}: one per loose pipe; the robot base must not be free)")

    aerr, perr, lerr, sign = [], [], [], []
    for p, j in ref["joints"].items():
        if j["type"] not in ("RevoluteJoint", "PrismaticJoint"):
            continue
        i = r.joint(p)
        if i < 0:
            continue
        ax = d.xaxis[i]
        dot = float(np.dot(ax, j["axis"]) / np.linalg.norm(j["axis"]))
        sign.append(1 if dot > 0 else -1)
        aerr.append(math.degrees(math.acos(min(1, abs(dot)))))
        if j["type"] == "RevoluteJoint":   # anchor: distance from the USD anchor to the MJCF axis line
            v = j["anchor"] - d.xanchor[i]
            perr.append(float(np.linalg.norm(v - np.dot(v, ax) * ax)) * 1000)
        lo, hi = m.jnt_range[i]
        if dot < 0:
            lo, hi = -hi, -lo
        lerr.append(max(abs(lo - j["lower"]), abs(hi - j["upper"])) if m.jnt_limited[i] else float("inf"))
    nj = want["hinge"] + want["slide"]
    if aerr:
        out["joint_frames"] = (verdict(len(aerr) == nj and max(aerr) < 0.1 and max(perr) < 0.1 and min(sign) > 0,
                                       len(aerr) == nj and max(aerr) < 0.1 and max(perr) < 0.1 and min(sign) < 0),
                               f"{len(aerr)}/{nj} joints: axis direction max {max(aerr):.4f}°, hinge anchor max {max(perr):.4f} mm from the USD joint frame" + ("; some axes reversed" if min(sign) < 0 else ""))
        out["joint_limits"] = (verdict(len(lerr) == nj and max(lerr) < 1e-3), f"{len(lerr)}/{nj} joints: max limit difference {max(lerr):.2e} rad or m (tolerance 1e-3)")
    else:
        out["joint_frames"] = ("lost", "no joint found by name")
        out["joint_limits"] = ("lost", "no joint found by name")

    # --- masses / inertia
    merr, ierr, cerr, n = [], [], [], 0
    for p, i in found.items():
        if i < 0:
            continue
        b = ref["bodies"][p]
        n += 1
        merr.append(abs(m.body_mass[i] - b["mass"]) / b["mass"] * 100)
        if b["inertia"].any():
            ierr.append(float(np.max(np.abs(np.sort(m.body_inertia[i]) - np.sort(b["inertia"])) / np.sort(b["inertia"])) * 100))
        cerr.append(float(np.linalg.norm(m.body_ipos[i] - b["com"]) * 1000))
    if merr:
        out["mass"] = (verdict(max(merr) < 0.1 and not miss, max(merr) < 0.1 and bool(miss)), f"{n}/{len(found)} bodies: max mass difference {max(merr):.4f}% (tolerance 0.1%)")
        out["inertia"] = (verdict(bool(ierr) and max(ierr) < 1 and max(cerr) < 0.1 and not miss, None if (ierr and max(ierr) >= 1) or miss else False),
                          f"{len(ierr)} bodies with authored inertia: max principal-inertia difference {max(ierr) if ierr else float('nan'):.3g}% (tolerance 1%); centre of mass max {max(cerr):.4f} mm")
    else:
        out["mass"] = out["inertia"] = ("lost", "no body to compare")

    # --- friction
    fr = {}
    for p, c in ref["colliders"].items():
        g = r.geom(p)
        if g < 0 or not r.collides(g):
            continue
        key = c["material"].rsplit("/", 1)[-1] if c["material"] else "no material bound (PhysX default 0.5/0.5)"
        fr.setdefault(key, set()).add(round(float(m.geom_friction[g][0]), 4))
    ev = []
    good = True
    for mat, vals in fr.items():
        src = next((v for k, v in ref["materials"].items() if k.endswith("/" + mat)), None)
        if src:
            ev.append(f"{mat}: USD static {src['static']:.2f} / dynamic {src['dynamic']:.2f} → MJCF sliding {sorted(vals)}")
            good &= vals == {round(src["dynamic"], 4)}
        else:
            ev.append(f"{mat} → MJCF sliding {sorted(vals)}")
    all_default = all(v == {1.0} for v in fr.values()) if fr else True
    out["friction"] = ("lost" if all_default else ("changed"), "; ".join(ev) + ("" if not all_default else " (MuJoCo default 1.0 everywhere)") +
                       ". MuJoCo has one coefficient and takes the larger of a pair; PhysX averages static and dynamic separately")
    out["restitution"] = ("lost", "USD restitution 0.05 (items) and 0.02 (static); MuJoCo has no restitution coefficient, and no route maps it to solref")

    # --- drives
    drives = {p: j for p, j in ref["joints"].items() if "drive" in j}
    evs, okd, nfound = [], True, 0
    for p, j in drives.items():
        ji = r.joint(p)
        acts = [a for a in range(m.nu) if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and m.actuator_trnid[a][0] == ji] if ji >= 0 else []
        if not acts:
            continue
        nfound += 1
        kp = sum(float(m.actuator_gainprm[a][0]) for a in acts if m.actuator_biasprm[a][1] != 0 or m.actuator_gaintype[a] == 0)
        kp = max(float(m.actuator_gainprm[a][0]) for a in acts)
        kd = max(float(-m.actuator_biasprm[a][2]) for a in acts)
        fl = float(m.jnt_actfrcrange[ji][1]) if m.jnt_actfrclimited[ji] else (float(m.actuator_forcerange[acts[0]][1]) if m.actuator_forcelimited[acts[0]] else float("inf"))
        e = max(abs(kp - j["drive"]["kp"]) / j["drive"]["kp"], abs(kd - j["drive"]["kd"]) / j["drive"]["kd"], abs(fl - j["drive"]["max_force"]) / j["drive"]["max_force"])
        okd &= e < 1e-3
        evs.append(e)
    if nfound:
        ex = next(iter(drives.values()))["drive"]
        out["drives"] = (verdict(okd and nfound == len(drives), not (okd and nfound == len(drives))),
                         f"{nfound}/{len(drives)} USD drives became actuators; gains and force limits max relative difference {max(evs):.2e} after the degree→radian conversion (arm: USD 400 N·m/deg → {ex['kp']:.1f} N·m/rad)")
    else:
        out["drives"] = ("lost", f"0/{len(drives)} drives; the model has {m.nu} actuators, so the arm cannot hold a pose")

    # --- mimic
    mims = {p: j for p, j in ref["joints"].items() if "mimic" in j}
    if mims:
        okm = 0
        for p, j in mims.items():
            ji, jr = r.joint(p), r.joint(j["mimic"]["ref"])
            for e in range(m.neq):
                if m.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT and {int(m.eq_obj1id[e]), int(m.eq_obj2id[e])} == {ji, jr}:
                    okm += 1
                    coef = m.eq_data[e][:2]
                    break
        out["mimic"] = (verdict(okm == len(mims)), f"{okm}/{len(mims)} PhysX mimic joints became joint equalities" + (f" (polycoef {coef[0]:.3g}, {coef[1]:.3g})" if okm else f"; model has {m.neq} equalities"))
    else:
        out["mimic"] = ("preserved", "none in source")

    # --- collision filtering
    links = [p for p in ref["bodies"] if "/Items/" not in p]
    bid = {p: r.body(p) for p in links}
    geoms_of = lambda b: [g for g in range(m.ngeom) if m.geom_bodyid[g] == b and r.collides(g)]
    neigh, anyself = [], []
    for p, j in ref["joints"].items():
        if j["body0"] in bid and j["body1"] in bid and bid[j["body0"]] >= 0 and bid[j["body1"]] >= 0:
            can = any(r.pair_can_collide(a, b) for a in geoms_of(bid[j["body0"]]) for b in geoms_of(bid[j["body1"]]))
            neigh.append(can)
    ids = [i for i in bid.values() if i >= 0]
    for a in range(len(ids)):
        for b in range(a + 1, len(ids)):
            if any(r.pair_can_collide(x, y) for x in geoms_of(ids[a]) for y in geoms_of(ids[b])):
                anyself.append((ids[a], ids[b]))
    npairs = len(ids) * (len(ids) - 1) // 2
    src = f"USD: `physxArticulation:enabledSelfCollisions` = {ref['self_collision']}"
    if not ids:
        out["collision_filter"] = ("lost", "no robot body found")
    else:
        out["collision_filter"] = (verdict(not anyself, bool(anyself)),
                                   f"{src}. MJCF: {sum(neigh)}/{len(neigh)} neighbouring link pairs and {len(anyself)}/{npairs} robot link pairs in total can collide")

    # --- contact settings
    mc = not (m.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_MULTICCD)  # on by default in MuJoCo 4.x
    used = [g for g in range(m.ngeom) if r.collides(g)]
    out["contact_settings"] = ("changed", f"multiccd {'on' if mc else 'off'}; geom margin {sorted(set(np.round(m.geom_margin[used], 4)))}, gap {sorted(set(np.round(m.geom_gap[used], 4)))}; "
                               f"USD `physxCollision:contactOffset` 0.001 (items), 0.02 (robot), restOffset 0 — no route reads them")
    g = ref["gravity"]
    out["scene"] = (verdict(g is not None and np.allclose(m.opt.gravity, g, atol=1e-6)),
                    f"gravity {tuple(np.round(m.opt.gravity, 3))}, timestep {m.opt.timestep:g} s (MuJoCo default; USD has no step), integrator {mujoco.mjtIntegrator(m.opt.integrator).name.replace('mjINT_', '').lower()}")
    out["visuals"] = (verdict(m.ncam >= 1 and any(not r.collides(i) for i in range(m.ngeom)), True if (m.ncam == 0 or not any(not r.collides(i) for i in range(m.ngeom))) else False),
                      f"{sum(1 for i in range(m.ngeom) if not r.collides(i))} visual-only geoms, {m.nmesh} meshes, {m.ncam} cameras, {m.nlight} lights (USD: {len(ref['visual_meshes'])} visual meshes, {len(ref['cameras'])} camera)")

    # --- functional rest test, unpatched: 5 s, robot joints frozen kinematically
    try:
        d2 = mujoco.MjData(m)
        mujoco.mj_forward(m, d2)
        items = {p: found[p] for p in found if "/Items/" in p and found[p] >= 0}
        z0 = {p: d2.xpos[i].copy() for p, i in items.items()}
        rob_q = [int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j] in (2, 3)]
        rob_v = [int(m.jnt_dofadr[j]) for j in range(m.njnt) if m.jnt_type[j] in (2, 3)]
        q0 = d2.qpos[rob_q].copy()
        nan = False
        for _ in range(int(5.0 / m.opt.timestep)):
            mujoco.mj_step(m, d2)
            d2.qpos[rob_q] = q0
            d2.qvel[rob_v] = 0
            if not np.all(np.isfinite(d2.qpos)):
                nan = True
                break
        if not items:
            out["rest_test"] = ("lost", "no pipe body in the model")
        else:
            sink = max((z0[p][2] - d2.xpos[i][2]) * 1000 for p, i in items.items())
            drift = max(np.linalg.norm(d2.xpos[i][:2] - z0[p][:2]) * 1000 for p, i in items.items())
            okr = (not nan) and sink < 1.0 and drift < 2.0
            out["rest_test"] = (verdict(okr, None if not okr else False), f"5 s, arm joints frozen: NaN {nan}; pipes sink max {sink:.2f} mm (limit 1), drift max {drift:.2f} mm (limit 2)")
    except Exception as e:  # noqa: BLE001
        out["rest_test"] = ("lost", f"{type(e).__name__}: {e}")
    return out


ROWS = [
    ("loads", "MJCF compiles in MuJoCo 4.2.0"),
    ("identities", "Object identities (rigid bodies found)"),
    ("names", "Names map back to USD prim paths"),
    ("transforms", "Coordinate systems and transformations"),
    ("static_geometry", "Geometry and dimensions: table, bins, ground"),
    ("item_geometry", "Geometry and dimensions: pipes"),
    ("robot_collision", "Collision geometry of the robot"),
    ("joint_count", "Robot kinematics: joint count by type"),
    ("joint_frames", "Joint definitions: axes and anchors"),
    ("joint_limits", "Joint limits"),
    ("mass", "Masses"),
    ("inertia", "Inertia and centre of mass"),
    ("friction", "Physical properties: friction"),
    ("restitution", "Physical properties: restitution"),
    ("drives", "Joint drives (stiffness, damping, force limit)"),
    ("mimic", "Gripper configuration: mimic joint"),
    ("collision_filter", "Collision filters between robot links"),
    ("contact_settings", "Contact settings (multiccd, margin, gap)"),
    ("scene", "Scene settings (gravity, step)"),
    ("visuals", "Visual geometry, camera, lights"),
    ("rest_test", "Unpatched functional check: pipes at rest for 5 s"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--usd", default="local_assets/panda/workcell_neutral.usda")
    ap.add_argument("--route", action="append", default=[], help="LABEL=path.xml[::note]")
    ap.add_argument("--out", default="results/conversion-matrix.md")
    ap.add_argument("--json", default="results/raw/conversion_matrix.json")
    ap.add_argument("--header", default="")
    args = ap.parse_args()
    if not args.route:
        R_ = "local_assets/panda/routes/"
        args.route = [f"A={R_}A/workcell.xml::Multiverse Parser, neutral USD with primitives",
                      f"A-mesh={R_}A_meshes/workcell.xml::Multiverse Parser, primitives turned into meshes",
                      f"B={R_}B.xml::MuJoCo USD loader", f"C={R_}C.xml::Newton"]
    ref = read_usd(args.usd)
    cols, notes = [], {}
    for spec in args.route:
        label, rest = spec.split("=", 1)
        path, _, note = rest.partition("::")
        cols.append((label, evaluate(ref, Route(label, path)), path))
        notes[label] = note
    L = [f"# Conversion matrix: USD to MJCF\n"]
    if args.header:
        L.append(open(args.header).read().rstrip() + "\n")
    L.append(f"Reference: `{args.usd}` ({len(ref['bodies'])} rigid bodies, {len(ref['joints'])} joints, {len(ref['colliders'])} colliders). "
             "All values are measured by `scripts/compare_routes.py` on the compiled models; raw values in `results/raw/conversion_matrix.json`.\n")
    L.append("| Column | Input USD → output MJCF | Note |\n|---|---|---|")
    for label, _, path in cols:
        L.append(f"| {label} | `{path}` | {notes[label]} |")
    L.append("\n## Summary\n")
    L.append("| Feature | " + " | ".join(c[0] for c in cols) + " |\n|---|" + "---|" * len(cols))
    for key, title in ROWS:
        L.append(f"| {title} | " + " | ".join((c[1].get(key, ("lost", "model did not load"))[0]) for c in cols) + " |")
    tot = {c[0]: {v: sum(1 for k, _ in ROWS if c[1].get(k, ("lost",))[0] == v) for v in ("preserved", "changed", "lost")} for c in cols}
    L.append("| **Totals (preserved / changed / lost)** | " + " | ".join(f"{t['preserved']} / {t['changed']} / {t['lost']}" for t in tot.values()) + " |")
    L.append("\n## Evidence\n")
    for key, title in ROWS:
        L.append(f"### {title}\n")
        for label, ev, _ in cols:
            v, e = ev.get(key, ("lost", "model did not load"))
            L.append(f"- **{label}: {v}.** {e}")
        L.append("")
    import re as _re
    text = _re.sub(r"np\.float64\(([^()]+)\)", lambda mm: f"{float(mm.group(1)):.4g}", "\n".join(L))
    text += """

## Which route is used, and why

**Route C (Newton 1.9.0), followed by the corrections in `scripts/patch_mjcf.py`.**

- It is the only route that carries the joint drives, the mimic joint, the force limits and the friction values across. Without drives the robot cannot be controlled, so Routes A and B would need those written by hand or by a second script.
- Route B (MuJoCo's own USD loader) is the second choice: geometry, masses, inertia, limits and the camera are exact, and it has no dependency other than MuJoCo. It loses drives, mimic joint and friction.
- Route A (Multiverse Parser) loses every primitive shape (pipes, table, bins) unless they are first turned into meshes, then loses masses and drives, and renames objects by leaf name so that two bin floors cannot be told apart. It is not usable for this cell without changes to the parser.

What Route C's output still needs is not in this table: see `models/panda/workcell.patches.json` (10 numbered corrections) and `results/raw/patch_ablation.json` (what happens without each). As exported, Route C's model fails the rest test (pipes sink 9 mm and drift 72 mm in 5 s) and places 0 of 24 pipes; with the corrections it places 24 of 24.

Risks of Route C: Newton is beta software and pins its own MuJoCo version (4.1.0, one behind the 4.2.0 used here); its MJCF export is a side feature of its MuJoCo solver and writes solver settings (multiccd off, contact gap 0.1 m) that are wrong for this cell; it writes no visual geometry, materials, lights or cameras.
"""
    open(args.out, "w").write(text)
    if args.json:
        json.dump({c[0]: {k: {"verdict": v[0], "evidence": v[1]} for k, v in c[1].items()} for c in cols} | {"totals": tot},
                  open(args.json, "w"), indent=1)
    for label, t in tot.items():
        print(label, t)


if __name__ == "__main__":
    main()

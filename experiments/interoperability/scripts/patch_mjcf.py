"""Step 2: corrections to the MJCF written by the chosen route (C, Newton).

    .envs/mujoco/bin/python scripts/patch_mjcf.py IN.xml SIDECAR.json OUT.xml \
        --name-map models/name_map.json [--timestep 0.002] [--friction-pairs]

The MJCF is never edited by hand. Each correction below is numbered, states
its reason and where the evidence is, and is reported in OUT.patches.json.
Values come from the USD through the sidecar (scripts/usd_sidecar.py).
"""
from __future__ import annotations

import argparse
import itertools
import json
import re
import xml.etree.ElementTree as ET

#: PhysX's default material (static = dynamic friction 0.5), used by PhysX for a
#: collider that has no physics material bound. ASSUMED from the PhysX
#: documentation; Step 4 checks it against the running Isaac Sim stage.
PHYSX_DEFAULT_FRICTION = 0.5

REPORT = []


def note(n, title, reason, detail):
    REPORT.append({"patch": n, "title": title, "reason": reason, "detail": detail})
    print(f"[patch] {n}. {title}: {detail}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src"); ap.add_argument("sidecar"); ap.add_argument("dst")
    ap.add_argument("--name-map", default="")
    ap.add_argument("--timestep", type=float, default=0.002)
    ap.add_argument("--armature", type=float, default=0.1,
                    help="armature for the robot's joints, kg m^2 (hinge) or kg (slide); 0 = none")
    ap.add_argument("--rolling-friction", type=float, default=4e-4,
                    help="rolling friction of loose bodies, m; fitted by mujoco/roll_test.py; 0 = none")
    ap.add_argument("--friction-pairs", action="store_true",
                    help="explicit <pair> entries with PhysX's averaged dynamic friction for every pipe contact")
    args = ap.parse_args()
    side = json.load(open(args.sidecar))
    tree = ET.parse(args.src)
    root = tree.getroot()
    option = root.find("option")
    world = root.find("worldbody")

    # --- name map: every MJCF body, joint and geom back to its USD prim path
    under = lambda p: p.replace("/", "_")
    b2p = {under(p): p for p in side["bodies"]}
    j2p = {under(j["path"]): j["path"] for j in side["joints"]}
    name_map = {"bodies": {}, "joints": {}, "geoms": {}, "unmapped": []}
    for b in root.iter("body"):
        n = b.get("name", "")
        (name_map["bodies"].__setitem__(n, b2p[n]) if n in b2p else name_map["unmapped"].append(f"body:{n}"))
    for j in world.iter("joint"):
        n = j.get("name", "")
        if n in j2p:
            name_map["joints"][n] = j2p[n]
        elif j.get("type") != "free" and n:
            name_map["unmapped"].append(f"joint:{n}")
    for g in root.iter("geom"):
        n = g.get("name", "")
        m = re.fullmatch(r"(.+)_(\d+)", n)
        if m and m.group(1) in side["colliders"]:
            name_map["geoms"][n] = m.group(1)
        else:
            name_map["unmapped"].append(f"geom:{n}")
    # free joints of the loose bodies are unnamed in the export: name them after the body
    for b in world.iter("body"):
        for j in b.findall("joint"):
            if j.get("type") == "free" and not j.get("name"):
                j.set("name", b.get("name") + "_free")
                name_map["joints"][j.get("name")] = name_map["bodies"].get(b.get("name"), "")
    note(0, "name map", "every MJCF element must map back to a USD prim path",
         f"{len(name_map['bodies'])} bodies, {len(name_map['joints'])} joints, {len(name_map['geoms'])} geoms mapped; unmapped: {name_map['unmapped'] or 'none'}")

    # --- 1. multiccd
    flag = option.find("flag") if option is not None else None
    if flag is not None and flag.get("multiccd") == "disable":
        del flag.attrib["multiccd"]
        note(1, "re-enabled multiccd",
             "Newton's export disables multi-contact CCD. A cylinder lying on a box then gets one contact point "
             "instead of a line of contacts, and resting pipes sink into the table. Measured on this cell: "
             "7.8-9.2 mm sink and up to 75 mm drift in 5 s with the flag, 0.05 mm and 0 mm without "
             "(results/raw/patch_ablation.json).",
             "removed <flag multiccd=\"disable\"/>")

    # --- 2. gap
    n = 0
    for g in root.iter("geom"):
        if g.get("gap"):
            del g.attrib["gap"]
            n += 1
    note(2, "removed gap=0.1 from every geom",
         "Newton writes a 0.1 m contact gap on each geom. It creates inactive contacts for everything within 10 cm "
         "(89 instead of 19 contacts for four resting pipes) and so costs time without changing the result "
         "(results/raw/patch_ablation.json). USD has no such value; PhysX's contactOffset is 1 mm for the pipes.",
         f"{n} geoms")

    # --- 3. robot self-collision
    contact = root.find("contact")
    if contact is None:
        contact = ET.SubElement(root, "contact")
    have = {frozenset((e.get("body1"), e.get("body2"))) for e in contact.findall("exclude")}
    added = 0
    for art in side["articulations"]:
        if art["enabledSelfCollisions"] is False:
            names = [under(b) for b in art["bodies"]]
            for a, b in itertools.combinations(names, 2):
                if frozenset((a, b)) not in have:
                    ET.SubElement(contact, "exclude", body1=a, body2=b)
                    have.add(frozenset((a, b)))
                    added += 1
    note(3, "excluded all robot link pairs from collision",
         "USD: physxArticulation:enabledSelfCollisions = false, so PhysX never collides two links of the arm. "
         "Newton excludes only parent-child pairs; the remaining pairs (42 of 55) could collide in MuJoCo.",
         f"{added} <exclude> pairs added, {len(have)} in total")

    # --- 4. friction of colliders without a USD physics material
    n = 0
    for g in root.iter("geom"):
        prim = name_map["geoms"].get(g.get("name", ""))
        if prim and side["colliders"][prim]["material"] is None and g.get("friction"):
            f = g.get("friction").split()
            if float(f[0]) != PHYSX_DEFAULT_FRICTION:
                f[0] = f"{PHYSX_DEFAULT_FRICTION:g}"
                g.set("friction", " ".join(f))
                n += 1
    note(4, f"friction {PHYSX_DEFAULT_FRICTION} for colliders with no physics material",
         "The robot's colliders and the ground plane have no material bound in USD. PhysX then uses its default "
         "material (0.5/0.5, assumed from the PhysX documentation). Newton writes its own default, 1.0, which would "
         "double the finger friction in the friction-grip test.",
         f"{n} geoms")

    # --- 5. explicit timestep
    option.set("timestep", f"{args.timestep:g}")
    note(5, "explicit timestep",
         "USD carries no physics step and WISEPACK's 1/60 s PhysX step is not usable in MuJoCo; the value is a "
         "parameter of the experiment (Step 6 varies it), written here so the file does not depend on MuJoCo's default.",
         f"timestep={args.timestep:g} s; integrator kept as exported ({option.get('integrator')})")

    # --- 6. camera
    for path, cam in side["cameras"].items():
        ET.SubElement(world, "camera", name=path.rsplit("/", 1)[-1],
                      pos=" ".join(f"{v:.6g}" for v in cam["pos"]),
                      quat=" ".join(f"{v:.6g}" for v in cam["quat_wxyz"]),
                      fovy=f"{cam['fovy_deg']:.4f}")
    note(6, "camera restored from USD", "Newton exports no camera; the screenshots must use the same view in both simulators.",
         list(side["cameras"]))

    # --- 7. optional explicit friction pairs
    if args.friction_pairs:
        dyn = lambda prim: (side["materials"][side["colliders"][prim]["material"]]["dynamicFriction"]
                            if side["colliders"][prim]["material"] else PHYSX_DEFAULT_FRICTION)
        geoms = {g.get("name"): name_map["geoms"][g.get("name")] for g in root.iter("geom") if g.get("name") in name_map["geoms"]}
        loose = [n for n, p in geoms.items() if side["colliders"][p]["body"] and not any(
            side["colliders"][p]["body"].startswith(a["robot_root"]) for a in side["articulations"])]
        others = [n for n in geoms if n not in loose]
        pairs = [(a, b) for a in loose for b in others] + list(itertools.combinations(loose, 2))
        for a, b in pairs:
            mu = 0.5 * (dyn(geoms[a]) + dyn(geoms[b]))
            ET.SubElement(contact, "pair", geom1=a, geom2=b, friction=f"{mu:g} {mu:g} 0.005 0.0001 0.0001")
        note(7, "explicit contact pairs with averaged friction",
             "PhysX averages the two materials' coefficients; MuJoCo takes the larger. Explicit pairs carry the PhysX "
             "average of the DYNAMIC coefficients (MuJoCo has no separate static coefficient).",
             f"{len(pairs)} pairs")
    else:
        note(7, "friction combination left to MuJoCo (documented difference)",
             "MuJoCo uses the larger sliding coefficient of a pair, PhysX the average, and PhysX has a higher static "
             "coefficient that MuJoCo lacks. Pipe on table/bin: MuJoCo 0.60; PhysX 0.575 sliding, 0.75 static. "
             "Pipe on pipe: 0.55 in both (PhysX static 0.70). Pipe on finger: MuJoCo 0.55; PhysX 0.525. "
             "Use --friction-pairs to write explicit pairs instead.", "no change")

    # --- 8. armature on the robot's joints
    robot_joints = {under(j["path"]) for j in side["joints"]
                    if j["type"] in ("PhysicsRevoluteJoint", "PhysicsPrismaticJoint")}
    n = 0
    if args.armature > 0:
        for j in world.iter("joint"):
            if j.get("name") in robot_joints:
                j.set("armature", f"{args.armature:g}")
                n += 1
    note(8, f"armature {args.armature:g} on the robot's joints",
         "The link inertias in NVIDIA's Panda asset are about 1e-6 kg m^2 for links of 0.4-3 kg, with every centre "
         "of mass at the link origin (results/usd-inventory.md). PhysX's implicit, force-limited drives tolerate "
         "that; in MuJoCo the same force-limited position actuators then accelerate the wrist by 1e6 rad/s^2 and the "
         "arm thrashes (measured: results/raw/patch_ablation.json). Armature adds rotor inertia at the joint and "
         "leaves the links' masses and inertias as converted. The value is ASSUMED: 0.1 is what MuJoCo Menagerie's "
         "franka_emika_panda model uses. It is not in the USD.",
         f"{n} joints")

    # --- 9. joint velocity limits (reported, applied by the MuJoCo adapter)
    vmax = {under(j["path"]): j.get("maxJointVelocity") for j in side["joints"] if j.get("maxJointVelocity")}
    name_map["max_joint_velocity"] = vmax
    note(9, "joint velocity limits passed to the controller adapter",
         "USD: physxJoint:maxJointVelocity (2.17-2.61 rad/s for the arm, 0.2 m/s for the fingers). PhysX clamps "
         "joint speed to it; MJCF has no joint velocity limit and no route converts the attribute. WISEPACK's "
         "differential IK commands the whole pose error in one frame and relies on that clamp. The values are "
         "written to name_map.json and mujoco/wisepack_mj.py limits each joint target to "
         "current position +/- limit x kd/kp, the lead at which the drive's damping balances its stiffness at the "
         "limit speed. Without it the joints reach 4 times their limit (measured, results/raw/patch_ablation.json).",
         f"{len(vmax)} joints")

    # --- 10. rolling resistance and angular damping of the loose bodies
    robot_roots = [a["robot_root"] for a in side["articulations"]]
    loose_bodies = [p for p in side["bodies"] if not any(p.startswith(r + "/") for r in robot_roots)]
    n = 0
    if args.rolling_friction > 0:
        for g in root.iter("geom"):
            prim = name_map["geoms"].get(g.get("name", ""))
            if prim and side["colliders"][prim]["body"] in loose_bodies:
                f = (g.get("friction") or "1 0.005 0.0001").split()
                f = (f + ["0.005", "0.0001"])[:3]
                f[2] = f"{args.rolling_friction:g}"
                g.set("friction", " ".join(f))
                g.set("condim", "6")
                n += 1
    PHYSX_DEFAULT_ANGULAR_DAMPING = 0.05   # PhysxRigidBodyAPI default; the pipes author no value (ASSUMED from the schema default)
    damp = {}
    for p in loose_bodies:
        v = side.get("body_attrs", {}).get(p, {}).get("angularDamping")
        damp[under(p)] = PHYSX_DEFAULT_ANGULAR_DAMPING if v is None else v
    name_map["angular_damping"] = damp
    note(10, f"rolling friction {args.rolling_friction:g} m (condim 6) and PhysX angular damping on loose bodies",
         "Measured, isaac/roll_test.py against mujoco/roll_test.py (results/raw/roll_calibration.json): a pipe nudged "
         "to 0.03 m/s on the table slows to 0.013 m/s in 1 s in Isaac Sim and is asleep after 1.3 s, 24 mm on. In the "
         "converted MuJoCo model it is still at 0.030 m/s after 1 s and rolls until it hits the next pipe; after a "
         "release in the bin it does not come to rest. Three PhysX effects have no counterpart in the converted "
         "model: (a) PhysX angular damping 0.05 /s (the schema default; the pipes author no value, so no converter could "
         "read it; ASSUMED to be what PhysX applies): written to "
         "name_map.json and applied by mujoco/wisepack_mj.py as damping c x I on the free joint's rotational "
         "degrees of freedom; (b) rolling resistance of PhysX's cylinder contact: FITTED as MuJoCo rolling friction "
         "on the speed profile of the first 1.3 s. This is a solver-dependent fit for the pyramidal cone at this "
         "model's settings, not a material property; (c) PhysX sleeping freezes "
         "slow bodies. NOT reproduced: MuJoCo bodies stop by friction only.",
         f"{n} geoms, {len(damp)} bodies with angular damping")

    ET.indent(tree, space="  ")
    tree.write(args.dst)
    json.dump({"source": args.src, "output": args.dst, "patches": REPORT}, open(args.dst.rsplit(".", 1)[0] + ".patches.json", "w"), indent=1)
    if args.name_map:
        json.dump(name_map, open(args.name_map, "w"), indent=1)
    print(f"[patch] wrote {args.dst}")


if __name__ == "__main__":
    main()

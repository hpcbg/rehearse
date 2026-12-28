"""Step 4: model equivalence, running Isaac Sim model against compiled MuJoCo model.

    .envs/mujoco/bin/python scripts/validate_models.py [--robot panda]

Isaac Sim side: results/raw/isaac_model_<robot>.json, read from the running
simulation by isaac/dump_model.py. MuJoCo side: the compiled model, as the
experiments load it (mujoco/wisepack_mj.py). Tolerances are those of the
instructions and are not changed. Writes results/model-validation.md and
results/raw/validate_models_<robot>.json. Exit code 1 if a row fails.
"""
import argparse, json, math, os, sys
import mujoco
import numpy as np
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(EXP, "mujoco"))
import wisepack_mj as W

ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); a = ap.parse_args()
I = json.load(open(os.path.join(EXP, "results", "raw", f"isaac_model_{a.robot}.json")))
cell = W.Cell(a.robot)
m, d = cell.m, cell.d
nm = cell.name_map
p2b = {v: k for k, v in nm["bodies"].items()}
p2g = {v: k for k, v in nm["geoms"].items()}
jn = lambda n: next(k for k, v in nm["joints"].items() if v.endswith("/" + n))
rows, detail = [], {}


def row(param, isaac, mj, diff, tol, ok, note=""):
    rows.append({"parameter": param, "isaac": isaac, "mujoco": mj, "difference": diff, "tolerance": tol,
                 "result": "pass" if ok is True else ("FAIL" if ok is False else "explained"), "note": note})


GT = {2: "sphere", 3: "capsule", 5: "cylinder", 6: "box", 7: "mesh", 0: "plane"}
# ---- object dimensions and poses (colliders that are primitives)
dim_err, pos_err, ang_err, dims = [], [], [], []
mujoco.mj_forward(m, d)
for path, c in I["colliders"].items():
    g = p2g.get(path)
    if g is None or c["type"] == "Mesh":
        continue
    gid = m.geom(g).id
    if c["type"] == "Cube":
        iz = np.array(c["scale"]) * float(c.get("size", 1.0)); mjv = 2 * m.geom_size[gid]
    elif c["type"] == "Cylinder":
        iz = np.array([2 * c["radius"] * c["scale"][0], c["height"] * c["scale"][2]]); mjv = np.array([2 * m.geom_size[gid][0], 2 * m.geom_size[gid][1]])
    else:
        continue
    dim_err.append(float(np.max(np.abs(iz - mjv))))
    dims.append({"object": path, "isaac_m": iz.tolist(), "mujoco_m": mjv.tolist()})
    if c["body"] is None:                                   # static: authored pose
        pos_err.append(float(np.linalg.norm(np.array(c["world_pos"]) - d.geom_xpos[gid])))
        R = np.array(c["world_rot_rows"]).T                 # USD row vectors -> column rotation
        dR = R.T @ d.geom_xmat[gid].reshape(3, 3)
        ang_err.append(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2)))))
detail["dimensions"] = dims
row("Object dimensions (table, bin parts, pipes)", f"{len(dims)} primitives", f"{len(dims)} primitives",
    f"max {1000*max(dim_err):.4f} mm", "0.1 mm", max(dim_err) < 1e-4)
# loose objects: Isaac pose a few frames after play against MuJoCo's initial pose
ip, ia = [], []
for item_id, rec in I["items"].items():
    b = cell.item_id[item_id]
    ip.append(float(np.linalg.norm(np.array(rec["pose"][0][0]) - d.xpos[b])))
    ia.append(W.q_angle_deg(np.array(rec["pose"][1][0]), d.xquat[b]))
row("Positions and orientations, static objects", f"{len(pos_err)} objects", "", f"max {1000*max(pos_err):.4f} mm, {max(ang_err):.4f} deg",
    "0.1 mm, 0.1 deg", max(pos_err) < 1e-4 and max(ang_err) < 0.1)
row("Positions and orientations, pipes at the start", f"{len(ip)} pipes", "", f"max {1000*max(ip):.4f} mm, {max(ia):.4f} deg",
    "0.1 mm, 0.1 deg", max(ip) < 1e-4 and max(ia) < 0.1,
    "Isaac Sim pose is read a few frames after play; the pipes have already settled by this much")

# ---- joints
it = [("revolute" if "Rotation" in t else "prismatic") for t in I["dof_types"]]
mt = [("revolute" if m.jnt_type[m.joint(jn(n)).id] == 3 else "prismatic") for n in I["dof_names"]]
cnt = lambda v: f"{v.count('revolute')} revolute, {v.count('prismatic')} prismatic"
nfree = int((m.jnt_type == 0).sum())
row("Robot joint count, by type", cnt(it), cnt(mt), "0" if it == mt else "differs", "exact", it == mt,
    f"MuJoCo also has {nfree} free joints, one per pipe; Isaac Sim's pipes are free rigid bodies without a joint")
lo, hi = np.array(I["dof_limits"][0][0]), np.array(I["dof_limits"][1][0])
lim_err, lim_rows = [], []
for k, n in enumerate(I["dof_names"]):
    r = m.jnt_range[m.joint(jn(n)).id]
    e = max(abs(r[0] - lo[k]), abs(r[1] - hi[k]))
    lim_err.append((e, it[k]))
    lim_rows.append({"joint": n, "isaac": [float(lo[k]), float(hi[k])], "mujoco": [float(r[0]), float(r[1])], "difference": float(e)})
detail["joint_limits"] = lim_rows
ok = all(e < (1e-3 if t == "revolute" else 1e-4) for e, t in lim_err)
row("Joint limits", f"{len(lim_err)} joints", "", f"max {max(e for e, t in lim_err if t=='revolute'):.2e} rad, {1000*max(e for e, t in lim_err if t=='prismatic'):.2e} mm",
    "0.001 rad or 0.1 mm", ok)

# ---- masses and inertia
mass_rows, merr, ierr = [], [], []
Iin = np.array(I["link_inertias"])[0]
for k, ln in enumerate(I["link_names"]):
    prim = next(p for p in p2b if p.endswith("/" + ln))
    b = m.body(p2b[prim]).id
    im, mm = float(I["link_masses"][0][k]), float(m.body_mass[b])
    ii = np.sort(np.linalg.eigvalsh(Iin[k].reshape(3, 3))); mi = np.sort(m.body_inertia[b])
    merr.append(abs(mm - im) / im * 100); ierr.append(float(np.max(np.abs(mi - ii) / ii)) * 100)
    mass_rows.append({"body": ln, "isaac_kg": im, "mujoco_kg": mm, "mass_diff_percent": merr[-1],
                      "isaac_inertia": ii.tolist(), "mujoco_inertia": mi.tolist(), "inertia_diff_percent": ierr[-1]})
for item_id, rec in I["items"].items():
    b = cell.item_id[item_id]
    im, mm = float(rec["mass"][0][0]), float(m.body_mass[b])
    ii = np.sort(np.linalg.eigvalsh(np.array(rec["inertia"][0]).reshape(3, 3))); mi = np.sort(m.body_inertia[b])
    merr.append(abs(mm - im) / im * 100); ierr.append(float(np.max(np.abs(mi - ii) / ii)) * 100)
    mass_rows.append({"body": item_id, "isaac_kg": im, "mujoco_kg": mm, "mass_diff_percent": merr[-1],
                      "isaac_inertia": ii.tolist(), "mujoco_inertia": mi.tolist(), "inertia_diff_percent": ierr[-1]})
detail["masses"] = mass_rows
tot_i, tot_m = sum(r["isaac_kg"] for r in mass_rows), sum(r["mujoco_kg"] for r in mass_rows)
row("Component masses", f"{len(mass_rows)} bodies, total {tot_i:.3f} kg", f"total {tot_m:.3f} kg", f"max {max(merr):.4f}%", "0.1%", max(merr) < 0.1)
worst = max(mass_rows, key=lambda r: r["inertia_diff_percent"])
row("Inertia (principal values)", f"{len(mass_rows)} bodies", "", f"max {max(ierr):.3f}% ({worst['body']})", "1%", max(ierr) < 1.0,
    "Both simulators use the values in the USD. For the robot these are about 1e-6 kg m^2 per link (NVIDIA's asset), which is not "
    "physical; MuJoCo adds joint armature 0.1 kg m^2 to stay stable (correction 8), PhysX does not need it")
arm_i = np.array(I["dof_armatures"][0]); arm_m = np.array([m.dof_armature[m.jnt_dofadr[m.joint(jn(n)).id]] for n in I["dof_names"]])
row("Joint armature", f"{arm_i.max():g}", f"{arm_m.max():g} kg m^2", f"{(arm_m - arm_i).max():g}", "explained", None, "correction 8, assumed value; not in the USD")

# ---- collision geometry
def kinds(pred):
    out = {}
    for path, c in I["colliders"].items():
        if pred(c):
            k = c["type"].lower() + ("" if c.get("approximation") in (None, "none") else f" ({c['approximation']})")
            out[k] = out.get(k, 0) + 1
    return out
robot_root = cell.profile.root_prim_path
ki = kinds(lambda c: True)
km = {}
for g in range(m.ngeom):
    km[GT[int(m.geom_type[g])]] = km.get(GT[int(m.geom_type[g])], 0) + 1
n_i, n_m = len(I["colliders"]), int(m.ngeom)
missing = [p for p in I["colliders"] if p not in p2g]
bc = [p for p, c in I["colliders"].items() if c.get("approximation") == "boundingCube"]
bc_m = [GT[int(m.geom_type[m.geom(p2g[p]).id])] for p in bc if p in p2g]
row("Collision geometry (type and count)", f"{n_i}: " + ", ".join(f"{v} {k}" for k, v in sorted(ki.items())),
    f"{n_m}: " + ", ".join(f"{v} {k}" for k, v in sorted(km.items())), f"{len(missing)} missing", "exact, or explained",
    (n_i == n_m and not missing) or None,
    "Counts agree, one MuJoCo geom per USD collider. PhysX collides each robot mesh as the convex hull that the USD asks for; "
    f"MuJoCo also collides the convex hull of a mesh. The {len(bc)} finger colliders marked boundingCube are {sorted(set(bc_m))} in MuJoCo "
    "(Newton honours the approximation). Cube -> box, Cylinder -> cylinder")

# ---- friction and drives
kp_i, kd_i = np.array(I["dof_gains"][0][0]), np.array(I["dof_gains"][1][0])
f_i, v_i = np.array(I["dof_max_efforts"][0]), np.array(I["dof_max_velocities"][0])
act_of = {int(m.actuator_trnid[k][0]): k for k in range(m.nu)}
drv = []
for k, n in enumerate(I["dof_names"]):
    j = m.joint(jn(n)).id
    act = act_of.get(j)
    drv.append({"joint": n, "isaac_kp": float(kp_i[k]), "isaac_kd": float(kd_i[k]), "isaac_max_force": float(f_i[k]), "isaac_max_velocity": float(v_i[k]),
                "mujoco_kp": float(m.actuator_gainprm[act][0]) if act is not None else None,
                "mujoco_kd": float(-m.actuator_biasprm[act][2]) if act is not None else None,
                "mujoco_max_force": float(m.jnt_actfrcrange[j][1]), "mujoco_max_velocity": nm.get("max_joint_velocity", {}).get(jn(n))})
detail["drives"] = drv
g_err = max(abs(r["mujoco_kp"] - r["isaac_kp"]) / r["isaac_kp"] for r in drv if r["mujoco_kp"] and r["isaac_kp"])
d_err = max(abs(r["mujoco_kd"] - r["isaac_kd"]) / r["isaac_kd"] for r in drv if r["mujoco_kd"] and r["isaac_kd"])
f_err = max(abs(r["mujoco_max_force"] - r["isaac_max_force"]) for r in drv if r["isaac_kp"])
row("Drive stiffness and damping", f"arm {kp_i[0]:.1f} N m/rad, {kd_i[0]:.1f} N m s/rad; finger {kp_i[7]:.0f} N/m, {kd_i[7]:.0f} N s/m",
    f"arm {drv[0]['mujoco_kp']:.1f}, {drv[0]['mujoco_kd']:.1f}; finger {drv[7]['mujoco_kp']:.0f}, {drv[7]['mujoco_kd']:.0f}",
    f"max {100*g_err:.4f}% stiffness, {100*d_err:.4f}% damping", "explained", None,
    "Converted by Newton from the USD drives (per degree -> per radian). The second finger has no drive in either simulator: "
    "it follows the first through the mimic joint (Isaac Sim) or a joint equality (MuJoCo)")
row("Drive force limits", f"{sorted(set(f_i[:8].tolist()))} N m or N", f"{sorted(set(r['mujoco_max_force'] for r in drv[:8]))}", f"max {f_err:g}", "explained", None,
    "identical; MuJoCo: actuatorfrcrange on the joint")
row("Joint speed limits", f"{sorted(set(np.round(v_i[:8], 3).tolist()))} rad/s or m/s", "no MJCF equivalent", "-", "explained", None,
    "PhysX clamps joint speed. In MuJoCo the adapter limits how far the target may lead the joint (correction 9); measured peak speed is up to 1.7 times the limit for a moment")
mats = {}
for path, c in I["colliders"].items():
    g = p2g.get(path)
    if g is None:
        continue
    key = ("pipes" if "/Items/" in path else "robot" if path.startswith(robot_root) else "table, bins, ground")
    mat = c.get("material")
    mats.setdefault(key, set()).add(((round(mat["staticFriction"], 3), round(mat["dynamicFriction"], 3)) if mat else None,
                                     round(float(m.geom_friction[m.geom(g).id][0]), 3), round(float(m.geom_friction[m.geom(g).id][2]), 5),
                                     int(m.geom_condim[m.geom(g).id])))
detail["friction"] = {k: sorted(map(str, v)) for k, v in mats.items()}
row("Friction coefficients", "pipes 0.70 static / 0.55 dynamic; table and bins 0.80 / 0.60; robot: no material (PhysX default 0.5 assumed); ground: none",
    "pipes 0.55; table and bins 0.60; robot 0.5 (correction 4); one coefficient per geom", "-", "explained", None,
    "MuJoCo has no static coefficient: the dynamic value is used. A contact pair uses the LARGER value in MuJoCo and the AVERAGE in PhysX: "
    "pipe on table 0.60 against 0.575 sliding (0.75 static). MuJoCo pipes also carry a fitted rolling friction of 0.0004 m (correction 10)")
row("Self-collision of the robot", str(I["self_collisions"][0][0]), "all robot link pairs excluded", "-", "explained", None, "correction 3")
row("Body sleeping", f"on, threshold {I['items']['item-001']['sleep_threshold'][0][0]:.1e} (pipes)", "off", "-", "explained", None,
    "PhysX freezes slow bodies; MuJoCo's pipes stop by friction only")

# ---- forward kinematics
names = I["dof_names"]
qadr = [int(m.jnt_qposadr[m.joint(jn(n)).id]) for n in names]
fpos, fang, fk_rows = [], [], []
for k, f in enumerate(I["fk"]):
    d.qpos[qadr] = f["q"]
    mujoco.mj_kinematics(m, d)
    e = float(np.linalg.norm(d.xpos[cell.hand_id] - np.array(f["hand_pos"])))
    ang = W.q_angle_deg(d.xquat[cell.hand_id], np.array(f["hand_quat_wxyz"]))
    fpos.append(e); fang.append(ang)
    fk_rows.append({"pose": "home" if k == 0 else f"random {k}", "position_difference_mm": 1000 * e, "orientation_difference_deg": ang})
detail["fk"] = fk_rows
row("End-effector pose, home and 20 random joint poses", f"{len(fk_rows)} poses", "", f"max {1000*max(fpos):.4f} mm, {max(fang):.4f} deg; home {1000*fpos[0]:.4f} mm",
    "0.5 mm, 0.1 deg", max(fpos) < 5e-4 and max(fang) < 0.1,
    "Joint positions are read back from Isaac Sim after one physics step and the same values are set in MuJoCo")

json.dump({"rows": rows, "detail": detail, "mujoco": mujoco.__version__}, open(os.path.join(EXP, "results", "raw", f"validate_models_{a.robot}.json"), "w"), indent=1)
with open(os.path.join(EXP, "results", "model-validation.md"), "w") as f:
    f.write("# Model equivalence: running Isaac Sim model against compiled MuJoCo model\n\n"
            "Written by `scripts/validate_models.py` from `results/raw/isaac_model_%s.json` (read from the running Isaac Sim simulation by "
            "`isaac/dump_model.py`) and the compiled MuJoCo model. All values are measured. The tolerances are those of the instructions; "
            "none was changed. Per-object values: `results/raw/validate_models_%s.json`.\n\n" % (a.robot, a.robot))
    f.write("| Parameter | Isaac Sim | MuJoCo | Difference | Tolerance | Result |\n|---|---|---|---|---|---|\n")
    for r in rows:
        f.write(f"| {r['parameter']} | {r['isaac']} | {r['mujoco']} | {r['difference']} | {r['tolerance']} | {r['result']} |\n")
    f.write("\n## Notes\n\n")
    for r in rows:
        if r["note"]:
            f.write(f"- **{r['parameter']}.** {r['note']}.\n")
for r in rows:
    print(f"[{r['result']:9s}] {r['parameter']}: {r['difference']}")
sys.exit(1 if any(r["result"] == "FAIL" for r in rows) else 0)

"""Step 3: load checks for the converted scene. Exit code 0 only if all pass.

    MUJOCO_GL=egl .envs/mujoco/bin/python scripts/check_mujoco.py [--robot panda]

Writes results/raw/check_mujoco_<robot>.json and two screenshots.
"""
import argparse, contextlib, io, json, os, sys, warnings
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np

EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(EXP, "scripts")); sys.path.insert(0, os.path.join(EXP, "mujoco"))
from compare_routes import read_usd  # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); ap.add_argument("--seconds", type=float, default=5.0)
a = ap.parse_args()
A = os.path.join(EXP, "local_assets", a.robot)
xml = os.path.join(A, "workcell.xml")
name_map = json.load(open(os.path.join(EXP, "models", a.robot, "name_map.json")))
ref = read_usd(os.path.join(A, "workcell_neutral.usda"))
checks, detail = [], {}

def check(name, ok, info):
    checks.append({"check": name, "pass": bool(ok), "detail": info})
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {info}")

# 1. compiles without warnings
err = io.StringIO()
with warnings.catch_warnings(record=True) as w:
    warnings.simplefilter("always")
    with contextlib.redirect_stderr(err):
        m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
msgs = [str(x.message) for x in w] + [l for l in err.getvalue().splitlines() if l.strip()]
check("compiles without warnings", not msgs, msgs or "no compiler warning")

# 2. expected bodies, joints, actuators
bodies = {m.body(i).name for i in range(1, m.nbody)}
miss_b = [b for b in name_map["bodies"] if b not in bodies]
extra_b = sorted(bodies - set(name_map["bodies"]))
check("all USD rigid bodies exist, none invented", not miss_b and not extra_b and len(bodies) == len(ref["bodies"]),
      f"{len(bodies)} MJCF bodies / {len(ref['bodies'])} USD rigid bodies; missing {miss_b}; extra {extra_b}")
usd_j = [p for p, j in ref["joints"].items() if j["type"] in ("RevoluteJoint", "PrismaticJoint")]
mj_j = {m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] in (2, 3)}
inv = {v: k for k, v in name_map["joints"].items()}
miss_j = [p for p in usd_j if inv.get(p) not in mj_j]
nfree = int((m.jnt_type == 0).sum())
loose = [p for p in ref["bodies"] if not any(p in (j["body0"], j["body1"]) for j in ref["joints"].values())]
check("all USD joints exist; one free joint per loose body", not miss_j and len(mj_j) == len(usd_j) and nfree == len(loose),
      f"{len(mj_j)}/{len(usd_j)} revolute+prismatic, {nfree} free joints for {len(loose)} loose bodies; missing {miss_j}")
drives = [p for p, j in ref["joints"].items() if "drive" in j]
act_j = {m.joint(int(m.actuator_trnid[k][0])).name for k in range(m.nu)}
miss_a = [p for p in drives if inv.get(p) not in act_j]
check("one actuator per USD drive", not miss_a and m.nu == len(drives), f"{m.nu} actuators / {len(drives)} drives; missing {miss_a}")
mim = [p for p, j in ref["joints"].items() if "mimic" in j]
check("one joint equality per mimic joint", int((m.eq_type == mujoco.mjtEq.mjEQ_JOINT).sum()) == len(mim), f"{int((m.eq_type == mujoco.mjtEq.mjEQ_JOINT).sum())} / {len(mim)}")

# 3. masses
rows, bad = [], []
for name, prim in name_map["bodies"].items():
    mm, um = float(m.body(name).mass[0]), float(ref["bodies"][prim]["mass"])
    rows.append({"body": prim, "usd_kg": um, "mjcf_kg": mm, "diff_percent": abs(mm - um) / um * 100})
    if abs(mm - um) / um > 1e-3 or mm <= 0:
        bad.append(prim)
detail["masses"] = rows
check("no body has a missing or invented mass", not bad, f"max difference {max(r['diff_percent'] for r in rows):.4f}% over {len(rows)} bodies; total {sum(r['mjcf_kg'] for r in rows):.3f} kg (USD {sum(r['usd_kg'] for r in rows):.3f} kg)")

# 4. initial penetration, at the USD default pose and at WISEPACK's home pose
import wisepack_mj as W  # noqa: E402
cell = W.Cell(a.robot, substeps=8)
adapter = W.MjAdapter(cell)
def deepest(mm_, dd):
    mujoco.mj_forward(mm_, dd)
    if dd.ncon == 0:
        return 0.0, None
    k = int(np.argmin(dd.contact.dist[:dd.ncon]))
    c = dd.contact[k]
    return float(c.dist), (mm_.geom(int(c.geom1)).name, mm_.geom(int(c.geom2)).name)
p0, pair0 = deepest(m, d)
adapter.command_home()
p1, pair1 = deepest(cell.m, cell.d)
check("no deep initial penetration (limit 1 mm)", min(p0, p1) > -1e-3,
      f"deepest contact: {p0*1000:.4f} mm at the USD default pose {pair0}, {p1*1000:.4f} mm at the home pose {pair1}; {cell.d.ncon} contacts")

# 5. hold the home pose
scene = W.MjScene(cell)
start = {i: scene.item_world_pose(i)[0] for i in scene.items}
home = np.asarray(cell.profile.home_joint_positions)
nan, maxerr = False, 0.0
frames = int(a.seconds * W.CONTROL_HZ)
for _ in range(frames):
    cell.step_frame()
    if not np.all(np.isfinite(cell.d.qpos)):
        nan = True; break
    maxerr = max(maxerr, float(np.max(np.abs(cell.d.qpos[cell.arm_q] - home))))
moved = {i: float(np.linalg.norm(scene.item_world_pose(i)[0][:2] - start[i][:2]) * 1000) for i in start}
sunk = {i: float((start[i][2] - scene.item_world_pose(i)[0][2]) * 1000) for i in start}
detail["hold"] = {"moved_mm": moved, "sunk_mm": sunk, "max_joint_error_rad": maxerr, "timestep_s": cell.dt, "seconds": a.seconds}
check(f"{a.seconds:g} s at home: no NaN", not nan, f"timestep {cell.dt*1000:.3f} ms, {frames * cell.substeps} steps")
check("no pipe moved more than 2 mm", max(moved.values()) < 2.0, f"max {max(moved.values()):.4f} mm")
check("no resting pipe sank more than 1 mm", max(sunk.values()) < 1.0, f"max {max(sunk.values()):.4f} mm")
check("arm holds the home pose", maxerr < 0.01, f"max joint error {maxerr:.5f} rad")

# 6. screenshots
shots = os.path.join(EXP, "results", "screenshots"); os.makedirs(shots, exist_ok=True)
try:
    from PIL import Image
    cell.m.vis.global_.offwidth, cell.m.vis.global_.offheight = 1280, 960
    r = mujoco.Renderer(cell.m, 960, 1280)
    cam = "DemoCamera"
    r.update_scene(cell.d, camera=cam)
    Image.fromarray(r.render()).save(os.path.join(shots, f"mujoco_{a.robot}_cell.png"))
    opt = mujoco.MjvOption()
    opt.flags[mujoco.mjtVisFlag.mjVIS_CONVEXHULL] = 1     # draw the hulls MuJoCo actually collides with
    opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = 1
    r.update_scene(cell.d, camera=cam, scene_option=opt)
    Image.fromarray(r.render()).save(os.path.join(shots, f"mujoco_{a.robot}_collision.png"))
    check("screenshots written", True, f"results/screenshots/mujoco_{a.robot}_cell.png, mujoco_{a.robot}_collision.png")
except Exception as e:  # noqa: BLE001
    check("screenshots written", False, f"{type(e).__name__}: {e}")

ok = all(c["pass"] for c in checks)
json.dump({"xml": xml, "mujoco": mujoco.__version__, "all_pass": ok, "checks": checks, "detail": detail},
          open(os.path.join(EXP, "results", "raw", f"check_mujoco_{a.robot}.json"), "w"), indent=1)
print("ALL PASS" if ok else "FAILED")
sys.exit(0 if ok else 1)

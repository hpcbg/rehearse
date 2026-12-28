"""Step 4, Isaac Sim side: read the model from the RUNNING simulation.

    $ISAAC_SIM_ROOT/python.sh isaac/dump_model.py [--robot panda]

Values come from PhysX through the tensor views (masses, inertias, limits,
gains, poses) and from the live stage (collider shapes). Also sets the home
pose and 20 random joint poses (seed 0) and reads the hand pose for each.
Writes results/raw/isaac_model_<robot>.json for scripts/validate_models.py.
"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as C
ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); a = ap.parse_args()
app = C.start()
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade

ctx = C.build(app, robot_id=a.robot)
scene, robot, profile = ctx["scene"], ctx["robot"], ctx["profile"]
app_utils.play(); app.update()
robot.initialise(); robot.validate_model(preset="isaac_cylinders_smoke")
art = robot.articulation
out, errors = {"robot": a.robot, "source": "running Isaac Sim 6.0.1 simulation (CPU PhysX)"}, {}


def get(name, fn):
    try:
        v = fn()
        v = v.numpy() if hasattr(v, "numpy") else v
        if isinstance(v, tuple):
            v = [x.numpy().tolist() if hasattr(x, "numpy") else x for x in v]
        out[name] = np.asarray(v).tolist() if not isinstance(v, list) else v
    except Exception as e:  # noqa: BLE001
        errors[name] = f"{type(e).__name__}: {e}"


out["dof_names"] = list(art.dof_names)
out["link_names"] = list(art.link_names)
get("dof_types", lambda: [str(t) for t in art.dof_types])
get("dof_limits", lambda: art.get_dof_limits())
get("dof_gains", lambda: art.get_dof_gains())
get("dof_max_efforts", lambda: art.get_dof_max_efforts())
get("dof_max_velocities", lambda: art.get_dof_max_velocities())
get("dof_armatures", lambda: art.get_dof_armatures())
get("dof_friction", lambda: art.get_dof_friction_properties())
get("link_masses", lambda: art.get_link_masses())
get("link_inertias", lambda: art.get_link_inertias())
get("link_coms", lambda: art.get_link_coms())
get("self_collisions", lambda: art.get_enabled_self_collisions())
get("solver_iterations", lambda: art.get_solver_iteration_counts())
get("sleep_thresholds", lambda: art.get_sleep_thresholds())

# loose bodies
items = {}
for item_id in sorted(scene.items):
    b = scene.items[item_id]
    rec = {}
    for k, fn in (("mass", b.get_masses), ("inertia", b.get_inertias), ("com", b.get_coms), ("pose", b.get_world_poses),
                  ("sleep_threshold", b.get_sleep_thresholds)):
        try:
            v = fn()
            rec[k] = [x.numpy().tolist() for x in v] if isinstance(v, tuple) else v.numpy().tolist()
        except Exception as e:  # noqa: BLE001
            errors[f"{item_id}.{k}"] = f"{type(e).__name__}: {e}"
    items[item_id] = rec
out["items"] = items

# colliders and shapes from the live stage
stage = stage_utils.get_current_stage(backend="usd")
cache = UsdGeom.XformCache()
cols = {}
for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        continue
    M = cache.GetLocalToWorldTransform(prim)
    scale = [M.GetRow3(i).GetLength() for i in range(3)]
    rec = {"type": prim.GetTypeName(), "world_pos": list(M.ExtractTranslation()), "scale": scale,
           "world_rot_rows": [list(M.GetRow3(i).GetNormalized()) for i in range(3)]}
    for attr in ("radius", "height", "size", "axis"):
        if prim.HasAttribute(attr) and prim.GetAttribute(attr).Get() is not None:
            rec[attr] = prim.GetAttribute(attr).Get()
    if prim.HasAttribute("physics:approximation"):
        rec["approximation"] = prim.GetAttribute("physics:approximation").Get()
    body = prim
    while body and body.IsValid() and not body.HasAPI(UsdPhysics.RigidBodyAPI):
        body = body.GetParent()
    rec["body"] = str(body.GetPath()) if body and body.IsValid() and str(body.GetPath()) != "/" else None
    mat = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")[0]
    if mat:
        mp = mat.GetPrim()
        rec["material"] = {k: mp.GetAttribute(f"physics:{k}").Get() for k in ("staticFriction", "dynamicFriction", "restitution")}
    cols[str(prim.GetPath())] = rec
out["colliders"] = cols

# forward kinematics: home and 20 random poses within the limits
lim = np.asarray(out.get("dof_limits", [[[]]]))
arm = robot._arm_indices or list(range(profile.arm_dof))
ndof = len(art.dof_names)
rng = np.random.default_rng(0)
fk = []
try:
    lo, hi = (np.asarray(lim[0])[0], np.asarray(lim[1])[0]) if len(lim) == 2 else (lim[0][:, 0], lim[0][:, 1])
    poses = [np.asarray(profile.home_joint_positions, float)] + [rng.uniform(lo[arm] * 0.9, hi[arm] * 0.9) for _ in range(20)]
    for q in poses:
        full = np.asarray(art.get_dof_positions().numpy()[0], float).copy()
        full[arm] = q
        art.set_dof_positions(full[None, :]); art.set_dof_position_targets(full[None, :]); art.set_dof_velocities(np.zeros((1, ndof)))
        SimulationManager.step(steps=1)
        qa = np.asarray(art.get_dof_positions().numpy()[0], float)
        hp, hq = robot.get_tcp_pose()
        lp, lq = art.get_world_poses()
        fk.append({"q": qa.tolist(), "hand_pos": hp.tolist(), "hand_quat_wxyz": hq.tolist()})
    out["fk"] = fk
except Exception as e:  # noqa: BLE001
    errors["fk"] = f"{type(e).__name__}: {e}"
out["hand_link"] = profile.end_effector_prim
out["errors"] = errors
path = os.path.join(C.EXP, "results", "raw", f"isaac_model_{a.robot}.json")
json.dump(out, open(path, "w"), indent=1, default=lambda o: list(o) if hasattr(o, "__iter__") else str(o))
print(f"[dump] wrote {path}; {len(cols)} colliders, {len(fk)} FK poses, errors: {errors or 'none'}")
app.close()

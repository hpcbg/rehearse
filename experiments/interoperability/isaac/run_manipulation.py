"""Step 5 in Isaac Sim: the same pick-carry-place runs as mujoco/run_manipulation.py.

    $ISAAC_SIM_ROOT/python.sh isaac/run_manipulation.py --grip weld --count 4
        [--grip friction] [--stepping physics|app] [--seeds 20] [--record]

Same WISEPACK PlacementSequence, same commands, same start offsets (same random
generator and seeds) and same success rule as the MuJoCo runs. All episodes run
in one Isaac Sim process; between episodes the pipes and the arm are put back.

--stepping physics  steps PhysX only (SimulationManager.step, no rendering):
                    used for timing.
--stepping app      steps the whole application (simulation_app.update), as
                    WISEPACK's own launcher does: renders every frame.
--grip friction     the temporary fixed joint is not created; everything else
                    is unchanged.
Writes results/raw/isaac_manip_<robot>_<tag>.json (+ .npz trajectory with --record).
"""
import argparse, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as C

ap = argparse.ArgumentParser()
ap.add_argument("--robot", default="panda")
ap.add_argument("--grip", choices=("weld", "friction"), default="weld")
ap.add_argument("--count", type=int, default=4)
ap.add_argument("--seeds", type=int, default=20)
ap.add_argument("--repeat-seed", type=int, default=7)
ap.add_argument("--repeats", type=int, default=5)
ap.add_argument("--stepping", choices=("physics", "app"), default="physics")
ap.add_argument("--record", action="store_true", help="record the nominal run's joint targets and poses")
ap.add_argument("--capture", default="", help="folder for PNG frames of the nominal run (DemoCamera, every 2nd frame); forces --stepping app")
ap.add_argument("--tag", default="")
ap.add_argument("--parts", default="", help="list of parts that replace the preset's pipes; the scene builder creates them from the list")
ap.add_argument("--out", default="", help="result file (default results/raw/isaac_manip_<robot>_<tag>.json)")
a = ap.parse_args()
if a.capture:
    a.stepping, a.seeds, a.repeats = "app", 0, 0

app = C.start()
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
from wisepack_core.isaac_contract import IsaacCommand, IsaacCommandType
from wisepack_core.isaac_transform import dimensions_for, mm_to_m, placement_pose, pose_to_world, table_pose_for_index
from wisepack_core.packing import OptimizerConfig, pack_optimized
from simulators.isaac.robot import PlacementSequence
from simulators.isaac import grasp as wp_grasp

PRESET, SEED = "isaac_cylinders_smoke", 42
ctx = C.build(app, robot_id=a.robot, preset=PRESET, seed=SEED, parts=os.path.abspath(a.parts) if a.parts else "")
scene, robot, layout, motion, scenario, physics = (ctx[k] for k in ("scene", "robot", "layout", "motion", "scenario", "physics"))
DT = physics.dt if hasattr(physics, "dt") else 1.0 / 60.0

app_utils.play(); app.update()
robot.initialise(); robot.validate_model(preset=PRESET)


CAP = {"rgb": None, "n": 0}
if a.capture:
    import omni.replicator.core as rep
    from PIL import Image
    os.makedirs(a.capture, exist_ok=True)
    CAP["rgb"] = rep.AnnotatorRegistry.get_annotator("rgb")
    CAP["rgb"].attach([rep.create.render_product("/World/DemoCamera", (1280, 720))])


def step():
    if a.stepping == "physics":
        SimulationManager.step(steps=1)
    else:
        app.update()
    if CAP["rgb"] is not None:
        CAP["n"] += 1
        if CAP["n"] % 2 == 0:
            data = CAP["rgb"].get_data()
            if data is not None and len(data):
                Image.fromarray(np.asarray(data)[:, :, :3].astype("uint8")).save(os.path.join(a.capture, f"f{CAP['n'] // 2:05d}.png"))


class NoWeld:
    """Stands in for WISEPACK's GraspJoint in the friction-grip runs: it
    records what is held and creates no joint."""
    def __init__(self):
        self.attached_item, self.offset_in_hand_m = None, np.zeros(3)
    @property
    def is_attached(self):
        return self.attached_item is not None
    def attach(self, hand_path, item_path, item_id, hand_position, hand_orientation, item_position, item_orientation):
        hc = wp_grasp._quat_conjugate(np.asarray(hand_orientation, float))
        self.offset_in_hand_m = wp_grasp._quat_rotate(hc, np.asarray(item_position, float) - np.asarray(hand_position, float))
        self.attached_item = item_id
    def detach(self):
        self.attached_item, self.offset_in_hand_m = None, np.zeros(3)


if a.grip == "friction":
    robot.grasp = NoWeld()

plan = pack_optimized(scenario, config=OptimizerConfig(seed=SEED, restarts=6))
index_of = {i.item_id: n for n, i in enumerate(scenario.items)}
commands = []
for index, placement in enumerate(plan.ordered_placements[:a.count]):
    item = scenario.item(placement.item_id)
    container = plan.container(placement.container_id)
    commands.append(IsaacCommand(
        command=IsaacCommandType.EXECUTE_ITEM, run_id=f"smoke-{PRESET}-{SEED}", sequence_index=index,
        item_id=item.item_id, dimensions=dimensions_for(item),
        source_pose=table_pose_for_index(index_of[item.item_id], item, layout), target_pose=placement_pose(placement),
        container_id=container.container_id, container_inner_mm=container.inner_size.to_dict(), plan_id=plan.plan_id,
        preset=PRESET, seed=SEED, robot_id=ctx["profile"].robot_id, scenario_revision=0))

# spawn poses, read once before anything moves
for _ in range(2):
    step()
SPAWN = {i: scene.item_world_pose(i) for i in sorted(scene.items)}
art = robot.articulation
ndof = len(art.dof_names)


def q_mul(p, q):
    return wp_grasp._quat_multiply(np.asarray(p, float), np.asarray(q, float))


def reset(perturb_seed):
    """Pipes back to their spawn poses (plus the seeded offsets), arm home."""
    robot.release_object()
    offsets = {}
    rng = np.random.default_rng(perturb_seed) if perturb_seed is not None else None
    for item_id in sorted(scene.items):
        p, q = SPAWN[item_id][0].copy(), SPAWN[item_id][1].copy()
        if rng is not None:                       # identical draws to mujoco/wisepack_mj.py perturb_items
            r = 0.005 * math.sqrt(rng.uniform()); th = rng.uniform(0, 2 * math.pi); yaw = math.radians(rng.uniform(-5.0, 5.0))
            p[0] += r * math.cos(th); p[1] += r * math.sin(th)
            q = q_mul([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], q)
            offsets[item_id] = {"dx_mm": 1000 * r * math.cos(th), "dy_mm": 1000 * r * math.sin(th), "yaw_deg": math.degrees(yaw)}
        body = scene.items[item_id]
        body.set_world_poses(positions=np.array([p]), orientations=np.array([q]))
        body.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
        scene.wake_item(item_id)
    art.set_dof_velocities(np.zeros((1, ndof)))
    robot.command_home()
    gi = robot._gripper_indices
    if gi:
        art.set_dof_positions(np.array([list(ctx["profile"].open_gripper_positions)], dtype=float), dof_indices=gi)
    return offsets


def strict(cmd):
    pos, quat = scene.item_world_pose(cmd.item_id)
    lin, ang = scene.item_velocities(cmd.item_id)
    ox, oy, oz = layout.container_origin_for(cmd.container_id)
    ix, iy, iz = (mm_to_m(float(cmd.container_inner_mm[k])) for k in ("x", "y", "z"))
    inside = (ox <= pos[0] <= ox + ix) and (oy <= pos[1] <= oy + iy)
    below = oz <= pos[2] <= oz + iz
    slow = float(np.linalg.norm(lin)) < motion.linear_velocity_threshold and float(np.linalg.norm(ang)) < motion.angular_velocity_threshold
    return {"inside_footprint": bool(inside), "below_rim": bool(below), "at_rest": bool(slow), "success": bool(inside and below and slow),
            "speed_mps": float(np.linalg.norm(lin)), "spin_radps": float(np.linalg.norm(ang)),
            "position_m": [float(v) for v in pos], "quat_wxyz": [float(v) for v in quat]}


def episode(perturb_seed, record=False):
    offsets = reset(perturb_seed)
    done = {}
    seq = PlacementSequence(scene=scene, layout=layout, motion=motion, physics_dt=1.0 / 60.0,
                            on_state=lambda *x, **k: None, on_done=lambda item, outcome: done.update(item=item, outcome=outcome))
    seq.attach_robot(robot)
    frames = 0
    for _ in range(120):
        step(); frames += 1
    start = {i: scene.item_world_pose(i) for i in scene.items}
    rec = {k: [] for k in ("targets", "q", "hand", "items", "weld", "state")}
    results = []
    t_wall, t_cpu = time.perf_counter(), time.process_time()
    for cmd in commands:
        done.clear()
        f0, w0, c0 = frames, time.perf_counter(), time.process_time()
        states, dropped, grasp = {}, None, {}
        if not seq.begin(cmd):
            results.append({"item_id": cmd.item_id, "success": False, "wisepack_ok": False, "settled": False, "reasons": ["refused"],
                            "position_error_mm": None, "axis_error_deg": None, "frames": 0, "sim_s": 0, "wall_s": 0, "cpu_s": 0, "dropped": None,
                            "at_rest": False, "inside_footprint": False})
            continue
        while not done and frames - f0 < 20000:
            seq.step()
            st = seq.state.value
            states[st] = states.get(st, 0) + 1
            if record:
                rec["targets"].append(np.asarray(art.get_dof_position_targets().numpy()[0], float))
                rec["weld"].append(1.0 if (robot.holding and a.grip == "weld") else 0.0)
                rec["state"].append(st)
            step(); frames += 1
            if record:
                rec["q"].append(robot.get_joint_state())
                hp, hq = robot.get_tcp_pose()
                rec["hand"].append(np.concatenate([hp, hq]))
                rec["items"].append(np.concatenate([np.concatenate(scene.item_world_pose(i)) for i in sorted(scene.items)]))
            if robot.holding and dropped is None:
                hp, hq = robot.get_tcp_pose()
                ip = scene.item_world_pose(cmd.item_id)[0]
                slip = float(np.linalg.norm(wp_grasp._quat_rotate(wp_grasp._quat_conjugate(hq), ip - hp) - robot.held_offset_m))
                if slip > 0.05:
                    dropped = {"frame": frames - f0, "state": st, "slip_m": slip}
        o = done.get("outcome")
        tgt, _ = pose_to_world(cmd.target_pose, layout)
        results.append({"item_id": cmd.item_id, "sequence_index": cmd.sequence_index,
                        "wisepack_ok": bool(o.ok) if o else False, "settled": bool(o.settled) if o else False,
                        "timed_out": bool(o.timed_out) if o else False,
                        "position_error_mm": o.position_error_mm if o else None, "axis_error_deg": o.axis_error_deg if o else None,
                        "reasons": list(o.reasons) if o else ["no outcome within 20000 frames"],
                        "target_world_m": [float(v) for v in tgt], "frames": frames - f0, "sim_s": (frames - f0) / 60.0,
                        "wall_s": time.perf_counter() - w0, "cpu_s": time.process_time() - c0,
                        "frames_per_state": states, "dropped": dropped, **strict(cmd)})
    out = {"robot": a.robot, "grip": a.grip, "count": a.count, "perturb_seed": perturb_seed, "offsets": offsets, "stepping": a.stepping,
           "items": results, "n_success": sum(r["success"] for r in results), "frames": frames,
           "pick_wall_s": time.perf_counter() - t_wall, "pick_cpu_s": time.process_time() - t_cpu,
           "start_poses": {i: {"position_m": [float(v) for v in p[0]], "quat_wxyz": [float(v) for v in p[1]]} for i, p in start.items()},
           "final_poses": {i: {"position_m": [float(v) for v in scene.item_world_pose(i)[0]],
                               "quat_wxyz": [float(v) for v in scene.item_world_pose(i)[1]]} for i in scene.items}}
    return out, rec


import contextlib, io
t0 = time.time()
sink = io.StringIO()
with contextlib.redirect_stdout(sink):
    nominal, rec = episode(None, record=a.record)
    seeded = [episode(s)[0] for s in range(a.seeds)]
    reps = [episode(a.repeat_seed)[0] for _ in range(a.repeats)]
items = [it for r in seeded for it in r["items"]]
perr = [it["position_error_mm"] for it in items if it["position_error_mm"] is not None]
aerr = [it["axis_error_deg"] for it in items if it["axis_error_deg"] is not None]
keys = sorted(reps[0]["final_poses"]) if reps else []
P = np.array([[r["final_poses"][k]["position_m"] for k in keys] for r in reps]) if reps else np.zeros((1, 1, 3))
pct = lambda v, q: float(np.percentile(v, q)) if len(v) else None
summary = {
    "variant": f"{a.grip} grip, WISEPACK PlacementSequence in Isaac Sim (CPU PhysX, 1/60 s), stepping={a.stepping}",
    "pipes_per_run": a.count, "runs": len(seeded),
    "success_pipes": int(sum(it["success"] for it in items)), "attempted_pipes": len(items),
    "success_rate": float(np.mean([it["success"] for it in items])) if items else None,
    "runs_all_pipes_ok": int(sum(r["n_success"] == len(r["items"]) for r in seeded)),
    "wisepack_ok_pipes": int(sum(it["wisepack_ok"] for it in items)), "settled_pipes": int(sum(it["settled"] for it in items)),
    "nominal_run_success": f"{nominal['n_success']}/{len(nominal['items'])}",
    "position_error_mm": {"median": pct(perr, 50), "p10": pct(perr, 10), "p90": pct(perr, 90), "max": pct(perr, 100)},
    "axis_error_deg": {"median": pct(aerr, 50), "p10": pct(aerr, 10), "p90": pct(aerr, 90), "max": pct(aerr, 100)},
    "sim_s_per_pick": {"median": pct([it["sim_s"] for it in items], 50), "min": pct([it["sim_s"] for it in items], 0), "max": pct([it["sim_s"] for it in items], 100)},
    "wall_s_per_pick": {"median": pct([it["wall_s"] for it in items], 50), "min": pct([it["wall_s"] for it in items], 0), "max": pct([it["wall_s"] for it in items], 100)},
    "cpu_s_per_pick_all_threads": {"median": pct([it["cpu_s"] for it in items], 50)},
    "failure_reasons": sorted({(it["reasons"][0][:90] if it["reasons"] else ("not at rest" if not it["at_rest"] else "outside bin or above rim")) for it in items if not it["success"]}),
    "success_by_item": {i: f"{sum(it['success'] for it in items if it['item_id'] == i)}/{sum(1 for it in items if it['item_id'] == i)}" for i in sorted({it['item_id'] for it in items})},
    "dropped_pipes": int(sum(1 for it in items if it.get("dropped"))),
    "reproducibility": {"seed": a.repeat_seed, "repeats": a.repeats,
                        "max_final_position_spread_mm": float(1000 * np.max(P.max(0) - P.min(0))), "bitwise_identical": bool(np.all(P == P[0])) if reps else None},
    "wall_s_total": time.time() - t0,
}
tag = a.tag or f"{a.grip}_{a.count}pipes_{a.stepping}"
base = os.path.abspath(a.out)[:-5] if a.out.endswith(".json") else os.path.join(C.EXP, "results", "raw", f"isaac_manip_{a.robot}_{tag}")
json.dump({"summary": summary, "nominal": nominal, "seeded": seeded, "repeats": reps}, open(base + ".json", "w"), indent=1)
if a.record:
    np.savez_compressed(base + "_trajectory.npz", targets=np.array(rec["targets"]), q=np.array(rec["q"]), hand=np.array(rec["hand"]),
                        items=np.array(rec["items"]), weld=np.array(rec["weld"]), state=np.array(rec["state"]),
                        dof_names=np.array(list(art.dof_names)), item_ids=np.array(sorted(scene.items)), dt=1.0 / 60.0)
print("[isaac-manip] " + json.dumps(summary))
print("[isaac-manip] log tail:", sink.getvalue()[-1200:])
app.close()

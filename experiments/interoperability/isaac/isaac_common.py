"""Shared start-up for the Isaac Sim experiment scripts (run with Isaac's python.sh).

Builds the WISEPACK cell exactly as scripts/export_workcell.py does, from the
WISEPACK copy, without ROS, streaming or capture.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(HERE)
WISEPACK = os.path.join(EXP, "third_party", "wisepack")
for pkg in ("wisepack_core", "wisepack_bringup"):
    sys.path.insert(0, os.path.join(WISEPACK, "wisepack_ws", "src", pkg))
sys.path.insert(0, WISEPACK)
os.environ.setdefault("WISEPACK_ISAAC_OBJECT_MARKERS", "0")


def start(headless=True, device=None):
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": headless, "renderer": "RaytracedLighting"})
    return app


def build(app, robot_id="panda", preset="isaac_cylinders_smoke", seed=42, with_robot=True, device="cpu", parts=""):
    from isaacsim.core.simulation_manager import SimulationManager
    from wisepack_core.generator import build_scenario
    from wisepack_core.isaac_transform import layout_for_robot
    from wisepack_core.robots import load_registry
    from wisepack_core.workcell import load_workcell
    from simulators.isaac.adapters import build_adapter
    from simulators.isaac.config import MotionConfig, PhysicsConfig
    from simulators.isaac.scene import WisepackScene
    profile = load_registry().resolve(explicit=robot_id.split("_")[0])
    physics, motion = PhysicsConfig(device=device), MotionConfig()
    layout = layout_for_robot(profile)
    scenario = build_scenario(preset, seed=seed)
    if parts:                                   # items are given parts (scripts/parts_scenario.py), not the preset's pipes
        sys.path.insert(0, os.path.join(EXP, "scripts"))
        from parts_scenario import scenario_from_parts
        scenario = scenario_from_parts(parts, preset, seed)
    SimulationManager.set_physics_sim_device(physics.device)
    app.update()
    allowed = int(getattr(scenario, "max_containers", 2) or 2)
    container_ids = [f"CNT-{n:02d}" for n in range(1, max(1, min(allowed, 2)) + 1)]
    if robot_id.endswith("_1bin"):          # REHEARSE reference cell: the one container WISEPACK uses
        container_ids = container_ids[:1]
    scene = WisepackScene(layout, physics)
    scene.build(scenario, container_ids)
    scene.add_frame_markers(load_workcell())
    robot = None
    if with_robot:
        robot = build_adapter(profile)
        robot.load(base_position=[0.0, 0.0, layout.table_top_z_m], base_orientation=[1.0, 0.0, 0.0, 0.0])
    app.update()
    return dict(profile=profile, physics=physics, motion=motion, layout=layout, scenario=scenario,
                scene=scene, robot=robot, container_ids=container_ids)

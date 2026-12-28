"""Step 1: export the WISEPACK workcell to USD, before physics starts.

Run with Isaac Sim's own interpreter, from anywhere:

    $ISAAC_SIM_ROOT/python.sh scripts/export_workcell.py --robot panda \
        --preset isaac_cylinders_smoke --seed 42

It imports the scene and robot modules from the WISEPACK *copy* under
third_party/wisepack and builds the cell exactly as
simulators/isaac/wisepack_isaac.py::WisepackIsaacApp.build does, minus the ROS
bridge, streaming and capture, which add nothing to the stage. The timeline is
never played, so the saved stage holds the authored state, not a simulated one.

Outputs (in local_assets/<robot>/, because they contain NVIDIA's robot model):
    workcell_isaac.usd      the stage as built (root layer, robot by reference)
    workcell_flat.usda      flattened, self-contained
and, in results/raw/:
    export_manifest_<robot>.json   scenario, layout, robot profile, checksums
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(HERE)
WISEPACK = os.path.join(EXP, "third_party", "wisepack")

parser = argparse.ArgumentParser()
parser.add_argument("--robot", default="panda")
parser.add_argument("--preset", default="isaac_cylinders_smoke")
parser.add_argument("--seed", type=int, default=42)
parser.add_argument("--out", default="")
ARGS = parser.parse_args()

for pkg in ("wisepack_core", "wisepack_bringup"):
    sys.path.insert(0, os.path.join(WISEPACK, "wisepack_ws", "src", pkg))
sys.path.insert(0, WISEPACK)
# The frame markers of a synchronized physical scene are debug geometry; the
# generated scene does not draw them, but keep the switch explicit.
os.environ.setdefault("WISEPACK_ISAAC_OBJECT_MARKERS", "0")

from wisepack_core.robots import load_registry  # noqa: E402

# Cell name: "<robot>" is the Phase 0 cell (two containers, as WISEPACK's scene builder makes it);
# "<robot>_1bin" is the REHEARSE reference cell with the one container the WISEPACK application uses.
PROFILE = load_registry().resolve(explicit=ARGS.robot.split("_")[0])
ONE_BIN = ARGS.robot.endswith("_1bin")
OUT = ARGS.out or os.path.join(EXP, "local_assets", ARGS.robot)
os.makedirs(OUT, exist_ok=True)

t0 = time.time()
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})

import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

from wisepack_core.generator import build_scenario  # noqa: E402
from wisepack_core.isaac_transform import (  # noqa: E402
    layout_for_robot, pose_to_world, source_pose_for)
from wisepack_core.workcell import load_workcell  # noqa: E402

from simulators.isaac.adapters import build_adapter  # noqa: E402
from simulators.isaac.config import MotionConfig, PhysicsConfig  # noqa: E402
from simulators.isaac.scene import WisepackScene  # noqa: E402


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    physics = PhysicsConfig.from_env()
    motion = MotionConfig.from_env()
    layout = layout_for_robot(PROFILE)
    scenario = build_scenario(ARGS.preset, seed=ARGS.seed)
    inner = scenario.container_template.inner_size
    layout.validate(inner, len(scenario.items), clearance_m=motion.container_clearance)

    SimulationManager.set_physics_sim_device(physics.device)
    simulation_app.update()

    allowed = int(getattr(scenario, "max_containers", 2) or 2)
    container_ids = [f"CNT-{n:02d}" for n in range(1, max(1, min(allowed, 2)) + 1)]
    if ONE_BIN:
        container_ids = container_ids[:1]
    scene = WisepackScene(layout, physics)
    scene.build(scenario, container_ids)
    scene.add_frame_markers(load_workcell())

    robot = build_adapter(PROFILE)
    robot.load(base_position=[0.0, 0.0, layout.table_top_z_m],
               base_orientation=[1.0, 0.0, 0.0, 0.0])
    simulation_app.update()

    stage = stage_utils.get_current_stage(backend="usd")
    # Record what WISEPACK sets at run time but does not author on the stage,
    # so the exported file is complete for other simulators: the physics step.
    # (WISEPACK passes physics_dt to its own loop; the stage default is used
    # by Kit.) Nothing is added to the stage here; it goes into the manifest.
    isaac_path = os.path.join(OUT, "workcell_isaac.usd")
    flat_path = os.path.join(OUT, "workcell_flat.usda")
    stage.GetRootLayer().Export(isaac_path)
    stage.Flatten().Export(flat_path)

    items = []
    for index, item in enumerate(scenario.items):
        position, orientation = pose_to_world(
            source_pose_for(None, index, item, layout), layout)
        items.append({
            "item_id": item.item_id, "index": index,
            "length_mm": item.length_mm,
            "outer_diameter_mm": item.outer_diameter_mm,
            "wall_thickness_mm": getattr(item, "wall_thickness_mm", None),
            "weight_kg": item.weight_kg,
            "material": str(getattr(item, "material", "")),
            "geometry_source": item.geometry_source,
            "world_position_m": [float(v) for v in position],
            "world_orientation_wxyz": [float(v) for v in orientation],
        })
    manifest = {
        "preset": ARGS.preset, "seed": ARGS.seed,
        "robot_id": PROFILE.robot_id,
        "robot_asset": getattr(robot, "_resolved_asset", ""),
        "robot_asset_variants": dict(PROFILE.asset_variants or {}),
        "articulation_root_resolved": getattr(robot, "_articulation_root", ""),
        "isaac_version": open(os.path.join(
            os.environ.get("ISAAC_PATH", ""), "VERSION")).read().strip()
        if os.environ.get("ISAAC_PATH") else "",
        "container_ids": container_ids,
        "container_inner_mm": [inner.x, inner.y, inner.z],
        "physics": physics.__dict__, "motion": motion.to_dict(),
        "item_contact_offset_m": WisepackScene.ITEM_CONTACT_OFFSET_M,
        "layout": {k: (list(v) if isinstance(v, tuple) else v)
                   for k, v in layout.__dict__.items()
                   if isinstance(v, (int, float, str, tuple, list, bool))},
        "stage": {
            "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage),
            "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
            "timeline_played": False,
        },
        "items": items,
        "files": {
            "workcell_isaac.usd": {"sha256": sha256(isaac_path),
                                   "bytes": os.path.getsize(isaac_path)},
            "workcell_flat.usda": {"sha256": sha256(flat_path),
                                   "bytes": os.path.getsize(flat_path)},
        },
        "export_wall_s": round(time.time() - t0, 1),
    }
    raw = os.path.join(EXP, "results", "raw")
    os.makedirs(raw, exist_ok=True)
    with open(os.path.join(raw, f"export_manifest_{ARGS.robot}.json"), "w") as f:
        json.dump(manifest, f, indent=2, default=str)
    print(f"[export] wrote {isaac_path} and {flat_path}")
    print(f"[export] manifest: results/raw/export_manifest_{ARGS.robot}.json")
    return 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:  # noqa: BLE001
        import traceback
        traceback.print_exc()
    finally:
        simulation_app.close()
    sys.exit(code)

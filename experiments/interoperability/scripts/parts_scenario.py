"""A WISEPACK scenario whose items are given parts instead of generated pipes.

Used when the items of a skill run are detached parts taken from the facility
model (scripts/build_skill_scene.py in the repository root writes the list).
The container, the permitted axes and everything else come from WISEPACK's
`isaac_cylinders_smoke` preset; only the item list is replaced. Each item keeps
the identifier, diameter, length and mass of its part.

The caller has put the WISEPACK copy on sys.path (mujoco/wisepack_mj.py and
isaac/isaac_common.py both do).
"""
import dataclasses
import json


def item_id_of(prim_name: str) -> str:
    """WISEPACK ids use hyphens, USD prim names underscores (scene.item_path)."""
    return prim_name.replace("_", "-")


def scenario_from_parts(path: str, preset: str = "isaac_cylinders_smoke", seed: int = 42):
    from wisepack_core.generator import build_scenario
    spec = json.load(open(path))
    scenario = build_scenario(preset, seed=seed)
    template = scenario.items[0]
    scenario.items = [dataclasses.replace(
        template, item_id=item_id_of(p["prim_name"]), length_mm=int(round(1000 * p["length_m"])),
        outer_diameter_mm=int(round(2000 * p["radius_m"])), inner_diameter_mm=None, weight_kg=float(p["mass_kg"]))
        for p in spec["parts"]]
    return scenario

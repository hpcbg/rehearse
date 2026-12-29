"""From the facility plan to a robot skill and back: one work package.

    python scripts/run_work_package.py --list                                  # areas where dismantling is under way
    python scripts/run_work_package.py --area npp_036                          # select, build the skill scenes, simulate in MuJoCo, update the state
    ISAAC=/path/to/isaac-sim/python.sh python scripts/run_work_package.py --area npp_036 --simulator isaac

Steps:
  1. facility level: read the inventory of one dismantling stage and list the areas being dismantled;
  2. work area: take the detached parts of one area that a compact arm may handle and check each against
     the assumed limits of the arm (payload, gripper opening);
  3. skill scenes: for every four selected parts, scripts/build_skill_scene.py reads the parts from the
     facility USD (identifier, metadata, the cylinder of the asset model, estimated mass) and puts them
     into the one-container reference cell: a USD layer, and its MJCF made with Newton;
  4. robot skill: the WISEPACK pick-and-place controller handles these parts. In MuJoCo it runs on the
     converted scene. In Isaac Sim the WISEPACK scene builder creates the parts from the same list;
  5. facility state: a part becomes "packaged" only if the unperturbed run placed that part in the
     container. A USD layer over the stage and the matching inventory are written.

Work package 001 of area npp_036 was made with an earlier version of this script that let the cell's own
four pipes stand in for the selected parts. Its files are kept; new packages get a new number.
"""
import argparse, collections, json, os, subprocess, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, Sdf, Usd, UsdGeom
from usdkit import ROOT, estimated_mass_kg

PAYLOAD_KG, GRIPPER_OPENING_M = 3.0, 0.08        # assumed limits of a Franka Panda class arm
TUBES_PER_RUN = 4
SKILL_TYPES = ("cut_small_tube", "cut_tube")
EXP = os.path.join(ROOT, "experiments", "interoperability")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", default="npp")
    ap.add_argument("--stage-name", default="stage_2_primary_circuit")
    ap.add_argument("--area", default="")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--simulator", choices=("mujoco", "isaac"), default="mujoco")
    ap.add_argument("--number", type=int, default=2, help="number of the work package (001 is the kept first version)")
    ap.add_argument("--seeds", type=int, default=5, help="additional runs per batch with perturbed start poses (reported, they do not change the state)")
    ap.add_argument("--rebuild", action="store_true", help="build the skill scenes again even if they exist")
    a = ap.parse_args()
    inv_path = os.path.join(ROOT, "results", a.output, f"{a.stage_name}-inventory.json")
    inv = json.load(open(inv_path))
    objs = inv["objects"]
    catalog = {c["name"]: c for c in json.load(open(os.path.join(ROOT, "assets", "catalog.json")))["assets"]}

    # 1. facility level
    plan = []
    for ar in inv["areas"]:
        if ar.get("state") != "dismantling_in_progress":
            continue
        mine = [o for o in objs if o["area_id"] == ar["id"]]
        st = collections.Counter(o["state"] for o in mine if o.get("origin") == "plant")
        plan.append({"area": ar["id"], "name": ar["name"], "plant_items": sum(st.values()), "removed": st.get("removed", 0),
                     "detached_parts_for_compact_arms": sum(1 for o in mine if o.get("handling") == "compact_arm" and o["state"] == "segmented"),
                     "compact_arms": sum(1 for o in mine if o["asset_type"] == "compact_manipulator"),
                     "packaging_cell": any(w["area_id"] == ar["id"] for w in inv.get("workcells", []))})
    if a.list or not a.area:
        print(json.dumps({"stage": a.stage_name, "areas_in_dismantling": plan}, indent=1))
        return

    # 2. work area
    area = next(p for p in plan if p["area"] == a.area)
    parts = [o for o in objs if o["area_id"] == a.area and o.get("handling") == "compact_arm" and o["state"] == "segmented"]
    checks, selected = [], []
    for o in parts:
        sx, sy, sz = catalog[o["asset_name"]]["size_m"]
        mass, grip = estimated_mass_kg(catalog[o["asset_name"]]), round(min(sx, sy, sz), 3)
        ok_arm = mass <= PAYLOAD_KG and grip <= GRIPPER_OPENING_M
        skill = o["asset_type"] in SKILL_TYPES
        checks.append({"id": o["id"], "asset": o["asset_name"], "derived_from": o.get("derivedFrom"), "estimated_mass_kg": mass, "smallest_dimension_m": grip,
                       "within_arm_limits": ok_arm, "skill_available": skill})
        if ok_arm and skill:
            selected.append(o)
    container = next((o for o in objs if o["area_id"] == a.area and o["category"] == "containers" and o["asset_name"].startswith("container_lidded")), None)
    if not selected or container is None:
        sys.exit("nothing to do: no selected part or no receiving container in this area")
    batches = [selected[i:i + TUBES_PER_RUN] for i in range(0, len(selected), TUBES_PER_RUN)]
    wp0 = f"wp_{a.area}_{a.number:03d}"
    wp = f"{wp0}_{a.simulator}"
    stage_dir = os.path.join(ROOT, "scenes", a.output, a.stage_name)
    raw_dir = os.path.join(ROOT, "results", a.output, "raw")
    os.makedirs(raw_dir, exist_ok=True)

    # 3. skill scenes with the selected parts, 4. robot skill
    import build_skill_scene
    outcome, placed, scenes, raws = [], [], [], []
    for k, batch in enumerate(batches, 1):
        base = os.path.join(stage_dir, "skill", wp0, f"batch_{k}")
        if a.rebuild or not os.path.exists(base + ".xml"):
            build_skill_scene.build(os.path.join(stage_dir, "facility.usda"), [o["id"] for o in batch], base)
        spec = json.load(open(base + ".json"))
        raw = os.path.join(raw_dir, f"work_package_{wp}_batch_{k}.json")
        common = ["--robot", "panda_1bin", "--grip", "weld", "--count", str(len(batch)), "--seeds", str(a.seeds), "--repeats", "2", "--parts", base + ".json", "--out", raw]
        if a.simulator == "mujoco":
            subprocess.run([sys.executable, "mujoco/run_manipulation.py", *common, "--xml", base + ".xml", "--name-map", base + ".name_map.json"],
                           cwd=EXP, check=True, stdout=subprocess.DEVNULL)
        else:
            isaac = os.environ.get("ISAAC") or sys.exit("set ISAAC to Isaac Sim's python.sh")
            env = {k_: v for k_, v in os.environ.items() if k_ not in ("PYTHONPATH", "ROS_DISTRO", "AMENT_PREFIX_PATH")}
            subprocess.run([isaac, "isaac/run_manipulation.py", *common], cwd=EXP, check=True, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        res = json.load(open(raw))
        nominal = {it["item_id"]: it for it in res["nominal"]["items"]}
        seeded = collections.defaultdict(list)
        for r in res["seeded"]:
            for it in r["items"]:
                seeded[it["item_id"]].append(bool(it["success"]))
        model = res["nominal"].get("item_model", {})
        for o, part in zip(batch, spec["parts"]):
            item = part["prim_name"].replace("_", "-")
            it = nominal.get(item)
            ok = bool(it and it["success"])
            outcome.append({"id": o["id"], "batch": k, "asset": part["asset"], "radius_m": part["radius_m"], "length_m": part["length_m"], "mass_kg": part["mass_kg"],
                            "simulated_body": model.get(item), "planned": it is not None, "success": ok,
                            "position_error_mm": it.get("position_error_mm") if it else None,
                            "reason_if_not": None if ok else ("the packing plan has no place for it in the container" if it is None else (it["reasons"][0] if it["reasons"] else "not at rest in the container")),
                            "perturbed_runs_ok": f"{sum(seeded[item])}/{len(seeded[item])}"})
            if ok:
                placed.append(o)
        scenes.append({k_: spec[k_] for k_ in ("usd", "mjcf")})
        raws.append({"file": os.path.relpath(raw, ROOT), **{k_: res["summary"].get(k_) for k_ in ("variant", "nominal_run_success", "success_pipes", "attempted_pipes", "timestep_s", "reproducibility")}})

    # 5. facility state
    layer_path = os.path.join(stage_dir, "updates", f"{wp}.usda")
    os.makedirs(os.path.dirname(layer_path), exist_ok=True)
    if os.path.exists(layer_path):
        os.remove(layer_path)
    layer = Sdf.Layer.CreateNew(layer_path)
    layer.subLayerPaths.append("../facility.usda")
    stage = Usd.Stage.Open(layer)
    by_id = {p.GetAttribute("rehearse:id").Get(): p for p in Usd.PrimRange(stage.GetPrimAtPath(f"/Facility/Areas/{a.area}"))
             if p.GetAttribute("rehearse:id").IsValid()}
    cpos = Gf.Vec3d(*UsdGeom.Xformable(by_id[container["id"]]).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())
    area_pos = Gf.Vec3d(*UsdGeom.Xformable(stage.GetPrimAtPath(f"/Facility/Areas/{a.area}")).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())
    for i, o in enumerate(placed):
        p = by_id[o["id"]]
        p.GetAttribute("rehearse:state").Set("packaged")
        p.CreateAttribute("rehearse:containerId", Sdf.ValueTypeNames.String).Set(container["id"])
        p.CreateAttribute("rehearse:workPackage", Sdf.ValueTypeNames.String).Set(wp)
        pos = cpos - area_pos + Gf.Vec3d(-0.3 + 0.12 * (i % 6), -0.2 + 0.2 * ((i // 6) % 3), 0.25 + 0.06 * (i // 18))     # laid in the receiving container
        p.GetAttribute("xformOp:translate").Set(pos)
        o.update(state="packaged", container_id=container["id"], work_package=wp, position_m=[round(v, 3) for v in (pos + area_pos)])
    stage.GetRootLayer().Save()
    after = os.path.join(ROOT, "results", a.output, f"{a.stage_name}-after-{wp}-inventory.json")
    json.dump({**inv, "state_layer": os.path.relpath(layer_path, ROOT), "work_package": wp}, open(after, "w"), indent=1)
    record = {
        "work_package": wp, "stage": a.stage_name, "area": area, "simulator": a.simulator,
        "limits_assumed": {"payload_kg": PAYLOAD_KG, "gripper_opening_m": GRIPPER_OPENING_M, "mass_estimate": "bounding box volume x an assumed effective density (scripts/usdkit.py)"},
        "assumptions": ["The parts in the skill scene are the selected facility parts: identifier, radius and length of the asset's cylinder, estimated mass.",
                        "Friction is the item material of the reference cell; the facility model carries none. Tubes are solid cylinders for collision.",
                        "Each batch starts with an empty container in the skill cell; the receiving container of the area takes the result.",
                        "Only straight tubes have a skill. Other detached parts stay segmented.",
                        "A part becomes packaged only if the unperturbed run placed that part at rest inside the container.",
                        "Cutting is not simulated: the parts are already detached in this dismantling stage."],
        "detached_parts_in_area": len(parts), "checks": checks, "selected": len(selected), "batches": len(batches), "parts_per_batch": TUBES_PER_RUN,
        "skill_scenes": scenes, "skill_results": raws,
        "outcome": outcome, "packaged": len(placed), "left_segmented": len(parts) - len(placed), "receiving_container": container["id"],
        "state_layer": os.path.relpath(layer_path, ROOT), "inventory_after": os.path.relpath(after, ROOT),
    }
    rec_path = os.path.join(ROOT, "results", a.output, "work-packages", f"{wp}.json")
    os.makedirs(os.path.dirname(rec_path), exist_ok=True)
    json.dump(record, open(rec_path, "w"), indent=1)
    print(json.dumps({k: record[k] for k in ("work_package", "detached_parts_in_area", "selected", "batches", "packaged", "left_segmented", "state_layer", "inventory_after")}, indent=1))
    print("record", os.path.relpath(rec_path, ROOT))


if __name__ == "__main__":
    main()

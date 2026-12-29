"""Checks of the nuclear decommissioning reference facility. Run after

    python scripts/build_assets.py && python scripts/build_facility.py --config configs/npp.yaml
    python tests/test_npp.py        (or: pytest tests)
"""
import collections, hashlib, json, os, subprocess, sys

import yaml
from pxr import Usd, UsdGeom, UsdPhysics

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
J = lambda p: json.load(open(os.path.join(ROOT, p)))
CFG = yaml.safe_load(open(os.path.join(ROOT, "configs/npp.yaml")))
STAGES = list(CFG["stages"])
INV = {s: J(f"results/npp/{s}-inventory.json") for s in STAGES}
CAT = {a["name"]: a for a in J("assets/catalog.json")["assets"]}
sys.path.insert(0, os.path.join(ROOT, "scripts"))
from usdkit import estimated_mass_kg  # noqa: E402

ARM_PAYLOAD_KG, ARM_REACH_M, GRIPPER_OPENING_M = 3.0, 0.855, 0.08


def test_three_stages_of_one_project():
    assert len(STAGES) == 3
    for s in STAGES:
        inv = INV[s]
        assert [a["id"] for a in inv["areas"]] == [a["id"] for a in CFG["areas"]] and len(inv["areas"]) >= 50
        assert os.path.exists(os.path.join(ROOT, f"scenes/npp/{s}/facility.usda"))
        ids = [o["id"] for o in inv["objects"]]
        assert len(ids) == len(set(ids)) > 14000
    states = lambda s: collections.Counter(o["state"] for o in INV[s]["objects"])
    assert states(STAGES[0])["removed"] == 0
    assert 0 < states(STAGES[1])["removed"] < states(STAGES[2])["removed"]
    assert {"inactive", "awaiting_dismantling", "removed", "segmented", "awaiting_transport", "packaged", "installed"} <= set(states(STAGES[2]))
    assert {a["state"] for a in INV[STAGES[2]]["areas"]} == {"inactive", "awaiting_dismantling", "dismantling_in_progress", "cleared_area"}


def test_plant_components_keep_their_identity_across_stages():
    plant = {s: {o["id"]: o for o in INV[s]["objects"] if o.get("origin") != "project"} for s in STAGES}
    base = plant[STAGES[0]]
    for s in STAGES[1:]:
        assert set(plant[s]) == set(base)
        for i, o in plant[s].items():
            assert o["asset_name"] == base[i]["asset_name"] and o["area_id"] == base[i]["area_id"]
            if o["mobility"] == "fixed" and o["asset_type"] != "bridge_crane_heavy":
                assert o["position_m"] == base[i]["position_m"], i
    assert all("_t" in o["id"] or o["id"].startswith("robot_") for o in INV[STAGES[2]]["objects"] if o.get("origin") == "project")


def test_inventory_entries_are_real_prims_and_removed_ones_are_inactive():
    for s in STAGES:
        r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts/export_inventory.py"), "--stage", f"scenes/npp/{s}/facility.usda",
                            "--inventory", f"results/npp/{s}-inventory.json", "--json", f"results/npp/{s}-inventory-from-usd.json"], capture_output=True, text=True)
        assert r.returncode == 0, r.stdout[-600:] + r.stderr[-600:]
        out = json.loads(r.stdout.strip().splitlines()[-1])
        present = [o for o in INV[s]["objects"] if o["state"] != "removed"]
        assert out["matches_generator_inventory"] and out["objects"] == len(present)          # a removed component is an inactive prim: not traversed
    st = Usd.Stage.Open(os.path.join(ROOT, f"scenes/npp/{STAGES[2]}/facility.usda"), Usd.Stage.LoadNone)
    removed = {o["id"] for o in INV[STAGES[2]]["objects"] if o["state"] == "removed"}
    found = 0
    for p in Usd.PrimRange.Stage(st, Usd.PrimAllPrimsPredicate):
        a = p.GetAttribute("rehearse:id")
        if a.IsValid() and a.Get() in removed:
            assert not p.IsActive() and p.GetAttribute("rehearse:state").Get() == "removed"
            found += 1
    assert found == len(removed)                                                                # the record of what stood there is kept


def test_plain_usd_views_and_selective_physics():
    st = Usd.Stage.Open(os.path.join(ROOT, f"scenes/npp/{STAGES[2]}/facility.usda"), Usd.Stage.LoadNone)
    root = st.GetDefaultPrim()
    assert UsdGeom.GetStageUpAxis(st) == "Z" and abs(UsdGeom.GetStageMetersPerUnit(st) - 1.0) < 1e-9
    assert set(root.GetVariantSet("view").GetVariantNames()) == {"full", "cutaway", "section"}
    assert len(root.GetChild("Buildings").GetChildren()) == len(CFG["buildings"])
    assert [p.GetName() for p in root.GetChild("Cameras").GetChildren()] == list(CFG["cameras"])
    bodies = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    assert bodies and all("Workcells" in str(p.GetPath()) for p in bodies)                     # only the pipes of the packaging cells are dynamic
    for f in sorted(os.listdir(os.path.join(ROOT, f"scenes/npp/{STAGES[2]}/areas"))):
        text = open(os.path.join(ROOT, f"scenes/npp/{STAGES[2]}/areas", f)).read()
        for word in ("Physx", "physx", "omni:", "isaac:", "mjc:", "newton:"):
            assert word not in text, (f, word)


def test_reference_workcell_is_the_one_container_cell():
    st = Usd.Stage.Open(os.path.join(ROOT, f"scenes/npp/{STAGES[2]}/facility.usda"), Usd.Stage.LoadNone)
    cells = st.GetPrimAtPath("/Facility/Workcells").GetChildren()
    assert len(cells) == 2
    for c in cells:
        assert [p.GetName() for p in c.GetPrimAtPath("Cell/Containers").GetChildren()] == ["CNT_01"]
    st0 = Usd.Stage.Open(os.path.join(ROOT, f"scenes/npp/{STAGES[0]}/facility.usda"), Usd.Stage.LoadNone)
    assert not st0.GetPrimAtPath("/Facility/Workcells").GetChildren()                          # no packaging cell before dismantling starts


def test_compact_arms_only_handle_what_they_can_lift():
    """Reach, payload and grip assumptions of the compact arms (docs/intervention-area.md)."""
    objs = INV[STAGES[2]]["objects"]
    parts = [o for o in objs if o.get("handling") == "compact_arm"]
    assert len(parts) > 100
    for o in parts:
        sx, sy, sz = CAT[o["asset_name"]]["size_m"]
        assert estimated_mass_kg(CAT[o["asset_name"]]) <= ARM_PAYLOAD_KG and min(sx, sy, sz) <= GRIPPER_OPENING_M, o["id"]
    heavy = [o for o in objs if o["asset_type"] in ("steam_generator", "reactor_vessel", "coolant_pump", "turbine_casing", "shield_slab")]
    assert heavy and all(o.get("handling") in ("crane", None) and o.get("handling") != "compact_arm" for o in heavy)
    area = "npp_036"
    mine = [o for o in objs if o["area_id"] == area]
    panda = next(o for o in mine if o["asset_name"] == "franka_panda")
    bin_ = next(o for o in mine if o["asset_name"] == "parts_bin_open")
    tools = next(o for o in mine if o["asset_name"] == "tool_stand_interchangeable")
    dist = lambda o: ((o["position_m"][0] - panda["position_m"][0]) ** 2 + (o["position_m"][1] - panda["position_m"][1]) ** 2) ** 0.5
    assert dist(bin_) <= ARM_REACH_M and dist(tools) <= ARM_REACH_M + 0.1
    pipes = [o for o in mine if o.get("origin") == "plant" and o["asset_type"] == "small_bore_pipe" and abs(o["yaw_deg"] or 0) < 1 and o["position_m"][2] < 2.0
             and abs(o["position_m"][1] - panda["position_m"][1]) < 1.0]
    assert pipes and min(abs(o["position_m"][1] - panda["position_m"][1]) for o in pipes) <= ARM_REACH_M      # the frame is within reach of position A
    derived = [o for o in mine if o.get("derivedFrom")]
    removed = {o["id"] for o in mine if o["state"] == "removed"}
    assert derived and all(o["derivedFrom"] in removed for o in derived)                         # every detached part comes from a removed component


def test_intervention_area_can_be_extracted_with_physics():
    out = "local_assets/bench/test_npp_036.usda"
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts/activate_area_physics.py"), "--areas-dir", f"scenes/npp/{STAGES[2]}/areas", "--area", "npp_036",
                        "--handling", "compact_arm", "--out", out], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-600:]
    st = Usd.Stage.Open(os.path.join(ROOT, out), Usd.Stage.LoadNone)
    bodies = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    assert len(bodies) == json.loads(r.stdout.strip().splitlines()[-1])["dynamic_bodies"] >= 20
    assert all(p.GetAttribute("rehearse:handling").Get() == "compact_arm" and UsdPhysics.MassAPI(p).GetMassAttr().Get() <= ARM_PAYLOAD_KG for p in bodies)
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts/export_area_flat.py"), "--stage", out, "--out", "local_assets/bench/test_npp_036_flat.usda"],
                       capture_output=True, text=True)
    assert r.returncode == 0 and json.loads(r.stdout.strip().splitlines()[-1])["dynamic_bodies"] == len(bodies)


def test_work_package_updates_the_facility_state():
    recs = sorted(f for f in os.listdir(os.path.join(ROOT, "results/npp/work-packages")) if f.endswith(".json"))
    assert recs, "run scripts/run_work_package.py --area npp_036 first"
    for f in recs:
        rec = J(f"results/npp/work-packages/{f}")
        after = {o["id"]: o for o in J(rec["inventory_after"])["objects"]}
        before = {o["id"]: o for o in INV[rec["stage"]]["objects"]}
        ok = [o["id"] for o in rec["outcome"] if o["success"]]
        assert rec["packaged"] == len(ok) and rec["packaged"] + rec["left_segmented"] == rec["detached_parts_in_area"]
        assert all(c["estimated_mass_kg"] <= ARM_PAYLOAD_KG for c in rec["checks"] if c["within_arm_limits"])
        st = Usd.Stage.Open(os.path.join(ROOT, rec["state_layer"]), Usd.Stage.LoadNone)
        prims = {p.GetAttribute("rehearse:id").Get(): p for p in st.Traverse() if p.GetAttribute("rehearse:id").IsValid()}
        for i in ok:
            assert before[i]["state"] == "segmented" and after[i]["state"] == "packaged"
            assert prims[i].GetAttribute("rehearse:state").Get() == "packaged" and prims[i].GetAttribute("rehearse:containerId").Get() == rec["receiving_container"]
        changed = [i for i in after if after[i]["state"] != before[i]["state"]]
        assert sorted(changed) == sorted(ok)                                                     # nothing else changed


def test_skill_scenes_hold_the_selected_facility_parts():
    """Work packages after 001: the skill scene of each batch holds the parts selected in the facility, with their own
    identifier, cylinder and mass, and only parts whose own run succeeded are packaged."""
    from usdkit import estimated_mass_kg
    catalog = {c["name"]: c for c in J("assets/catalog.json")["assets"]}
    recs = [J(f"results/npp/work-packages/{f}") for f in sorted(os.listdir(os.path.join(ROOT, "results/npp/work-packages"))) if f.endswith(".json")]
    recs = [r for r in recs if r.get("skill_scenes")]
    assert recs, "run scripts/run_work_package.py --area npp_036 first"
    for rec in recs:
        fac = Usd.Stage.Open(os.path.join(ROOT, "scenes/npp", rec["stage"], "facility.usda"))
        src = {p.GetAttribute("rehearse:id").Get(): p for p in fac.Traverse() if p.GetAttribute("rehearse:id").IsValid()}
        seen = []
        for sc in rec["skill_scenes"]:
            spec = J(sc["usd"][:-5] + ".json")
            st = Usd.Stage.Open(os.path.join(ROOT, sc["usd"]))
            items = [p for p in st.GetPrimAtPath("/World/Items").GetChildren() if p.IsActive()]
            assert [p.GetName() for p in items] == [q["id"] for q in spec["parts"]]                     # the cell's own pipes are gone
            mj = open(os.path.join(ROOT, sc["mjcf"])).read()
            for p, q in zip(items, spec["parts"]):
                f = src[q["id"]]
                assert str(f.GetPath()) == q["source_prim"] and f.GetAttribute("rehearse:assetName").Get() == q["asset"] == p.GetAttribute("rehearse:assetName").Get()
                asset = Usd.Stage.Open(os.path.join(ROOT, catalog[q["asset"]]["file"]))
                cyl = UsdGeom.Cylinder(asset.GetPrimAtPath("/Asset/Geometry").GetChildren()[0])
                assert abs(p.GetAttribute("radius").Get() - cyl.GetRadiusAttr().Get()) < 1e-9 and abs(p.GetAttribute("height").Get() - cyl.GetHeightAttr().Get()) < 1e-9
                assert abs(p.GetAttribute("physics:mass").Get() - estimated_mass_kg(catalog[q["asset"]])) < 1e-6
                assert p.GetAttribute("rehearse:derivedFrom").Get() == f.GetAttribute("rehearse:derivedFrom").Get()
                assert not any("Physx" in t for t in p.GetAppliedSchemas())
                assert f'name="_World_Items_{q["id"]}"' in mj and f'size="{cyl.GetRadiusAttr().Get():g} {cyl.GetHeightAttr().Get() / 2:g}"' in mj
                seen.append(q["id"])
        out = {o["id"]: o for o in rec["outcome"]}
        assert sorted(seen) == sorted(out)
        for o in rec["outcome"]:
            body = o["simulated_body"]
            if body:                                                                                   # MuJoCo reports the body it simulated
                assert abs(body["radius_m"] - o["radius_m"]) < 1e-6 and abs(body["length_m"] - o["length_m"]) < 1e-6 and abs(body["mass_kg"] - o["mass_kg"]) < 1e-6
        raw = [J(r["file"]) for r in rec["skill_results"]]
        nominal = {it["item_id"].replace("-", "_"): it["success"] for r in raw for it in r["nominal"]["items"]}
        assert {i for i, o in out.items() if o["success"]} == {i for i, ok in nominal.items() if ok}       # state follows each part's own result


def test_generation_is_reproducible():
    h = lambda: [hashlib.sha256(open(os.path.join(ROOT, f"results/npp/{s}-inventory.json"), "rb").read()).hexdigest() for s in STAGES]
    before = h()
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts/build_facility.py"), "--config", "configs/npp.yaml"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-800:]
    assert h() == before


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn(); print("PASS", name)
            except Exception as e:  # noqa: BLE001
                fails += 1; print("FAIL", name, type(e).__name__, str(e)[:300])
    sys.exit(1 if fails else 0)

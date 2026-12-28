"""Checks of the generated facility. Run after scripts/build_assets.py and scripts/build_facility.py:

    python tests/test_facility.py        (or: pytest tests)
"""
import collections, hashlib, json, os, subprocess, sys

import yaml
from pxr import Usd, UsdGeom, UsdPhysics

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
J = lambda p: json.load(open(os.path.join(ROOT, p)))


def test_catalog_files_exist_and_are_plain_usd():
    cat = J("assets/catalog.json")["assets"]
    assert len(cat) == len({a["name"] for a in cat}) >= 150
    for a in cat:
        path = os.path.join(ROOT, a["file"])
        assert os.path.exists(path), a["file"]
        text = open(path).read()
        for word in ("Physx", "physx", "omni:", "isaac:", "mjc:", "newton:"):          # no simulator-specific schema
            assert word not in text, (a["file"], word)
        st = Usd.Stage.Open(path)
        assert UsdGeom.GetStageUpAxis(st) == "Z" and abs(UsdGeom.GetStageMetersPerUnit(st) - 1.0) < 1e-9
        assert any(p.HasAPI(UsdPhysics.CollisionAPI) for p in st.Traverse()), a["file"]


def test_areas_match_config():
    cfg = yaml.safe_load(open(os.path.join(ROOT, "configs/facility.yaml")))
    inv = J("results/facility-inventory.json")
    ids = [a["id"] for a in inv["areas"]]
    assert ids == [a["id"] for a in cfg["areas"]] and len(set(ids)) == len(ids) == 50
    for a in inv["areas"]:
        assert os.path.exists(os.path.join(ROOT, a["file"])) and a["objects"] > 0, a["id"]


def test_inventory_entries_are_real_prims():
    """Every inventory entry is a prim in the composed facility with the same metadata, and the other way round."""
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts/export_inventory.py"), "--json", "results/facility-inventory-from-usd.json"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    out = json.loads(r.stdout.strip().splitlines()[-1])
    assert out["matches_generator_inventory"] and out["objects"] == out["instanceable"] == len(J("results/facility-inventory.json")["objects"])


def test_summary_counts_agree_with_inventory():
    s, inv = J("results/facility-summary.json"), J("results/facility-inventory.json")
    objs = inv["objects"]
    assert s["placed_object_instances"] == len(objs) and s["areas"] == len(inv["areas"])
    assert s["unique_asset_models_used"] == len({o["asset_name"] for o in objs})
    assert s["individually_represented_components"] == sum(o["category"] == "components" for o in objs)
    assert s["static_objects"] + s["movable_objects_no_physics_by_default"] == len(objs)
    assert len({o["id"] for o in objs}) == len(objs)
    areas = {a["id"]: a["rect"] for a in inv["areas"]}
    for o in objs:                                       # every object lies inside (or on the edge of) its area
        x0, y0, x1, y1 = areas[o["area_id"]]
        assert x0 - 1.5 <= o["position_m"][0] <= x1 + 1.5 and y0 - 1.5 <= o["position_m"][1] <= y1 + 1.5, o


def test_facility_stage():
    st = Usd.Stage.Open(os.path.join(ROOT, "scenes/facility/facility.usda"), Usd.Stage.LoadNone)
    root = st.GetDefaultPrim()
    assert len(root.GetChild("Areas").GetChildren()) == 50
    cams = [p.GetName() for p in root.GetChild("Cameras").GetChildren()]
    assert cams == ["facility_overview", "facility_isometric", "facility_floorplan", "industrial_hall", "detailed_work_area",
                    "wisepack_integration", "component_staging", "container_area"]
    assert set(root.GetVariantSet("view").GetVariantNames()) == {"full", "cutaway"}
    root.GetVariantSet("view").SetVariantSelection("cutaway")
    roof = st.GetPrimAtPath("/Facility/Areas/area_001/Roof")
    assert UsdGeom.Imageable(roof).ComputeVisibility() == "invisible"
    bodies = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    assert len(bodies) == 4 and all("Workcells" in str(p.GetPath()) for p in bodies)      # selective physics: only the cell's pipes


def test_reference_workcell_has_one_container():
    st = Usd.Stage.Open(os.path.join(ROOT, "scenes/workcells/wisepack_cell.usda"), Usd.Stage.LoadNone)
    assert [p.GetName() for p in st.GetPrimAtPath("/Workcell/Cell/Containers").GetChildren()] == ["CNT_01"]
    assert len(st.GetPrimAtPath("/Workcell/Cell/Items").GetChildren()) == 4
    full = Usd.Stage.Open(os.path.join(ROOT, "scenes/workcells/wisepack_cell.usda"))             # with the robot payload
    assert full.GetPrimAtPath("/Workcell/Robot/panda_link0").IsValid() and full.GetPrimAtPath("/Workcell/Robot/panda_hand").IsValid()
    xml = open(os.path.join(ROOT, "experiments/interoperability/models/panda_1bin/cell_only.xml")).read()
    assert "CNT_01" in xml and "CNT_02" not in xml
    two = open(os.path.join(ROOT, "experiments/interoperability/models/cell_only.xml")).read()
    assert "CNT_02" in two                                # the Phase 0 two-container model is still there, unchanged


def test_all_references_resolve():
    """Every layer the facility needs is found. The robot export names Isaac Sim material and texture files that are not shipped."""
    from pxr import UsdUtils
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(os.path.join(ROOT, "scenes/facility/facility.usda"))
    assert len(layers) > 200
    assert all(u.endswith((".mdl", ".png")) for u in unresolved), unresolved
    for needed in ("scenes/areas/area_001.usda", "scenes/workcells/wisepack_cell.usda", "assets/components/pipe_dn100_l30.usda",
                   "experiments/interoperability/models/panda_1bin/cell_only_neutral.usda",
                   "experiments/interoperability/local_assets/panda_1bin/workcell_flat.usda"):
        assert any(l.realPath.endswith(needed) for l in layers), needed


def test_workcell_is_placed_in_its_area():
    cfg = yaml.safe_load(open(os.path.join(ROOT, "configs/facility.yaml")))
    st = Usd.Stage.Open(os.path.join(ROOT, "scenes/facility/facility.usda"), Usd.Stage.LoadNone)
    for w in cfg["workcells"]:
        x0, y0, x1, y1 = next(a["rect"] for a in cfg["areas"] if a["id"] == w["area"])
        prim = st.GetPrimAtPath(f"/Facility/Workcells/{w['id']}")
        t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        assert x0 + 1 < t[0] < x1 - 1 and y0 + 1 < t[1] < y1 - 1 and abs(t[2]) < 1e-6
        table = st.GetPrimAtPath(f"/Facility/Workcells/{w['id']}/Cell/Table")
        assert table.IsValid() and table.HasAPI(UsdPhysics.CollisionAPI)
        assert not st.GetPrimAtPath(f"/Facility/Workcells/{w['id']}/Cell/GroundPlane").IsActive()   # the facility floor is used


def test_generation_is_reproducible():
    h = lambda: hashlib.sha256(open(os.path.join(ROOT, "results/facility-inventory.json"), "rb").read()).hexdigest()
    before = h()
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts/build_facility.py")], capture_output=True, text=True)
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

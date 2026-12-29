"""Robot skill scene for detached parts taken from the facility model.

    python scripts/build_skill_scene.py --stage-name stage_2_primary_circuit --parts component_036_t0001,component_036_t0003 --out scenes/npp/stage_2_primary_circuit/skill/demo/batch_1

For each part the facility USD is read: the prim with that rehearse:id, its metadata, and the geometry of the
asset model it references. A straight tube is one UsdGeom.Cylinder in its asset; its radius and length are
taken as they are. The mass is the same estimate the area physics layers use (usdkit.estimated_mass_kg).

Written (OUT is a path without extension):
  OUT.usda            a layer over the one-container reference cell (the Isaac Sim export of Phase 0): the
                      cell's four pipes are deactivated and the parts stand in the pick row, each a rigid
                      body with plain UsdPhysics and its facility metadata;
  OUT.json            the list of parts: identifier, source prim, asset, radius, length, mass;
  OUT.xml             the scene converted to MJCF with Newton and corrected by the Phase 0 patch script
                      (the conversion route of Phase 0, unchanged), with OUT.name_map.json and OUT.patches.json.
The conversion needs the Newton environment (NEWTON_PY). Without it, pass --no-convert.

The friction of a part is the cell's item material (the facility model carries no friction). The collision
shape in the skill scene is the tube's cylinder; the facility-wide collision model uses its bounding box.
"""
import argparse, json, os, subprocess, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from usdkit import ROOT, estimated_mass_kg

EXP = os.path.join(ROOT, "experiments", "interoperability")
REFERENCE_CELL = os.path.join(EXP, "local_assets", "panda_1bin", "workcell_flat.usda")
ITEMS = "/World/Items"
META = ("id", "assetName", "assetType", "category", "areaId", "state", "handling", "derivedFrom", "origin")


def read_parts(stage_file, ids):
    """Identifier, metadata and geometry of each part, read from the facility USD and its asset files."""
    stage = Usd.Stage.Open(stage_file)
    catalog = {c["name"]: c for c in json.load(open(os.path.join(ROOT, "assets", "catalog.json")))["assets"]}
    found = {}
    for p in stage.Traverse():
        a = p.GetAttribute("rehearse:id")
        if a.IsValid() and a.Get() in ids:
            found[a.Get()] = p
    parts = []
    for i in ids:
        if i not in found:
            raise SystemExit(f"{i}: no prim with this identifier in {stage_file}")
        p = found[i]
        meta = {k: p.GetAttribute(f"rehearse:{k}").Get() for k in META if p.GetAttribute(f"rehearse:{k}").IsValid()}
        asset_file = os.path.join(ROOT, catalog[meta["assetName"]]["file"])
        asset = Usd.Stage.Open(asset_file)
        geo = [g for g in asset.GetPrimAtPath("/Asset/Geometry").GetChildren() if g.IsA(UsdGeom.Gprim)]
        part = {"id": i, "prim_name": i, "source_prim": str(p.GetPath()), "asset": meta["assetName"], "asset_file": os.path.relpath(asset_file, ROOT),
                "metadata": meta, "mass_kg": estimated_mass_kg(catalog[meta["assetName"]]), "mass_source": "usdkit.estimated_mass_kg (bounding box x assumed effective density)"}
        if len(geo) == 1 and geo[0].IsA(UsdGeom.Cylinder):
            c = UsdGeom.Cylinder(geo[0])
            part.update(shape="cylinder", radius_m=float(c.GetRadiusAttr().Get()), length_m=float(c.GetHeightAttr().Get()), asset_axis=c.GetAxisAttr().Get())
        else:
            part.update(shape="other", geometry=[g.GetTypeName() for g in geo])
        parts.append(part)
    return parts


def write_layer(parts, out):
    """The parts in the pick row of the reference cell, as a layer over the cell."""
    ref = Usd.Stage.Open(REFERENCE_CELL)
    old = [p for p in ref.GetPrimAtPath(ITEMS).GetChildren()]
    slots = [Gf.Vec3d(*p.GetAttribute("xformOp:translate").Get()) for p in old]
    table_z = slots[0][2] - old[0].GetAttribute("radius").Get()
    lying = old[0].GetAttribute("xformOp:orient").Get()                  # cylinder axis Z turned to world X, as the cell's pipes lie
    if len(parts) > len(slots):
        raise SystemExit(f"{len(parts)} parts, the pick row has {len(slots)} places")
    if os.path.exists(out):
        os.remove(out)
    layer = Sdf.Layer.CreateNew(out)
    layer.subLayerPaths.append(os.path.relpath(REFERENCE_CELL, os.path.dirname(out)))
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(stage.GetPrimAtPath(str(ref.GetDefaultPrim().GetPath())))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(ref)); UsdGeom.SetStageMetersPerUnit(stage, UsdGeom.GetStageMetersPerUnit(ref))
    UsdPhysics.SetStageKilogramsPerUnit(stage, UsdPhysics.GetStageKilogramsPerUnit(ref))
    for p in old:
        stage.OverridePrim(p.GetPath()).SetActive(False)
    steel, item_mat = (UsdShade.Material(stage.GetPrimAtPath(x)) for x in ("/World/Looks/Steel", "/World/PhysicsMaterials/Item"))
    for k, part in enumerate(parts):
        r, h = part["radius_m"], part["length_m"]
        c = UsdGeom.Cylinder.Define(stage, f"{ITEMS}/{part['prim_name']}")
        c.CreateAxisAttr("Z"); c.CreateRadiusAttr(r); c.CreateHeightAttr(h)
        c.CreateExtentAttr([(-r, -r, -h / 2), (r, r, h / 2)])
        c.CreateDisplayColorAttr([(0.56, 0.58, 0.6)])
        c.AddTranslateOp().Set(Gf.Vec3d(slots[k][0], slots[k][1], table_z + r))
        c.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(lying)
        c.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1, 1, 1))
        prim = c.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim); UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(part["mass_kg"])
        b = UsdShade.MaterialBindingAPI.Apply(prim)
        b.Bind(steel); b.Bind(item_mat, materialPurpose="physics")
        for key, v in part["metadata"].items():
            prim.CreateAttribute(f"rehearse:{key}", Sdf.ValueTypeNames.String).Set(str(v))
        prim.CreateAttribute("rehearse:sourcePrim", Sdf.ValueTypeNames.String).Set(part["source_prim"])
        part["pick_position_m"] = [slots[k][0], slots[k][1], table_z + r]
    layer.Save()


def convert(usda, out):
    """USD -> MJCF: flatten, then the Phase 0 route (prepare_usd, Newton, sidecar, patch)."""
    tmp = os.path.join(ROOT, "local_assets", "skill", os.path.relpath(out, ROOT).replace(os.sep, "_"))
    os.makedirs(os.path.dirname(tmp), exist_ok=True)
    flat = Usd.Stage.Open(usda)
    flat.Flatten().Export(tmp + "_flat.usda")
    st = Usd.Stage.Open(tmp + "_flat.usda")
    for p in [p for p in Usd.PrimRange.Stage(st, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)) if not p.IsActive()]:
        st.RemovePrim(p.GetPath())                                        # the deactivated pipes of the reference cell
    st.GetRootLayer().Save()
    py = sys.executable
    newton = os.environ.get("NEWTON_PY", os.path.join(EXP, ".envs", "newton", "bin", "python"))
    env = dict(os.environ, WARP_CACHE_PATH=os.environ.get("WARP_CACHE_PATH", os.path.join(EXP, ".envs", ".warp-cache")))
    run = lambda *cmd: subprocess.run(cmd, cwd=EXP, check=True, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    run(py, "scripts/prepare_usd.py", tmp + "_flat.usda", tmp + "_neutral.usda")
    run(newton, "scripts/route_c_newton.py", tmp + "_neutral.usda", tmp + "_C.xml")
    run(py, "scripts/usd_sidecar.py", tmp + "_neutral.usda", tmp + "_sidecar.json")
    run(py, "scripts/patch_mjcf.py", tmp + "_C.xml", tmp + "_sidecar.json", out + ".xml", "--name-map", out + ".name_map.json")
    for f in (out + ".patches.json", out + ".name_map.json", out + ".xml"):      # public files carry no local paths
        t = open(f).read()
        if ROOT in t:
            open(f, "w").write(t.replace(ROOT, "<repo>"))


def build(stage_file, ids, out, do_convert=True):
    parts = read_parts(stage_file, ids)
    bad = [p["id"] for p in parts if p["shape"] != "cylinder"]
    if bad:
        raise SystemExit(f"no skill scene for parts that are not straight tubes: {bad}")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    write_layer(parts, out + ".usda")
    spec = {"facility_stage": os.path.relpath(stage_file, ROOT), "reference_cell": os.path.relpath(REFERENCE_CELL, ROOT), "usd": os.path.relpath(out + ".usda", ROOT),
            "mjcf": os.path.relpath(out + ".xml", ROOT) if do_convert else None, "conversion": "Newton (ModelBuilder.add_usd, SolverMuJoCo), then experiments/interoperability/scripts/patch_mjcf.py",
            "parts": parts}
    if do_convert:
        convert(out + ".usda", out)
    json.dump(spec, open(out + ".json", "w"), indent=1)
    return spec


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", default="npp"); ap.add_argument("--stage-name", default="stage_2_primary_circuit")
    ap.add_argument("--parts", required=True, help="comma-separated rehearse:id values")
    ap.add_argument("--out", required=True, help="output path without extension")
    ap.add_argument("--no-convert", action="store_true")
    a = ap.parse_args()
    s = build(os.path.join(ROOT, "scenes", a.output, a.stage_name, "facility.usda"), a.parts.split(","), os.path.abspath(a.out), not a.no_convert)
    print(json.dumps({"usd": s["usd"], "mjcf": s["mjcf"], "parts": [{k: p[k] for k in ("id", "asset", "radius_m", "length_m", "mass_kg")} for p in s["parts"]]}, indent=1))

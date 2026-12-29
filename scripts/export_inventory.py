"""Read the inventory back out of the USD files (not from the generator's memory).

    python scripts/export_inventory.py [--stage scenes/facility/facility.usda] [--json results/facility-inventory-from-usd.json] [--csv FILE]

Every placed object carries `rehearse:` attributes (id, assetType, assetName, areaId, state, mobility). This script
walks the composed stage, collects them, and checks the result against results/facility-inventory.json.
Exit code 1 if the two disagree.
"""
import argparse, collections, csv, json, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Usd, UsdGeom
from usdkit import ROOT


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", default="scenes/facility/facility.usda")
    ap.add_argument("--json", default="results/facility-inventory-from-usd.json")
    ap.add_argument("--csv", default="")
    ap.add_argument("--inventory", default="results/facility-inventory.json", help="the generator's inventory to check against")
    a = ap.parse_args()
    stage = Usd.Stage.Open(os.path.join(ROOT, a.stage), Usd.Stage.LoadNone)       # payloads (the robot) are not needed
    cache = UsdGeom.XformCache()
    areas, objects = [], []
    for p in stage.Traverse():
        get = lambda k: (p.GetAttribute(f"rehearse:{k}").Get() if p.GetAttribute(f"rehearse:{k}").IsValid() else None)
        if get("areaType"):
            areas.append({"id": get("id"), "name": get("name"), "type": get("areaType"), "prim": str(p.GetPath())})
        elif get("assetName") and get("origin") != "benchmark":
            t = cache.GetLocalToWorldTransform(p).ExtractTranslation()
            ref = p.GetPrimStack()[0].referenceList.prependedItems[0].assetPath if p.GetPrimStack() and p.GetPrimStack()[0].referenceList.prependedItems else None
            objects.append({"id": get("id"), "asset_type": get("assetType"), "asset_name": get("assetName"), "area_id": get("areaId"),
                            "state": get("state"), "mobility": get("mobility"), "instance": p.IsInstance(),
                            "asset_reference": "assets/" + ref.split("assets/")[-1] if ref else None,
                            "position_m": [round(t[0], 3), round(t[1], 3), round(t[2], 3)], "prim": str(p.GetPath())})
    out = {"stage": a.stage, "areas": areas, "objects": objects}
    json.dump(out, open(os.path.join(ROOT, a.json), "w"), indent=0)
    if a.csv:
        with open(os.path.join(ROOT, a.csv), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(objects[0])); w.writeheader(); w.writerows(objects)
    ref = json.load(open(os.path.join(ROOT, a.inventory)))
    # In a dismantling stage a removed component is an inactive prim: it is in the inventory, but not in the traversal.
    expected = [o for o in ref["objects"] if not ("stage" in ref and o["state"] == "removed")]
    by_id = {o["id"]: o for o in expected}
    problems = []
    if len(objects) != len(expected):
        problems.append(f"object count {len(objects)} != {len(expected)}")
    if len({o['id'] for o in objects}) != len(objects):
        problems.append("duplicate ids")
    for o in objects:
        r = by_id.get(o["id"])
        if r is None or any(o[k] != r[k] for k in ("asset_type", "asset_name", "area_id", "state", "mobility", "asset_reference")) \
                or max(abs(x - y) for x, y in zip(o["position_m"], r["position_m"])) > 2e-3:
            problems.append(f"mismatch {o['id']}")
            if len(problems) > 5:
                break
    print(json.dumps({"areas": len(areas), "objects": len(objects), "instanceable": sum(o["instance"] for o in objects),
                      "unique_asset_models": len({o["asset_name"] for o in objects}),
                      "by_mobility": dict(collections.Counter(o["mobility"] for o in objects)), "matches_generator_inventory": not problems, "problems": problems}))
    sys.exit(1 if problems else 0)


if __name__ == "__main__":
    main()

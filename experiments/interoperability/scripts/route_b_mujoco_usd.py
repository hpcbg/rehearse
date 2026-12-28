"""Route B: MuJoCo's own (experimental) USD loader. USD -> MjSpec -> MJCF.

    .envs/mujoco/bin/python scripts/route_b_mujoco_usd.py IN.usda OUT.xml [--summary S.json]
"""
import argparse, json, sys, time, os, io, contextlib
import mujoco

ap = argparse.ArgumentParser()
ap.add_argument("usd"); ap.add_argument("xml"); ap.add_argument("--summary", default="")
a = ap.parse_args()
res = {"route": "B", "tool": f"mujoco {mujoco.__version__} + mujoco-usd", "input": a.usd, "ok": False}
t = time.time()
try:
    spec = mujoco.MjSpec.from_file(a.usd)
    m = spec.compile()
    os.makedirs(os.path.dirname(os.path.abspath(a.xml)), exist_ok=True)
    open(a.xml, "w").write(spec.to_xml())
    res.update(ok=True, nbody=m.nbody, njnt=m.njnt, ngeom=m.ngeom, nu=m.nu, neq=m.neq,
               nmesh=m.nmesh, nq=m.nq, nv=m.nv,
               joint_types={n: int((m.jnt_type == i).sum()) for i, n in enumerate(("free", "ball", "slide", "hinge"))})
except Exception as e:  # noqa: BLE001
    res["error"] = f"{type(e).__name__}: {e}"
res["wall_s"] = round(time.time() - t, 2)
print(json.dumps(res))
if a.summary:
    json.dump(res, open(a.summary, "w"), indent=1)
sys.exit(0 if res["ok"] else 1)

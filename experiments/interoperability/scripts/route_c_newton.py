"""Route C: Newton. ModelBuilder.add_usd -> SolverMuJoCo(save_to_mjcf=...).

    .envs/newton/bin/python scripts/route_c_newton.py IN.usda OUT.xml [--summary S.json]

Newton is used as a converter only. The solver object is built once so that it
writes the MJCF; nothing is simulated here.
"""
import argparse, json, os, sys, time
os.environ.setdefault("WARP_CACHE_PATH", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".envs", ".warp-cache"))
import warp as wp
wp.config.quiet = True
import newton, mujoco

ap = argparse.ArgumentParser()
ap.add_argument("usd"); ap.add_argument("xml"); ap.add_argument("--summary", default="")
ap.add_argument("--device", default="cpu")
a = ap.parse_args()
res = {"route": "C", "tool": f"newton {newton.__version__}, mujoco {mujoco.__version__}, warp {wp.__version__}", "input": a.usd, "ok": False}
t = time.time()
try:
    with wp.ScopedDevice(a.device):
        b = newton.ModelBuilder()
        info = b.add_usd(a.usd)
        res.update(parsed_bodies=b.body_count, parsed_joints=b.joint_count, parsed_shapes=b.shape_count)
        model = b.finalize()
        os.makedirs(os.path.dirname(os.path.abspath(a.xml)), exist_ok=True)
        solver = newton.solvers.SolverMuJoCo(model, save_to_mjcf=a.xml)
    m = mujoco.MjModel.from_xml_path(a.xml)
    res.update(ok=True, nbody=m.nbody, njnt=m.njnt, ngeom=m.ngeom, nu=m.nu, neq=m.neq,
               nmesh=m.nmesh, nq=m.nq, nv=m.nv,
               joint_types={n: int((m.jnt_type == i).sum()) for i, n in enumerate(("free", "ball", "slide", "hinge"))})
except Exception as e:  # noqa: BLE001
    import traceback
    res["error"] = f"{type(e).__name__}: {e}"
    res["traceback"] = traceback.format_exc()[-1500:]
res["wall_s"] = round(time.time() - t, 2)
print(json.dumps({k: v for k, v in res.items() if k != "traceback"}))
if a.summary:
    json.dump(res, open(a.summary, "w"), indent=1)
sys.exit(0 if res["ok"] else 1)

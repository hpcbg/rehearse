"""Browser view of a REHEARSE scene with Newton's Viser viewer (reused from Phase 0).

    python scripts/export_area_flat.py --stage scenes/facility/facility.usda --out local_assets/view/facility_flat.usda
    NEWTON_PY scripts/view_viser.py --usd local_assets/view/facility_flat.usda [--seconds 60] [--port 8090]

Shows the collision model (boxes) that the physics backends use, not the rendered geometry.
The server binds to 127.0.0.1 only, sharing is off, and it stops after --seconds. To look at it from
another machine use an SSH tunnel:  ssh -L 8090:127.0.0.1:8090 <host>
"""
import argparse, os, time, urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("WARP_CACHE_PATH", os.path.join(ROOT, "experiments", "interoperability", ".envs", ".warp-cache"))
import warp as wp
import newton
import newton.viewer

ap = argparse.ArgumentParser()
ap.add_argument("--usd", required=True); ap.add_argument("--seconds", type=float, default=60); ap.add_argument("--port", type=int, default=8090)
a = ap.parse_args()
wp.config.quiet = True
t0 = time.time()
b = newton.ModelBuilder()
b.add_usd(os.path.join(ROOT, a.usd) if not os.path.isabs(a.usd) else a.usd)
model = b.finalize(device="cpu")
state = model.state()
newton.eval_fk(model, model.joint_q, model.joint_qd, state)
t_model = time.time() - t0
viewer = newton.viewer.ViewerViser(host="127.0.0.1", port=a.port, share=False, verbose=False)
viewer.set_model(model)
viewer.begin_frame(0.0); viewer.log_state(state); viewer.end_frame()
print(f"[viser] http://127.0.0.1:{a.port}  model built in {t_model:.1f} s, served after {time.time() - t0:.1f} s; bodies {model.body_count}, shapes {model.shape_count}", flush=True)
time.sleep(2)
try:
    r = urllib.request.urlopen(f"http://127.0.0.1:{a.port}/", timeout=5)
    print(f"[viser] HTTP {r.status}, {len(r.read())} bytes", flush=True)
except Exception as e:  # noqa: BLE001
    print(f"[viser] request failed: {type(e).__name__}: {e}", flush=True)
time.sleep(max(0.0, a.seconds - 2))
try:
    viewer.close()
except Exception as e:  # noqa: BLE001
    print("[viser] close:", e)
print("[viser] stopped")

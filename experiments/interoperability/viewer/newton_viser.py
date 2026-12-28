"""Browser view of the facility USD with Newton's Viser viewer (Stage C test).

    WARP_CACHE_PATH=.envs/.warp-cache .envs/newton/bin/python viewer/newton_viser.py [--seconds 20]

Loads local_assets/<robot>/workcell_neutral.usda (the same file the MJCF is made
from) and serves it at http://127.0.0.1:8090. The server binds to 127.0.0.1
only, `share` is off, and it stops after --seconds. Nothing is exposed outside
this machine.
"""
import argparse, os, time, urllib.request
import warp as wp
import newton
import newton.viewer

ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); ap.add_argument("--seconds", type=float, default=20)
ap.add_argument("--port", type=int, default=8090)
a = ap.parse_args()
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
wp.config.quiet = True
b = newton.ModelBuilder()
b.add_usd(os.path.join(EXP, "local_assets", a.robot, "workcell_neutral.usda"))
model = b.finalize()
state = model.state()
newton.eval_fk(model, model.joint_q, model.joint_qd, state)
t0 = time.time()
viewer = newton.viewer.ViewerViser(host="127.0.0.1", port=a.port, share=False, verbose=False)
viewer.set_model(model)
viewer.begin_frame(0.0); viewer.log_state(state); viewer.end_frame()
print(f"[viser] serving http://127.0.0.1:{a.port} after {time.time()-t0:.1f} s; bodies {model.body_count}, shapes {model.shape_count}")
time.sleep(2)
try:
    r = urllib.request.urlopen(f"http://127.0.0.1:{a.port}/", timeout=5)
    body = r.read()
    print(f"[viser] HTTP {r.status}, {len(body)} bytes, page title present: {b'<title' in body}")
except Exception as e:  # noqa: BLE001
    print(f"[viser] request failed: {type(e).__name__}: {e}")
time.sleep(max(0.0, a.seconds - 2))
try:
    viewer.close()
except Exception as e:  # noqa: BLE001
    print("[viser] close:", e)
print("[viser] stopped")

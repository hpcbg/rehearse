"""Load time, memory and physics-only step rate of a REHEARSE scene in Isaac Sim (headless).

    /path/to/isaac-sim/python.sh scripts/bench_isaac.py --stage scenes/areas/area_022_physics.usda --out results/raw/x.json
        [--steps 600] [--settle 240] [--device cpu] [--render-frames 0]

Physics is stepped with SimulationManager.step, which does not render. If --render-frames is given, the
viewport frame rate is measured afterwards, separately. Nothing is installed into Isaac Sim.
"""
import argparse, json, os, subprocess, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--stage", required=True)
ap.add_argument("--out", default="")
ap.add_argument("--steps", type=int, default=600)
ap.add_argument("--settle", type=int, default=240)
ap.add_argument("--device", default="cpu")
ap.add_argument("--render-frames", type=int, default=0)
ap.add_argument("--label", default="")
a = ap.parse_args()

t0 = time.perf_counter()
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
t_app = time.perf_counter() - t0
import numpy as np
import omni.usd
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
from pxr import Usd, UsdGeom, UsdPhysics

SimulationManager.set_physics_sim_device(a.device)
t1 = time.perf_counter()
ctx = omni.usd.get_context()
ctx.open_stage(os.path.join(ROOT, a.stage) if not os.path.isabs(a.stage) else a.stage)
stage = ctx.get_stage()
for _ in range(10):
    app.update()
t_load = time.perf_counter() - t1
for p in stage.Traverse():                      # the robot payload is not part of this measurement
    if p.GetName() == "Robot" and p.HasPayload():
        p.Unload()
bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
ninst = sum(1 for p in stage.Traverse() if p.IsInstance())
if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
    UsdPhysics.Scene.Define(stage, "/PhysicsScene")


def pose(p):
    m = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return np.array(m.ExtractTranslation())


t2 = time.perf_counter()
app_utils.play(); app.update()
t_play = time.perf_counter() - t2
start = np.array([pose(p) for p in bodies]) if bodies else np.zeros((0, 3))
t = time.perf_counter(); SimulationManager.step(steps=a.settle); t_settle = time.perf_counter() - t
t = time.perf_counter(); SimulationManager.step(steps=a.steps); dt = time.perf_counter() - t
app.update()
end = np.array([pose(p) for p in bodies]) if bodies else np.zeros((0, 3))
move = np.linalg.norm(end - start, axis=1) if len(bodies) else np.zeros(0)
rss = int(next(l for l in open("/proc/self/status") if l.startswith("VmRSS")).split()[1]) / 1024
gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout
mine = [int(l.split(",")[1]) for l in gpu.strip().splitlines() if l.split(",")[0].strip() == str(os.getpid())]
out = {"label": a.label, "stage": a.stage, "device": a.device, "isaac_start_s": round(t_app, 2), "stage_open_s": round(t_load, 2),
       "physics_parse_on_play_s": round(t_play, 2), "prims": len(list(stage.Traverse())), "instances": ninst, "dynamic_bodies": len(bodies),
       "physics_dt_s": 1 / 60, "settle_steps": a.settle, "settle_steps_per_s": round(a.settle / t_settle, 1),
       "measured_steps": a.steps, "physics_steps_per_s": round(a.steps / dt, 1), "real_time_factor_physics_only": round(a.steps / dt / 60, 2),
       "process_rss_mb": round(rss), "gpu_memory_mb": mine[0] if mine else None}
if len(bodies):
    out.update({"displacement_after_run_m_median": round(float(np.median(move)), 4), "displacement_after_run_m_max": round(float(move.max()), 3),
                "bodies_moved_more_than_0.2m": int((move > 0.2).sum()), "bodies_below_floor": int((end[:, 2] < -0.5).sum())})
if a.render_frames:
    cam = next((p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)), None)
    for _ in range(30):
        app.update()
    t = time.perf_counter()
    for _ in range(a.render_frames):
        app.update()
    out["app_updates_per_s_physics_and_rendering"] = round(a.render_frames / (time.perf_counter() - t), 1)
print("[bench]", json.dumps(out), flush=True)
if a.out:
    os.makedirs(os.path.dirname(os.path.join(ROOT, a.out)), exist_ok=True)
    json.dump(out, open(os.path.join(ROOT, a.out), "w"), indent=1)
app.close()

"""Step 6b: Isaac Sim start-up time and memory for the WISEPACK cell (headless).
Writes results/raw/isaac_load_memory.json."""
import json, os, subprocess, sys, time
T0 = time.time()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as C
app = C.start()
t_app = time.time() - T0
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
ctx = C.build(app)
t_scene = time.time() - T0
app_utils.play(); app.update()
ctx["robot"].initialise(); ctx["robot"].command_home()
t_ready = time.time() - T0
t = time.perf_counter(); SimulationManager.step(steps=600); phys = 600 / (time.perf_counter() - t)
rss = int(next(l for l in open("/proc/self/status") if l.startswith("VmRSS")).split()[1]) / 1024
gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout
mine = [int(l.split(",")[1]) for l in gpu.strip().splitlines() if l.split(",")[0].strip() == str(os.getpid())]
out = {"app_start_s": t_app, "scene_built_s": t_scene, "ready_to_step_s": t_ready, "process_rss_mb": rss, "gpu_memory_mb": mine[0] if mine else None,
       "physics_steps_per_s_arm_at_home": phys, "physics_step_s": 1 / 60, "real_time_factor_physics_only": phys / 60}
json.dump(out, open(os.path.join(C.EXP, "results", "raw", "isaac_load_memory.json"), "w"), indent=1)
print("[load]", json.dumps(out))
app.close()

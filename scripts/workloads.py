"""The simulation workloads of the scalability study. One task is one independent scenario.

manipulation   One perturbed rehearsal of a work-package batch: the WISEPACK packing plan is computed, then
               the Franka Panda picks the detached facility tubes of the batch and places them in the
               container under WISEPACK's controller (60 Hz controller, 480 Hz physics, weld grasp), in
               MuJoCo. Task i shifts each tube by up to 5 mm and 5 degrees with random seed i. The scene
               is a skill scene written by scripts/build_skill_scene.py.
area           One settling run of a work area: the converted collision model of an area with its detached
               parts as free bodies (scripts/activate_area_physics.py, Newton conversion). Task i shifts
               each part by up to 5 mm with seed i and simulates 5 s at 240 Hz. No robot.

Both are used by scripts/run_scenarios.py (the unit a batch system would start) and by the benchmarks.
"""
import json, os, resource, subprocess, sys, threading, time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXP = os.path.join(ROOT, "experiments", "interoperability")
DEFAULT_BATCH = "scenes/npp/stage_2_primary_circuit/skill/wp_npp_036_002/batch_1"


class Manipulation:
    name = "manipulation"

    def __init__(self, batch=DEFAULT_BATCH, substeps=8):
        self.batch, self.substeps = os.path.join(ROOT, batch), substeps
        self.describe = {"workload": "manipulation", "skill_scene": batch, "controller_hz": 60, "physics_hz": 60 * substeps, "grip": "weld",
                         "task": "plan and execute one perturbed pick-and-place rehearsal of the batch (seed = task index)"}

    def init(self):
        os.environ["OMP_NUM_THREADS"] = "1"
        sys.path.insert(0, os.path.join(EXP, "mujoco"))
        import mujoco
        import wisepack_mj as W
        self.W = W
        self.n = len(json.load(open(self.batch + ".json"))["parts"])
        self.cell = W.Cell("panda_1bin", substeps=self.substeps, xml=self.batch + ".xml", name_map=self.batch + ".name_map.json")
        self.describe.update(mujoco=mujoco.__version__, parts_per_task=self.n, bodies=int(self.cell.m.nbody - 1), dof=int(self.cell.m.nv),
                             geoms=int(self.cell.m.ngeom), timestep_s=self.cell.dt)
        self.run(-1)                                       # warm-up, not counted

    def run(self, i):
        r = self.W.run_episode(cell=self.cell, grip="weld", count=self.n, parts=self.batch + ".json", perturb_seed=None if i < 0 else i)
        return {"steps": int(r["frames"] * self.substeps), "sim_s": r["sim_s"], "ok": int(r["n_success"]), "items": len(r["items"]),
                "finite": not r["nan"], "physics_and_control_cpu_s": r["cpu_s"]}


class Area:
    name = "area"

    def __init__(self, xml="local_assets/bench/npp_036_add100.xml", dt=1 / 240, sim_seconds=5.0):
        self.xml, self.dt, self.sim_seconds = os.path.join(ROOT, xml), dt, sim_seconds
        self.describe = {"workload": "area", "model": xml, "physics_hz": round(1 / dt), "simulated_s_per_task": sim_seconds,
                         "task": "settle the detached parts of the area from start poses shifted by up to 5 mm (seed = task index)"}

    def init(self):
        import mujoco
        self.mj = mujoco
        self.m = mujoco.MjModel.from_xml_path(self.xml)
        self.m.geom_gap[:] = 0.0
        self.m.opt.timestep = self.dt
        self.d = mujoco.MjData(self.m)
        self.free = [int(self.m.jnt_qposadr[j]) for j in range(self.m.njnt) if self.m.jnt_type[j] == 0]
        self.steps = int(round(self.sim_seconds / self.dt))
        self.describe.update(mujoco=mujoco.__version__, free_bodies=len(self.free), dof=int(self.m.nv), geoms=int(self.m.ngeom), timestep_s=self.dt)
        self.run(-1)

    def run(self, i):
        mj, m, d = self.mj, self.m, self.d
        mj.mj_resetData(m, d)
        if i >= 0:
            rng = np.random.default_rng(i)
            for a in self.free:
                d.qpos[a:a + 2] += rng.uniform(-0.005, 0.005, 2)
        mj.mj_step(m, d, self.steps)
        return {"steps": self.steps, "sim_s": self.sim_seconds, "ok": int(np.isfinite(d.qpos).all()), "items": 1, "finite": bool(np.isfinite(d.qpos).all()),
                "contacts": int(d.ncon)}


def make(name, **kw):
    return {"manipulation": Manipulation, "area": Area}[name](**{k: v for k, v in kw.items() if v is not None})


def max_rss_mb():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def cpu_topology():
    """Logical CPUs by kind, from sysfs: a core with two hardware threads is a performance core here."""
    cores = {}
    for c in sorted(os.sched_getaffinity(0)):
        try:
            sib = open(f"/sys/devices/system/cpu/cpu{c}/topology/thread_siblings_list").read().strip()
            sib = [int(x) for x in (range(int(sib.split("-")[0]), int(sib.split("-")[1]) + 1) if "-" in sib else sib.split(","))]
        except OSError:
            sib = [c]
        cores[min(sib)] = sib
    multi = any(len(s) > 1 for s in cores.values())
    p_first = [s[0] for s in cores.values() if len(s) > 1 or not multi]
    p_second = [s[1] for s in cores.values() if len(s) > 1]
    e = [s[0] for s in cores.values() if len(s) == 1 and multi]
    return {"physical_cores": len(cores), "logical_cpus": sum(len(s) for s in cores.values()),
            "performance_cores_first_thread": p_first, "performance_cores_second_thread": p_second, "efficiency_cores": e}


def affinity_order(policy, topo=None):
    t = topo or cpu_topology()
    p1, p2, e = t["performance_cores_first_thread"], t["performance_cores_second_thread"], t["efficiency_cores"]
    if policy == "p_e_smt":          # one thread per performance core, then efficiency cores, then the second threads
        return p1 + e + p2
    if policy == "p_smt":            # both threads of each performance core, core by core
        return [c for pair in zip(p1, p2) for c in pair]
    if policy == "p_smt_e":          # performance cores with both threads, then efficiency cores
        return p1 + p2 + e
    if policy == "e_only":
        return list(e)
    raise ValueError(policy)


def hardware():
    def sh(cmd):
        try:
            import subprocess
            return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=10).stdout.strip()
        except Exception:  # noqa: BLE001
            return ""
    rd = lambda p: (open(p).read().strip() if os.path.exists(p) else "")
    model = next((l.split(":", 1)[1].strip() for l in open("/proc/cpuinfo") if l.startswith("model name")), "")
    mem = next((int(l.split()[1]) // 1024 for l in open("/proc/meminfo") if l.startswith("MemTotal")), 0)
    t = cpu_topology()
    return {"cpu": model, **t, "max_mhz": {k: rd(f"/sys/devices/system/cpu/cpu{v[0]}/cpufreq/cpuinfo_max_freq")[:-3] for k, v in
                                           (("performance_core", t["performance_cores_first_thread"]), ("efficiency_core", t["efficiency_cores"])) if v},
            "governor": rd("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"), "memory_mb": mem, "kernel": os.uname().release,
            "python": sys.version.split()[0], "gpu": sh("nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader"),
            "load_average_at_start": os.getloadavg()[0], "time": time.strftime("%Y-%m-%d %H:%M:%S")}


class GpuSampler(threading.Thread):
    """GPU utilisation and memory of the whole card, sampled with nvidia-smi while a block runs."""
    def __init__(self):
        super().__init__(daemon=True); self.rows, self.stop = [], threading.Event()
    def run(self):
        p = subprocess.Popen(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits", "-lms", "250"], stdout=subprocess.PIPE, text=True)
        while not self.stop.is_set():
            line = p.stdout.readline()
            if line.strip():
                self.rows.append([float(x) for x in line.split(",")])
        p.terminate()
    def result(self):
        self.stop.set(); self.join(timeout=2)
        r = np.array(self.rows) if self.rows else np.zeros((1, 2))
        return {"gpu_utilisation_percent_mean": float(r[:, 0].mean()), "gpu_utilisation_percent_max": float(r[:, 0].max()), "gpu_memory_used_mb_max": float(r[:, 1].max()), "samples": len(r)}


def collect(queue, procs, n=None, what="result", stall_s=1800.0):
    """n messages from the workers. A plain queue.get() waits for ever when a worker has died, so this
    looks at the workers once a second and stops the run instead: the remaining workers are terminated and
    the error names the worker and its exit code. stall_s: longest wait for one message."""
    import queue as _q, time as _t
    out, last = [], _t.monotonic()
    while len(out) < (len(procs) if n is None else n):
        try:
            out.append(queue.get(timeout=1.0)); last = _t.monotonic()
            continue
        except _q.Empty:
            pass
        dead = [(k, p.exitcode) for k, p in enumerate(procs) if p.exitcode not in (None, 0)]
        if dead or _t.monotonic() - last > stall_s:
            for p in procs:
                if p.is_alive():
                    p.terminate()
            raise RuntimeError(f"waiting for {what}: " + (f"worker(s) died (index, exit code): {dead}" if dead else f"no message for {stall_s:.0f} s"))
    return out


def save_json(obj, path):
    """Write through a temporary file so that an interrupted run leaves the previous file intact."""
    import json as _j
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".part"
    with open(tmp, "w") as f:
        _j.dump(obj, f, indent=1)
    os.replace(tmp, path)

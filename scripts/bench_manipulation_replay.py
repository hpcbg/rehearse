"""Active robotic manipulation on CPU (MuJoCo) and GPU (MuJoCo Warp): replay of one recorded skill run.

    WARP_CACHE_PATH=... $NEWTON_PY scripts/bench_manipulation_replay.py --replay local_assets/hpc/replay_batch_1 \
        --worlds 32,64,128,256,512,1024,2048,4096 --cpu-workers 1,8,24 --out results/hpc/raw/manipulation_replay.json

Input: scripts/record_skill_replay.py (model, start state, actuator targets per 60 Hz frame, weld switching).
Every world or CPU task replays the same commands on parts whose start poses are shifted by up to 5 mm and
5 degrees with seed = world index (the perturbation of the closed-loop runs). The arm moves, the weld grasp
is switched on and off per world with the relative pose found in that world, the parts are carried and
dropped into the container. Open loop: no controller reacts.

Same model, time step (1/480 s), integrator and solver settings on both sides; MuJoCo and MuJoCo Warp are
the versions of one environment. Reported: throughput, timing split (initialisation, first call with kernel
compilation, execution), GPU memory and utilisation, and the outcome per world (parts at rest inside the
container at the end), compared between CPU and GPU for the same seeds.
"""
import argparse, json, math, os, subprocess, sys, threading, time
from multiprocessing import get_context

import mujoco
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import workloads as WL  # noqa: E402
ap = argparse.ArgumentParser()
ap.add_argument("--replay", default="local_assets/hpc/replay_batch_1")
ap.add_argument("--worlds", default="32,64,128,256,512,1024,2048,4096")
ap.add_argument("--cpu-workers", default="1,8,24"); ap.add_argument("--cpu-tasks-per-worker", type=int, default=4)
ap.add_argument("--repeats", type=int, default=3)
ap.add_argument("--nconmax", type=int, default=96); ap.add_argument("--njmax", type=int, default=384)
ap.add_argument("--frames", type=int, default=0, help="replay only the first N frames (test)")
ap.add_argument("--first-seed", type=int, default=0, help="seed of world 0; give every job of an array its own range")
ap.add_argument("--fresh", action="store_true", help="ignore rows already in --out; default: keep them and run only what is missing")
ap.add_argument("--retry-failed", action="store_true", help="run again the world counts recorded as failed in --out")
ap.add_argument("--out", required=True)
a = ap.parse_args()
# Read every array now. np.load gives a lazy archive: forked workers would then share one file position and
# reads from several workers at once fail with zipfile.BadZipFile (this stalled the first run with 24 workers).
with np.load(os.path.join(ROOT, a.replay + ".npz")) as _z:
    R = {k: _z[k] for k in _z.files}
CTRL, HELD = R["ctrl"], R["held"]
if a.frames:
    CTRL, HELD = CTRL[:a.frames], HELD[:a.frames]
SUB, SETTLE = int(R["substeps"]), int(R["settle_frames"])
STEPS = (len(CTRL) + SETTLE) * SUB


def load():
    m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, a.replay + ".xml"))
    m.opt.timestep = float(R["timestep"])
    m.dof_damping[:] = R["dof_damping"]
    return m


M = load()
ITEM_B = [M.body(str(n)).id for n in R["item_body"]]
ITEM_Q = [int(M.jnt_qposadr[M.body_jntadr[b]]) for b in ITEM_B]
ITEM_V = [int(M.jnt_dofadr[M.body_jntadr[b]]) for b in ITEM_B]
HAND = M.body(str(R["hand_body"])).id
WELD = [M.equality(str(n)).id for n in R["weld"]]
BOX, (VLIN, VANG) = R["container_box"], R["rest_thresholds"]


def qmul(p, q):
    return np.stack([p[..., 0] * q[..., 0] - p[..., 1] * q[..., 1] - p[..., 2] * q[..., 2] - p[..., 3] * q[..., 3],
                     p[..., 0] * q[..., 1] + p[..., 1] * q[..., 0] + p[..., 2] * q[..., 3] - p[..., 3] * q[..., 2],
                     p[..., 0] * q[..., 2] - p[..., 1] * q[..., 3] + p[..., 2] * q[..., 0] + p[..., 3] * q[..., 1],
                     p[..., 0] * q[..., 3] + p[..., 1] * q[..., 2] - p[..., 2] * q[..., 1] + p[..., 3] * q[..., 0]], -1)


def qconj(q):
    return q * np.array([1.0, -1.0, -1.0, -1.0])


def qrot(q, v):
    return qmul(qmul(q, np.concatenate([np.zeros(v.shape[:-1] + (1,)), v], -1)), qconj(q))[..., 1:]


def start_qpos(seed):
    """Start state with the perturbation of mujoco/wisepack_mj.py perturb_items (same draws, same order)."""
    q = R["qpos0"].copy()
    rng = np.random.default_rng(seed)
    for adr in ITEM_Q:                                    # item ids are stored sorted
        r = 0.005 * math.sqrt(rng.uniform()); th = rng.uniform(0, 2 * math.pi); yaw = math.radians(rng.uniform(-5.0, 5.0))
        q[adr] += r * math.cos(th); q[adr + 1] += r * math.sin(th)
        q[adr + 3:adr + 7] = qmul(np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), q[adr + 3:adr + 7])
    return q


def outcome(qpos, qvel):
    """Per world and part: at rest inside the container box. Arrays (..., nq), (..., nv)."""
    ok = []
    for adr, v in zip(ITEM_Q, ITEM_V):
        p = qpos[..., adr:adr + 3]
        inside = np.all((p >= BOX[0]) & (p <= BOX[1]), -1)
        slow = (np.linalg.norm(qvel[..., v:v + 3], axis=-1) < VLIN) & (np.linalg.norm(qvel[..., v + 3:v + 6], axis=-1) < VANG)
        ok.append(inside & slow)
    return np.stack(ok, -1)


def weld_data(hand_p, hand_q, item_p, item_q):
    rel_p = qrot(qconj(hand_q), item_p - hand_p)
    rel_q = qmul(qconj(hand_q), item_q)
    return rel_p, rel_q


def cpu_replay(m, d, seed):
    mujoco.mj_resetData(m, d)
    d.qpos[:] = start_qpos(seed); d.ctrl[:] = R["ctrl0"]; d.eq_active[WELD] = 0
    mujoco.mj_forward(m, d)
    mujoco.mj_step(m, d, SETTLE * SUB)
    held = -1
    for f in range(len(CTRL)):
        d.ctrl[:] = CTRL[f]
        if HELD[f] != held:
            if held >= 0:
                d.eq_active[WELD[held]] = 0
            held = int(HELD[f])
            if held >= 0:
                b, e = ITEM_B[held], WELD[held]
                rp, rq = weld_data(d.xpos[HAND], d.xquat[HAND], d.xpos[b], d.xquat[b])
                m.eq_data[e, 0:3] = 0.0; m.eq_data[e, 3:6] = rp; m.eq_data[e, 6:10] = rq; m.eq_data[e, 10] = 1.0
                d.eq_active[e] = 1
        mujoco.mj_step(m, d, SUB)
    return d.qpos.copy(), d.qvel.copy()


def cpu_worker(cpu, seeds, ready, start, results):
    os.sched_setaffinity(0, {cpu})
    m = load(); d = mujoco.MjData(m)
    cpu_replay(m, d, 10 ** 6) if not a.frames else None            # warm-up
    ready.put(1); start.wait()
    out = [cpu_replay(m, d, s) for s in seeds]
    results.put((time.perf_counter(), seeds, [o[0] for o in out], [o[1] for o in out]))


def cpu_bench(p, order):
    ctx = get_context("fork")
    ready, results, start = ctx.Queue(), ctx.Queue(), ctx.Event()
    n = a.cpu_tasks_per_worker
    ps = [ctx.Process(target=cpu_worker, args=(order[k], list(range(k * n, (k + 1) * n)), ready, start, results)) for k in range(p)]
    [x.start() for x in ps]; WL.collect(ready, ps, what="worker initialisation")
    t0 = time.perf_counter(); start.set()
    res = WL.collect(results, ps, what="worker results"); [x.join() for x in ps]
    T = max(r[0] for r in res) - t0
    fin = {s: (q, v) for r in res for s, q, v in zip(r[1], r[2], r[3])}
    return T, fin


def main():
    order = WL.affinity_order("p_e_smt")
    path = os.path.join(ROOT, a.out)
    key = {"replay": a.replay, "frames": a.frames, "first_seed": a.first_seed, "repeats": a.repeats, "cpu_tasks_per_worker": a.cpu_tasks_per_worker,
           "nconmax_per_world": a.nconmax, "njmax_per_world": a.njmax}
    old = json.load(open(path)) if os.path.exists(path) and not a.fresh else None
    if old and old.get("run_key") != key:
        sys.exit(f"{a.out} holds results of other settings; give another --out or --fresh")
    out = {"replay": a.replay, "recording": json.load(open(os.path.join(ROOT, a.replay + ".json"))), "hardware": WL.hardware(), "mujoco": mujoco.__version__,
           "timestep_s": float(M.opt.timestep), "physics_steps_per_episode": STEPS, "simulated_s_per_episode": STEPS * float(M.opt.timestep),
           "model": {"bodies": int(M.nbody - 1), "dof": int(M.nv), "geoms": int(M.ngeom), "actuators": int(M.nu), "equalities": int(M.neq)},
           "solver": {"integrator": int(M.opt.integrator), "solver": int(M.opt.solver), "iterations": int(M.opt.iterations), "ls_iterations": int(M.opt.ls_iterations),
                      "tolerance": float(M.opt.tolerance), "cone": int(M.opt.cone), "impratio": float(M.opt.impratio)},
           "run_key": key, "cpu": [], "gpu": [], "errors": [], "cpu_final_state": {}}
    if old:                                                    # resume: keep finished rows
        out.update({k: old[k] for k in ("cpu", "gpu", "errors", "cpu_final_state")})
        if a.retry_failed:
            out["errors"] = []
        print(f"[resume] kept CPU rows {[r['workers'] for r in out['cpu']]}, GPU rows {[r['worlds'] for r in out['gpu']]}, failed {[e['worlds'] for e in out['errors']]}", flush=True)
    cpu_final = {int(s): (np.array(q), np.array(v)) for s, (q, v) in out["cpu_final_state"].items()}
    for p in [int(x) for x in a.cpu_workers.split(",") if x]:
        if any(r["workers"] == p for r in out["cpu"]):
            continue
        runs = []
        for _ in range(a.repeats):
            T, fin = cpu_bench(p, order)
            runs.append(T); cpu_final.update(fin)
        n = p * a.cpu_tasks_per_worker
        ok = outcome(np.array([fin[s][0] for s in sorted(fin)]), np.array([fin[s][1] for s in sorted(fin)]))
        row = {"workers": p, "episodes": n, "execution_s": runs, "execution_s_median": float(np.median(runs)), "episodes_per_s_median": n / float(np.median(runs)),
               "steps_per_s_median": n * STEPS / float(np.median(runs)), "steps_per_s_min": n * STEPS / max(runs), "steps_per_s_max": n * STEPS / min(runs),
               "parts_in_container_at_rest": int(ok.sum()), "parts": int(ok.size), "episodes_all_parts_ok": int(ok.all(-1).sum()),
               "parts_ok_by_item": {str(n): int(ok[:, k].sum()) for k, n in enumerate(R["item_ids"])}}
        out["cpu"].append(row)
        out["cpu_final_state"] = {str(s): [q.tolist(), v.tolist()] for s, (q, v) in cpu_final.items()}
        WL.save_json(out, path)
        print("[cpu]", json.dumps({k: v for k, v in row.items() if k != "execution_s"}), flush=True)

    import warp as wp
    import mujoco_warp as mjw
    wp.config.quiet = True
    out["warp"], out["mujoco_warp"], out["gpu_device"] = wp.__version__, getattr(mjw, "__version__", ""), str(wp.get_device("cuda:0"))
    out["nconmax_per_world"], out["njmax_per_world"] = a.nconmax, a.njmax
    d0 = mujoco.MjData(M); d0.qpos[:] = R["qpos0"]; d0.ctrl[:] = R["ctrl0"]; mujoco.mj_forward(M, d0)
    for W in [int(x) for x in a.worlds.split(",") if x]:
        if any(r["worlds"] == W for r in out["gpu"]) or any(e["worlds"] == W for e in out["errors"]):
            continue
        try:
            with wp.ScopedDevice("cuda:0"):
                dev = wp.get_device("cuda:0")
                q0 = np.stack([start_qpos(a.first_seed + s) for s in range(W)])

                def episode(m, d):
                    wp.copy(d.qpos, wp.array(q0, dtype=wp.float32)); d.qvel.zero_(); d.time.zero_() if hasattr(d, "time") else None
                    wp.copy(d.ctrl, wp.array(np.tile(R["ctrl0"], (W, 1)), dtype=wp.float32))
                    act = np.zeros((W, M.neq), dtype=bool); wp.copy(d.eq_active, wp.array(act, dtype=bool))
                    eq = np.tile(M.eq_data[None].astype(np.float32), (W, 1, 1))
                    for _ in range(SETTLE * SUB):
                        mjw.step(m, d)
                    held = -1
                    for f in range(len(CTRL)):
                        wp.copy(d.ctrl, wp.array(np.tile(CTRL[f], (W, 1)), dtype=wp.float32))
                        if HELD[f] != held:
                            if held >= 0:
                                act[:, WELD[held]] = False
                            held = int(HELD[f])
                            if held >= 0:
                                xp, xq = d.xpos.numpy(), d.xquat.numpy()
                                rp, rq = weld_data(xp[:, HAND].astype(float), xq[:, HAND].astype(float), xp[:, ITEM_B[held]].astype(float), xq[:, ITEM_B[held]].astype(float))
                                e = WELD[held]
                                eq[:, e, 0:3] = 0.0; eq[:, e, 3:6] = rp; eq[:, e, 6:10] = rq; eq[:, e, 10] = 1.0
                                m.eq_data = wp.array(eq, dtype=m.eq_data.dtype)
                                act[:, e] = True
                            wp.copy(d.eq_active, wp.array(act, dtype=bool))
                        for _ in range(SUB):
                            mjw.step(m, d)
                    wp.synchronize()

                t = time.perf_counter()
                m = mjw.put_model(M)
                d = mjw.put_data(M, d0, nworld=W, nconmax=a.nconmax, njmax=a.njmax)
                wp.synchronize(); init_s = time.perf_counter() - t
                t = time.perf_counter(); mjw.step(m, d); wp.synchronize(); first_s = time.perf_counter() - t
                times, util = [], None
                for rep in range(a.repeats):
                    smp = WL.GpuSampler(); smp.start()
                    t = time.perf_counter(); episode(m, d); times.append(time.perf_counter() - t)
                    util = smp.result()
                qpos, qvel = d.qpos.numpy().astype(float), d.qvel.numpy().astype(float)
                ok = outcome(qpos, qvel)
                nacon, nefc = int(d.nacon.numpy()[0]), d.nefc.numpy()
                both = sorted(set(cpu_final) & set(range(W))) if a.first_seed == 0 else []
                diff = [float(np.linalg.norm(qpos[s, adr:adr + 3] - cpu_final[s][0][adr:adr + 3])) for s in both for adr in ITEM_Q]
                agree = [bool(x) for s in both for x in (outcome(cpu_final[s][0], cpu_final[s][1]) == ok[s])]
                T = float(np.median(times))
                row = {"worlds": W, "initialisation_s": init_s, "first_step_with_kernel_compilation_s": first_s, "execution_s": times, "execution_s_median": T,
                       "world_steps_per_s_median": W * STEPS / T, "world_steps_per_s_min": W * STEPS / max(times), "world_steps_per_s_max": W * STEPS / min(times),
                       "steps_per_s_per_world": STEPS / T, "batch_step_ms": 1000 * T / STEPS, "episodes_per_s": W / T,
                       "gpu_memory_allocated_by_warp_mb": float(wp.get_mempool_used_bytes(dev) / 2 ** 20) if hasattr(wp, "get_mempool_used_bytes") else None, **util,
                       "parts_in_container_at_rest": int(ok.sum()), "parts": int(ok.size), "worlds_all_parts_ok": int(ok.all(-1).sum()),
                       "parts_ok_by_item": {str(n): int(ok[:, k].sum()) for k, n in enumerate(R["item_ids"])}, "finite": bool(np.isfinite(qpos).all()),
                       "contacts_at_end_per_world": nacon / W, "contact_overflow": bool(nacon >= a.nconmax * W), "max_constraint_rows": int(nefc.max()), "constraint_overflow": bool(nefc.max() >= a.njmax),
                       "against_cpu_same_seeds": {"seeds": len(both), "final_part_position_difference_mm_median": 1000 * float(np.median(diff)) if diff else None,
                                                  "final_part_position_difference_mm_max": 1000 * float(np.max(diff)) if diff else None,
                                                  "same_outcome_parts": int(sum(agree)), "parts": len(agree)}}
                out["gpu"].append(row)
                WL.save_json(out, path)
                print("[gpu]", json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items() if k != "execution_s"}), flush=True)
                del m, d
        except Exception as e:  # noqa: BLE001
            out["errors"].append({"worlds": W, "error": f"{type(e).__name__}: {e}"[:1500]})
            print("[gpu] FAILED", W, f"{type(e).__name__}: {str(e)[:600]}", flush=True)
        WL.save_json(out, path)
    out["gpu"].sort(key=lambda r: r["worlds"]); out["cpu"].sort(key=lambda r: r["workers"])
    WL.save_json(out, path)
    print("wrote", a.out)


if __name__ == "__main__":
    main()

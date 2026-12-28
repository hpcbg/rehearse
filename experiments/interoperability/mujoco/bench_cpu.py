"""Step 6a: CPU cost of one pick-carry-place cycle in MuJoCo, on one core.

    .envs/mujoco/bin/python mujoco/bench_cpu.py            # all parts
    .envs/mujoco/bin/python mujoco/bench_cpu.py --quick     # 2 repeats, for a test

No rendering. One cycle = WISEPACK's PlacementSequence for one pipe (weld grip),
from HOME to settled in the bin, with N more pipes already lying settled in the
cell. Times are CPU seconds of the process (time.process_time), pinned to one
performance core. Writes results/raw/bench_mujoco_cpu.json.
"""
import argparse, json, math, os, sys, time
from multiprocessing import Process, Queue
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STEEL = 7850.0
P_CORES = [0, 2, 4, 6, 8, 10, 12, 14]          # one logical CPU per performance core (lscpu)
E_CORES = [16, 17, 18, 19, 20, 21, 22, 23]     # efficiency cores


def extra_pipes(n, seed=0):
    """n settled pipes: diameter 40-70 mm, length 150-250 mm, 3 mm wall steel tube.
    8 stacked in the second bin, the rest lying on free table areas, 7 of them
    crosswise on top of others."""
    rng = np.random.default_rng(seed)
    X, Y = [math.sqrt(0.5), 0, math.sqrt(0.5), 0], [math.sqrt(0.5), -math.sqrt(0.5), 0, 0]   # cylinder axis along world X / Y
    slots = []
    for layer, ys in ((0, (0.365, 0.438, 0.511)), (1, (0.365, 0.438, 0.511)), (2, (0.40, 0.475))):
        slots += [((0.798, y, 0.408 + 0.036 + 0.072 * layer), X, 0.07, 0.25) for y in ys][: 3 if layer < 2 else 2]
    # behind the robot, clear of its base (|y| > 0.15)
    a1 = [((-0.245, -0.55 + 0.08 * k, 0.436), X, 0.07, 0.25) for k in (0, 1, 2, 3, 4, 9, 10, 11, 12, 13, 14)]
    c = [((x, y, 0.436), X, 0.07, 0.25) for y in (-0.55, -0.47) for x in (0.05, 0.32, 0.59)]
    dd = [((x, 0.64, 0.436), X, 0.07, 0.25) for x in (0.05, 0.32, 0.59)]
    e = [((x, y, 0.436), X, 0.07, 0.25) for y in (0.14, 0.22) for x in (0.20, 0.47, 0.69)]
    a2 = [((x, y, 0.436 + 0.075), Y, 0.07, 0.25) for y in (-0.39, 0.37) for x in (-0.30, -0.19)]   # crosswise on a1
    c2 = [((x, -0.51, 0.436 + 0.075), Y, 0.07, 0.25) for x in (0.05, 0.32, 0.59)]                  # crosswise on c
    slots = slots[:8] + a1 + c + dd + e + a2 + c2
    assert len(slots) >= 40
    out = []
    for k, (pos, quat, dmax, lmax) in enumerate(slots[:n]):
        d = rng.uniform(0.040, dmax)
        L = rng.uniform(0.150, lmax)
        r, ri = d / 2, d / 2 - 0.003
        out.append({"item_id": f"extra-{k:03d}", "body": f"extra_{k:03d}", "pos": list(pos), "quat": quat,
                    "radius": r, "length": L, "mass": STEEL * math.pi * (r * r - ri * ri) * L})
    return out


def scaling_worker(n, substeps, pin, rounds, start, q):
    """Compile once, wait for the common start signal, then run `rounds` episodes of 4 cycles."""
    os.sched_setaffinity(0, {pin})
    import wisepack_mj as W
    cell = W.Cell("panda", substeps=substeps, extra_items=extra_pipes(n))
    W.run_episode(cell=cell, grip="weld", count=1, settle_frames=360)       # warm-up, not timed
    q.put("ready")
    start.wait()
    t0, sim, ok = time.perf_counter(), 0.0, 0
    for _ in range(rounds):
        r = W.run_episode(cell=cell, grip="weld", count=4, settle_frames=360)
        sim += sum(x["sim_s"] for x in r["items"]) + 6.0                     # + the 360 settle frames
        ok += r["n_success"]
    q.put({"sim_s": sim, "wall_s": time.perf_counter() - t0, "ok": ok, "cycles": 4 * rounds})


def cycle(n, substeps, hollow=0, pin=None, cycles=1, q=None):
    if pin is not None:
        os.sched_setaffinity(0, {pin})
    import wisepack_mj as W
    cell = W.Cell("panda", substeps=substeps, extra_items=extra_pipes(n), hollow_segments=hollow)
    t0 = time.perf_counter()
    r = W.run_episode(cell=cell, grip="weld", count=cycles, settle_frames=360)
    it = r["items"]
    start, final = r["start_poses"], r["final_poses"]
    moved = [1000 * float(np.linalg.norm(np.array(final[k]["position_m"]) - np.array(start[k]["position_m"])))
             for k in final if k.startswith("extra-")]
    out = {"n_settled": n, "substeps": substeps, "timestep_ms": 1000 * cell.dt, "hollow_segments": hollow,
           "cpu_s": [x["cpu_s"] for x in it], "sim_s": [x["sim_s"] for x in it], "frames": [x["frames"] for x in it],
           "success": [bool(x["success"]) for x in it], "mean_contacts": [x["mean_contacts"] for x in it],
           "ngeom": int(cell.m.ngeom), "nv": int(cell.m.nv), "nan": r["nan"],
           "extra_max_move_mm_during_cycle": max(moved) if moved else 0.0, "wall_s": time.perf_counter() - t0}
    if q is not None:
        q.put(out)
    return out


def isolated(**kw):
    """Run one measurement in a fresh process."""
    q = Queue()
    p = Process(target=cycle, kwargs=dict(kw, q=q))
    p.start()
    out = q.get()
    p.join()
    return out


def stats(v):
    return {"median": float(np.median(v)), "min": float(np.min(v)), "max": float(np.max(v)), "n": len(v)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    reps = 2 if a.quick else 5
    res = {"machine": open("/proc/cpuinfo").read().split("model name")[1].split("\n")[0].strip(": \t"),
           "pinned_cpu": P_CORES[0], "repeats": reps, "grid": [], "hollow": [], "scaling": []}
    for n in (0, 4, 10, 20, 40):
        for sub in (4, 8, 16):
            runs = [isolated(n=n, substeps=sub, pin=P_CORES[0]) for _ in range(reps)]
            row = {"n_settled": n, "substeps": sub, "timestep_ms": runs[0]["timestep_ms"],
                   "cpu_s_per_cycle": stats([r["cpu_s"][0] for r in runs]), "sim_s_per_cycle": runs[0]["sim_s"][0],
                   "cpu_s_per_sim_s": stats([r["cpu_s"][0] / r["sim_s"][0] for r in runs]),
                   "mean_contacts": runs[0]["mean_contacts"][0], "success": all(r["success"][0] for r in runs),
                   "nan": any(r["nan"] for r in runs), "extra_max_move_mm": runs[0]["extra_max_move_mm_during_cycle"],
                   "bodies_nv": runs[0]["nv"]}
            res["grid"].append(row)
            print(f"N={n:2d} dt={row['timestep_ms']:.2f} ms: {row['cpu_s_per_cycle']['median']:.3f} s CPU per cycle "
                  f"[{row['cpu_s_per_cycle']['min']:.3f}-{row['cpu_s_per_cycle']['max']:.3f}], {row['sim_s_per_cycle']:.1f} s simulated, "
                  f"{row['mean_contacts']:.0f} contacts, ok={row['success']}, settled pipes moved <= {row['extra_max_move_mm']:.1f} mm", flush=True)
    for n, seg in ((10, 0), (10, 8), (10, 16)):
        runs = [isolated(n=n, substeps=8, hollow=seg, pin=P_CORES[0]) for _ in range(reps)]
        row = {"n_settled": n, "hollow_segments": seg, "timestep_ms": runs[0]["timestep_ms"], "ngeom": runs[0]["ngeom"],
               "cpu_s_per_cycle": stats([r["cpu_s"][0] for r in runs]), "sim_s_per_cycle": runs[0]["sim_s"][0],
               "cpu_s_per_sim_s": stats([r["cpu_s"][0] / r["sim_s"][0] for r in runs]),
               "mean_contacts": runs[0]["mean_contacts"][0], "success": all(r["success"][0] for r in runs)}
        res["hollow"].append(row)
        print(f"hollow segments={seg:2d} N={n}: {row['cpu_s_per_cycle']['median']:.3f} s per cycle, {row['cpu_s_per_sim_s']['median']:.4f} CPU s per simulated s, "
              f"{row['mean_contacts']:.0f} contacts, {row['ngeom']} geoms, ok={row['success']}", flush=True)
    order = P_CORES + E_CORES
    from multiprocessing import Event
    for procs in (1, 2, 4, 8, 16):
        thr = []
        for _ in range(reps):
            q, start = Queue(), Event()
            ps = [Process(target=scaling_worker, args=(10, 8, order[k], 3, start, q)) for k in range(procs)]
            [p.start() for p in ps]
            [q.get() for _ in ps]                      # all compiled and warm
            t0 = time.perf_counter(); start.set()
            outs = [q.get() for _ in ps]
            wall = time.perf_counter() - t0
            [p.join() for p in ps]
            thr.append({"sim_s_per_wall_s": sum(o["sim_s"] for o in outs) / wall,
                        "cycles_per_s": sum(o["cycles"] for o in outs) / wall})
        row = {"processes": procs, "cpus": order[:procs], "cycles_per_wall_s": stats([t["cycles_per_s"] for t in thr]),
               "sim_s_per_wall_s": stats([t["sim_s_per_wall_s"] for t in thr])}
        res["scaling"].append(row)
        print(f"{procs:2d} processes: {row['sim_s_per_wall_s']['median']:.0f} simulated s per wall s "
              f"[{row['sim_s_per_wall_s']['min']:.0f}-{row['sim_s_per_wall_s']['max']:.0f}], {row['cycles_per_wall_s']['median']:.1f} cycles per s", flush=True)
    base = res["scaling"][0]["sim_s_per_wall_s"]["median"]
    for row in res["scaling"]:
        row["speedup"] = row["sim_s_per_wall_s"]["median"] / base
        row["efficiency"] = row["speedup"] / row["processes"]

    # batch of 40 parts: part k is placed while k pipes already lie settled (CALCULATED from the grid, linear interpolation)
    res["batch40"] = []
    for sub in (4, 8, 16):
        pts = sorted((r["n_settled"], r["cpu_s_per_cycle"]["median"]) for r in res["grid"] if r["substeps"] == sub)
        xs, ys = zip(*pts)
        total = float(sum(np.interp(k, xs, ys) for k in range(40)))
        res["batch40"].append({"substeps": sub, "timestep_ms": 1000 / (60 * sub), "cpu_s_batch": total,
                               "core_hours_batch": total / 3600, "assumed_core_hours": 0.5,
                               "ratio_to_assumption": total / 3600 / 0.5})
        print(f"batch of 40 at {1000/(60*sub):.2f} ms: {total:.1f} CPU s = {total/3600:.5f} core-hours ({100*total/3600/0.5:.2f}% of the assumed 0.5)")
    json.dump(res, open(os.path.join(EXP, "results", "raw", "bench_mujoco_cpu.json"), "w"), indent=1)


if __name__ == "__main__":
    main()

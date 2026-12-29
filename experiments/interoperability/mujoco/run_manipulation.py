"""Step 5 in MuJoCo: variants 2+3 (WISEPACK controller, weld grip) and 4 (friction grip).

    .envs/mujoco/bin/python mujoco/run_manipulation.py --grip weld     --count 4
    .envs/mujoco/bin/python mujoco/run_manipulation.py --grip friction --count 4 [--set gripper_max_force=70 ...]

For each call: 20 runs with fixed perturbation seeds 0..19 (up to 5 mm, 5 deg per
pipe), one unperturbed run, and one seed run 5 times for reproducibility.
Writes results/raw/mujoco_<tag>.json (one record per run, per item).
"""
import argparse, json, os, sys, time
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def one(job):
    os.environ["OMP_NUM_THREADS"] = "1"
    import wisepack_mj as W
    r = W.run_episode(**job)
    r.pop("trajectory", None); r.pop("log_tail", None)
    return r


def parse_set(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        try:
            out[k] = float(v) if "." in v or "e" in v.lower() else int(v)
        except ValueError:
            out[k] = v
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default="panda")
    ap.add_argument("--grip", choices=("weld", "friction"), default="weld")
    ap.add_argument("--count", type=int, default=4, help="pipes per run: 1 = single pick, 4 = all four")
    ap.add_argument("--substeps", type=int, default=8)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--repeat-seed", type=int, default=7)
    ap.add_argument("--repeats", type=int, default=5)
    ap.add_argument("--set", action="append", help="recorded model override, e.g. gripper_max_force=70")
    ap.add_argument("--grip-dwell", type=int, default=0,
                    help="frames the controller waits after closing the gripper before it lifts (0 = WISEPACK unchanged)")
    ap.add_argument("--tag", default="")
    ap.add_argument("--procs", type=int, default=8)
    ap.add_argument("--parts", default="", help="list of parts that replace the preset's pipes (with --xml and --name-map of the cell that holds them)")
    ap.add_argument("--xml", default=""); ap.add_argument("--name-map", default="")
    ap.add_argument("--out", default="", help="result file (default results/raw/mujoco_manip_<robot>_<tag>.json)")
    a = ap.parse_args()
    ov = parse_set(a.set)
    base = dict(robot=a.robot, grip=a.grip, count=a.count, substeps=a.substeps, overrides=ov or None, grip_dwell=a.grip_dwell)
    if a.parts:
        base.update(parts=os.path.abspath(a.parts), cell_kwargs={"xml": os.path.abspath(a.xml), "name_map": os.path.abspath(a.name_map)})
    jobs = ([dict(base, perturb_seed=None)] + [dict(base, perturb_seed=s) for s in range(a.seeds)]
            + [dict(base, perturb_seed=a.repeat_seed) for _ in range(a.repeats)])
    t = time.time()
    with Pool(a.procs) as pool:
        runs = pool.map(one, jobs)
    nominal, seeded, rep = runs[0], runs[1:1 + a.seeds], runs[1 + a.seeds:]
    items = [it for r in seeded for it in r["items"]]
    ok = [it["success"] for it in items]
    perr = [it["position_error_mm"] for it in items if it["position_error_mm"] is not None]
    aerr = [it["axis_error_deg"] for it in items if it["axis_error_deg"] is not None]
    # reproducibility: spread of the final poses over identical runs
    keys = sorted(rep[0]["final_poses"])
    P = np.array([[r["final_poses"][k]["position_m"] for k in keys] for r in rep])
    summary = {
        "variant": f"{a.grip} grip, WISEPACK PlacementSequence and differential IK in MuJoCo",
        "pipes_per_run": a.count, "runs": len(seeded), "overrides": ov, "grip_dwell_frames": a.grip_dwell,
        "timestep_s": runs[0]["timestep_s"],
        "success_pipes": int(sum(ok)), "attempted_pipes": len(ok), "success_rate": float(np.mean(ok)),
        "runs_all_pipes_ok": int(sum(r["n_success"] == len(r["items"]) for r in seeded)),
        "wisepack_ok_pipes": int(sum(it["wisepack_ok"] for it in items)),
        "settled_pipes": int(sum(it["settled"] for it in items)),
        "nominal_run_success": f"{nominal['n_success']}/{len(nominal['items'])}",
        "position_error_mm": {"median": float(np.median(perr)), "p10": float(np.percentile(perr, 10)), "p90": float(np.percentile(perr, 90)), "min": float(np.min(perr)), "max": float(np.max(perr))} if perr else None,
        "axis_error_deg": {"median": float(np.median(aerr)), "p10": float(np.percentile(aerr, 10)), "p90": float(np.percentile(aerr, 90)), "max": float(np.max(aerr))} if aerr else None,
        "sim_s_per_pick": {"median": float(np.median([it["sim_s"] for it in items])), "min": float(np.min([it["sim_s"] for it in items])), "max": float(np.max([it["sim_s"] for it in items]))},
        "cpu_s_per_pick": {"median": float(np.median([it["cpu_s"] for it in items]))},
        "grasp_normal_force_N_at_lift": {"median": float(np.median([it["grasp"].get("LIFT", 0.0) for it in items if it.get("grasp")] or [0]))},
        "failure_reasons": sorted({(it["reasons"][0][:90] if it["reasons"] else ("not at rest" if not it["at_rest"] else ("outside bin" if not it["inside_footprint"] else "above rim"))) for it in items if not it["success"]}),
        "reproducibility": {"seed": a.repeat_seed, "repeats": a.repeats,
                            "max_final_position_spread_mm": float(1000 * np.max(P.max(0) - P.min(0))),
                            "bitwise_identical": bool(np.all(P == P[0]))},
        "success_by_item": {i: f"{sum(it['success'] for it in items if it['item_id'] == i)}/{sum(1 for it in items if it['item_id'] == i)}" for i in sorted({it['item_id'] for it in items})},
        "dropped_pipes": int(sum(1 for it in items if it.get("dropped"))),
        "nan_runs": int(sum(r["nan"] for r in runs)),
        "wall_s_total": time.time() - t,
    }
    tag = a.tag or f"{a.grip}_{a.count}pipes" + ("".join(f"_{k}-{v}" for k, v in ov.items())) + (f"_dwell{a.grip_dwell}" if a.grip_dwell else "")
    path = os.path.abspath(a.out) if a.out else os.path.join(EXP, "results", "raw", f"mujoco_manip_{a.robot}_{tag}.json")
    json.dump({"summary": summary, "nominal": nominal, "seeded": seeded, "repeats": rep}, open(path, "w"), indent=1)
    print(json.dumps(summary, indent=1))
    print("wrote", path)


if __name__ == "__main__":
    main()

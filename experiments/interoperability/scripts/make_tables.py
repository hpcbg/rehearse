"""Collect every number used in the reports from the raw result files.

    .envs/mujoco/bin/python scripts/make_tables.py     -> results/raw/tables.md, results/raw/tables.json
"""
import json, os
import numpy as np
EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R = os.path.join(EXP, "results", "raw")
L = lambda n: json.load(open(os.path.join(R, n)))
man = L("export_manifest_panda.json")
out, T = [], {}
P = out.append
q = lambda v, p: float(np.percentile(v, p))

# bins: inner box of each container, from the layout that both simulators use
import sys
sys.path.insert(0, os.path.join(EXP, "mujoco"))
import wisepack_mj as W
lay = W.layout_for_robot(W.load_registry().resolve(explicit="panda"))
BINS = {c: (lay.container_origin_for(c), (0.300, 0.220, 0.150)) for c in ("CNT-01", "CNT-02")}


def in_bin(p):
    for (o, s) in BINS.values():
        if all(o[k] <= p[k] <= o[k] + s[k] for k in range(3)):
            return True
    return False


def manip(sim, name):
    d = L(f"{sim}_manip_panda_{name}.json")
    s, runs = d["summary"], d["seeded"]
    items = [it for r in runs for it in r["items"]]
    end = [sum(in_bin(r["final_poses"][it["item_id"]]["position_m"]) for it in r["items"]) for r in runs]
    perr = [it["position_error_mm"] for it in items if it["success"] and it["position_error_mm"] is not None]
    aerr = [it["axis_error_deg"] for it in items if it["success"] and it["axis_error_deg"] is not None]
    rep = d["repeats"]
    rep_end = [sum(in_bin(r["final_poses"][it["item_id"]]["position_m"]) for it in r["items"]) for r in rep]
    return {"success": s["success_pipes"], "tried": s["attempted_pipes"], "runs_ok": s["runs_all_pipes_ok"], "runs": s["runs"],
            "end_in_bin": int(sum(end)), "runs_all_in_bin_at_end": int(sum(e == s["pipes_per_run"] for e in end)),
            "dropped": s.get("dropped_pipes"), "perr": perr, "aerr": aerr,
            "sim_s": s["sim_s_per_pick"]["median"], "rep_bitwise": s["reproducibility"]["bitwise_identical"],
            "rep_spread_mm": s["reproducibility"]["max_final_position_spread_mm"], "rep_end_in_bin": rep_end,
            "reasons": s["failure_reasons"], "raw": d}


rows = [("Weld grip, 1 pipe", "weld_1pipes", "weld_1pipes_physics"), ("Weld grip, 4 pipes", "weld_4pipes", "weld_4pipes_physics"),
        ("Friction grip, 4 pipes, controller unchanged", "friction_4pipes", "friction_4pipes_physics")]
P("## A. Pick, carry and place: same controller, same seeds, both simulators\n")
P("20 runs per row with start offsets up to 5 mm and 5 deg (seeds 0-19). Success per pipe = in the bin, below the rim, slower than 0.01 m/s and 0.10 rad/s, judged when WISEPACK's sequence ends for that pipe. *Still in a bin at the end* is judged after the last pipe of the run.\n")
P("| Case | Simulator | Pipes placed | Runs with all pipes placed | Still in a bin at the end of the run | Distance to planned position, successful pipes: median (10%-90%) mm | Axis error: median (90%) deg | Simulated time per pipe, median s |")
P("|---|---|---|---|---|---|---|---|")
T["manip"] = {}
for label, mj, iz in rows:
    for sim, name in (("MuJoCo", mj), ("Isaac Sim", iz)):
        r = manip("mujoco" if sim == "MuJoCo" else "isaac", name)
        T["manip"][f"{label} / {sim}"] = {k: v for k, v in r.items() if k not in ("raw", "perr", "aerr")}
        pe = f"{q(r['perr'],50):.0f} ({q(r['perr'],10):.0f}-{q(r['perr'],90):.0f})" if r["perr"] else "-"
        ae = f"{q(r['aerr'],50):.1f} ({q(r['aerr'],90):.1f})" if r["aerr"] else "-"
        P(f"| {label} | {sim} | {r['success']}/{r['tried']} | {r['runs_ok']}/{r['runs']} | {r['end_in_bin']}/{r['tried']} | {pe} | {ae} | {r['sim_s']:.1f} |")
P("\nFriction grip in MuJoCo with recorded changes (20 runs, 4 pipes each):\n")
P("| Change | Pipes placed | Pipes lost from the hand | Finger force on the pipe when the lift starts, median N |")
P("|---|---|---|---|")
for label, name in (("none (controller and model as converted)", "friction_4pipes"), ("controller waits 45 frames (0.75 s) for the fingers to close", "friction_4pipes_dwell45"),
                    ("+ finger force limit 7.2 -> 70 N and finger stiffness 400 -> 5000 N/m", "friction_4pipes_strong_gripper"),
                    ("+ hand 15 mm lower, elliptic friction cones, impratio 10", "friction_4pipes_best_effort")):
    s = L(f"mujoco_manip_panda_{name}.json")["summary"]
    P(f"| {label} | {s['success_pipes']}/{s['attempted_pipes']} | {s['dropped_pipes']}/{s['attempted_pipes']} | {s['grasp_normal_force_N_at_lift']['median']:.1f} |")

# difference between simulators, same seed, same pipe
mj, iz = L("mujoco_manip_panda_weld_4pipes.json"), L("isaac_manip_panda_weld_4pipes_physics.json")
dpos, dax = [], []
for a, b in zip(mj["seeded"], iz["seeded"]):
    for x, y in zip(a["items"], b["items"]):
        if x["success"] and y["success"]:
            dpos.append(1000 * float(np.linalg.norm(np.array(x["position_m"]) - np.array(y["position_m"]))))
            ax = lambda qq: W.q_rot(qq, [0, 0, 1])
            dax.append(float(np.degrees(np.arccos(min(1.0, abs(float(np.dot(ax(x["quat_wxyz"]), ax(y["quat_wxyz"]))))))))) 
T["between_simulators"] = {"n": len(dpos), "pos_mm": [q(dpos, p) for p in (10, 50, 90, 100)], "axis_deg": [q(dax, p) for p in (10, 50, 90, 100)]}
P(f"\nSame seed, same pipe, MuJoCo against Isaac Sim (weld grip, 4 pipes, {len(dpos)} pipes placed in both): final position differs by "
  f"{q(dpos,50):.0f} mm in the median (10%-90%: {q(dpos,10):.0f}-{q(dpos,90):.0f} mm, max {q(dpos,100):.0f} mm); pipe axis by {q(dax,50):.1f} deg in the median "
  f"(90%: {q(dax,90):.1f} deg, max {q(dax,100):.0f} deg). The bin is 300 x 220 mm inside.\n")

P("## B. Reproducibility: one seed, five identical runs\n")
P("| Case | Simulator | Final positions bit-identical | Largest spread of a final position, mm | Pipes in a bin at the end, per run |")
P("|---|---|---|---|---|")
for label, mjn, izn in rows:
    for sim, name in (("MuJoCo", mjn), ("Isaac Sim", izn)):
        r = manip("mujoco" if sim == "MuJoCo" else "isaac", name)
        P(f"| {label} | {sim} | {'yes' if r['rep_bitwise'] else 'no'} | {r['rep_spread_mm']:.3f} | {r['rep_end_in_bin']} |")
P("\nMuJoCo: each run is a new process. Isaac Sim: the five runs follow each other in one process, with pipes and arm put back in between.\n")

rp = L("replay_isaac_panda.json")
T["replay"] = rp
P("## C. Variant 1: Isaac Sim joint targets replayed in MuJoCo (4 pipes, weld, no controller)\n")
P(f"- Pipes placed: MuJoCo {rp['mujoco_success_pipes']}/4, Isaac Sim {rp['isaac_success_pipes']}/4.")
P(f"- Arm joint difference during the run: RMS {rp['arm_joint_error_rad']['rms']:.4f} rad, 95% {rp['arm_joint_error_rad']['p95']:.4f} rad, max {rp['arm_joint_error_rad']['max']:.3f} rad.")
P(f"- Hand position difference: median {rp['hand_position_error_mm']['median']:.1f} mm, 95% {rp['hand_position_error_mm']['p95']:.1f} mm, max {rp['hand_position_error_mm']['max']:.1f} mm.")
P("- Final pipe position difference: " + ", ".join(f"{k} {v['final_position_difference_mm']:.0f} mm" for k, v in rp["final"].items()) + ".\n")

rc = L("roll_calibration.json")
P("## D. Rolling resistance and stability at rest\n")
P("| Test | Isaac Sim | MuJoCo, converter output | MuJoCo, corrected |")
P("|---|---|---|---|")
raw = next(r for r in rc["mujoco"] if r["case"].startswith("converted")); pat = next(r for r in rc["mujoco"] if r["case"].startswith("patched"))
P(f"| Pipe nudged to 0.03 m/s: speed after 1 s | {rc['isaac']['speed_at_1s_mps']:.4f} m/s | {raw['speed_at_1s_mps']:.4f} m/s | {pat['speed_at_1s_mps']:.4f} m/s |")
P(f"| Distance rolled in 10 s | {rc['isaac']['distance_10s_mm']:.0f} mm (asleep after {rc['isaac']['asleep_at_frame']/60:.1f} s) | {raw['distance_10s_mm']:.0f} mm (stopped by the next pipe) | {pat['distance_10s_mm']:.0f} mm |")
ab = {r["removed"]: r for r in L("patch_ablation.json")["rows"]}
ck = L("check_mujoco_panda.json")["detail"]["hold"]
P(f"| Pipes at rest for 5 s: largest sinking / sideways drift | - | {ab['all (converter output + harness)']['rest_sink_mm']:.1f} mm / {ab['all (converter output + harness)']['rest_drift_mm']:.0f} mm | {max(ck['sunk_mm'].values()):.3f} mm / {max(ck['moved_mm'].values()):.3f} mm |")
P("\n## E. Corrections: what happens when one is left out (MuJoCo, weld grip, 6 starts x 4 pipes)\n")
P("| Correction left out | Sinking at rest, mm | Drift at rest, mm | Pipes placed |")
P("|---|---|---|---|")
for k, r in ab.items():
    P(f"| {k} | {r['rest_sink_mm']:.3f} | {r['rest_drift_mm']:.3f} | {r['weld_pipes_ok']}/{r['weld_pipes_tried']} |")
T["ablation"] = ab

b = L("bench_mujoco_cpu.json")
T["bench"] = b
P(f"\n## F. CPU cost in MuJoCo, one performance core of the {b['machine']}, no rendering\n")
P("One cycle = one pipe from HOME to settled in the bin (weld grip). Median of 5 runs, range in brackets.\n")
P("| Pipes already lying settled | Contacts (mean) | Time step 4.17 ms | 2.08 ms | 1.04 ms |")
P("|---|---|---|---|---|")
for n in (0, 4, 10, 20, 40):
    g = {r["substeps"]: r for r in b["grid"] if r["n_settled"] == n}
    P(f"| {n} | {g[8]['mean_contacts']:.0f} | " + " | ".join(f"{g[s]['cpu_s_per_cycle']['median']:.3f} s [{g[s]['cpu_s_per_cycle']['min']:.3f}-{g[s]['cpu_s_per_cycle']['max']:.3f}]" for s in (4, 8, 16)) + " |")
P(f"\nSimulated time per cycle: {min(r['sim_s_per_cycle'] for r in b['grid']):.1f}-{max(r['sim_s_per_cycle'] for r in b['grid']):.1f} s. All cycles succeeded: {all(r['success'] for r in b['grid'])}. No NaN: {not any(r['nan'] for r in b['grid'])}.\n")
P("| Batch of 40 parts (calculated: part k is handled with k pipes settled) | CPU seconds | Core-hours | Share of the assumed 0.5 core-hours |")
P("|---|---|---|---|")
for r in b["batch40"]:
    P(f"| time step {r['timestep_ms']:.2f} ms | {r['cpu_s_batch']:.1f} | {r['core_hours_batch']:.4f} | {100*r['ratio_to_assumption']:.2f}% |")
P("\n| Hollow pipes (10 settled, 2.08 ms) | Geoms | Contacts | CPU s per cycle | CPU s per simulated s |")
P("|---|---|---|---|---|")
for r in b["hollow"]:
    P(f"| {'solid cylinder' if not r['hollow_segments'] else 'tube made of %d boxes' % r['hollow_segments']} | {r['ngeom']} | {r['mean_contacts']:.0f} | {r['cpu_s_per_cycle']['median']:.3f} | {r['cpu_s_per_sim_s']['median']:.4f} |")
P("\n| Processes (one per core; 8 performance cores first, then efficiency cores) | Simulated s per wall s | Cycles per s | Speed-up | Efficiency |")
P("|---|---|---|---|---|")
for r in b["scaling"]:
    P(f"| {r['processes']} | {r['sim_s_per_wall_s']['median']:.0f} [{r['sim_s_per_wall_s']['min']:.0f}-{r['sim_s_per_wall_s']['max']:.0f}] | {r['cycles_per_wall_s']['median']:.1f} | {r['speedup']:.2f} | {100*r['efficiency']:.0f}% |")

P("\n## G. Simulator comparison, same task (4 pipes, weld grip, no extra pipes), no rendering\n")
izs, mjs = iz["summary"], mj["summary"]
iza = L("isaac_manip_panda_weld_4pipes_app.json")["summary"]
P("| | MuJoCo 4.2.0 | Isaac Sim 6.0.1, physics only | Isaac Sim 6.0.1, with rendering (as WISEPACK runs it) |")
P("|---|---|---|---|")
P(f"| Physics step | 2.08 ms (8 per control frame) | 16.7 ms (1 per control frame) | 16.7 ms |")
P(f"| Simulated time per pipe, median | {mjs['sim_s_per_pick']['median']:.1f} s | {izs['sim_s_per_pick']['median']:.1f} s | {iza['sim_s_per_pick']['median']:.1f} s |")
mjw = float(np.median([it["wall_s"] for r in mj["seeded"] for it in r["items"]]))
P(f"| Wall time per pipe, median | {mjw:.3f} s | {izs['wall_s_per_pick']['median']:.2f} s | {iza['wall_s_per_pick']['median']:.2f} s |")
P(f"| CPU time per pipe, all threads, median | {mjs['cpu_s_per_pick']['median']:.3f} s | {izs['cpu_s_per_pick_all_threads']['median']:.1f} s | {iza['cpu_s_per_pick_all_threads']['median']:.1f} s |")
P(f"| Real-time factor (simulated / wall) | {mjs['sim_s_per_pick']['median']/mjw:.0f} | {izs['sim_s_per_pick']['median']/izs['wall_s_per_pick']['median']:.1f} | {iza['sim_s_per_pick']['median']/iza['wall_s_per_pick']['median']:.1f} |")
T["sim_compare"] = {"mujoco_wall": mjw, "mujoco_cpu": mjs['cpu_s_per_pick']['median'], "isaac_wall": izs['wall_s_per_pick']['median'], "isaac_cpu": izs['cpu_s_per_pick_all_threads']['median'],
                    "isaac_app_wall": iza['wall_s_per_pick']['median'], "isaac_app_cpu": iza['cpu_s_per_pick_all_threads']['median']}
P("\nBoth columns include WISEPACK's Python controller (60 calls per simulated second). Isaac Sim's times also include the tensor-API calls that the controller makes to read poses and Jacobians.\n")

w = L("bench_warp_N10.json")
T["warp"] = w
P(f"## H. MuJoCo Warp {w['mujoco_warp']} on the RTX 4090 against MuJoCo on one CPU core\n")
P(f"Scene: the cell with 14 pipes lying settled and the arm holding its home pose; {w['nv']} degrees of freedom, {w['settled_contacts_cpu']} contacts, time step {1000*w['timestep_s']:.2f} ms; no controller, no rendering. "
  f"Buffers: {w['nconmax_per_world']} contacts and {w['njmax_per_world']} constraint rows per world; no overflow in any run. First call (kernel compilation, excluded): up to 84 s, once.\n")
P(f"MuJoCo {w['mujoco_for_cpu_baseline']}, one core: {w['cpu_one_core_steps_per_s']['median']:.0f} steps/s [{w['cpu_one_core_steps_per_s']['min']:.0f}-{w['cpu_one_core_steps_per_s']['max']:.0f}]; a pipe moved {w['cpu_drift_check']['max_pipe_position_change_mm']:.4f} mm in {w['cpu_drift_check']['simulated_s']:.0f} simulated s.\n")
P("| Worlds | World-steps per s, median [range] | Against one CPU core | Largest pipe movement in 2.1 simulated s |")
P("|---|---|---|---|")
for r in w["gpu"]:
    P(f"| {r['nworld']} | {r['world_steps_per_s']['median']:.0f} [{r['world_steps_per_s']['min']:.0f}-{r['world_steps_per_s']['max']:.0f}] | {r['speedup_vs_one_cpu_core']:.2f} x | {r['max_pipe_position_change_mm']:.1f} mm |")
P("")
open(os.path.join(R, "tables.md"), "w").write("# Tables generated by scripts/make_tables.py from the raw result files\n\n" + "\n".join(out) + "\n")
json.dump(T, open(os.path.join(R, "tables.json"), "w"), indent=1, default=str)
print("\n".join(out))

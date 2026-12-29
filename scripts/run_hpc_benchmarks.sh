#!/usr/bin/env bash
# Scalability study on one workstation: CPU strong and weak scaling, core kinds, GPU batching, CPU against GPU.
# Usage: scripts/run_hpc_benchmarks.sh [prepare|strong|weak|cores|gpu|manipulation|hybrid|plots|all]
# Needs: PY (python with usd-core, mujoco, matplotlib), NEWTON_PY (python with newton, mujoco, mujoco_warp).
# Nothing else should run on the machine. Check that nobody else is using the CPU or the GPU first.
# Raw results: results/hpc/raw/. Report: results/hpc-scalability-report.md. Figures: docs/figures/performance/.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-$PWD/experiments/interoperability/.envs/mujoco/bin/python}
NEWTON_PY=${NEWTON_PY:-$PWD/experiments/interoperability/.envs/newton/bin/python}
export WARP_CACHE_PATH=${WARP_CACHE_PATH:-$PWD/experiments/interoperability/.envs/.warp-cache}
WHAT=${1:-all}
R=results/hpc/raw
B=local_assets/bench
S=scenes/npp/stage_2_primary_circuit
WORKERS=${WORKERS:-1,2,4,8,12,16,24}
WORLDS=${WORLDS:-32,64,128,256,512,1024,2048,4096}
ADDED=${ADDED:-"0 50 100 200 400"}          # parts added to the 27 detached parts of the area: 27, 77, 127, 227, 427 active parts
REPEATS=${REPEATS:-3}
mkdir -p $R $B local_assets/hpc
is() { [[ $WHAT == "$1" || $WHAT == all ]]; }

if is prepare; then
  for n in $ADDED; do                        # area models, as scripts/run_npp_experiments.sh makes them
    [[ -f $B/npp_036_add$n.xml ]] && continue
    $PY scripts/activate_area_physics.py --areas-dir $S/areas --area npp_036 --handling compact_arm --add-parts $n --drop 145,60.7,151,62.2,0.06 --out $B/npp_036_add$n.usda
    $PY scripts/export_area_flat.py --stage $B/npp_036_add$n.usda --out $B/npp_036_add${n}_flat.usda
    (cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py ../../$B/npp_036_add${n}_flat.usda ../../$B/npp_036_add$n.xml)
  done
  [[ -f $S/skill/wp_npp_036_002/batch_1.xml ]] || $PY scripts/run_work_package.py --area npp_036     # skill scenes with the facility parts
  $PY scripts/record_skill_replay.py --out local_assets/hpc/replay_batch_1
fi
if is strong; then
  $PY scripts/bench_cpu_scaling.py --workload manipulation --mode strong --tasks 480 --workers $WORKERS --repeats $REPEATS --out $R/strong_manipulation.json
  $PY scripts/bench_cpu_scaling.py --workload area --mode strong --tasks 192 --workers $WORKERS --repeats $REPEATS --out $R/strong_area_127.json
fi
if is weak; then
  $PY scripts/bench_cpu_scaling.py --workload manipulation --mode weak --tasks-per-worker 20 --workers $WORKERS --repeats $REPEATS --out $R/weak_manipulation.json
  $PY scripts/bench_cpu_scaling.py --workload area --mode weak --tasks-per-worker 10 --workers $WORKERS --repeats $REPEATS --out $R/weak_area_127.json
fi
if is cores; then                            # performance cores, efficiency cores, second hardware threads
  for w in manipulation area; do
    t=240; [[ $w == area ]] && t=96
    $PY scripts/bench_cpu_scaling.py --workload $w --mode strong --tasks $t --policy p_e_smt --workers 1,8,16,24 --repeats $REPEATS --out $R/cores_${w}_p_e_smt.json
    $PY scripts/bench_cpu_scaling.py --workload $w --mode strong --tasks $t --policy e_only --workers 1,8 --repeats $REPEATS --out $R/cores_${w}_e_only.json
    $PY scripts/bench_cpu_scaling.py --workload $w --mode strong --tasks $t --policy p_smt --workers 2,8,16 --repeats $REPEATS --out $R/cores_${w}_p_smt.json
  done
fi
if is gpu; then
  for n in $ADDED; do
    $NEWTON_PY scripts/bench_gpu_batch.py --xml $B/npp_036_add$n.xml --worlds $WORLDS --cpu-workers 1,8,24 --repeats $REPEATS --out $R/gpu_batch_area_$((27 + n)).json
  done
fi
if is hybrid; then
  $NEWTON_PY scripts/bench_hybrid.py --xml $B/npp_036_add100.xml --worlds 2048 --repeats $REPEATS --out $R/hybrid_area_127.json
  $NEWTON_PY scripts/bench_hybrid.py --xml $B/npp_036_add0.xml --worlds 4096 --repeats $REPEATS --out $R/hybrid_area_27.json
fi
if is manipulation; then
  # resumable: finished rows stay in the output file; run under scripts/run_watched.sh to restart a stalled run
  $NEWTON_PY scripts/bench_manipulation_replay.py --replay local_assets/hpc/replay_batch_1 --worlds $WORLDS --cpu-workers 1,8,24 --repeats $REPEATS --out $R/manipulation_replay.json
fi
if is plots; then
  $PY scripts/plot_scalability.py
fi

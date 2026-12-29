#!/usr/bin/env bash
# Measurements on the nuclear decommissioning reference facility (configs/npp.yaml).
# Usage: scripts/run_npp_experiments.sh [generate|isaac|mujoco|instances|skill|render|all]
# Needs: PY (python with usd-core, mujoco), NEWTON_PY (python with newton, mujoco_warp), ISAAC (Isaac Sim python.sh).
# Check that nobody else is using the GPU before running the Isaac and MuJoCo Warp parts.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-$PWD/experiments/interoperability/.envs/mujoco/bin/python}
NEWTON_PY=${NEWTON_PY:-$PWD/experiments/interoperability/.envs/newton/bin/python}
ISAAC=${ISAAC:-${ISAAC_SIM_ROOT:-}/python.sh}
isaac() { env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH "$ISAAC" "$@"; }
WHAT=${1:-all}
STAGE=${STAGE:-stage_2_primary_circuit}
AREA=${AREA:-npp_036}                       # the robotic intervention area
ADDED=${ADDED:-"0 50 100 200 400"}          # detached parts added to the 27 of the stage, as load
DROP=${DROP:-145,60.7,151,62.2,0.06}        # free floor of the area where the added parts are laid
S=scenes/npp/$STAGE
B=local_assets/bench
R=results/npp/raw
mkdir -p $B $R

if [[ $WHAT == generate || $WHAT == all ]]; then
  for i in 1 2 3; do
    /usr/bin/time -f "%e s wall, %M kB peak, all stages" -o $R/generate_time_$i.txt $PY scripts/build_facility.py --config configs/npp.yaml > /dev/null
  done
fi

layers() {   # one physics layer per number of active parts
  for n in $ADDED; do
    $PY scripts/activate_area_physics.py --areas-dir $S/areas --area $AREA --handling compact_arm --add-parts $n --drop $DROP --out $B/${AREA}_add$n.usda
  done
}

if [[ $WHAT == isaac || $WHAT == all ]]; then
  layers
  isaac scripts/bench_isaac.py --stage $S/facility.usda --label "whole facility, $STAGE, static" --render-frames 300 --out $R/isaac_facility_static.json 2>&1 | grep "^\[bench\]"
  isaac scripts/bench_isaac.py --stage $S/areas/$AREA.usda --label "$AREA, static" --render-frames 300 --out $R/isaac_${AREA}_static.json 2>&1 | grep "^\[bench\]"
  for n in $ADDED; do
    isaac scripts/bench_isaac.py --stage $B/${AREA}_add$n.usda --label "$AREA, 27 + $n active parts" --out $R/isaac_${AREA}_add$n.json 2>&1 | grep "^\[bench\]"
  done
fi

if [[ $WHAT == mujoco || $WHAT == instances || $WHAT == all ]]; then
  layers
  for n in $ADDED; do
    $PY scripts/export_area_flat.py --stage $B/${AREA}_add$n.usda --out $B/${AREA}_add${n}_flat.usda
    (cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py ../../$B/${AREA}_add${n}_flat.usda ../../$B/${AREA}_add$n.xml --summary ../../$R/newton_${AREA}_add$n.json | tail -1)
  done
fi

if [[ $WHAT == mujoco || $WHAT == all ]]; then
  for n in $ADDED; do
    taskset -c 0 $PY scripts/bench_mujoco.py --xml $B/${AREA}_add$n.xml --label "$AREA, 27 + $n active parts" --out $R/mujoco_${AREA}_add$n.json
  done
fi

if [[ $WHAT == instances || $WHAT == all ]]; then   # independent instances of the same area model
  for n in 0 100; do
    WARP_CACHE_PATH=$PWD/experiments/interoperability/.envs/.warp-cache $NEWTON_PY scripts/bench_instances.py --xml $B/${AREA}_add$n.xml \
      --label "$AREA, 27 + $n active parts" --procs 1,2,4,8,16,24 --warp-worlds 1,16,64,256,1024 --out $R/instances_${AREA}_add$n.json
  done
fi

if [[ $WHAT == skill || $WHAT == all ]]; then      # plan -> work area -> robot skill -> facility state, with both simulators
  $PY scripts/run_work_package.py --stage-name $STAGE --list > $R/plan_$STAGE.json
  $PY scripts/run_work_package.py --stage-name $STAGE --area $AREA                         # skill scenes from the facility parts, MuJoCo
  ISAAC=$ISAAC $PY scripts/run_work_package.py --stage-name $STAGE --area $AREA --simulator isaac
fi

if [[ $WHAT == render || $WHAT == all ]]; then
  isaac scripts/render_facility.py --stage $S/facility.usda --out docs/screenshots/npp --warmup 90 --fps-frames 120 --stats $R/render_stats_$STAGE.json 2>&1 | grep -E "^saved|stage open"
fi

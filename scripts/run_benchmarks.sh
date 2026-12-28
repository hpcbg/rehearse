#!/usr/bin/env bash
# REHEARSE facility measurements. Usage: scripts/run_benchmarks.sh [generate|render|isaac|mujoco|all]
# Needs: PY (python with usd-core, mujoco), NEWTON_PY (python with newton), ISAAC (Isaac Sim python.sh).
# Check that nobody else is using the GPU before running the Isaac parts.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-$PWD/experiments/interoperability/.envs/mujoco/bin/python}
NEWTON_PY=${NEWTON_PY:-$PWD/experiments/interoperability/.envs/newton/bin/python}
ISAAC=${ISAAC:-${ISAAC_SIM_ROOT:-}/python.sh}
isaac() { env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH "$ISAAC" "$@"; }
WHAT=${1:-all}
AREA=${AREA:-area_022}
COUNTS=${COUNTS:-"0 50 100 200 400 all"}
B=local_assets/bench
R=results/raw
mkdir -p $B $R

if [[ $WHAT == generate || $WHAT == all ]]; then
  for i in 1 2 3; do
    /usr/bin/time -f "%e s wall, %M kB peak" -o $R/generate_time_$i.txt $PY scripts/build_facility.py > /dev/null
    $PY -c "import json;print(json.load(open('results/facility-summary.json'))['generation_time_s'])" >> $R/generate_time_$i.txt
  done
  /usr/bin/time -f "%e s wall, %M kB peak" -o $R/assets_time.txt $PY scripts/build_assets.py > /dev/null
  $PY scripts/build_facility.py > /dev/null
fi

layers() {   # one physics layer per body count ("all" = every movable object of the area)
  for n in $COUNTS; do [[ $n == 0 ]] && continue
    lim=$n; [[ $n == all ]] && lim=0
    $PY scripts/activate_area_physics.py --area $AREA --limit $lim --out $B/${AREA}_n$n.usda
  done
}

if [[ $WHAT == isaac || $WHAT == all ]]; then
  layers
  isaac scripts/bench_isaac.py --stage scenes/facility/facility.usda --label "whole facility, static" --render-frames 300 --out $R/isaac_facility_static.json 2>&1 | grep "^\[bench\]"
  isaac scripts/bench_isaac.py --stage scenes/areas/$AREA.usda --label "$AREA, static" --render-frames 300 --out $R/isaac_${AREA}_n0.json 2>&1 | grep "^\[bench\]"
  for n in $COUNTS; do [[ $n == 0 ]] && continue
    isaac scripts/bench_isaac.py --stage $B/${AREA}_n$n.usda --label "$AREA, $n dynamic" --out $R/isaac_${AREA}_n$n.json 2>&1 | grep "^\[bench\]"
  done
fi

if [[ $WHAT == mujoco || $WHAT == all ]]; then
  layers
  for n in $COUNTS; do [[ $n == 0 ]] && continue
    $PY scripts/export_area_flat.py --stage $B/${AREA}_n$n.usda --out $B/${AREA}_n${n}_flat.usda
    (cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py ../../$B/${AREA}_n${n}_flat.usda ../../$B/${AREA}_n$n.xml --summary ../../$R/newton_${AREA}_n$n.json | tail -1)
    taskset -c 0 $PY scripts/bench_mujoco.py --xml $B/${AREA}_n$n.xml --label "$AREA, $n dynamic" --out $R/mujoco_${AREA}_n$n.json
  done
fi

if [[ $WHAT == render || $WHAT == all ]]; then
  isaac scripts/render_facility.py --warmup 90 --fps-frames 120 --stats $R/render_stats_facility.json 2>&1 | grep -E "^saved|stage open"
fi

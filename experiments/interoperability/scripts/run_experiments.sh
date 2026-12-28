#!/usr/bin/env bash
# Runs every measurement of Phase 0 in order. Nothing runs in parallel with a timing.
#   scripts/run_experiments.sh [mujoco|isaac|all]
set -uo pipefail
cd "$(dirname "$0")/.."
PY=.envs/mujoco/bin/python
ISAAC="env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH ${ISAAC_SIM_ROOT:?set ISAAC_SIM_ROOT to the Isaac Sim directory}/python.sh"
L=results/raw/logs; mkdir -p $L
what=${1:-all}
if [[ $what == mujoco || $what == all ]]; then
  $PY scripts/check_mujoco.py                                   > $L/check_mujoco.log 2>&1
  $PY mujoco/roll_test.py                                       > $L/roll_test_mujoco.log 2>&1
  $PY scripts/patch_ablation.py                                 > $L/patch_ablation.log 2>&1
  $PY mujoco/run_manipulation.py --grip weld --count 1          > $L/mujoco_weld_1.log 2>&1
  $PY mujoco/run_manipulation.py --grip weld --count 4          > $L/mujoco_weld_4.log 2>&1
  $PY mujoco/run_manipulation.py --grip friction --count 4      > $L/mujoco_friction_4.log 2>&1
  $PY mujoco/run_manipulation.py --grip friction --count 4 --grip-dwell 45 > $L/mujoco_friction_4_dwell.log 2>&1
  $PY mujoco/run_manipulation.py --grip friction --count 4 --grip-dwell 45 --set gripper_max_force=70 --set gripper_kp=5000 \
      --tag friction_4pipes_strong_gripper                      > $L/mujoco_friction_4_strong.log 2>&1
  $PY mujoco/run_manipulation.py --grip friction --count 4 --grip-dwell 45 --set gripper_max_force=70 --set gripper_kp=5000 \
      --set grasp_lower_mm=15 --set cone=elliptic --set impratio=10 --tag friction_4pipes_best_effort > $L/mujoco_friction_4_best.log 2>&1
  $PY mujoco/bench_cpu.py                                       > $L/bench_mujoco_cpu.log 2>&1
fi
if [[ $what == isaac || $what == all ]]; then
  if nvidia-smi --query-compute-apps=pid --format=csv,noheader | grep -q .; then
    echo "another process is using the GPU; not starting Isaac Sim" | tee $L/isaac_skipped.log; exit 3
  fi
  $ISAAC isaac/roll_test.py                                               > $L/roll_test_isaac.log 2>&1
  $ISAAC isaac/run_manipulation.py --grip weld --count 4 --record         > $L/isaac_weld_4.log 2>&1
  $ISAAC isaac/run_manipulation.py --grip weld --count 1                  > $L/isaac_weld_1.log 2>&1
  $ISAAC isaac/run_manipulation.py --grip friction --count 4              > $L/isaac_friction_4.log 2>&1
  $ISAAC isaac/run_manipulation.py --grip weld --count 4 --stepping app --seeds 5 --repeats 0 > $L/isaac_weld_4_app.log 2>&1
fi
echo "experiments done: $what"

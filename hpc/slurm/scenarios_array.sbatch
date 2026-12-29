#!/bin/bash
# Independent rehearsal scenarios on CPU nodes: one array task = one node = one chunk of scenarios.
#
#   sbatch --array=0-155 hpc/slurm/scenarios_array.sbatch            # 156 chunks x 640 = 99,840 scenarios
#
# EXAMPLE, NOT YET RUN ON A CLUSTER. Partition, account, module names and core counts are placeholders for
# the target system. The Python environment needs only requirements.txt (MuJoCo, usd-core, NumPy) and the
# WISEPACK source; no GPU, no Isaac Sim, no display.
#SBATCH --job-name=rehearse-scn
#SBATCH --account=CHANGE_ME
#SBATCH --partition=CHANGE_ME
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=128
#SBATCH --hint=nomultithread
#SBATCH --time=00:20:00
#SBATCH --output=logs/%x_%A_%a.out
set -euo pipefail
cd "${REHEARSE_ROOT:-$SLURM_SUBMIT_DIR}"
source "${REHEARSE_VENV:-.venv}/bin/activate"
export OMP_NUM_THREADS=1 MUJOCO_GL=egl

RUN=${RUN:-results/hpc/runs/${SLURM_ARRAY_JOB_ID}}
CHUNK_SIZE=${CHUNK_SIZE:-640}                   # scenarios per array task: 5 per core on a 128-core node
BATCH=${BATCH:-scenes/npp/stage_2_primary_circuit/skill/wp_npp_036_002/batch_1}

srun --cpu-bind=cores python scripts/run_scenarios.py --workload manipulation --batch "$BATCH" \
    --chunk "$SLURM_ARRAY_TASK_ID" --chunk-size "$CHUNK_SIZE" --workers "$SLURM_CPUS_PER_TASK" --out-dir "$RUN"
# afterwards, once:  python scripts/run_scenarios.py --merge "$RUN"

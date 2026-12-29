#!/bin/bash
# The same work as one job on several CPU nodes: one srun step per node, each with its own chunk.
#
#   sbatch hpc/slurm/scenarios_multinode.sbatch
#
# EXAMPLE, NOT YET RUN ON A CLUSTER. Use this form when the site limits the number of array tasks; otherwise
# the job array is simpler and a failed chunk is repeated on its own.
#SBATCH --job-name=rehearse-mn
#SBATCH --account=CHANGE_ME
#SBATCH --partition=CHANGE_ME
#SBATCH --nodes=8
#SBATCH --ntasks-per-node=1
#SBATCH --cpus-per-task=128
#SBATCH --hint=nomultithread
#SBATCH --time=00:30:00
#SBATCH --output=logs/%x_%j.out
set -euo pipefail
cd "${REHEARSE_ROOT:-$SLURM_SUBMIT_DIR}"
source "${REHEARSE_VENV:-.venv}/bin/activate"
export OMP_NUM_THREADS=1 MUJOCO_GL=egl
RUN=${RUN:-results/hpc/runs/${SLURM_JOB_ID}}
CHUNK_SIZE=${CHUNK_SIZE:-640}
FIRST_CHUNK=${FIRST_CHUNK:-0}

for k in $(seq 0 $((SLURM_NNODES - 1))); do
  srun --nodes=1 --ntasks=1 --cpus-per-task="$SLURM_CPUS_PER_TASK" --cpu-bind=cores --exact \
      python scripts/run_scenarios.py --workload manipulation --chunk $((FIRST_CHUNK + k)) --chunk-size "$CHUNK_SIZE" \
      --workers "$SLURM_CPUS_PER_TASK" --out-dir "$RUN" &
done
wait
python scripts/run_scenarios.py --merge "$RUN"

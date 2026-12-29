#!/bin/bash
# Batched environments with MuJoCo Warp on GPU nodes: one array task = one GPU = one batch of worlds.
#
#   sbatch --array=0-31 hpc/slurm/gpu_batch_array.sbatch
#
# EXAMPLE, NOT YET RUN ON A CLUSTER, and not run on any compute GPU (A100, H100, H200): the measurements in
# results/hpc-scalability-report.md are from one RTX 4090. The environment needs Newton, MuJoCo Warp and Warp
# with a CUDA driver; no ray tracing, no Isaac Sim, no display. Set WARP_CACHE_PATH to node-local or shared
# storage so that kernels are compiled once.
#SBATCH --job-name=rehearse-gpu
#SBATCH --account=CHANGE_ME
#SBATCH --partition=CHANGE_ME
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --gpus=1
#SBATCH --cpus-per-task=8
#SBATCH --time=00:30:00
#SBATCH --output=logs/%x_%A_%a.out
set -euo pipefail
cd "${REHEARSE_ROOT:-$SLURM_SUBMIT_DIR}"
source "${REHEARSE_NEWTON_VENV:-.venv-newton}/bin/activate"
export WARP_CACHE_PATH=${WARP_CACHE_PATH:-$PWD/.warp-cache}
RUN=${RUN:-results/hpc/runs/${SLURM_ARRAY_JOB_ID}}
mkdir -p "$RUN"

# The replay benchmark is the available GPU workload today: W worlds replay one recorded skill run on
# differently perturbed parts. A learning workload would replace this line; the array structure stays.
srun python scripts/bench_manipulation_replay.py --replay local_assets/hpc/replay_batch_1 --worlds "${WORLDS:-4096}" \
    --first-seed $((SLURM_ARRAY_TASK_ID * ${WORLDS:-4096})) \
    --cpu-workers "" --repeats 1 --out "$RUN/gpu_$(printf %04d "$SLURM_ARRAY_TASK_ID").json"

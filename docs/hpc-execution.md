# Execution on supercomputers: preliminary model

This page describes how the REHEARSE workloads are meant to run on a distributed-memory system such as the EuroHPC machines, and what has been prepared for it. **Nothing on this page has been run on a cluster.** All measurements so far are from one workstation ([../results/hpc-scalability-report.md](../results/hpc-scalability-report.md)). The Slurm files are examples that have not been submitted anywhere.

## What is computed

A rehearsal is made of **scenarios**. A scenario is one simulated execution of a piece of the plan under one set of conditions: one work-package batch with one perturbation of the part positions, one settling run of a work area, later one variant of a sequence or of a robot position. A scenario

- reads the same input files as every other scenario (the converted model of a skill scene or area, a few hundred kilobytes);
- is identified by an integer, which is also its random seed;
- runs in one process on one core, needs about 170 MB of memory and no GPU, no display and no Isaac Sim;
- writes a small result record;
- gives the same result wherever and whenever it runs (MuJoCo on the CPU was bit-identical in every repeat measured).

Scenarios do not communicate. This is why the workload suits large-scale parallel execution: the number of scenarios that can run side by side is limited by the number of cores, not by the program.

## Where synchronisation is needed

The facility ties scenarios together at a few points, and the execution model keeps these outside the parallel part:

| Dependency | Why | How it is handled |
|---|---|---|
| Facility state after a work package | a part can be packaged only once; the next package of an area starts from the state the previous one left | the state update (`scripts/run_work_package.py`, a USD layer and an inventory) is one short serial step after the scenarios of the package have been collected |
| Order of work inside an area | a part must be detached before it is handled; the container of a batch must be emptied before the next batch | batches of one area form a chain; chains of different areas are independent |
| Shared resources of the plan | cranes, transport routes, containers and buffer areas are used by several areas | decided at the facility planning level before the physics runs; a plan variant fixes them |
| Repetitions and plan variants | none | fully independent: this is the bulk of the work |

So one rehearsal of the facility is a set of chains (one per area), each chain a sequence of batches, each batch a set of independent perturbed scenarios. A study of R repetitions of P plans multiplies everything by R x P without adding any dependency. With a thousand rehearsals of a facility with about 50 areas, tens of thousands of chains are open at any time, far more than the cores of any allocation considered here, so the dependencies do not limit the use of the cores. They do set a floor on the wall time of a single rehearsal: the longest chain of one area.

## The unit of execution

`scripts/run_scenarios.py` runs a contiguous range of scenario numbers (a chunk) with a given number of worker processes and writes one file per chunk. Chunks share nothing, can run in any order on any node and can be repeated after a failure. `--merge` collects them.

```bash
python scripts/run_scenarios.py --workload manipulation --chunk 7 --chunk-size 64 --workers 8 --out-dir results/hpc/runs/demo
python scripts/run_scenarios.py --merge results/hpc/runs/demo
```

This is the same code path that the workstation measurements use (`scripts/workloads.py`).

## Distribution

**Multiple CPU nodes.** One Slurm array task per node. The task starts one worker per physical core, each pinned, and runs its chunk. `hpc/slurm/scenarios_array.sbatch`:

```bash
sbatch --array=0-155 hpc/slurm/scenarios_array.sbatch      # 156 chunks x 640 scenarios, one 128-core node each
```

Where a site limits array sizes, `hpc/slurm/scenarios_multinode.sbatch` does the same inside one multi-node job with one `srun` step per node. No MPI is needed. The file system sees one small result file per chunk, not one per scenario.

**Independent operational scenarios.** Plan variants, repetitions and perturbations are ranges of scenario numbers. A study is described by a table (plan, area, batch, seed range) from which the array indices are derived. Batches of one area that depend on each other are submitted as dependent jobs (`sbatch --dependency=afterok:<job>`), with the serial state update between them.

**Multiple GPU nodes.** One array task per GPU, each stepping one batch of environments with MuJoCo Warp (`hpc/slurm/gpu_batch_array.sbatch`). The environments of one GPU are independent of those on other GPUs, so GPUs scale like nodes. Compiled kernels are cached (`WARP_CACHE_PATH`): on the workstation the first step took a few seconds without the cache and a fraction of a second with it.

**Robot-learning environments.** Not implemented. The intended shape: each GPU holds a few thousand environments of one skill scene and produces experience; a learner collects it. For population or parameter sweeps (several runs with different settings or seeds) every run is an array task and nothing is shared. Synchronous training across GPUs would need communication between nodes and is not planned for the first stage. What exists today as a GPU workload is the open-loop replay of a recorded skill run in thousands of perturbed environments (`scripts/bench_manipulation_replay.py`).

**CPU and GPU together.** The measurements suggest a division of work rather than a mixture: closed-loop rehearsal with the planner and the controller on CPU cores, large batches of environments on GPUs. See the hybrid measurement in the report.

## Software on the cluster

| Part | Needs | Notes |
|---|---|---|
| CPU scenarios | Python 3.12, `requirements.txt` (MuJoCo, usd-core, NumPy, PyYAML), the WISEPACK source | no GPU, no display, no Isaac Sim; a virtual environment or a container |
| GPU batches | Newton, MuJoCo Warp, Warp, a CUDA driver | no ray tracing: MuJoCo Warp is a compute workload. Not yet run on A100, H100 or H200 |
| Model preparation | Isaac Sim (rendering, scene export) and Newton (conversion) | stays on the RTX workstation; only converted models and part lists go to the cluster |

## Illustrative workload projections

These are **projections, not measurements**. They are calculated by `scripts/make_hpc_tables.py` from one measured value and three assumptions:

- measured: one batch rehearsal (four tubes planned, picked and placed) takes 0.477 core-seconds on one performance core of the workstation, 0.119 core-seconds per part;
- assumed: one core of a supercomputer node does 0.40 of the work of that core;
- assumed: independent scenarios on many nodes run with an efficiency of 0.85;
- assumed: 120 s of fixed overhead per job.

T(N) = W / (N x 0.85) + 120 s, without queue waiting.

| Workload | Core-hours | 128 cores | 512 cores | 1,024 cores | 3,072 cores |
|---|---|---|---|---|---|
| 1,000 rehearsals of one batch of 4 parts | 0.33 | 2.2 min | 2.0 min | 2.0 min | 2.0 min |
| One rehearsal of the reference facility (14,161 components) | 1.2 | 2.6 min | 2.2 min | 2.1 min | 2.0 min |
| 100 rehearsals of the reference facility | 117 | 67 min | 18 min | 10 min | 4.7 min |
| 1,000 rehearsals of the reference facility | 1,172 | 10.8 h | 2.7 h | 83 min | 29 min |

This table covers only the skill that exists (pick and place of small tubes with a weld grasp). Cutting, friction grasping, heavy handling and transport are not in it and will cost more. [../results/hpc-resource-requirements.md](../results/hpc-resource-requirements.md) gives the same projection with an allowance factor of 10 for the unmeasured physics.

Two things follow from the form of T(N). Small workloads are dominated by the fixed overhead, so more cores do not shorten them. And a single facility rehearsal has only about as many independent chains as areas in work, so the large core counts serve the studies with many repetitions and plan variants.

## Steps before any claim of multi-node scaling

1. Benchmark access to a EuroHPC system: install the CPU environment, run `scripts/run_hpc_benchmarks.sh strong weak` on one node, and measure the speed of one core against the workstation (the first assumption above).
2. Run the job array on 1, 2, 4, 8 and more nodes with a fixed number of scenarios (strong scaling across nodes) and with a fixed number per node (weak scaling), and record start-up time, file system load and the spread between nodes (the second and third assumptions).
3. Run MuJoCo Warp on one compute GPU with the batch sizes of the workstation study, then on several GPUs.
4. Replace the projections on this page by the measured values.

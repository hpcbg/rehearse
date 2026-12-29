# REHEARSE: computational requirements and scaling projections

This document derives the computing requirements of REHEARSE from measured active manipulation and projects them to distributed-memory systems. It is written as supporting material for applications for computing time.

**How to read it.** Three kinds of numbers appear, and each table says which kind it holds:

- **Measured**: on one workstation (Intel i7-13700K, RTX 4090), with scripts and raw files in this repository. Report: [hpc-scalability-report.md](hpc-scalability-report.md).
- **Assumed**: a value chosen for the calculation, not measured. Each one is listed in section 2 with the reason and the experiment that will replace it.
- **Calculated**: arithmetic on the two. The arithmetic is in `scripts/make_hpc_tables.py`; the results are in [hpc/tables.md](hpc/tables.md) and `hpc/derived.json`. The script accepts further workloads and cost bases (`--extra`), so the same calculation can be made for a project plan of any size.

No number here was measured on a supercomputer, on more than one node, or on a compute GPU.

## 1. The measured unit of work

One **batch rehearsal**: four tubes taken from the facility model (21 to 48 mm diameter, 0.20 to 0.30 m, 0.13 to 0.86 kg) are planned, picked, carried and placed into a container by a Franka Panda with the WISEPACK planner and controller, in MuJoCo at 480 Hz, from perturbed start poses.

| Measured | Value | Source |
|---|---|---|
| Computing time of one batch rehearsal on one performance core | 0.477 core-seconds | `results/hpc/raw/strong_manipulation.json`: 480 rehearsals in 228.81 s |
| Per part handled | 0.119 core-seconds | the same, 4 parts per batch |
| Simulated time per batch rehearsal | 33.7 s (71 times faster than real time) | the same |
| Memory per process | 168 MB | the same |
| Start-up per process | 0.70 s | the same |
| Parts placed at rest in the container | 1,865 of 1,920 (97 %) | the same |
| Speedup on 8 equal cores | 7.40 (efficiency 0.93) | the same |
| The same scenarios on other cores and worker counts | same number of parts placed in all 21 runs | the same |

What the unit contains: packing plan, pre-grasp, grasp (a weld constraint, not friction), lift, carry, place, release, for small light tubes.

What it does not contain, and what a real rehearsal needs: cutting a part free; a friction grasp, which so far fails in both simulators and will need finer contact settings; heavy and large parts with cranes and manipulators; bent tubes, sheets, brackets, insulation; movement of mobile machines and transport between areas; the surroundings of the work area as collision geometry; sensing. None of these has been measured.

## 2. Assumptions

| Assumption | Value | Why this value | Replaced by |
|---|---|---|---|
| Speed of one core of a supercomputer node against one performance core of the workstation | 0.40 | Server processors run at roughly half the clock rate of a 5.3 GHz desktop core and are built for many cores, not for single-thread speed. 0.40 is meant to be on the low side. | One-node run of `scripts/run_hpc_benchmarks.sh strong` on the target system |
| Efficiency of independent scenarios across many nodes | 0.85 | The scenarios share nothing, so the loss is start-up, uneven chunks, the file system and idle cores at the end of a job. On one machine with equal cores 0.90 to 0.93 was measured at 8 workers. | Job arrays on 1 to many nodes |
| Fixed overhead per job | 120 s | Job start, loading the environment, model initialisation, merging results. Not measured. | The same runs |
| Allowance for the physics that has not been measured | factor 10 | No basis in measurement. It stands for everything listed at the end of section 1. It may be too low or too high. | Measurements of each missing skill as it is implemented |
| Every component is handled once per rehearsal, at the cost of the measured unit | | The existing skill covers only small straight tubes. Counting every component at that cost is an extrapolation; the allowance factor is meant to cover it. | Skills for the other component classes |

Queue waiting time is not part of any figure.

## 3. Cost of handling one part

| Basis | Kind | Core-seconds per part | Core-seconds per batch of 4 parts |
|---|---|---|---|
| A. Workstation performance core | measured | 0.119 | 0.48 |
| B. Supercomputer core | calculated: A / 0.40 | 0.298 | 1.19 |
| C. Supercomputer core, with the allowance for unmeasured physics | calculated: B x 10 | 2.98 | 11.9 |

Basis B is a lower bound: it is the cost of a rehearsal that does much less than a dismantling operation needs. Basis C is the working estimate until the missing skills are measured. Contact-rich cutting and fine friction contact can cost far more than a weld grasp, so the true cost of a complete rehearsal may lie above C as well.

## 4. Requirements by workload

Calculated. Core-hours, each component handled once per rehearsal. The reference facility is the synthetic model of this repository with 14,161 plant components in 52 areas.

| Workload | Part handlings | A. measured, workstation core | B. supercomputer core | C. with allowance |
|---|---|---|---|---|
| 1,000 rehearsals of one batch of 4 parts (repeated trials, parameter sweep, uncertainty analysis of one skill step) | 4,000 | 0.13 | 0.33 | 3.3 |
| One work area (average of the reference facility) | 272 | 0.009 | 0.023 | 0.23 |
| One complete rehearsal of the reference facility | 14,161 | 0.47 | 1.2 | 11.7 |
| Variations of one operational plan: 100 rehearsals | 1,416,100 | 47 | 117 | 1,172 |
| 1,000 complete rehearsals | 14,161,000 | 469 | 1,172 | 11,719 |

Notes:

- "One work area" is an average. Areas differ widely: the intervention area `npp_036` has 27 detached parts waiting, of which the existing skill can handle 11.
- Requirements grow in proportion to the number of components, of rehearsals per plan and of plans. For another facility size or study size, multiply, or give the workloads to `scripts/make_hpc_tables.py --extra`.
- Skill development and uncertainty analysis have the same structure as rehearsal: the same batch with other seeds and parameters. Their size is a choice of the study.

## 5. Illustrative workload projections

Calculated: T(N) = W / (N x 0.85) + 120 s for a workload of W core-seconds on N cores. Pure computing time of one job, without queue waiting.

Basis B (the skill that exists, on the assumed supercomputer core):

| Workload | Core-hours | 128 cores | 512 cores | 1,024 cores | 3,072 cores |
|---|---|---|---|---|---|
| 1,000 rehearsals of one batch | 0.33 | 2.2 min | 2.0 min | 2.0 min | 2.0 min |
| One complete rehearsal of the reference facility | 1.2 | 2.6 min | 2.2 min | 2.1 min | 2.0 min |
| 100 rehearsals of the reference facility | 117 | 67 min | 18 min | 10 min | 4.7 min |
| 1,000 rehearsals of the reference facility | 1,172 | 10.8 h | 2.7 h | 83 min | 29 min |

Basis C (with the allowance factor of 10):

| Workload | Core-hours | 128 cores | 512 cores | 1,024 cores | 3,072 cores |
|---|---|---|---|---|---|
| 1,000 rehearsals of one batch | 3.3 | 3.8 min | 2.5 min | 2.2 min | 2.1 min |
| One complete rehearsal of the reference facility | 11.7 | 8.5 min | 3.6 min | 2.8 min | 2.3 min |
| 100 rehearsals of the reference facility | 1,172 | 10.8 h | 2.7 h | 83 min | 29 min |
| 1,000 rehearsals of the reference facility | 11,719 | 4.5 days | 27 h | 13.5 h | 4.5 h |

How to read the projections:

- **They assume that the work can be spread evenly over N cores.** That holds for repetitions and plan variants. A single rehearsal has only as many independent chains as the facility has areas in work (about 50), and the batches of one area follow each other, so one rehearsal cannot use thousands of cores; at these costs it does not need them.
- **On the smaller workloads the fixed overhead dominates**: one facility rehearsal on basis C is 2.3 min on 3,072 cores, of which 2 min is the assumed overhead. More cores do not help there.
- **The large core counts pay off for the studies**, not for single runs: 1,000 rehearsals fall from days to hours.
- The projections are conservative in two assumptions that are close to measurements (core speed 0.40, efficiency 0.85) and unsupported in the allowance factor. A measured multi-node efficiency does not exist.

## 6. GPU requirements

GPUs are intended for robot learning: many environments of one skill scene producing experience for a policy. No learning has been run. The nearest measured case is the open-loop replay of one recorded skill run in batched environments with MuJoCo Warp on the RTX 4090 ([hpc-scalability-report.md](hpc-scalability-report.md), section 9).

| | Value | Kind |
|---|---|---|
| Throughput at 4,096 environments of the manipulation scene | 77,843 environment steps/s, 4.56 replayed rehearsals/s | measured, RTX 4090 |
| GPU memory at 4,096 environments | 3.9 GB | measured |
| One GPU-hour at this rate | 2.8 x 10^8 environment steps, 16,400 replayed rehearsals | calculated |
| The same replay on the 24 logical CPUs of the workstation | 27.0 rehearsals/s, 97,000 per hour | measured |

- **For replaying or evaluating this small scene, CPU cores are faster than the GPU** (5.9 times on this workstation). GPU hours are not the right resource for rehearsal or for uncertainty analysis of scenes of this size.
- **The case for GPUs is learning**, where the policy network runs on the same device as the environments, and larger scenes with hundreds of environments (section 8 of the scalability report). Neither the learning throughput nor the number of environment steps a skill needs has been measured, so no GPU-hour requirement can be derived yet.
- **Behaviour differs.** The GPU replay placed 84 % of the parts against 90 % for the same replay on the CPU. Skills trained in GPU environments must be validated on the CPU, which adds CPU hours to every training round.
- **No compute GPU was measured.** The rate of an A100, H100 or H200 for this workload is unknown. Those GPUs have more memory than the 24 GB that limited the larger scenes here.

## 7. What to measure first on a supercomputer

- **The quantities that decide the requirement are unknown**: the cost of the missing skills, and the speed and efficiency on the target system. A small allocation is enough to measure the second group: one node for the single-core speed and the node-level scaling, then 2 to 16 nodes for the job arrays.
- **Memory and storage are small.** About 170 MB per process; a 128-core node needs about 22 GB. One result record per scenario is a few hundred bytes; chunk files keep the number of files low.
- **Software.** CPU runs need Python, MuJoCo and the project scripts, no GPU and no Isaac Sim. GPU runs need MuJoCo Warp and a CUDA driver, no ray tracing. Execution model and Slurm examples: [../docs/hpc-execution.md](../docs/hpc-execution.md).

## 8. Limits of this document

- All measurements are from one workstation. No multi-node scalability has been measured.
- The unit of work is one skill on small tubes with a weld grasp. The figures must not be read as the cost of the complete dismantling operation.
- The allowance factor has no measured basis.
- The facility is synthetic, and the numbers of rehearsals are examples, not results.
- No computing allocation has been awarded on the basis of this document.

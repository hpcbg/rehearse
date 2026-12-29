# REHEARSE: scalability study on one workstation

This report measures how the REHEARSE simulation workload uses the CPU cores and the GPU of one workstation, as a basis for planning its execution on a supercomputer. **Everything measured here was measured on one machine.** Nothing was run on a cluster, on several nodes, or on a compute GPU. Projections for larger systems are in [hpc-resource-requirements.md](hpc-resource-requirements.md) and [../docs/hpc-execution.md](../docs/hpc-execution.md), and are labelled as such.

- Scripts: `scripts/run_hpc_benchmarks.sh` (all series), `scripts/bench_cpu_scaling.py`, `scripts/bench_gpu_batch.py`, `scripts/bench_hybrid.py`, `scripts/record_skill_replay.py`, `scripts/bench_manipulation_replay.py`, `scripts/workloads.py`
- Raw results: `results/hpc/raw/*.json` (every repeat, hardware and versions in each file)
- All tables: [hpc/tables.md](hpc/tables.md), produced by `scripts/make_hpc_tables.py`
- Figures: `docs/figures/performance/`, produced by `scripts/plot_scalability.py`

## 1. Summary

| Question | Measured answer |
|---|---|
| Does the rehearsal workload scale over CPU cores? | Yes, up to the number of equal cores. On the 8 performance cores the speedup is 7.4 for robot manipulation and 7.2 for work area physics (efficiency 0.93 and 0.90). |
| What limits it beyond 8 workers on this machine? | The hardware, not the program: the next 8 cores are efficiency cores (0.53 to 0.60 of a performance core) and the last 8 logical CPUs are second hardware threads (+17 to 22 % per core). All 24 logical CPUs give 11.2 and 10.6 times one core. |
| Weak scaling? | With equal cores the time stays within 11 % of one worker up to 8 workers. With unequal cores the time is that of the slowest core, so fixed shares per worker waste the fast cores; a shared queue does not. |
| When is the GPU faster than a CPU core? | From 32 to 128 environments, depending on the scene. |
| When is the GPU faster than the whole CPU? | Only for larger scenes: from 512 environments with 127 or 227 loose parts, from 256 with 427. For 27 and 77 loose parts the 24 logical CPUs were faster at every batch size. |
| GPU limit | Memory. 24 GB hold 4,096 environments of 77 parts, 2,048 of 127, 1,024 of 227 and 256 of 427. |
| CPU and GPU together | 0.92 to 0.95 of the sum of the two alone, 1.3 to 1.7 times the better one alone. |
| Active manipulation on the GPU | One recorded skill run replayed in 32 to 4,096 environments: 0.34 to 4.6 rehearsals per second. One CPU core does 2.5, the 24 logical CPUs 27. For this small, long, sequential workload the CPU is 5.9 times faster than the GPU. |
| Does the GPU give the same result? | No. The replay ends with 90 to 94 % of the parts at rest in the container on the CPU and 80 to 88 % on the GPU; for the same start poses 78 to 85 % of the parts have the same outcome. |

## 2. Platform and method

| | |
|---|---|
| CPU | Intel Core i7-13700K: 8 performance cores with two hardware threads each (up to 5.3 GHz), 8 efficiency cores with one thread each (up to 4.2 GHz); 16 physical cores, 24 logical CPUs |
| Memory | 64 GB |
| GPU | NVIDIA GeForce RTX 4090, 24 GB, driver 580.196.07 |
| System | Linux 7.0.0, frequency governor `powersave` (intel_pstate), Python 3.12.3 |
| CPU physics | MuJoCo 4.2.0 (CPU scaling series), MuJoCo 4.1.0 (the environment that also holds MuJoCo Warp: GPU comparisons and replay) |
| GPU physics | MuJoCo Warp 4.1.0, Warp 1.20.1 |

Method, the same for every series:

- **Three repeats** of every configuration. Tables give the median and, in brackets, the smallest and largest repeat. Figures show the same range as error bars.
- **Process affinity.** Every worker process is pinned to one logical CPU with `sched_setaffinity`. Order: first hardware thread of each performance core (logical CPUs 0, 2, ..., 14), then the efficiency cores (16 to 23), then the second hardware threads (1, 3, ..., 15). So 8 workers use the 8 performance cores, 16 workers all physical cores, 24 workers all logical CPUs.
- **Initialisation, compilation and execution are timed separately.** Workers load their model and run one warm-up scenario before a common start signal; the execution time runs from that signal to the end of the last worker. On the GPU the first step, which includes loading or compiling the kernels, is timed on its own and is not part of the throughput.
- **Same settings within a comparison.** Time step, solver, iterations, tolerance and friction cone are those of the model file and are identical on CPU and GPU within a comparison. They are stored in the raw files.
- **The machine was otherwise idle.** GPU use by other processes was checked before every series (183 MB in use by the desktop, no compute process).
- **Workloads are those of the project**, not synthetic ones: section 3.

What was not controlled: CPU frequency and temperature were not recorded during the runs, turbo and the `powersave` governor were left as they are, and the kernel was free to move other processes.

## 3. Workloads

| Name | What one scenario is | Size |
|---|---|---|
| **Robot manipulation** | One rehearsal of a work-package batch: the four facility tubes of `wp_npp_036_002` batch 1 lie in the packaging cell with perturbed start poses (seed = scenario number, up to 5 mm and 5 degrees). The WISEPACK packing planner places them, the WISEPACK controller (60 Hz, differential inverse kinematics) picks and places them with the weld grasp. Physics at 480 Hz. Planner, controller and physics all run in the worker. | about 16,200 physics steps, 34 s simulated, 0.48 s on one performance core |
| **Work area physics** | The intervention area `npp_036` with its 27 detached parts and 100 added parts as loose rigid bodies, 5 s of simulation at 240 Hz from perturbed start positions. No robot. | 1,200 steps, 127 free bodies, 762 degrees of freedom, about 520 contacts |
| **Work area, five sizes** | The same area with 27, 77, 127, 227 and 427 loose parts, stepped at rest. | 162 to 2,562 degrees of freedom |
| **Manipulation replay** | The recorded actuator targets and grasp events of one closed-loop manipulation run, replayed open loop on perturbed start poses. Needed because the WISEPACK controller is Python code for one robot and cannot run inside a GPU batch. | 17,080 steps, 35.6 s simulated |

The manipulation workload is the unit of a rehearsal: the facility is rehearsed batch by batch. The area workloads show how the cost grows with the number of loose parts in a scene.

## 4. CPU strong scaling

A fixed number of scenarios, taken by the workers from a common queue: 480 manipulation scenarios (7.76 million physics steps, 4.5 hours of simulated time) and 192 area scenarios.

![CPU strong scaling: speedup](../docs/figures/performance/cpu_strong_speedup.png)

| Workers p | CPUs added | Manipulation T(p) | S(p) | E(p) | Scenarios/s | Area T(p) | S(p) | E(p) | Scenarios/s |
|---|---|---|---|---|---|---|---|---|---|
| 1 | performance core | 228.81 s | 1.00 | 1.00 | 2.10 | 63.12 s | 1.00 | 1.00 | 3.04 |
| 2 | performance core | 113.69 s | 2.01 | 1.01 | 4.22 | 31.55 s | 2.00 | 1.00 | 6.09 |
| 4 | performance cores | 56.67 s | 4.04 | 1.01 | 8.47 | 16.19 s | 3.90 | 0.97 | 11.86 |
| 8 | performance cores | 30.91 s | 7.40 | 0.93 | 15.53 | 8.76 s | 7.20 | 0.90 | 21.91 |
| 12 | 4 efficiency cores | 25.87 s | 8.85 | 0.74 | 18.56 | 7.10 s | 8.90 | 0.74 | 27.06 |
| 16 | 4 efficiency cores | 22.28 s | 10.27 | 0.64 | 21.55 | 6.28 s | 10.06 | 0.63 | 30.59 |
| 24 | 8 second threads | 20.39 s | 11.22 | 0.47 | 23.54 | 5.96 s | 10.59 | 0.44 | 32.22 |

S(p) = T(1)/T(p), E(p) = S(p)/p. The repeats of the manipulation series differ by less than 1 %, those of the area series by up to 6 %.

![CPU parallel efficiency](../docs/figures/performance/cpu_parallel_efficiency.png)

![CPU strong scaling: execution time](../docs/figures/performance/cpu_strong_time.png)

- **Up to 4 workers the scaling is ideal**, and at 8 it is 7 to 10 % below. The workers share nothing, so the loss at 8 is not in the program. Its cause was not measured; a lower turbo frequency with all performance cores active and the shared cache are the usual ones.
- **Beyond 8 workers the efficiency against p falls because the added CPUs are slower**, as the next section shows. E(p) against a single performance core understates how well the workload uses this machine.
- **The outcome does not depend on the number of workers.** The 480 manipulation scenarios placed 1,865 of 1,920 parts at rest in the container, the same number in every one of the 21 runs.
- **Memory** is 168 MB per manipulation worker and 95 MB per area worker (peak resident set size), linear in the number of workers: 4.0 GB and 2.3 GB at 24.
- **Initialisation** takes 0.70 s per manipulation worker (model, WISEPACK scenario, one warm-up) and 0.40 s per area worker, rising to 1.25 s and 0.78 s when 24 start together. It is not part of T(p).

## 5. Performance cores, efficiency cores and second threads

The same fixed workloads (240 manipulation scenarios, 96 area scenarios) on chosen sets of logical CPUs.

![Kinds of CPU core, manipulation](../docs/figures/performance/cpu_core_kinds_manipulation.png)

| Configuration | Workers | Manipulation, scenarios/s | Against 1 performance core | Area, scenarios/s | Against 1 performance core |
|---|---|---|---|---|---|
| 1 performance core | 1 | 2.11 | 1.00 | 3.04 | 1.00 |
| 1 efficiency core | 1 | 1.13 | 0.53 | 1.83 | 0.60 |
| 1 performance core, both threads | 2 | 2.57 | 1.22 | 3.55 | 1.17 |
| 8 performance cores, one thread each | 8 | 15.70 | 7.45 | 21.93 | 7.21 |
| 8 efficiency cores | 8 | 8.61 | 4.09 | 13.04 | 4.29 |
| 4 performance cores, both threads | 8 | 9.73 | 4.62 | 13.33 | 4.38 |
| 8 performance + 8 efficiency cores | 16 | 21.04 | 9.98 | 31.00 | 10.19 |
| 8 performance cores, both threads | 16 | 17.52 | 8.31 | 25.00 | 8.22 |
| all 24 logical CPUs | 24 | 23.21 | 11.01 | 32.66 | 10.74 |

- **An efficiency core does 0.53 (manipulation) to 0.60 (area) of the work of a performance core.** Eight of them scale among themselves with efficiency 0.95 and 0.89.
- **The second hardware thread adds 22 % and 17 %** to a performance core, and 11 % and 14 % when all eight cores use it.
- **For 16 workers, 8 performance and 8 efficiency cores are better than 8 performance cores with both threads** (21.0 against 17.5 scenarios per second).
- **The parts do not add up exactly.** 8 performance cores alone and 8 efficiency cores alone give 7.45 + 4.09 = 11.5 performance-core equivalents; together they give 10.0, which is 86 %. With the second threads the machine reaches 11.0. The cause of the 14 % loss was not measured.
- **Consequence for the 24-worker result.** Taking the single-core values as the capacity of each logical CPU (8 x 1, 8 x 0.53, 8 x 0.22 = 14.0 performance-core equivalents), the measured 11.2 is 80 % of the capacity of this machine. The parallel efficiency of 0.47 against p = 24 compares with 24 performance cores that the machine does not have.
- **Consequence for supercomputers.** The nodes of the EuroHPC systems have equal cores. The result to carry over is the behaviour on equal cores (efficiency 0.90 to 0.93 at 8, cause of the loss unknown), not the curve beyond 8. Whether second hardware threads are worth using there has to be measured on the target system.

## 6. CPU weak scaling

Every worker gets the same number of scenarios of its own (20 manipulation, 10 area), so the work grows with the number of workers.

![CPU weak scaling](../docs/figures/performance/cpu_weak_scaling.png)

| Workers p | Manipulation: scenarios | T(p) | T(1)/T(p) | Scenarios/s | Area: scenarios | T(p) | T(1)/T(p) | Scenarios/s |
|---|---|---|---|---|---|---|---|---|
| 1 | 20 | 9.41 s | 1.00 | 2.13 | 10 | 3.27 s | 1.00 | 3.06 |
| 2 | 40 | 9.44 s | 1.00 | 4.24 | 20 | 3.28 s | 1.00 | 6.10 |
| 4 | 80 | 9.52 s | 0.99 | 8.40 | 40 | 3.34 s | 0.98 | 11.99 |
| 8 | 160 | 10.42 s | 0.90 | 15.36 | 80 | 3.66 s | 0.89 | 21.83 |
| 12 | 240 | 20.01 s | 0.47 | 11.99 | 120 | 6.55 s | 0.50 | 18.33 |
| 16 | 320 | 20.23 s | 0.47 | 15.82 | 160 | 6.68 s | 0.49 | 23.94 |
| 24 | 480 | 22.23 s | 0.42 | 21.60 | 240 | 7.80 s | 0.42 | 30.75 |

- **On equal cores the time is nearly constant**: 1 to 8 workers finish eight times the work in 1.11 times the time.
- **From 12 workers the time doubles**, because the run ends when the slowest worker ends and an efficiency core needs 1.7 to 1.9 times as long. With 12 workers the fast cores were idle for half of the run (the slowest worker finished 9.8 s after the fastest), and the throughput fell below that of 8 workers.
- **Scheduling matters on unequal processors.** With the common queue of section 4, the same 24 CPUs finished 23.5 manipulation scenarios per second; with fixed shares 21.6. On a cluster with equal cores fixed shares per node are fine; chunks should still be small enough that a slow node does not hold up a job.
- **What this demonstrates for distributed execution.** Independent scenarios, repeated trials with different seeds and parameter sweeps have exactly this structure: each worker needs only the model files and a range of scenario numbers. Nothing in the weak-scaling run is shared between workers except the start signal and the result queue, and neither would exist between nodes. `scripts/run_scenarios.py` runs the same scenarios as independent chunks.

## 7. GPU batching with MuJoCo Warp

MuJoCo Warp steps W copies of one model (environments, "worlds") in one batch on the GPU. This is a different kind of scaling from sections 4 and 6: one process, one device, and the batch size W as the variable. The work area model was run at rest in five sizes with 32 to 4,096 environments, three timed blocks of 200 steps after settling.

![GPU batching throughput](../docs/figures/performance/gpu_batch_throughput.png)

Environment steps per second, all environments together (median; full tables with ranges, memory and utilisation in [hpc/tables.md](hpc/tables.md)):

| Environments | 27 parts | 77 parts | 127 parts | 227 parts | 427 parts |
|---|---|---|---|---|---|
| 32 | 4,053 | 3,936 | 3,799 | 2,765 | 1,313 |
| 64 | 7,987 | 7,103 | 7,270 | 5,083 | 2,331 |
| 128 | 13,954 | 12,412 | 13,882 | 9,130 | 3,975 |
| 256 | 23,028 | 19,478 | 25,166 | 15,100 | 5,914 |
| 512 | 34,133 | 27,442 | 40,462 | 21,381 | out of memory |
| 1,024 | 44,482 | 32,519 | 52,409 | 24,198 | out of memory |
| 2,048 | 49,871 | 33,756 | 58,117 | out of memory | out of memory |
| 4,096 | 52,378 | 34,592 | out of memory | out of memory | out of memory |

GPU memory in use and mean utilisation at the largest batch that ran: 6.2 GB and 93 % (27 parts, 4,096), 15.7 GB and 95 % (77 parts, 4,096), 17.6 GB and 96 % (127 parts, 2,048), 19.0 GB and 97 % (227 parts, 1,024), 15.1 GB and 95 % (427 parts, 256).

- **Throughput grows with the batch and then levels off.** For 27 parts it doubles from 32 to 64 environments and gains 5 % from 2,048 to 4,096. Small batches leave the GPU waiting (33 to 44 % utilisation at 32 environments); from about 1,024 environments it is above 80 %.
- **Each environment gets slower as the batch grows.** One batch step takes 7.9 ms with 32 environments of 27 parts and 78 ms with 4,096, so a single environment advances at 127 and 13 steps per second: 0.53 and 0.05 of real time at 240 Hz. A GPU batch is a throughput device. It is not a way to finish one scenario quickly.
- **Maximum sustainable throughput on this GPU** is the last value of each column: about 52,000 (27 parts), 35,000 (77), 58,000 (127), 24,000 (227) and 5,900 (427) environment steps per second.
- **Memory sets the limit**, not time. Memory grows nearly in proportion to environments times parts; the buffers for contacts and constraints were sized at three times the count at rest. The next batch size would have needed 28 to 38 GB in the four cases that failed first.
- **Initialisation and compilation.** Creating the batch takes 0.02 to 3.7 s. The first step takes up to 7.2 s when kernels have to be compiled for a model size and under 0.35 s when they come from the cache.
- **No overflow of the contact or constraint buffers and no non-finite state** in any run.
- **Not explained:** the scene with 77 parts is slower on the GPU than the one with 127 parts from 128 environments on. On the CPU the order is as expected (5,189 against 3,346 steps per second on one core). The cause was not investigated; the two scenes are different piles of parts and the number of solver iterations to convergence may differ. The timed blocks of one run also get slower from the first to the third (5.9, 6.3, 6.6 s in one case), which is the range shown as error bars.

## 8. CPU against GPU: scene size

The same model files, time step (1/240 s) and solver settings on both, at rest. CPU: MuJoCo 4.1.0, independent processes. GPU: best batch size that ran.

![CPU against GPU by scene size](../docs/figures/performance/cpu_vs_gpu_scene_complexity.png)

| Loose parts | 1 core | 8 performance cores | 24 logical CPUs | GPU, best | at | GPU / 24 CPUs | GPU passes 1 core at | 8 cores at | 24 CPUs at |
|---|---|---|---|---|---|---|---|---|---|
| 27 | 11,632 | 89,348 | 137,829 | 52,378 | 4,096 env. | 0.38 | 128 env. | never | never |
| 77 | 5,189 | 40,398 | 58,537 | 34,592 | 4,096 env. | 0.59 | 64 env. | never | never |
| 127 | 3,346 | 25,730 | 33,250 | 58,117 | 2,048 env. | 1.75 | 32 env. | 512 env. | 512 env. |
| 227 | 1,890 | 14,078 | 17,384 | 24,198 | 1,024 env. | 1.39 | 32 env. | 256 env. | 512 env. |
| 427 | 939 | 6,722 | 5,067 | 5,914 | 256 env. | 1.17 | 32 env. | never | 256 env. |

Steps per second. "32 env." is the smallest batch tested, so the true crossing may be lower. "Never" means not at any batch size that fitted into memory.

- **Against one CPU core the GPU wins early**: from 128 environments for the smallest scene and at the smallest batch tested for scenes of 127 parts and more.
- **Against the whole CPU the GPU wins only for the larger scenes**, by a factor of 1.2 to 1.75, and needs at least 256 to 512 environments to do so.
- **For small scenes the CPU is faster at every batch size**: 24 logical CPUs do 2.6 times the best GPU throughput with 27 parts.
- **The minimum workload at which the GPU becomes advantageous** therefore has two parts: a scene of roughly a hundred loose parts or more, and several hundred environments of it at once. A study with fewer than a few hundred simultaneous variants of one scene is better served by CPU cores.
- **The largest scene shows a CPU limit too**: with 427 parts, 24 processes (5,067 steps per second) are slower than 8 (6,722). The 24 processes together need more cache and memory bandwidth than the desktop processor has; this was not analysed further. Server processors have more of both per core, so this point may lie elsewhere on a supercomputer node.
- These scenes are at rest. PhysX in Isaac Sim is not part of this comparison.

## 9. CPU against GPU: active manipulation

The closed-loop skill cannot run in a GPU batch, because its planner and controller are Python code written for one robot. To compare the devices on a moving robot with grasping and placing, one closed-loop run was recorded (actuator targets at 60 Hz and the grasp and release events; 2,015 controller frames, 17,080 physics steps of 1/480 s, 35.6 s simulated) and replayed open loop: on CPU cores with MuJoCo 4.1.0 and in W environments with MuJoCo Warp 4.1.0. Same model file, time step and solver settings. Every environment has its own perturbed start poses (seed = environment number, up to 5 mm and 5 degrees) and its own grasp constraint data. Three repeats.

![CPU against GPU during active manipulation](../docs/figures/performance/cpu_vs_gpu_manipulation.png)

| Device | Workers or environments | Rehearsals/s | Physics steps/s | Time for one pass | GPU memory | GPU utilisation |
|---|---|---|---|---|---|---|
| CPU, replay | 1 | 2.48 | 42,420 | 1.6 s | | |
| CPU, replay | 8 | 18.87 | 322,349 | 1.7 s | | |
| CPU, replay | 24 | 27.04 | 461,778 | 3.6 s | | |
| CPU, closed loop with planner and controller (section 4) | 24 | 23.54 | 380,778 | | | |
| GPU, replay | 32 | 0.34 | 5,852 | 93 s | 0.7 GB | 15 % |
| GPU, replay | 64 | 0.65 | 11,109 | 98 s | 0.8 GB | 24 % |
| GPU, replay | 128 | 1.06 | 18,068 | 121 s | 0.8 GB | 37 % |
| GPU, replay | 256 | 1.69 | 28,914 | 151 s | 0.9 GB | 46 % |
| GPU, replay | 512 | 2.71 | 46,348 | 189 s | 1.1 GB | 61 % |
| GPU, replay | 1,024 | 3.56 | 60,807 | 288 s | 1.5 GB | 73 % |
| GPU, replay | 2,048 | 4.14 | 70,653 | 495 s | 2.3 GB | 82 % |
| GPU, replay | 4,096 | 4.56 | 77,843 | 899 s | 3.9 GB | 88 % |

The repeats differ by less than 0.5 % on the GPU and by up to 11 % on 8 CPU cores.

**Performance**

- **The GPU passes one CPU core at 512 environments** and reaches 1.8 times one core at 4,096.
- **It does not reach 8 cores at any batch size.** The 24 logical CPUs do 5.9 times the best GPU throughput, and even the closed-loop run with planner and controller is 5.2 times faster.
- **Why.** The model is small (33 degrees of freedom, about 13 contacts) and the episode is long and strictly sequential: 17,080 steps, each depending on the one before. A batch step costs at least 5.5 ms on the GPU however few environments there are, so one pass cannot take less than 93 s, while a CPU core does the same 17,080 steps in 0.4 s. Batching adds environments to each step but cannot shorten the chain of steps.
- **Memory is not the limit here**: 3.9 GB at 4,096 environments. Larger batches were not run; the gain from 2,048 to 4,096 was 10 %.
- This is one model on one consumer GPU with one implementation. It says nothing about compute GPUs or about a learning workload in which the policy also runs on the GPU.

**Differences in simulation behaviour**

| | Parts at rest in the container at the end | Rehearsals with all four parts |
|---|---|---|
| CPU, closed loop (section 4, MuJoCo 4.2.0) | 1,865 of 1,920 (97 %) | |
| CPU, replay, 96 start poses | 347 of 384 (90 %) | 66 of 96 |
| GPU, replay, 32 environments | 112 of 128 (88 %) | 21 of 32 |
| GPU, replay, 128 environments | 412 of 512 (80 %) | 58 of 128 |
| GPU, replay, 4,096 environments | 13,682 of 16,384 (84 %) | 2,115 of 4,096 |

- **Open loop is worse than closed loop**, as expected: the recorded motion does not react to where the part actually is. The closed-loop run placed 97 %, the replay on the CPU 90 %.
- **The GPU places fewer parts than the CPU from the same start poses.** For the 96 start poses run on both, 300 to 311 of 384 parts (78 to 81 %) have the same outcome, and the final positions of the parts differ by 30 to 34 mm in the median and by up to 300 mm.
- **By part**, at 4,096 environments: 82 %, 97 %, 85 % and 71 % of the four tubes are placed. The thinnest tube (21 mm) is the one placed least often on both devices.
- **No contact or constraint buffer overflowed and all states stayed finite**, so the difference is not a numerical failure. MuJoCo Warp is a separate implementation in single precision with its own collision and solver code; small differences grow over 17,000 steps of contact. The cause of the lower success was not investigated further.
- **Consequence.** A result obtained in GPU environments cannot be assumed to hold on the CPU or in Isaac Sim. A skill trained on the GPU has to be checked in the CPU simulation, where the closed-loop rehearsal runs.

## 10. CPU and GPU at the same time

23 MuJoCo processes on 23 logical CPUs and one MuJoCo Warp batch driven from the remaining performance core, in three phases of 8 s: CPU only, GPU only, both. Three repeats, medians.

| | 127 parts, 2,048 environments | 27 parts, 4,096 environments |
|---|---|---|
| CPU only, steps/s | 35,944 | 129,448 |
| GPU only, environment steps/s | 41,384 | 51,867 |
| Together: CPU part | 35,333 | 130,273 |
| Together: GPU part | 36,377 | 46,395 |
| Together: total | 71,892 | 175,497 |
| Total / sum of the separate runs | 0.92 | 0.95 |
| Total / better single device | 1.71 | 1.33 |

- **The two devices hardly disturb each other.** The CPU part is unchanged; the GPU part loses 11 to 12 % when the other cores are busy. The GPU needs one CPU core to drive it.
- **A node with CPUs and a GPU is best used with both**, for work that can be split: here 1.3 to 1.7 times the better device alone.
- The GPU-only value for 127 parts (41,384) is lower than in section 7 (58,117 at the same batch size). The two were measured differently (8 s phases counted by time here, blocks of 200 steps there, and the 23 worker processes exist during the GPU-only phase). The difference was not investigated; within each table the values are comparable.

**Which device for which workload**, from sections 7 to 10:

| Class of workload | Better served by | Basis |
|---|---|---|
| Closed-loop rehearsal with planner and controller in Python, one robot per scenario | CPU cores, one scenario per core | the only form in which it runs today; scales as section 4 |
| Many variants of a small scene (tens of parts) | CPU cores | section 8: CPU faster at every batch size |
| Hundreds to thousands of variants of a larger scene (a hundred parts or more) | GPU | section 8: 1.2 to 1.75 times the whole CPU |
| Scenes too large for a useful batch in GPU memory (427 parts: 256 environments in 24 GB) | CPU cores, or GPUs with more memory | section 7 |
| Robot learning, where a policy is evaluated in the batch | GPU | not measured here; the replay in section 9 is the nearest measured case |
| Mixed studies | both at once | this section |

## 11. Limitations

- **One workstation, one run of each series.** A desktop processor with unequal cores and a consumer GPU. No cluster, no second node, no compute GPU (A100, H100, H200). Nothing here is a measurement of multi-node scaling.
- **Frequency, temperature and power were not recorded**, so the losses at 8 workers and when all cores are busy are described but not explained.
- **One skill, one batch.** The manipulation workload is the pick and place of four straight tubes with a weld grasp. Cutting, the friction grasp (which fails in both simulators), heavier parts, mobile machines and transport are not in it. Their cost is unknown and may be much higher.
- **The work area scenes are at rest** and their added parts are a load, not facility components.
- **The GPU manipulation run is an open-loop replay**, not the closed-loop skill, and its outcome differs from the CPU (section 9).
- **Two MuJoCo versions**: 4.2.0 for the CPU scaling series, 4.1.0 wherever CPU and GPU are compared. Throughput of the two is not compared with each other.
- **Buffer sizes on the GPU** (contacts and constraints per environment) were chosen by hand. Smaller buffers would allow larger batches and risk overflow.
- **Rendering is not part of any number here.**
- An earlier attempt of the replay series stopped without result: worker processes created by `fork` shared the file position of a lazily read `.npz` archive and some failed while reading it. The recording is now read into memory before the workers start, the parent stops a run when a worker dies, and the replay series saves every finished row and resumes. No measurement from the failed attempt is used.

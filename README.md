# REHEARSE

**HPC-accelerated digital twin for virtual rehearsal of nuclear dismantling operations**

*Simulate the entire dismantling operation before the first cut.*

![Synthetic nuclear decommissioning reference facility, roofs hidden and two outer walls taken out](docs/screenshots/npp/site-sectional.png)

![Flight through the reactor hall and down into a steam generator compartment](docs/gifs/npp-walkthrough.gif)

The full flight: [docs/videos/npp-walkthrough.mp4](docs/videos/npp-walkthrough.mp4). All pictures on this page are renders of the generated OpenUSD model, made with Isaac Sim or MuJoCo; the graphs are drawn from measured data.

## Overview

REHEARSE is a platform for rehearsing robotic dismantling work in simulation before it is carried out on site. One facility model in OpenUSD drives several simulators: NVIDIA Isaac Sim for interactive development and visualization, MuJoCo for large numbers of simulations on CPU cores, and MuJoCo Warp for batched simulation on GPUs. A working prototype exists today:

- **A complete reference facility.** A procedurally generated nuclear decommissioning plant with 52 operational areas, 14,161 individually identified components and three dismantling stages of the same project.
- **Integrated facility modelling and robotic skills.** A work package is selected from the facility inventory, its parts are taken from the facility model into a robot cell, a pick-and-place skill is simulated on them, and the facility state is updated with the result.
- **Cross-simulator interoperability.** The same unchanged planner and controller drive the robot in Isaac Sim and in MuJoCo, from one OpenUSD model.
- **Measured computational scalability.** A speedup of 7.4 on eight processor cores, 58,100 environment steps per second on one GPU, and an execution model prepared for European supercomputers.

The platform is built to grow: towards facility-wide operational rehearsal, a library of transferable robotic skills, and robot learning at scale on EuroHPC systems ([development roadmap](#development-roadmap)).

REHEARSE builds on WISEPACK, a robotic packing workcell by the same company ([hpcbg/wisepack](https://github.com/hpcbg/wisepack)). The workcell, its planner and its controller come from WISEPACK. The facility, the conversion workflow, the work-package chain and the scalability study are new.

## The industrial challenge

Dismantling a nuclear power plant takes decades. Thousands of components have to be reached, cut, lifted, measured, sorted and packed, in a fixed order, in rooms that were never designed for it, and with as little time spent by people near the work as possible. Robots can take over a growing part of this, but each intervention is close to unique: the room, the access, the parts and the tools differ from one work area to the next.

Rehearsing an intervention in simulation answers practical questions before anyone enters the room. Can the arm reach the pipe from where it can stand? Does the cut piece fit the gripper and the container? In which order should the parts go? How long does the package take, and how reliable is the skill? Answering them for a whole plant means many work areas, many variants of each task and many repetitions. That makes operational rehearsal a computing problem as much as a robotics problem, and a natural application for supercomputers.

The same need exists wherever robots work in unstructured industrial environments: decommissioning of other installations, maintenance in hazardous areas, recycling and waste handling.

## From RTX workstations to supercomputers

**The industrial problem.** Rehearsing a complete robotic dismantling operation means simulating many robots, thousands of components and many variants of each task, over and over. That takes far more computation than a single workstation offers.

**The technical problem.** NVIDIA Isaac Sim provides a powerful environment for creating and interacting with complex robotic digital twins. However, its GPU requirements prevent its supported deployment on many supercomputing systems equipped with compute-oriented accelerators rather than RTX graphics hardware. The Isaac Sim 6.0.1 requirements state: "GPUs without RT Cores (A100, H100) are not supported."

**Why this matters for European supercomputing.** The EuroHPC systems are built around such accelerators. The EuroHPC list gives NVIDIA A100 GPUs for MeluXina, Karolina, Vega and Deucalion, and NVIDIA H200 GPUs for Discoverer in Bulgaria (four DGX H200 systems with 32 GPUs). The H200 is a compute GPU of the same line as the H100. The Isaac Sim page does not name it.

**The approach.** REHEARSE separates environment modelling and interactive visualization from large-scale physics simulation and robot learning. OpenUSD is the authoritative representation of the facility and its robotic systems. The same underlying model can be used:

- in **Isaac Sim** on an RTX workstation, for interactive development and visualization;
- in **MuJoCo**, for large-scale CPU simulations;
- in **MuJoCo Warp**, for parallel GPU-based simulation and robot learning. MuJoCo Warp is an implementation of MuJoCo "optimized for NVIDIA hardware and parallel simulation", developed by NVIDIA and Google DeepMind.

This architecture enables the development of complex robotic environments on conventional RTX workstations while targeting European supercomputing infrastructure for computationally demanding workloads.

**Demonstrated.** A robot workcell and a work area of the nuclear facility run from the same OpenUSD model in Isaac Sim, in MuJoCo and in MuJoCo Warp, and the workload scales over CPU cores and GPU environments as measured [below](#hpc-performance-and-scalability). All measurements are from one RTX workstation. Execution on EuroHPC systems, including H200-class GPUs, is the next stage of development.

References: [Isaac Sim 6.0.1 requirements](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/requirements.html) · [EuroHPC supercomputers](https://www.eurohpc-ju.europa.eu/supercomputers/our-supercomputers_en) · [MuJoCo Warp](https://mujoco.readthedocs.io/en/latest/mjwarp/)

## Architecture

![Architecture: implemented parts solid, planned parts dashed](docs/figures/architecture.png)

- **OpenUSD** holds the one authoritative model: geometry, and on every object its identifier, type, area, dismantling state and handling class. Everything else is generated from it by a script and can be generated again.
- **The facility inventory** is read back from the USD prims, so the inventory and the model cannot drift apart.
- **Planning and robot control are independent of the simulator.** A work package is selected from the inventory. The WISEPACK placement sequence and inverse kinematics are the same code in both simulators.
- **Isaac Sim** reads the USD directly. It is used for interactive scenes, rendering and PhysX physics, on an RTX workstation.
- **Newton** converts USD to MuJoCo's MJCF format.
- **MuJoCo** runs a converted area or cell on CPU cores, one scenario per process. **MuJoCo Warp** runs many environments of the same model on a GPU.
- **Feedback.** The result of a simulated skill is written back as a USD layer over the facility stage and as an updated inventory.
- **Next stages** (dashed in the diagram): further robot skills, scenario studies on supercomputers, robot learning, operational planning and XR review.

Details: [docs/architecture.md](docs/architecture.md).

## HPC Performance and Scalability

**Why this workload suits large-scale parallel execution.** A rehearsal is made of scenarios: one work-package batch under one set of conditions. The main advantage of REHEARSE is that multiple operational scenarios and repeated simulations can run independently across computing nodes, while selected facility-level dependencies require synchronization. Repetitions, perturbed trials, parameter sweeps and plan variants share nothing and need one core and about 170 MB each. What needs synchronization is small and serial: the facility state after a work package, the order of batches inside one area, and shared cranes, routes and containers, which the plan fixes before the physics runs.

**Key results**, measured on one workstation (Intel i7-13700K with 8 performance and 8 efficiency cores, NVIDIA RTX 4090; three repeats, medians). The CPU workload is active robot manipulation: the planner and controller pick and place four tubes taken from the facility model.

| | Measured |
|---|---|
| Strong scaling on eight performance cores | **7.4× speedup**, about **93 % parallel efficiency** |
| Weak scaling on eight performance cores | about **90 % efficiency**: eight times the work in 1.11 times the time |
| All 24 logical CPUs of the workstation | **11.2× speedup** |
| GPU batching, work area with 127 loose parts | **58,100 environment steps per second** with 2,048 parallel environments |
| CPU and GPU used at the same time | 92 to 95 % of the sum of both alone, up to 1.7 times the better device |
| One batch rehearsal | 0.48 core-seconds, 71 times faster than real time, the same result on any number of workers |

These results give a solid experimental foundation for investigating scalability on the homogeneous nodes of supercomputers.

### CPU strong scaling

![CPU strong scaling: measured speedup of two workloads against the ideal line, 1 to 24 worker processes](docs/figures/performance/cpu_strong_speedup.png)

A fixed workload of 480 rehearsals is finished by 1 to 24 worker processes. Up to four workers the speedup is ideal, and on the eight performance cores it reaches 7.4. All 24 logical CPUs together reach 11.2. Work area physics without a robot (orange) scales the same way.

The workstation processor is heterogeneous, and this contributes to the lower efficiency beyond eight workers: the next eight processors are efficiency cores, each doing 0.53 of the work of a performance core, and the last eight are second hardware threads, which add 22 % per core. Other factors, including cache contention, memory bandwidth and clock frequency, may also contribute; they were not measured individually.

### CPU parallel efficiency

![CPU parallel efficiency against the number of worker processes](docs/figures/performance/cpu_parallel_efficiency.png)

Efficiency is the speedup divided by the number of workers. On equal cores it stays between 1.0 and 0.93. Supercomputer nodes have equal cores, so this is the part of the curve that carries over.

### CPU weak scaling

![CPU weak scaling: execution time and aggregate throughput with a fixed number of scenarios per worker](docs/figures/performance/cpu_weak_scaling.png)

Here every worker gets the same number of scenarios, so the work grows with the number of workers, as it does when a study is spread over more cores. From one to eight performance cores the execution time stays nearly constant (left) and the throughput grows almost linearly (right): about 90 % weak-scaling efficiency. From twelve workers on, the run waits for the slower efficiency cores, which need almost twice as long for their share. This is the behaviour of independent scenarios, repeated trials and parameter sweeps, and it is what a job array on a cluster reproduces at larger scale.

### GPU batching throughput

![GPU batching with MuJoCo Warp: throughput and rate of each environment against the number of parallel environments](docs/figures/performance/gpu_batch_throughput.png)

MuJoCo Warp steps many copies of one scene in a single batch on the GPU. Left: total throughput grows with the batch size; for the work area with 127 loose parts it rises from 3,800 steps per second with 32 environments to 58,100 with 2,048. Right: each single environment advances more slowly as the batch grows, so a GPU batch is a way to raise throughput over many environments. The batch size is bounded by the 24 GB of memory of the card; GPUs with more memory allow larger batches and larger scenes.

### CPU and GPU

![CPU against GPU for work areas with 27 to 427 loose parts](docs/figures/performance/cpu_vs_gpu_scene_complexity.png)

Which device is faster depends on the workload. For work areas of about a hundred loose parts or more, one GPU with several hundred environments outperforms all 24 logical CPUs, by a factor of up to 1.75. For small scenes the CPU cores are faster. The label at each GPU point is the batch size that gave the best throughput.

![CPU against GPU during active robotic manipulation: rehearsals per second against the number of GPU environments](docs/figures/performance/cpu_vs_gpu_manipulation.png)

Active manipulation: one recorded pick-and-place run replayed from perturbed start poses on both devices. The GPU reaches 4.6 rehearsals per second with 4,096 environments and passes one CPU core at 512; the 24 logical CPUs reach 27. A small scene with a long sequence of steps favours CPU cores, and the replay also ends slightly differently on the two devices (90 % of the parts placed on the CPU, 84 % on the GPU). The two devices complement each other: closed-loop rehearsal on CPU cores, large batches of environments on GPUs, and both at once on the same node with 92 to 95 % of their combined throughput.

### Illustrative Workload Projections

Independent scenario evaluations and repeated robotic simulations can be distributed across hundreds or thousands of CPU cores: each chunk of scenarios is one task of a job array and needs only the model files and a range of scenario numbers. The following examples illustrate the potential reduction in execution time for large simulation studies.

| Study, with the measured manipulation workload | One workstation (24 logical CPUs, measured rate) | 128 cores | 1,024 cores | 3,072 cores |
|---|---|---|---|---|
| 100 rehearsals of the reference facility (14,161 components) | 4.2 h | 67 min | 10 min | 4.7 min |
| 1,000 rehearsals of the reference facility | 42 h | 10.8 h | 83 min | 29 min |

Assumptions of the projected columns: every component is handled once per rehearsal at the measured cost of 0.119 core-seconds; a supercomputer core does 0.40 of the work of the workstation's performance core; independent scenarios run across nodes with an efficiency of 0.85; 120 s of fixed overhead per job; no queue waiting. The workstation column extends the measured rate of 23.5 batch rehearsals per second to the size of the study. The projections are calculated, not measured, and will be replaced by measurements on a EuroHPC system.

The measured workload is the pick and place of small tubes. The simulation of complete dismantling operations will add cutting, friction grasping, heavy handling and transport, whose computing cost is still to be measured; [results/hpc-resource-requirements.md](results/hpc-resource-requirements.md) carries the calculation with an allowance for it.

- Full study, method and limits: [results/hpc-scalability-report.md](results/hpc-scalability-report.md)
- Computational requirements and projections for 128 to 3,072 cores: [results/hpc-resource-requirements.md](results/hpc-resource-requirements.md)
- Execution model for supercomputers and Slurm job examples: [docs/hpc-execution.md](docs/hpc-execution.md), `hpc/slurm/`
- Raw data and all tables: `results/hpc/raw/`, [results/hpc/tables.md](results/hpc/tables.md) · further figures: `docs/figures/performance/`

## Nuclear decommissioning reference facility

![The site, stage 2](docs/screenshots/npp/site-exterior.png)

A synthetic plant with the general character of older VVER-440-type units, such as the historical industrial context of Kozloduy units 1 to 4: a long turbine hall, an intermediate building, a heavy concrete reactor building with one hall for two units, low annexes and a banded ventilation stack. The layout, the dimensions and every component are original designs. The model is generic: it does not reconstruct the Kozloduy site or any other plant, and its reactor systems are inactive geometry.

| | |
|---|---|
| ![Reactor hall](docs/screenshots/npp/reactor-hall.png) | ![Steam generator compartment](docs/screenshots/npp/primary-equipment.png) |
| Reactor hall of unit 1: open floor slabs, a steam generator on the bridge crane, the covered reactor well | Steam generator compartment below: horizontal steam generators, the concrete reactor shaft, the pressuriser |
| ![Turbine hall](docs/screenshots/npp/turbine-hall.png) | ![Dismantling work area in the turbine hall](docs/screenshots/npp/dismantling-work-area.png) |
| Turbine hall, partly dismantled | Dismantling of a turbine set: scaffolding, a demolition machine, a heavy manipulator |
| ![Heavy lift hardstand](docs/screenshots/npp/heavy-handling.png) | ![Sorting and packaging hall](docs/screenshots/npp/packaging-area.png) |
| Heavy handling: crawler crane and a steam generator on a transporter | Sorting and packaging hall with the WISEPACK cell and its single container |

| The facility in numbers | |
|---|---|
| Operational areas | 52 |
| Building envelopes | 10 |
| Individually identified plant components | 14,161 |
| of these, small-bore pipe pieces and valves (DN 15 to DN 40) within reach of a compact arm once cut | 2,528 |
| Reusable asset models in the library / used in the facility | 347 / 243 |
| Main equipment | 2 inactive reactor vessels, 12 horizontal steam generators, 12 main coolant pumps, 2 pressurisers, 4 turbine sets, 8 deaerator tanks, 80 removable floor slabs |
| Configurable dismantling stages of one project | 3 |
| Robotic, handling and transport systems represented in the advanced dismantling stage | 45, of 10 kinds |
| Views | full, roofs hidden, sectional (USD variants) |

Every figure comes from `results/npp/*-summary.json` and is checked against the USD model by `tests/test_npp.py`.

**Procedural and extensible.** The whole facility is generated by script from one description file and a library of parametric asset models: all three stages in 23 seconds. Buildings, areas, equipment and dismantling stages are entries of that description, so larger plants, other plant types and other industrial facilities can be generated with the same tools. The first facility of the project, a generic industrial site with 50 areas and 16,523 placed objects, is generated the same way (`configs/facility.yaml`, [results/performance-report.md](results/performance-report.md)).

Full description: [docs/npp-facility.md](docs/npp-facility.md).

## Dismantling stages and robotic intervention areas

### Dismantling stages

![The same view before dismantling and in stage 2](docs/screenshots/npp/stage-comparison.png)

The generator produces different stages of the same project. Every plant component keeps its identifier in every stage, and a removed component stays in the model as a deactivated record with its metadata, so the history of the project can be followed through the inventory.

| Stage | Removed plant components | Items brought in by the project | Objects present |
|---|---|---|---|
| 0: plant shut down | 0 | 1 | 15,212 |
| 1: turbine hall being dismantled | 2,056 | 424 | 13,579 |
| 2: turbine hall half cleared, unit 1 primary circuit being dismantled | 6,888 | 824 | 9,116 |

Component states: `installed`, `inactive`, `awaiting_dismantling`, `removed`, `segmented`, `awaiting_transport`, `packaged`, `in_use`. Area states: `inactive`, `awaiting_dismantling`, `dismantling_in_progress`, `cleared_area`. These are simulation abstractions, not regulatory or radiological classifications.

### Robotic intervention area

| | |
|---|---|
| ![Robotic intervention area](docs/screenshots/npp/intervention-area.png) | ![The compact arm at the pipe frame](docs/screenshots/npp/intervention-detail.png) |
| The area: a vessel section behind curved partitions, pipe frames, the arm, a sorting station, the packaging cell | A Franka Panda on a mobile pedestal with a tool stand and a bin of detached parts |

One work area is detailed around a compact arm: a vessel section, wall partitions, profile frames with small-bore pipes, valves, clamps and insulation, an arm on a mobile pedestal with interchangeable tools, a bin of detached parts, a sorting station and the WISEPACK packaging cell. The design is inspired by the public description of the CEA demonstrator in the JARVIS EDF pilot and is sized so that it can be rebuilt as a laboratory mock-up. It is an independent design and does not reproduce that demonstrator's hardware or models.

Reach and payload are kept realistic. Parts for a compact arm are checked against 3 kg and an 80 mm gripper opening; steam generators, pumps and slabs are for cranes.

**From the facility plan to the robot skill and back.** `scripts/run_work_package.py` links the three levels of the model. It reads the facility plan, selects the work area and its detached parts, checks them against the arm's limits, and extracts the selected parts from the facility model into the skill cell with their identifier, shape, size and mass. The pick-and-place skill then runs on these parts in the simulator, and a part is set to `packaged` in the facility state only if its own run placed it.

| Work package `wp_npp_036_002` | MuJoCo | Isaac Sim |
|---|---|---|
| Facility tubes selected (21 to 48 mm diameter, 0.20 to 0.30 m, 0.13 to 0.86 kg) | 11 | 11 |
| Placed in the container and set to `packaged` in the facility state | 11 of 11 | 11 of 11 |
| Placed in runs with perturbed start poses (5 per batch) | 55 of 55 | 48 of 55 |

Details, the mock-up plan and the opportunities for validation with CEA: [docs/intervention-area.md](docs/intervention-area.md).

## Cross-simulator interoperability and experimental results

![The same packing task in Isaac Sim and in MuJoCo](docs/gifs/workcell-packing-isaac-mujoco.gif)

![The one-container cell after a packing run, in Isaac Sim and in MuJoCo](docs/screenshots/workcell-one-container-isaac-mujoco.png)

The WISEPACK workcell (a Franka Panda arm that packs cut pipe segments into a container) was exported from Isaac Sim to OpenUSD and converted to MJCF with **Newton** (`ModelBuilder.add_usd`, then `SolverMuJoCo`). Three conversion routes were evaluated: Newton, MuJoCo's own USD loader, and Multiverse Parser. Newton carried the joint drives, the gripper coupling and friction across and is the route used. Nine scripted corrections complete the conversion; each one is listed and tested separately.

The WISEPACK planner and controller then run unchanged in both simulators. The pictures show the same controller packing four pipes with a weld grasp.

All results in this section were measured on one workstation (Intel i7-13700K, RTX 4090).

### One workcell in two simulators

| | Isaac Sim 6.0.1 | MuJoCo 4.2.0 |
|---|---|---|
| **Geometry and kinematics** of the converted model | reference | link positions within 0.0008 mm, orientations within 0.055°, masses within 0.0002 % |
| **Weld grasp**, 1 pipe, picks that succeeded | 20 of 20 | 20 of 20 |
| **Weld grasp**, 4 pipes | 79 of 80 | 79 of 80 |
| **Friction grasp**, 4 pipes | 0 of 80 | 0 of 80 |
| **Computation**: wall time per pipe, physics only | 2.40 s | 0.093 s |
| Model load time | 8.1 s | 0.003 s |
| Same result when repeated | no (4 pipes) | yes, bit for bit |

The same task succeeds in both simulators at the same rate with the weld grasp, and MuJoCo computes it 26 times faster and reproducibly, which is what large studies need. The simulators are different physics engines and do not produce the same motion: final pipe positions differ by 32 mm at the median for the same seed. The friction-only grasp is the open problem in both and the next step for the skill. This table was measured with the earlier two-container layout of the cell; the current one-container reference cell passed a regression in both simulators (20 of 20 picks each). MuJoCo Warp stepped 4,096 copies of the cell on the GPU at 98,265 environment steps per second.

Full report: [experiments/interoperability/results/interoperability-report.md](experiments/interoperability/results/interoperability-report.md). Short version: [proposal-summary.md](experiments/interoperability/results/proposal-summary.md). Video: [docs/videos/workcell-packing-isaac-mujoco.mp4](docs/videos/workcell-packing-isaac-mujoco.mp4).

### One work area of the nuclear facility in three backends

The robotic intervention area of stage 2, extracted from the facility model and simulated on its own. Its 27 detached parts are rigid bodies; further parts were added as computational load.

| Active parts | Isaac Sim (PhysX, 1/60 s steps) | MuJoCo, one core (1/240 s steps) |
|---|---|---|
| 27 | 2,672 steps/s | 12,420 steps/s |
| 127 | 2,643 steps/s | 3,618 steps/s |
| 427 | 2,656 steps/s | 947 steps/s |

The two columns use different step sizes and solvers, and PhysX does not simulate bodies at rest, so they describe each backend and are not a like-for-like comparison. The whole facility in stage 2 is generated in about 8 seconds and opens in Isaac Sim in 1.1 seconds. Scaling of this area over CPU cores and GPU environments: [HPC Performance and Scalability](#hpc-performance-and-scalability).

Report with every number and the raw files: [results/npp-report.md](results/npp-report.md).

### Scope of the demonstrated results

- **Demonstrated:** the facility model and its stages; one robotic skill (pick and place of straight tubes with a weld grasp) on parts taken from the facility, in two simulators; the feedback to the facility state; scalability on one workstation.
- **Model scope:** the facility is synthetic. Reactor operation, fuel behaviour, radiation and plant systems are outside the model, and geometry is built from simple shapes. Robots and machines outside the packaging cell are placed as models and are not yet driven by skills.
- **Ahead:** execution on supercomputers and compute GPUs, further skills, robot learning and validation against a physical mock-up, as set out in the [development roadmap](#development-roadmap).

Detailed methods and limitations are in the technical reports listed under [Documentation](#documentation).

## Installation and execution

**Set up and generate the facilities.** Needs only Python 3.12.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python scripts/build_assets.py                                   # asset library -> assets/
.venv/bin/python scripts/build_facility.py --config configs/npp.yaml       # nuclear facility, three stages -> scenes/npp/, results/npp/
.venv/bin/python scripts/build_facility.py                                 # generic facility -> scenes/, results/
.venv/bin/python tests/test_npp.py && .venv/bin/python tests/test_facility.py
```

**From the plan to the skill and back.** The listing needs nothing more. The simulation needs the WISEPACK source (below).

```bash
.venv/bin/python scripts/run_work_package.py --list                        # areas in dismantling, parts waiting
.venv/bin/python scripts/run_work_package.py --area npp_036                # select, simulate in MuJoCo, write the new facility state
```

**MuJoCo demonstration of the reference cell.** Without the robot (no further setup) and with the robot and the WISEPACK controller:

```bash
MUJOCO_GL=egl .venv/bin/python scripts/demo_mujoco_cell.py --shot local_assets/shots/cell_mujoco.png
(cd experiments/interoperability && MUJOCO_GL=egl ../../.venv/bin/python mujoco/run_manipulation.py --robot panda_1bin --grip weld --count 4 --seeds 5 --tag demo)
```

**Isaac Sim: load and render.** Needs NVIDIA Isaac Sim 6; `ISAAC` is its `python.sh`.

```bash
S=scenes/npp/stage_2_primary_circuit
$ISAAC scripts/load_scene.py --scene $S/facility.usda --view section       # the whole plant
$ISAAC scripts/load_scene.py --scene $S/areas/npp_036.usda                 # the intervention area on its own
$ISAAC scripts/render_facility.py --stage $S/facility.usda --out docs/screenshots/npp
$ISAAC scripts/record_walkthrough.py --stage $S/facility.usda --keys configs/npp.yaml --view full --out docs/videos/npp-walkthrough.mp4
```

**One work area in MuJoCo and MuJoCo Warp.** Needs the Newton environment (`NEWTON_PY`) for the conversion.

```bash
ISAAC=/path/to/isaac-sim/python.sh scripts/run_npp_experiments.sh mujoco      # layers, flat export, Newton conversion, MuJoCo
scripts/run_npp_experiments.sh instances                                    # CPU processes and GPU worlds
```

**External dependencies.** The facilities need none. The Franka Panda model (Apache 2.0) is in the repository. The robot experiment also needs the WISEPACK source, which is cloned separately:

```bash
git clone https://github.com/hpcbg/wisepack experiments/interoperability/third_party/wisepack
```

All commands, the environments and the benchmarks: [docs/installation.md](docs/installation.md). The Phase 0 experiment step by step: [experiments/interoperability/README.md](experiments/interoperability/README.md).

## Documentation

- [results/hpc-scalability-report.md](results/hpc-scalability-report.md): CPU and GPU scalability study, method and limitations
- [results/hpc-resource-requirements.md](results/hpc-resource-requirements.md): computational requirements and illustrative projections
- [docs/hpc-execution.md](docs/hpc-execution.md): execution model for supercomputers, Slurm examples
- [docs/npp-facility.md](docs/npp-facility.md): the nuclear decommissioning reference facility, its stages and states
- [docs/intervention-area.md](docs/intervention-area.md): the robotic intervention area, the three levels, the CEA reference, the mock-up plan
- [docs/architecture.md](docs/architecture.md): model structure, metadata, physics levels, backends
- [docs/installation.md](docs/installation.md): environments and every command
- [docs/asset-provenance.md](docs/asset-provenance.md): where each asset comes from and what may be published
- [results/npp-report.md](results/npp-report.md): measurements on the nuclear facility
- [results/performance-report.md](results/performance-report.md): measurements on the generic facility
- [experiments/interoperability/README.md](experiments/interoperability/README.md): the interoperability experiment step by step

## Development roadmap

The prototype is the first stage of the platform. The next stages:

| Next stage | Starting point in this repository |
|---|---|
| **Multi-node execution on EuroHPC infrastructure** | Scalability measured on one workstation; scenario runner, execution model and Slurm job examples prepared for CPU and GPU nodes |
| **Facility-wide operational planning and optimization** | Work-package selection from the inventory and state feedback for one area; sequencing, logistics and resource optimization build on this chain |
| **Additional robotic intervention skills** | One pick-and-place skill running in two simulators; cutting, friction grasping, tool changes and further part shapes follow |
| **GPU-accelerated robot learning** | Batched GPU environments of the skill scene measured at up to 77,800 environment steps per second; training of skills is the next step |
| **Transfer of robotic skills between different facilities** | Procedural facility generation and two generated facilities; skills defined on parts and cells, independent of the building |
| **Interactive XR supervision** | Interactive OpenUSD scenes in Isaac Sim and a browser viewer; immersive review of a work area before an intervention |
| **Physical validation using representative laboratory mock-ups** | An intervention area sized for a laboratory mock-up, inspired by the CEA demonstrator; comparison of simulated and physical runs |
| **Industrial evaluation and commercial deployment** | An open platform under the MIT licence; evaluation with operators and service providers on their own facilities |

## Licensing and acknowledgements

The original REHEARSE code, documents, generated models and pictures are under the MIT licence ([LICENSE](LICENSE)).

The Franka Panda robot model in the workcell exports comes from the NVIDIA Isaac Sim 6.0.1 asset library, where it is listed as Apache 2.0. Its files, the licence text and the attribution are named in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Isaac Sim, Newton, MuJoCo, MuJoCo Warp and OpenUSD are installed separately under their own licences. See also [docs/asset-provenance.md](docs/asset-provenance.md).

REHEARSE is developed by High Performance Creators Ltd and builds on its WISEPACK project.

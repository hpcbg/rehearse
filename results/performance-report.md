# REHEARSE facility: performance report

Measured on 28 December 2026 on one workstation: Intel i7-13700K (8 performance and 8 efficiency cores), 62 GiB RAM, NVIDIA RTX 4090 (24 GB), driver 580.196.07, Ubuntu 24.04. Isaac Sim 6.0.1, MuJoCo 4.2.0, Newton 1.9.0, usd-core 25.11. No other process was using the GPU.

These are preliminary single-workstation measurements, one run each unless stated. They are not HPC results. Raw files are in `results/raw/`; the commands are in `scripts/run_benchmarks.sh`.

## What was measured

| Scene | Areas | Placed objects | Dynamic bodies |
|---|---|---|---|
| Whole facility (`scenes/facility/facility.usda`) | 50 | 16,523 (159 asset models) | 4 |
| Component staging area (`scenes/areas/area_022.usda`) | 1 | 838 | 0 to 762, chosen with `--limit` |

Area 022 holds stillages of pipes, baskets of cut tubes and pallets: 762 movable objects.

## Generation

| Step | Result | Source |
|---|---|---|
| Asset library, 193 models | 0.47 s, 125 MB peak memory | `raw/assets_time.txt` |
| Facility: 50 area files, facility file, inventory | 8.3 to 8.8 s wall over three runs, 0.36 to 0.38 GB peak memory | `raw/generate_time_*.txt` |
| Size on disk | assets 1.7 MB, scenes 13 MB, inventory JSON 5 MB | |

Generation runs on one CPU core with plain Python and usd-core. It gives the same inventory every time (tested by hash).

## Loading and memory in Isaac Sim

| | Whole facility | One area (022) | Source |
|---|---|---|---|
| Isaac Sim start (before any scene) | 5.7 s | 5.7 s | `raw/isaac_facility_static.json`, `raw/isaac_area_022_n0.json` |
| Open the stage | 1.2 s | 0.2 s | |
| Parse physics when play starts | 0.8 s | 0.1 s | |
| Process memory (RSS) after loading and stepping | 6.5 GB | 6.0 GB | |
| GPU memory, headless, default viewport | 3.6 GB | 2.6 GB | |
| GPU memory after rendering the eight views at 1920 x 1080 in one session | 7.1 GB | not measured | `raw/render_stats_facility.json` |

Most of the memory is Isaac Sim itself: the Phase 0 workcell alone used 6.2 GB of process memory and 3.0 GB on the GPU. The whole facility adds about 0.3 GB of process memory and 0.5 GB of GPU memory to that. This is the effect of instancing: 16,523 objects share 159 models.

## Rendering

Frame rate of the RTX real-time renderer, headless, 1920 x 1080, physics off, 120 frames per view after 90 warm-up frames (`raw/render_stats_facility.json`):

| View | Frames per second |
|---|---|
| facility_overview | 69.8 |
| facility_isometric | 67.1 |
| facility_floorplan | 62.0 |
| container_area | 62.7 |
| industrial_hall | 58.8 |
| wisepack_integration | 57.5 |
| component_staging | 57.3 |
| detailed_work_area | 57.0 |

This is the rate of Isaac Sim's update loop with one camera, including the copy of each frame to main memory. Whether the loop was held back by a frame limiter was not checked, so read these as "at least".

The 49-second walkthrough (1,470 frames at 1280 x 720, two updates per frame, encoded on the fly) took 28 s to render.

## Physics only

No rendering in any number in this section.

### Isaac Sim (PhysX, CPU), step 1/60 s

`SimulationManager.step` only. "While settling" is the first 240 steps after play, when every dynamic body is moving. "At rest" is the next 600 steps.

| Dynamic bodies in area 022 | Steps per second while settling | Steps per second at rest | Source |
|---|---|---|---|
| 0 | 2,886 | 2,929 | `raw/isaac_area_022_n0.json` |
| 50 | 1,048 | 2,852 | `raw/isaac_area_022_n50.json` |
| 100 | 870 | 2,814 | `raw/isaac_area_022_n100.json` |
| 200 | 419 | 2,834 | `raw/isaac_area_022_n200.json` |
| 400 | 290 | 2,791 | `raw/isaac_area_022_n400.json` |
| 762 (all) | 94 | 2,783 | `raw/isaac_area_022_nall.json` |

Once the objects have come to rest PhysX puts them to sleep and the step costs almost the same as with no dynamic bodies. While they move, the rate falls with the number of bodies: with 762 moving bodies it is 94 steps per second, which is 1.6 times real time. The settling figure includes the first steps after play, which carry one-off start-up cost.

**Whole facility, 4 dynamic bodies: 56 steps per second** (0.93 times real time), against 2,929 for one area with none (`raw/isaac_facility_static.json`). With rendering in the loop it is 38 updates per second. So the physics step of the complete site is slow even though almost nothing in it moves. The cause was not investigated. It is the measured reason for switching physics on per area and not for the site.

### MuJoCo (CPU, one thread), step 1/240 s

The same area and the same sets of bodies, converted with Newton. Pinned to one performance core. 4 s of settling, then 10 s measured (`raw/mujoco_area_022_n*.json`).

| Dynamic bodies | Geoms | Contacts (mean) | Steps per second | Times real time |
|---|---|---|---|---|
| 50 | 940 | 200 | 7,174 | 29.9 |
| 100 | 940 | 400 | 3,620 | 15.1 |
| 200 | 940 | 802 | 1,885 | 7.9 |
| 400 | 940 | 1,606 | 958 | 4.0 |
| 762 (all) | 940 | 3,212 | 478 | 2.0 |

MuJoCo's cost here is proportional to the number of bodies in contact: twice the bodies, half the rate. Bodies at rest cost the same as moving ones, because sleeping was not enabled.

Conversion of the area to MJCF by Newton took 1.5 s for 50 bodies and 6.1 s for 762 (`raw/newton_area_022_n*.json`). MuJoCo then loads the 762-body model in 0.13 s.

### Comparing the two

| 762 dynamic bodies, area 022 | Isaac Sim (PhysX) | MuJoCo |
|---|---|---|
| Step size | 1/60 s | 1/240 s |
| Simulated time per wall second, bodies moving | 1.6 s | 2.0 s |
| Simulated time per wall second, bodies at rest | 46 s | 2.0 s |
| CPU threads | Isaac Sim's default | 1 |

The comparison is rough. The step sizes differ (each simulator ran at the step it is normally used with), the collision shapes are boxes in both, and the contact models differ. PhysX ran with Isaac Sim's default threading and with sleeping; MuJoCo ran on one thread without sleeping.

### Do the stacks stay where they were put?

Displacement of the 762 bodies after the run, from their generated positions:

| | Isaac Sim (14 s simulated) | MuJoCo (14 s simulated) |
|---|---|---|
| Median | 14 mm | 36 mm |
| Largest | 0.28 m | 0.33 m |
| Moved more than 0.2 m | 10 | 13 |
| Fell through the floor | 0 | 0 |

The parts are generated with small gaps and settle under gravity. A few cut tubes in the baskets shift further. Nothing leaves its holder through the floor in either simulator.

## Not measured

- GPU PhysX, and MuJoCo Warp on a facility area. Phase 0 measured MuJoCo Warp on the workcell only: 98,265 world-steps per second for 4,096 copies.
- More than one area active at once, and more than 762 dynamic bodies.
- Several runs per configuration: there are no error bars.
- Any HPC system. The scaling runs are future work.
- Frame rate in an interactive window, and the browser viewer's frame rate.

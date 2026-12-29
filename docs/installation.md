# Installation and commands

Every command on this page was run on the development workstation (Ubuntu 24.04, Python 3.12, Intel i7-13700K, RTX 4090, NVIDIA driver 580) unless it is marked otherwise. Paths are relative to the repository root.

## 1. Base environment

Enough to generate the facility, export the inventory, run the tests and the MuJoCo benchmark.

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
PY=.venv/bin/python
```

## 2. Generate the facility

```bash
$PY scripts/build_assets.py          # 193 asset models -> assets/, assets/catalog.json      (0.5 s)
$PY scripts/build_facility.py        # 50 areas, facility, workcell scene, inventory          (8 s)
$PY scripts/export_inventory.py --csv results/facility-inventory.csv     # inventory read back from the USD
$PY tests/test_facility.py           # 9 checks
```

To change the facility, edit `configs/facility.yaml` (areas, cameras, seed) or the recipes in `scripts/build_facility.py`, and run the two build scripts again.

## 3. Isaac Sim: load, switch cameras, render

Needs NVIDIA Isaac Sim 6.0.1. Nothing is installed into it. Set `ISAAC` to its `python.sh`. If a ROS environment is sourced in the shell, clear it for the call as shown.

```bash
ISAAC="env -u PYTHONPATH -u ROS_DISTRO -u AMENT_PREFIX_PATH /path/to/isaac-sim/python.sh"

$ISAAC scripts/load_scene.py --scene facility            # whole facility: load time and counts
$ISAAC scripts/load_scene.py --scene area_022            # one area
$ISAAC scripts/load_scene.py --scene workcell            # the WISEPACK reference cell with its robot
$ISAAC scripts/load_scene.py --scene facility --camera container_area --view cutaway    # one picture from one camera

$ISAAC scripts/render_facility.py                        # eight views -> docs/screenshots/
$ISAAC scripts/render_facility.py --view full --cameras facility_overview,facility_isometric --suffix=-roof
$ISAAC scripts/record_walkthrough.py --gif docs/gifs/facility-walkthrough.gif           # needs ffmpeg
$PY scripts/make_composite.py                            # three pictures in one
```

Camera names: `facility_overview`, `facility_isometric`, `facility_floorplan`, `industrial_hall`, `detailed_work_area`, `wisepack_integration`, `component_staging`, `container_area`.

The Franka Panda is loaded into the workcell by default; `--no-robot` leaves it out. `load_scene.py --gui` opens a window; it needs a display and was not tested on the headless workstation.

## 4. Physics for one area

```bash
$PY scripts/activate_area_physics.py --area area_022                 # -> scenes/areas/area_022_physics.usda
$PY scripts/activate_area_physics.py --area area_022 --limit 100 --out local_assets/bench/area_022_n100.usda
$ISAAC scripts/bench_isaac.py --stage scenes/areas/area_022_physics.usda
```

## 5. MuJoCo from the same model

Needs the Newton environment of Phase 0 (`experiments/interoperability/envs/requirements-newton.txt`). `NEWTON_PY` is its Python.

```bash
$PY scripts/export_area_flat.py --stage scenes/areas/area_022_physics.usda --out local_assets/bench/area_022_flat.usda
(cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py ../../local_assets/bench/area_022_flat.usda ../../local_assets/bench/area_022.xml)
$PY scripts/bench_mujoco.py --xml local_assets/bench/area_022.xml
```

## 6. Browser viewer

Newton's Viser viewer, bound to 127.0.0.1. It shows the collision model.

```bash
$PY scripts/export_area_flat.py --stage scenes/facility/facility.usda --out local_assets/view/facility_flat.usda
$NEWTON_PY scripts/view_viser.py --usd local_assets/view/facility_flat.usda --seconds 60
```

Tested to the point that the server answers HTTP 200 on localhost. The page was not looked at in a browser on the headless workstation.

## 7. Benchmarks

```bash
scripts/run_benchmarks.sh generate     # generation time, three runs
scripts/run_benchmarks.sh mujoco       # area_022 with 50 to 762 dynamic bodies, MuJoCo
scripts/run_benchmarks.sh isaac        # the same in Isaac Sim, and the whole facility
scripts/run_benchmarks.sh render       # eight views with frame rates
```

Raw results go to `results/raw/`. The report is `results/performance-report.md`. Check that nobody else is using the GPU first.

## 8. The nuclear decommissioning reference facility

Generation and tests need only the environment of step 1.

```bash
$PY scripts/build_facility.py --config configs/npp.yaml                    # three stages -> scenes/npp/, results/npp/   (23 s)
$PY scripts/build_facility.py --config configs/npp.yaml --stage stage_2_primary_circuit     # one stage
$PY scripts/export_inventory.py --stage scenes/npp/stage_2_primary_circuit/facility.usda --inventory results/npp/stage_2_primary_circuit-inventory.json
$PY tests/test_npp.py                # 9 checks
$PY scripts/make_architecture_diagram.py                                   # docs/figures/architecture.png
```

Isaac Sim (give `--stage` and `--scene` as paths):

```bash
S=scenes/npp/stage_2_primary_circuit
$ISAAC scripts/load_scene.py --scene $S/facility.usda --view section
$ISAAC scripts/load_scene.py --scene $S/areas/npp_036.usda                 # the intervention area on its own
$ISAAC scripts/render_facility.py --stage $S/facility.usda --out docs/screenshots/npp        # ten views, each in the view its camera names
$ISAAC scripts/record_walkthrough.py --stage $S/facility.usda --keys configs/npp.yaml --view full --out docs/videos/npp-walkthrough.mp4 --gif docs/gifs/npp-walkthrough.gif --gif-window 33,43
```

Camera names: `site_exterior`, `site_sectional`, `reactor_hall`, `primary_equipment`, `turbine_hall`, `dismantling_work_area`, `heavy_handling`, `packaging_area`, `intervention_area`, `intervention_detail`.

Work packages. The listing needs nothing more. The skill run needs the WISEPACK source and the Newton environment (step 10): the selected parts are read from the facility USD, written into a skill scene over the one-container cell and converted to MJCF. For Isaac Sim set `ISAAC`.

```bash
$PY scripts/run_work_package.py --list
$PY scripts/run_work_package.py --area npp_036                                   # MuJoCo: scenes/npp/<stage>/skill/, results/npp/work-packages/
ISAAC=/path/to/isaac-sim/python.sh $PY scripts/run_work_package.py --area npp_036 --simulator isaac
$PY scripts/build_skill_scene.py --parts component_036_t0001,component_036_t0016 --out local_assets/skill_test/batch   # one skill scene on its own
```

Measurements (`results/npp-report.md`). Check that nobody else is using the GPU first.

```bash
export ISAAC=/path/to/isaac-sim/python.sh NEWTON_PY=/path/to/newton/env/bin/python
scripts/run_npp_experiments.sh generate     # generation time, three runs
scripts/run_npp_experiments.sh isaac        # whole facility, and the intervention area with 27 to 427 active parts
scripts/run_npp_experiments.sh mujoco       # the same area: flat export, Newton conversion, MuJoCo
scripts/run_npp_experiments.sh instances    # independent instances: MuJoCo processes and MuJoCo Warp worlds
scripts/run_npp_experiments.sh skill        # one work package in MuJoCo and in Isaac Sim
scripts/run_npp_experiments.sh render       # the ten views with frame rates
```

Composite pictures:

```bash
$PY scripts/make_composite.py --pair docs/screenshots/npp/turbine-hall-stage0.png docs/screenshots/npp/turbine-hall.png --left-caption "Stage 0" --right-caption "Stage 2" --out docs/screenshots/npp/stage-comparison.png
```

## 9. Scalability study

The measurements of [results/hpc-scalability-report.md](../results/hpc-scalability-report.md). They need the MuJoCo environment (`PY`), the Newton environment with MuJoCo Warp (`NEWTON_PY`), the WISEPACK source and an idle machine. Check that nobody else is using the CPU or the GPU first.

```bash
scripts/run_hpc_benchmarks.sh prepare        # area models with 27 to 427 loose parts, skill scenes, recorded skill run
scripts/run_hpc_benchmarks.sh strong         # CPU strong scaling, 1 to 24 worker processes (about 25 min)
scripts/run_hpc_benchmarks.sh weak           # CPU weak scaling
scripts/run_hpc_benchmarks.sh cores          # performance cores, efficiency cores, second hardware threads
scripts/run_hpc_benchmarks.sh gpu            # MuJoCo Warp, 32 to 4,096 environments, against CPU processes, five scene sizes
scripts/run_hpc_benchmarks.sh hybrid         # CPU processes and GPU environments at the same time
scripts/run_hpc_benchmarks.sh manipulation   # the recorded skill run replayed on CPU cores and in GPU environments (about 2 h)
$PY scripts/make_hpc_tables.py               # results/hpc/tables.md, results/hpc/derived.json
$PY scripts/plot_scalability.py              # docs/figures/performance/
```

Long series can run under a watchdog. It reads the CPU time and GPU activity of the benchmark's own processes, the growth of the log and changes of the output file; reports `running`, `compiling`, `waiting`, `deadlock`, `out-of-memory`, `failed` or `completed`; and restarts a deadlocked run, which then resumes from the rows already saved:

```bash
PROGRESS=results/hpc/raw/manipulation_replay.json scripts/run_watched.sh local_assets/logs/hpc_manipulation.log scripts/run_hpc_benchmarks.sh manipulation
cat local_assets/logs/hpc_manipulation.log.status
```

Scenario chunks, as a cluster job would run them ([hpc-execution.md](hpc-execution.md), Slurm examples in `hpc/slurm/`):

```bash
$PY scripts/run_scenarios.py --workload manipulation --chunk 0 --chunk-size 64 --workers 8 --out-dir results/hpc/runs/demo
$PY scripts/run_scenarios.py --merge results/hpc/runs/demo
```

## 10. The interoperability experiment (Phase 0)


See `experiments/interoperability/README.md`. It needs a checkout of the WISEPACK source in `experiments/interoperability/third_party/wisepack`. The robot model, the converted models and all raw results are in the repository.

```bash
cd experiments/interoperability
git clone https://github.com/hpcbg/wisepack third_party/wisepack && git -C third_party/wisepack checkout d0df46a
scripts/convert.sh panda_1bin                      # USD -> MJCF for the one-container reference cell (Newton environment)
MUJOCO_GL=egl $PY scripts/check_mujoco.py --robot panda_1bin
MUJOCO_GL=egl $PY mujoco/run_manipulation.py --robot panda_1bin --grip weld --count 4 --seeds 5 --tag demo
ISAAC_SIM_ROOT=/path/to/isaac-sim scripts/run_experiments.sh mujoco      # the full Phase 0 series; or: isaac, all
```

## Troubleshooting

- Pictures come out empty in a script of your own: Isaac Sim delivers camera frames only while the timeline plays. The scripts here start it with physics switched off.
- `not found: scenes/...`: run the two build scripts first.
- The robot is drawn in plain colours: its Isaac Sim material file is not part of the repository.

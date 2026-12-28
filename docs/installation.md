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

## 8. The interoperability experiment (Phase 0)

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

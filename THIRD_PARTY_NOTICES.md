# Third-party notices

The MIT licence in `LICENSE` covers the original REHEARSE code, documents, generated models and pictures owned by High Performance Creators Ltd. The material below has its own licence.

## Franka Panda robot model: Apache License 2.0

| | |
|---|---|
| What | The Franka Panda arm with its two-finger gripper (geometry, kinematics, physical parameters) |
| Source | NVIDIA Isaac Sim 6.0.1 asset library, `Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd`, variants `Gripper = AlternateFinger`, `Mesh = Performance` |
| Licence | Apache License 2.0, as stated for FrankaPanda in the Isaac Sim 6.0.1 robot asset catalogue (https://docs.isaacsim.omniverse.nvidia.com/6.0.1/assets/usd_assets_robots.html). Isaac Sim ships the licence text as `PACKAGE-LICENSES/franka-LICENSE.txt`; the same text is in `licenses/Apache-2.0.txt`. |
| Upstream | The catalogue links the licence to the `franka_description` package of the franka_ros project by Franka Robotics GmbH (formerly Franka Emika GmbH). |
| Files here that contain it | `experiments/interoperability/local_assets/panda_1bin/workcell_isaac.usd`, `workcell_flat.usda`, `workcell_neutral.usda`, `workcell.xml`; `experiments/interoperability/local_assets/panda/workcell_isaac.usd`, `workcell_flat.usda`, `workcell_neutral.usda`, `workcell.xml`, `bench_N10.xml` |
| Changes made | The files are exports of a scene that places the robot in the WISEPACK cell. `workcell_flat.usda` is the composed scene as Isaac Sim wrote it. `workcell_neutral.usda` is produced from it by `scripts/prepare_usd.py` (changes listed in `workcell_neutral.changes.json`). `workcell.xml` is the conversion to MJCF by Newton with the corrections in `models/*/workcell.patches.json`: collision meshes are convex hulls, and physical parameters were corrected as documented in the interoperability report. |

Not included: the exports name three files by path that belong to other packages and are not in this repository. They are Isaac Sim's `OmniPBR.mdl` material, an Isaac Sim marker texture (`wireframe-blue.png`), and a roughness texture that WISEPACK writes to a temporary directory. Without them the robot is drawn with plain colours.

The exports also contain empty placeholder prims named after the Robotiq 2F-85 gripper, left by a variant that is not selected. They hold no geometry. The Robotiq gripper model itself, which the catalogue lists under a different agreement, is not in this repository.

## WISEPACK: MIT

The table, container and pipe segments of the reference workcell, and the planner and controller used in the experiments, come from WISEPACK (https://github.com/hpcbg/wisepack), Copyright (c) 2026 High Performance Creators Ltd, MIT licence. The WISEPACK source is not copied into this repository; the experiment scripts expect a checkout of it.

## Software used, not redistributed

NVIDIA Isaac Sim 6.0.1 (NVIDIA licence terms), Newton 1.9.0, MuJoCo 4.2.0, MuJoCo Warp 4.1.0, Warp 1.20.1, OpenUSD 25.11, Viser 1.1.1, Matplotlib 3.10.8 (figures of the scalability study). Each is installed separately under its own licence.

Pictures and videos in this repository are outputs of these simulators showing REHEARSE's own models, the WISEPACK cell and the Franka Panda model.

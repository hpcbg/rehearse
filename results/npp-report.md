# Nuclear decommissioning reference facility: measurements

Measured on 29 December 2026 on one workstation: Intel Core i7-13700K (8 performance cores with two threads each, 8 efficiency cores, 24 logical CPUs), NVIDIA GeForce RTX 4090 (24 GB), Isaac Sim 6.0.1, MuJoCo 4.2.0 (4.1.0 inside the Newton environment), MuJoCo Warp 4.1.0, Warp 1.20.1, Newton 1.9.0, usd-core 25.11. Nothing here was run on a supercomputer or on an H200 or any other compute GPU.

All numbers come from `scripts/run_npp_experiments.sh`; the raw files are in `results/npp/raw/`. Rendering and physics are reported separately.

## 1. Generation

| | Value | Source |
|---|---|---|
| Asset library | 347 models | `assets/catalog.json` |
| All three stages, one command | 22.6 to 23.0 s wall, 0.47 to 0.50 GB peak memory (3 runs) | `raw/generate_time_*.txt` |
| One stage, generator only | 6.5 to 8.2 s | `<stage>-summary.json` |
| Stage 2: inventory entries / objects present / geometry primitives drawn | 16,035 / 9,116 / 52,519 | `stage_2_primary_circuit-summary.json` |

The same description gives the same inventory on every run (`tests/test_npp.py`, `test_generation_is_reproducible`).

## 2. Rendering in Isaac Sim (RTX, 1920 x 1080)

Stage 2, whole facility, static (`raw/isaac_facility_static.json`, `raw/render_stats_stage_2_primary_circuit.json`):

| | Value |
|---|---|
| Stage open | 1.1 s (11,155 prims, 9,115 instances) |
| Physics parsing on play | 0.46 s |
| Application updates per second, physics and rendering together, first camera | 55.8 |
| Process memory / GPU memory | 6.4 GB / 3.7 GB |

Rendered frames per second for each camera view are in the render statistics file, section 6.

## 3. One work area with physics: different numbers of active components

Area `npp_036` (the robotic intervention area) of stage 2, on its own. The 27 detached parts of the stage are rigid bodies; everything else is a static collider. To raise the load, further detached parts of the same kinds (cut tubes, I-beam pieces, brackets) were laid on a free part of the floor. These added parts exist in the measurement layers only. They are not in the facility and not in its inventory.

Isaac Sim: PhysX on the CPU, 1/60 s steps, 240 settling steps, then 600 measured steps, no rendering. MuJoCo: the same layer exported flat, converted with Newton, one CPU core, 1/240 s steps, 4 s settling, then 10 s measured.

| Active parts | Isaac Sim steps/s | Isaac Sim x real time | MuJoCo steps/s | MuJoCo x real time | MuJoCo contacts | Newton conversion |
|---|---|---|---|---|---|---|
| 27 | 2,672 | 44.5 | 12,420 | 51.7 | 123 | 1.0 s |
| 77 | 2,692 | 44.9 | 5,630 | 23.5 | 323 | 1.1 s |
| 127 | 2,643 | 44.1 | 3,618 | 15.1 | 523 | 1.3 s |
| 227 | 2,665 | 44.4 | 2,044 | 8.5 | 923 | 1.6 s |
| 427 | 2,656 | 44.3 | 947 | 3.9 | 1,820 | 2.8 s |

Files: `raw/isaac_npp_036_add*.json`, `raw/mujoco_npp_036_add*.json`, `raw/newton_npp_036_add*.json`. The static area alone steps at 2,761 steps/s in Isaac Sim (`raw/isaac_npp_036_static.json`).

What the table says, and what it does not:

- The two columns are not a like-for-like comparison. The time steps differ (1/60 s and 1/240 s), the solvers differ, and the collision shapes differ after conversion.
- The Isaac Sim rate does not change with the number of parts. The parts lie at rest, and PhysX stops simulating bodies at rest. MuJoCo was run without such sleeping and solves every contact in every step, so its rate falls as the contacts grow. The Isaac Sim column therefore measures a resting scene, not the cost of that many active contacts.
- The parts do not stay equally still. In Isaac Sim 4 of the 27 parts moved more than 0.2 m during the run, one of them 2.0 m; in MuJoCo none did (largest movement 0.19 m). With 400 added parts, stacked three high, 56 parts moved more than 0.2 m in Isaac Sim and 96 in MuJoCo. No part fell through the floor and all values stayed finite in both.
- The collision model is boxes. A tube collides as its bounding box.

## 4. Independent simulation instances of the same area

`scripts/bench_instances.py` on the converted area model, physics only.

CPU: P separate MuJoCo processes, each pinned to its own logical CPU, one per physical core first.

| Instances | 27 parts: steps/s in total | x one instance | 127 parts: steps/s in total | x one instance |
|---|---|---|---|---|
| 1 | 11,480 | 1.0 | 3,327 | 1.0 |
| 2 | 22,713 | 2.0 | 6,631 | 2.0 |
| 4 | 45,775 | 4.0 | 13,303 | 4.0 |
| 8 | 90,861 | 7.9 | 26,131 | 7.9 |
| 16 | 137,663 | 12.0 | 38,570 | 11.6 |
| 24 | 147,120 | 12.8 | 38,743 | 11.6 |

Up to 8 instances each runs on a performance core of its own and the total grows in proportion. Instances 9 to 16 run on the slower efficiency cores, and 17 to 24 share performance cores as second threads.

GPU: one process, W worlds in MuJoCo Warp on the RTX 4090. The first call, which compiles the kernels, is excluded.

| Worlds | 27 parts: world-steps/s | x one CPU instance | 127 parts: world-steps/s | x one CPU instance |
|---|---|---|---|---|
| 1 | 162 | 0.01 | 140 | 0.04 |
| 16 | 2,487 | 0.22 | 2,202 | 0.66 |
| 64 | 9,650 | 0.84 | 8,534 | 2.6 |
| 256 | 26,559 | 2.3 | 29,503 | 8.9 |
| 1,024 | 47,747 | 4.2 | 55,742 | 16.8 |

Files: `raw/instances_npp_036_add0.json`, `raw/instances_npp_036_add100.json`. No contact or constraint buffer overflowed and all values stayed finite; the parts moved by at most 0.12 m in 1.3 s simulated.

- For the small model (27 parts) the 24 CPU instances together are three times faster than 1,024 GPU worlds. For the larger model (127 parts) 1,024 GPU worlds are 1.4 times faster than the 24 CPU instances together.
- A single world on the GPU is far slower than a single CPU core. The GPU pays off only with many worlds.
- The worlds are identical copies at rest. No robot acts in them.

## 5. Robotic handling of detached parts: first work package (stand-in parts)

`scripts/run_work_package.py`, work package `wp_npp_036_001`: the 27 detached parts of area `npp_036`, of which 11 are straight tubes within the limits of the compact arm and have a skill. The WISEPACK controller packs four tubes per run into the single container of the reference cell (weld grasp); three runs with perturbation seeds 0 to 2.

| | MuJoCo 4.2.0 | Isaac Sim 6.0.1 (PhysX, CPU) |
|---|---|---|
| Tubes placed in the container | 12 of 12 | 12 of 12 |
| Parts set to `packaged` in the facility state | 11 | 11 |
| Position error of the placed tube, median (10th to 90th percentile) | 32 mm (13 to 112) | 31 mm (12 to 82) |
| Simulated time per pick, median | 7.2 s | 7.4 s |
| Computing time per pick, median | 0.094 s CPU | 2.5 s wall |
| Same seed repeated twice | identical, bit for bit | final positions differ by up to 0.8 mm |

Files: `raw/work_package_wp_npp_036_001_mujoco.json`, `raw/work_package_wp_npp_036_001_isaac.json`, `work-packages/*.json`, the state layers `scenes/npp/stage_2_primary_circuit/updates/*.usda` and the inventories `stage_2_primary_circuit-after-*-inventory.json`.

Assumptions and limits:

- The skill cell handles its own four tubes (25 mm radius, 0.15 to 0.20 m long) as stand-ins for the selected tubes (21 to 48 mm diameter, 0.2 to 0.3 m long).
- Weld grasp, as in Phase 0. The friction grasp is unsolved in both simulators.
- Three runs show that the chain works end to end. They are not a success rate. Phase 0 has the larger samples for this skill.
- Picking, lifting, moving and placing are simulated. Cutting and transport between areas are not.
- The two simulators do not give identical physics. The placement errors above differ, as they did in Phase 0.

## 5b. Work package with the parts of the facility

Work package `wp_npp_036_002`, made with the current `scripts/run_work_package.py`. Section 5 is kept as it was measured; this section replaces its first limit. The 11 selected tubes are read from the facility USD and put into the skill cell with their identifier, radius, length and estimated mass (`scripts/build_skill_scene.py`, scenes in `scenes/npp/stage_2_primary_circuit/skill/wp_npp_036_002/`), in three batches of 4, 4 and 3. Each batch is run once unperturbed and five times with perturbed start poses. A part is set to `packaged` only if the unperturbed run placed it.

| | MuJoCo 4.2.0 | Isaac Sim 6.0.1 (PhysX, CPU) |
|---|---|---|
| Parts selected / placed in the unperturbed runs | 11 / 11 | 11 / 11 |
| Parts set to `packaged` in the facility state | 11 | 11 |
| Parts placed in the perturbed runs | 55 of 55 | 48 of 55 |
| Position error of the placed tube, median per batch | 45, 37, 19 mm | 48, 20, 38 mm |
| Computing time per pick, median per batch | 0.11, 0.10, 0.09 s CPU | 2.2, 2.3, 2.4 s wall |
| Same seed repeated twice | identical, bit for bit | final positions differ by up to 9 mm |

Parts: 3 tubes of 21 mm x 0.20 m (0.13 kg), 4 of 34 mm x 0.20 m (0.35 kg), 2 of 34 mm x 0.30 m (0.52 kg), 2 of 48 mm x 0.25 m (0.86 kg). MuJoCo reports the same radius, length and mass for the bodies it simulated; `tests/test_npp.py` compares the skill scenes with the facility model.

Files: `raw/work_package_wp_npp_036_002_{mujoco,isaac}_batch_{1,2,3}.json`, `work-packages/wp_npp_036_002_{mujoco,isaac}.json`, state layers `scenes/npp/stage_2_primary_circuit/updates/wp_npp_036_002_*.usda`.

Assumptions and limits:

- Masses are estimates from size and an assumed density. Friction is that of the item material of the reference cell.
- In Isaac Sim the WISEPACK scene builder creates the parts from the same list; it does not load the USD skill layer.
- In six of the seven failed placements in Isaac Sim the tube had left the table before the arm came for it. No tube did so in MuJoCo. The cause was not investigated.
- The other limits of section 5 hold: weld grasp, no cutting, no transport, no identical physics, an illustration of the chain and not a success rate.

The computing cost of this skill over many scenarios, on CPU cores and on the GPU, is measured in [hpc-scalability-report.md](hpc-scalability-report.md).

## 6. Pictures and video

`docs/screenshots/npp/*.png` are rendered by `scripts/render_facility.py` from the generated USD with Isaac Sim (RTX, 1920 x 1080); `raw/render_stats_stage_2_primary_circuit.json` records the view and the frame rate of each. `intervention-area-mujoco.png` is rendered by MuJoCo's own renderer from the converted model. `docs/videos/npp-walkthrough.mp4` is recorded by `scripts/record_walkthrough.py`. `docs/figures/architecture.png` is a drawing, not a render.

## 7. What must not be concluded

- These are measurements of one small work area with resting parts and of one pick-and-place skill. They do not predict the cost or the success of dismantling a plant, and they should not be scaled up to the whole operation.
- The numbers hold for this workstation. Scaling on a supercomputer has not been measured.
- The facility is synthetic. No radiological quantity is modelled or implied.

# REHEARSE Phase 0: summary for the proposal

28 December 2026. Every number is **measured** on one workstation (Intel i7-13700K, RTX 4090) unless marked *calculated* or *assumed*. Tables and sources: `results/raw/tables.md`. Full report: `results/interoperability-report.md`.

## 1. Does the conversion work?

**Yes, by script, with corrections.** The WISEPACK cell (Franka Panda, table, two bins, four steel tubes) is exported from Isaac Sim 6.0.1 to OpenUSD and converted to MJCF for MuJoCo 4.2.0. WISEPACK's own pick-carry-place controller then runs in MuJoCo without a change to its code.

- **Route:** Newton 1.9.0 (USD → MJCF), then `scripts/patch_mjcf.py`. Of three routes tested, it is the only one that carries joint drives, the gripper's mimic joint and friction across. MuJoCo's own USD loader is second (exact geometry and masses, no drives). Multiverse Parser lost all primitive shapes and the masses.
- **Lost or changed by the conversion:** contact settings, robot self-collision filter, friction of colliders without a material, static friction (MuJoCo has one coefficient), restitution, joint speed limits, body sleeping, angular damping, camera, lights and all visual geometry.
- **Corrections:** 9, all applied by script and listed with reasons. Three are necessary for the task: multi-point contact (as exported, resting pipes sink 9 mm and drift 72 mm in 5 s), joint armature (assumed value 0.1; the NVIDIA robot asset has link inertias of about 10⁻⁶ kg m²) and a rolling resistance fitted to one Isaac Sim measurement. Without the corrections 0 of 24 pipes are placed; with them 24 of 24.
- **Model check:** dimensions, poses, joint limits, masses, inertia and hand pose at 21 joint configurations agree within the proposed tolerances (largest hand-pose difference 0.0008 mm).

## 2. Computing cost

One pick-carry-place cycle of one pipe, weld grip, MuJoCo on **one CPU core**, no rendering, about 7 simulated seconds:

| Pipes already lying in the cell | 0 | 10 | 40 |
|---|---|---|---|
| CPU seconds per cycle, time step 2.08 ms | 0.085 | 0.154 | 0.342 |
| CPU seconds per cycle, time step 1.04 ms | 0.136 | 0.280 | 0.663 |

- **Batch of 40 parts (*calculated* from five measured pipe counts): 0.0024 core-hours at 2.08 ms, 0.0044 at 1.04 ms. That is 0.5 % to 0.9 % of the assumed 0.5 core-hours.**
- Largest usable time step: about 2 ms (79 of 80 pipes placed; 80 of 80 at 1.04 ms; 74 of 80 at 4.17 ms; 26 of 80 at 8.3 ms).
- Hollow tubes modelled as 16 boxes cost 1.7 times the solid cylinder.
- Independent processes scale linearly to 4 cores and reach 7.4 times on the 8 performance cores.
- The same task in Isaac Sim (CPU PhysX, no rendering) takes 9.4 CPU-seconds per pipe against 0.093 in MuJoCo, about 100 times more.
- MuJoCo Warp on the RTX 4090 reaches 3.7 times one CPU core at 4096 parallel worlds for this scene. A resting pipe drifts 24 mm in 2 s there, so the GPU result is a throughput figure only.

**Still missing:** cutting (not simulated as physics in WISEPACK, cost unmeasured), friction gripping, piles of pipes inside one bin beyond 8, larger or longer pipes, more than one robot, sensors and rendering. The assumed 0.5 core-hours leaves a factor of 100 to 200 for these.

## 3. Gripping

| Grip | MuJoCo | Isaac Sim |
|---|---|---|
| Weld (fixed joint while carrying), 1 pipe, 20 runs | 20 of 20 | 20 of 20 |
| Weld, 4 pipes, 20 runs | 79 of 80 pipes | 79 of 80 pipes |
| Friction, 4 pipes, 20 runs | **0 of 80** | **0 of 80** |

The friction grip fails in both simulators, for the same reasons: the controller lifts without waiting for the fingers, the asset's finger drive presses with at most 7 to 10 N against pipes of 0.7 to 1.1 kg, and the flat finger pads meet a round pipe up to 15 mm off-centre. Three recorded changes in MuJoCo (wait for the fingers, 70 N grip, lower grasp) raised the grip force to 70 N but still placed 0 of 80. Friction gripping of round tubes needs a designed grasp and gripper; it is not obtained by removing the weld.

With the weld grip, the two simulators place the same number of pipes, but a pipe's final position differs by 32 mm in the median (up to 171 mm) and its axis by 11.5° between them for the same start. MuJoCo repeats bit-identically; Isaac Sim did not when four pipes were placed.

## 4. What the proposal can say

**Truthful:**

> "In a preliminary experiment, a robot workcell exported from NVIDIA Isaac Sim as OpenUSD was converted by script to MuJoCo, and the same pick-and-place controller placed 79 of 80 tubes in both simulators. One pick-and-place cycle took 0.1 to 0.7 CPU-seconds on one core in MuJoCo, which makes large parameter studies on CPU nodes realistic."

> "The conversion is not lossless: nine documented corrections were needed, and final object positions differ between the simulators by centimetres."

**Must not claim:**

- that the conversion is automatic or lossless, or that the two simulators give the same physical result;
- that friction gripping works (0 of 80 in both);
- that the measured 0.0024 core-hours is the cost of a WISEPACK batch: cutting and friction gripping are not in it. It supports the 0.5 core-hours as a safe upper assumption, not as a measurement;
- any GPU or supercomputer speed-up. All timings are from one workstation; a EuroHPC figure would be an extrapolation.

## Which workcell the results belong to

Two layouts of the WISEPACK cell exist in this experiment. No Phase 0 number was changed when the second one was added.

| | Phase 0 cell (`panda`) | Reference cell (`panda_1bin`) |
|---|---|---|
| Containers | 2 | 1, as WISEPACK uses |
| Status | Historical. Kept as measured. | Current reference for REHEARSE |
| Results | Everything in this document and in `results/raw/` whose file name does not contain `1bin` | Regression only: files with `1bin` in the name |
| Models | `models/cell_only*.{usda,xml}`, `models/panda/` | `models/panda_1bin/` |
| Pictures and recordings | `*_panda_*` | `*_panda_1bin_*`, `side_by_side_1bin_weld_final.png` |

Regression of the one-container cell (weld grasp, 4 pipes, 5 seeds): MuJoCo 20 of 20 picks, bit-identical when repeated (`raw/mujoco_manip_panda_1bin_weld_4pipes.json`); Isaac Sim 20 of 20 picks (`raw/isaac_manip_panda_1bin_*`); `check_mujoco.py --robot panda_1bin` passes all checks. The controller, the conversion scripts and the corrections are the same as for the Phase 0 cell. The friction grasp, the benchmarks and the ablation were not repeated on the one-container cell.

The conversion from USD to MJCF is done with Newton in both cases, not with Multiverse Parser. Multiverse Parser was one of three routes tried and was not used, because it lost the primitive shapes and the masses.

# Robotic intervention area and the three levels of the model

REHEARSE connects three levels:

| Level | What | Where |
|---|---|---|
| 1. Facility | the whole synthetic plant with its dismantling stages, for planning | `scenes/npp/<stage>/facility.usda`, [npp-facility.md](npp-facility.md) |
| 2. Work area | one detailed robotic intervention area, built around a compact arm | area `npp_036`, `scenes/npp/<stage>/areas/npp_036.usda` |
| 3. Robot skill | the WISEPACK one-container cell with its controller | `scenes/workcells/wisepack_cell.usda`, `experiments/interoperability/` |

The work area is part of the facility and can also be opened and simulated on its own. The skill cell is placed in the work area by reference and is the same model that Phase 0 ran in Isaac Sim and in MuJoCo.

## Reference: the CEA demonstrator of the JARVIS project

The design of the work area takes its inspiration from the nuclear decommissioning pilot of the JARVIS project, in which EDF is the end user and CEA hosts a physical, non-radioactive testbed. The public project material describes the testbed as a room-sized mock-up with static elements, "walls, vessel, and extremity supports, pipes", in which a compact robot arm on a platform maps the scene, measures along taught paths and cuts tubes, supports and heat insulation, and a packaging task in which pre-cut parts (tubes of several diameters, bent tubes, flat and curved sheets, I-beams) are picked from a bin and placed in containers.

REHEARSE uses this as inspiration only:

- no CEA hardware, software or digital model was used or seen, and nothing here is claimed to be compatible with the CEA testbed;
- the dimensions and the arrangement of the area are our own;
- sources: the public page of the JARVIS EDF pilot and the public project annex that describes the testbed. The video of the pilot could not be read automatically; only its title was used.

## The area

Area `npp_036`, the auxiliary vessel room of the east annex, 15 x 16 m. It keeps part of the original plant (two tanks, pipes under the ceiling) and holds the intervention cell.

![The intervention area in stage 2](screenshots/npp/intervention-area.png)

| Element | Model | Size |
|---|---|---|
| Vessel section | `vessel_bottom_section`: lower head of a small vessel hung in a steel frame, with three drain lines and valves below | 2.7 m wide, 3.55 m high |
| Wall partitions | two `curved_wall_r3_h25` | 5 m wide, 2.5 m high |
| Pipe frames | `profile_frame_30x20` and `profile_frame_20x20`, aluminium profile | 3.3 and 2.3 m long, 2 m high |
| Small-bore pipework on the frames | ten lines of DN 15, DN 25 and DN 40 with globe valves, on clamps, at 0.6 to 1.6 m height; four insulated pieces on top | 21 to 48 mm outer diameter |
| Compact arm, position A | Franka Panda (the WISEPACK robot model) on `robot_pedestal_mobile` | base at 0.75 m, 0.65 m in front of the long frame |
| Interchangeable tools | `tool_stand_interchangeable` with five tool shapes (shears, circular saw, gripper, 3D sensor, measuring probe) | within 0.9 m of the arm |
| Bin for detached parts | `parts_bin_open` | 0.62 x 0.42 m, within 0.85 m of the arm |
| Sorting station, position B | `sorting_table`, a generic 7-axis arm on a second pedestal, two sorting trays | table 1.6 x 0.8 m |
| Packaging | the WISEPACK cell with its single container, and a lidded container that receives the result | |
| Supervision | two camera masts, floodlights, an operator console, barriers, a filter unit, a site power board | |

![The compact arm at the pipe frame](screenshots/npp/intervention-detail.png)

In stage 2 the dismantling of this area is at 0.45 of its sequence. The insulation, a part of the small-bore lines and their clamps and valves are removed. For each removed piece one detached part lies in the bin or on the sorting table and names the component it came from: 27 parts, of which 11 are straight tubes.

## Reach, size and payload

The assumptions for a compact arm of the Franka Panda class are a payload of 3 kg, a reach of 0.855 m and a gripper opening of 80 mm. They are constants in `scripts/recipes_npp.py`, `scripts/run_work_package.py` and `tests/test_npp.py`.

| Detached part | Size | Estimated mass |
|---|---|---|
| straight tube, 21 to 50 mm diameter, 0.15 to 0.30 m long | smallest dimension 21 to 50 mm | 0.13 to 0.86 kg |
| bent tube | 32 to 46 mm | 0.34 to 1.0 kg |
| I-beam piece, 0.2 m | 46 mm | 1.1 kg |
| support bracket | 40 mm | 1.5 kg |
| curved sheet / sheet with bracket | 20 mm / 44 mm | 1.9 / 2.5 kg |
| insulation half shell, 0.5 m | 65 mm | 0.64 kg |

The masses are estimates from the bounding box and an assumed effective density (`scripts/usdkit.py`), not measured values. The test `test_compact_arms_only_handle_what_they_can_lift` checks every part marked for a compact arm against the limits, checks that the bin and the tool stand lie within reach of position A, that the pipe frame is within reach, and that steam generators, pumps, slabs, casings and vessels are never marked for a compact arm.

The arm reaches about one metre of the 3 m frame from one position. The pedestal is mobile for that reason: a real intervention moves it along the frame. The model shows one position.

## From the plan to the skill and back

`scripts/run_work_package.py` runs the chain for one work package. `scripts/run_npp_experiments.sh skill` runs it with both simulators.

1. **Facility planning.** `--list` reads the inventory of a stage and lists the areas in dismantling, with the number of removed components, the detached parts waiting, the compact arms present and whether a packaging cell stands there (`results/npp/raw/plan_stage_2_primary_circuit.json`).
2. **Selection of a work area.** `--area npp_036` takes the detached parts of that area that are marked for a compact arm.
3. **Checks.** Each part is checked against payload and gripper opening. A skill exists for straight tubes only, so 11 of the 27 parts are selected.
4. **Skill scenes with the selected parts.** For every four selected parts `scripts/build_skill_scene.py` reads the parts from the facility USD: the prim with that identifier, its metadata, and the cylinder of the asset model it references (radius and length as they are). It writes a USD layer over the one-container reference cell in which the cell's own pipes are deactivated and the facility parts lie in the pick row as rigid bodies, with their identifier, `derivedFrom` and the path of the prim they came from. The mass is the same estimate that the area physics layers use. The layer is converted to MJCF with Newton and the Phase 0 corrections, the same route as the reference cell. Three scenes: `scenes/npp/stage_2_primary_circuit/skill/wp_npp_036_002/batch_1` to `batch_3` (`.usda`, `.json`, `.xml`).
5. **Robot simulation.** The WISEPACK packing planner places the parts of a batch in the container and the WISEPACK controller picks and places them. In MuJoCo it runs on the converted scene. In Isaac Sim the WISEPACK scene builder creates the parts from the same list (identifier, diameter, length, mass). Each batch is run once unperturbed and five times with start poses shifted by up to 5 mm and 5 degrees.
6. **Facility state.** A part becomes `packaged` only if the unperturbed run placed that part at rest inside the container. A USD layer over the stage (`scenes/npp/<stage>/updates/<package>.usda`) sets the state of these parts, records the receiving container and the work package, and moves them into the container. The inventory after the package is written next to it. A part that was not placed, or for which the packing plan found no place, stays `segmented` with the reason in the record.

| Work package `wp_npp_036_002` | MuJoCo 4.2.0 | Isaac Sim 6.0.1 |
|---|---|---|
| Detached parts in the area / selected | 27 / 11 | 27 / 11 |
| Parts placed in the unperturbed runs | 11 of 11 | 11 of 11 |
| Parts set to `packaged` / left `segmented` | 11 / 16 | 11 / 16 |
| Parts placed in the perturbed runs (5 per batch) | 55 of 55 | 48 of 55 |
| Same seed repeated | identical, bit for bit | final positions differ by up to 9 mm |
| Record | `results/npp/work-packages/wp_npp_036_002_mujoco.json` | `results/npp/work-packages/wp_npp_036_002_isaac.json` |

The selected parts as simulated (from the facility model; MuJoCo reports the same radius, length and mass for the bodies it simulated):

| Asset | Parts | Diameter | Length | Estimated mass |
|---|---|---|---|---|
| `tube_cut_d21_l200` | 3 | 21 mm | 0.20 m | 0.13 kg |
| `tube_cut_d34_l200` | 4 | 34 mm | 0.20 m | 0.35 kg |
| `tube_cut_d34_l300` | 2 | 34 mm | 0.30 m | 0.52 kg |
| `tube_cut_d48_l250` | 2 | 48 mm | 0.25 m | 0.86 kg |

What this does and does not show:

- The parts in the skill scene are the facility's parts by identifier, shape, size and mass. Their friction is the item material of the reference cell, because the facility model carries no friction. A tube is a solid cylinder for collision; the facility-wide collision model uses its bounding box.
- The masses are estimates (bounding box and an assumed density), not values of real tubes.
- Each batch starts with an empty container in the skill cell. Emptying it into the receiving container of the area is not simulated.
- In Isaac Sim seven placements failed in the perturbed runs, all in the first two of the five runs of a batch. In six of them the tube had left the table and lay on the floor five to six metres away when the arm came for it; in the seventh the arm did not reach the pre-grasp pose in time after such a case. No tube left the table in MuJoCo. The cause has not been investigated. One known difference: the rolling resistance of the MuJoCo model was fitted in Phase 0 to pipes of 50 mm diameter, and Isaac Sim has none.
- The grasp is the weld grasp of Phase 0. The friction grasp fails in both simulators and is an open problem.
- Cutting is not simulated. The parts are already detached in this stage.
- The 16 parts without a skill (bent tubes, brackets, sheets, insulation shells) stay `segmented`.
- Three batches with five perturbed runs each are an illustration of the chain, not a success rate.

Work package `wp_npp_036_001` was made with the first version of the script, in which the cell's own four pipes stood in for the selected parts. Its records and state layers are kept as they were written.

## The area on its own, in both simulators

```bash
S=scenes/npp/stage_2_primary_circuit
python scripts/activate_area_physics.py --areas-dir $S/areas --area npp_036 --handling compact_arm --out local_assets/bench/npp_036_add0.usda
$ISAAC scripts/bench_isaac.py --stage local_assets/bench/npp_036_add0.usda                    # PhysX
python scripts/export_area_flat.py --stage local_assets/bench/npp_036_add0.usda --out local_assets/bench/npp_036_add0_flat.usda
(cd experiments/interoperability && $NEWTON_PY scripts/route_c_newton.py ../../local_assets/bench/npp_036_add0_flat.usda ../../local_assets/bench/npp_036_add0.xml)
python scripts/bench_mujoco.py --xml local_assets/bench/npp_036_add0.xml                      # MuJoCo
```

The area file has no reference to the rest of the facility, so it loads alone (`$ISAAC scripts/load_scene.py --scene scenes/npp/stage_2_primary_circuit/areas/npp_036.usda`). The conversion to MuJoCo is the Newton route of Phase 0. The converted model holds the collision boxes of the area and the 27 detached parts as free bodies; the arm is not part of this model.

![The converted area in MuJoCo: collision geometry, detached parts in orange](screenshots/npp/intervention-area-mujoco.png)

## Rebuilding the area as a physical mock-up

The area was sized so that a non-radioactive mock-up of it could be built in a laboratory around an existing compact arm.

| Item | In the model | For a mock-up |
|---|---|---|
| Floor space | about 6 x 5 m for the cell, the bin and the sorting table | a laboratory bay |
| Arm | Franka Panda on a 0.75 m pedestal | the laboratory's arm on a mobile base or a fixed pedestal |
| Pipe frame | aluminium profile, 3.3 x 2.0 m | standard 40 mm profile |
| Pipework | steel tube, 21 to 48 mm diameter, on clamps | steel or aluminium tube, plastic tube for first trials |
| Vessel section | 2.7 m steel head in a frame | a lighter dummy (formed sheet or fibre-reinforced shell); it is a visual and collision obstacle, not a load |
| Wall partitions | 2.5 m curved panels | plywood or sheet panels |
| Tools | five tool shapes on a stand | the tools available: gripper, camera, and a cutting tool only behind proper guarding |
| Parts bin, sorting table, trays | 0.62 x 0.42 m bin, 1.6 x 0.8 m table | standard boxes and a workbench |
| Packaging | WISEPACK cell with one container | the existing WISEPACK equipment |

No mock-up has been built. The table is a plan.

## Opportunities for integration and validation with CEA

None of the following has been agreed or started.

- **Geometry check.** Compare the generic work area with the real testbed on the points that matter for a compact arm: frame heights, pipe diameters, clearances, the position of the arm. The USD description can be adjusted from a few measured dimensions, without any digital model from CEA.
- **Skill validation.** Run the pick-and-place skill on the physical testbed with the part families used there, and compare success, cycle time and placement error with both simulators. This would give the measured reference that the simulators lack today.
- **Grasping.** The friction grasp that fails in simulation is the first thing to test against a real gripper and real tubes.
- **Robot model.** The pilot's public material does not state which arm is used. A second arm (for example an xArm 7) would need its own description in USD and its own conversion. Today the 7-axis arm in the model is a static stand-in.
- **Interfaces.** The pilot works with ROS 2. The WISEPACK controller is called directly from Python in both simulators. A ROS 2 interface for the simulated cell would be the natural link.
- **Scale.** Once a skill is validated on the testbed, the same skill can be evaluated in many simulated variants of a work area (part mix, bin filling, frame position) on a supercomputer. This is the planned use of the MuJoCo and MuJoCo Warp backends.

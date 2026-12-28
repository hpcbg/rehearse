# Model equivalence: running Isaac Sim model against compiled MuJoCo model

Written by `scripts/validate_models.py` from `results/raw/isaac_model_panda.json` (read from the running Isaac Sim simulation by `isaac/dump_model.py`) and the compiled MuJoCo model. All values are measured. The tolerances are those of the instructions; none was changed. Per-object values: `results/raw/validate_models_panda.json`.

| Parameter | Isaac Sim | MuJoCo | Difference | Tolerance | Result |
|---|---|---|---|---|---|
| Object dimensions (table, bin parts, pipes) | 15 primitives | 15 primitives | max 0.0000 mm | 0.1 mm | pass |
| Positions and orientations, static objects | 11 objects |  | max 0.0000 mm, 0.0000 deg | 0.1 mm, 0.1 deg | pass |
| Positions and orientations, pipes at the start | 4 pipes |  | max 0.0324 mm, 0.0774 deg | 0.1 mm, 0.1 deg | pass |
| Robot joint count, by type | 7 revolute, 2 prismatic | 7 revolute, 2 prismatic | 0 | exact | pass |
| Joint limits | 9 joints |  | max 5.72e-08 rad, 8.94e-07 mm | 0.001 rad or 0.1 mm | pass |
| Component masses | 15 bodies, total 21.793 kg | total 21.793 kg | max 0.0002% | 0.1% | pass |
| Inertia (principal values) | 15 bodies |  | max 0.000% (panda_link5) | 1% | pass |
| Joint armature | 0 | 0.1 kg m^2 | 0.1 | explained | explained |
| Collision geometry (type and count) | 29: 11 cube, 4 cylinder, 2 mesh (boundingCube), 11 mesh (convexHull), 1 plane | 29: 13 box, 4 cylinder, 11 mesh, 1 plane | 0 missing | exact, or explained | pass |
| Drive stiffness and damping | arm 22918.3 N m/rad, 4583.7 N m s/rad; finger 400 N/m, 80 N s/m | arm 22918.3, 4583.7; finger 400, 80 | max 0.0001% stiffness, 0.0001% damping | explained | explained |
| Drive force limits | [7.199999809265137, 12.0, 87.0] N m or N | [7.2, 12.0, 87.0] | max 1.90735e-07 | explained | explained |
| Joint speed limits | [0.2, 2.175, 2.61] rad/s or m/s | no MJCF equivalent | - | explained | explained |
| Friction coefficients | pipes 0.70 static / 0.55 dynamic; table and bins 0.80 / 0.60; robot: no material (PhysX default 0.5 assumed); ground: none | pipes 0.55; table and bins 0.60; robot 0.5 (correction 4); one coefficient per geom | - | explained | explained |
| Self-collision of the robot | False | all robot link pairs excluded | - | explained | explained |
| Body sleeping | on, threshold 5.0e-05 (pipes) | off | - | explained | explained |
| End-effector pose, home and 20 random joint poses | 21 poses |  | max 0.0008 mm, 0.0548 deg; home 0.0005 mm | 0.5 mm, 0.1 deg | pass |

## Notes

- **Positions and orientations, pipes at the start.** Isaac Sim pose is read a few frames after play; the pipes have already settled by this much.
- **Robot joint count, by type.** MuJoCo also has 4 free joints, one per pipe; Isaac Sim's pipes are free rigid bodies without a joint.
- **Inertia (principal values).** Both simulators use the values in the USD. For the robot these are about 1e-6 kg m^2 per link (NVIDIA's asset), which is not physical; MuJoCo adds joint armature 0.1 kg m^2 to stay stable (correction 8), PhysX does not need it.
- **Joint armature.** correction 8, assumed value; not in the USD.
- **Collision geometry (type and count).** Counts agree, one MuJoCo geom per USD collider. PhysX collides each robot mesh as the convex hull that the USD asks for; MuJoCo also collides the convex hull of a mesh. The 2 finger colliders marked boundingCube are ['box'] in MuJoCo (Newton honours the approximation). Cube -> box, Cylinder -> cylinder.
- **Drive stiffness and damping.** Converted by Newton from the USD drives (per degree -> per radian). The second finger has no drive in either simulator: it follows the first through the mimic joint (Isaac Sim) or a joint equality (MuJoCo).
- **Drive force limits.** identical; MuJoCo: actuatorfrcrange on the joint.
- **Joint speed limits.** PhysX clamps joint speed. In MuJoCo the adapter limits how far the target may lead the joint (correction 9); measured peak speed is up to 1.7 times the limit for a moment.
- **Friction coefficients.** MuJoCo has no static coefficient: the dynamic value is used. A contact pair uses the LARGER value in MuJoCo and the AVERAGE in PhysX: pipe on table 0.60 against 0.575 sliding (0.75 static). MuJoCo pipes also carry a fitted rolling friction of 0.0004 m (correction 10).
- **Self-collision of the robot.** correction 3.
- **Body sleeping.** PhysX freezes slow bodies; MuJoCo's pipes stop by friction only.
- **End-effector pose, home and 20 random joint poses.** Joint positions are read back from Isaac Sim after one physics step and the same values are set in MuJoCo.

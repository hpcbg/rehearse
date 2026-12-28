# Conversion matrix: USD to MJCF

Reference: `local_assets/panda/workcell_neutral.usda` (15 rigid bodies, 11 joints, 29 colliders). All values are measured by `scripts/compare_routes.py` on the compiled models; raw values in `results/raw/conversion_matrix.json`.

| Column | Input USD → output MJCF | Note |
|---|---|---|
| A | `local_assets/panda/routes/A/workcell.xml` | Multiverse Parser, neutral USD with primitives |
| A-mesh | `local_assets/panda/routes/A_meshes/workcell.xml` | Multiverse Parser, primitives turned into meshes |
| B | `local_assets/panda/routes/B.xml` | MuJoCo USD loader |
| C | `local_assets/panda/routes/C.xml` | Newton |

## Summary

| Feature | A | A-mesh | B | C |
|---|---|---|---|---|
| MJCF compiles in MuJoCo 4.2.0 | preserved | preserved | preserved | preserved |
| Object identities (rigid bodies found) | lost | preserved | preserved | preserved |
| Names map back to USD prim paths | changed | changed | preserved | preserved |
| Coordinate systems and transformations | changed | preserved | preserved | preserved |
| Geometry and dimensions: table, bins, ground | lost | changed | preserved | preserved |
| Geometry and dimensions: pipes | lost | changed | preserved | preserved |
| Collision geometry of the robot | changed | changed | changed | preserved |
| Robot kinematics: joint count by type | changed | preserved | preserved | preserved |
| Joint definitions: axes and anchors | preserved | preserved | preserved | preserved |
| Joint limits | preserved | preserved | preserved | preserved |
| Masses | lost | lost | preserved | preserved |
| Inertia and centre of mass | lost | lost | preserved | preserved |
| Physical properties: friction | lost | lost | lost | changed |
| Physical properties: restitution | lost | lost | lost | lost |
| Joint drives (stiffness, damping, force limit) | lost | lost | lost | preserved |
| Gripper configuration: mimic joint | lost | lost | lost | preserved |
| Collision filters between robot links | preserved | preserved | changed | changed |
| Contact settings (multiccd, margin, gap) | changed | changed | changed | changed |
| Scene settings (gravity, step) | preserved | preserved | preserved | preserved |
| Visual geometry, camera, lights | changed | changed | preserved | changed |
| Unpatched functional check: pipes at rest for 5 s | lost | preserved | preserved | lost |
| **Totals (preserved / changed / lost)** | 5 / 6 / 10 | 9 / 6 / 6 | 14 / 3 / 4 | 15 / 4 / 2 |

## Evidence

### MJCF compiles in MuJoCo 4.2.0

- **A: preserved.** compiles: 43 bodies, 9 joints, 15 geoms, 0 actuators, 0 equalities
- **A-mesh: preserved.** compiles: 47 bodies, 13 joints, 33 geoms, 0 actuators, 0 equalities
- **B: preserved.** compiles: 15 bodies, 13 joints, 34 geoms, 0 actuators, 0 equalities
- **C: preserved.** compiles: 15 bodies, 13 joints, 29 geoms, 8 actuators, 1 equalities

### Object identities (rigid bodies found)

- **A: lost.** 11/15 rigid bodies found by name; missing: item_001, item_002, item_003, item_004
- **A-mesh: preserved.** 15/15 rigid bodies found by name
- **B: preserved.** 15/15 rigid bodies found by name
- **C: preserved.** 15/15 rigid bodies found by name

### Names map back to USD prim paths

- **A: changed.** MJCF body names: leaf prim name only (duplicates get a _0 suffix)
- **A-mesh: changed.** MJCF body names: leaf prim name only (duplicates get a _0 suffix)
- **B: preserved.** MJCF body names: full prim path
- **C: preserved.** MJCF body names: prim path with '/' replaced by '_'

### Coordinate systems and transformations

- **A: changed.** body world poses at the default configuration: max 0.0000 mm, 0.0000° over 11 bodies
- **A-mesh: preserved.** body world poses at the default configuration: max 0.0000 mm, 0.0000° over 15 bodies
- **B: preserved.** body world poses at the default configuration: max 0.0007 mm, 0.0001° over 15 bodies
- **C: preserved.** body world poses at the default configuration: max 0.0004 mm, 0.0002° over 15 bodies

### Geometry and dimensions: table, bins, ground

- **A: lost.** 0/12 static colliders (table, bin panels, ground) present
- **A-mesh: changed.** 11/12 static colliders (table, bin panels, ground) present as mesh; max size difference 0.000 mm, max position difference 550.0000 mm
- **B: preserved.** 12/12 static colliders (table, bin panels, ground) present as box/plane; max size difference 0.000 mm, max position difference 0.0000 mm
- **C: preserved.** 12/12 static colliders (table, bin panels, ground) present as box/plane; max size difference 0.000 mm, max position difference 0.0000 mm

### Geometry and dimensions: pipes

- **A: lost.** 0/4 pipe cylinders present
- **A-mesh: changed.** 4/4 pipe cylinders present as mesh; max size difference 0.000 mm, max position difference 0.0000 mm
- **B: preserved.** 4/4 pipe cylinders present as cylinder; max size difference 0.000 mm, max position difference 0.0000 mm
- **C: preserved.** 4/4 pipe cylinders present as cylinder; max size difference 0.000 mm, max position difference 0.0000 mm

### Collision geometry of the robot

- **A: changed.** 13/13 robot collision meshes present (convexHull→mesh: 11, boundingCube→mesh: 2); `boundingCube` approximation ignored (full mesh hull used)
- **A-mesh: changed.** 13/13 robot collision meshes present (convexHull→mesh: 11, boundingCube→mesh: 2); `boundingCube` approximation ignored (full mesh hull used)
- **B: changed.** 13/13 robot collision meshes present (convexHull→mesh: 11, boundingCube→mesh: 2); `boundingCube` approximation ignored (full mesh hull used)
- **C: preserved.** 13/13 robot collision meshes present (convexHull→mesh: 11, boundingCube→box: 2)

### Robot kinematics: joint count by type

- **A: changed.** hinge 7/7, slide 2/2, free 0 (expected 4: one per loose pipe; the robot base must not be free)
- **A-mesh: preserved.** hinge 7/7, slide 2/2, free 4 (expected 4: one per loose pipe; the robot base must not be free)
- **B: preserved.** hinge 7/7, slide 2/2, free 4 (expected 4: one per loose pipe; the robot base must not be free)
- **C: preserved.** hinge 7/7, slide 2/2, free 4 (expected 4: one per loose pipe; the robot base must not be free)

### Joint definitions: axes and anchors

- **A: preserved.** 9/9 joints: axis direction max 0.0000°, hinge anchor max 0.0000 mm from the USD joint frame
- **A-mesh: preserved.** 9/9 joints: axis direction max 0.0000°, hinge anchor max 0.0000 mm from the USD joint frame
- **B: preserved.** 9/9 joints: axis direction max 0.0001°, hinge anchor max 0.0007 mm from the USD joint frame
- **C: preserved.** 9/9 joints: axis direction max 0.0002°, hinge anchor max 0.0003 mm from the USD joint frame

### Joint limits

- **A: preserved.** 9/9 joints: max limit difference 8.75e-08 rad or m (tolerance 1e-3)
- **A-mesh: preserved.** 9/9 joints: max limit difference 8.75e-08 rad or m (tolerance 1e-3)
- **B: preserved.** 9/9 joints: max limit difference 8.78e-08 rad or m (tolerance 1e-3)
- **C: preserved.** 9/9 joints: max limit difference 8.78e-08 rad or m (tolerance 1e-3)

### Masses

- **A: lost.** 11/15 bodies: max mass difference 100.0000% (tolerance 0.1%)
- **A-mesh: lost.** 15/15 bodies: max mass difference 100.0000% (tolerance 0.1%)
- **B: preserved.** 15/15 bodies: max mass difference 0.0002% (tolerance 0.1%)
- **C: preserved.** 15/15 bodies: max mass difference 0.0002% (tolerance 0.1%)

### Inertia and centre of mass

- **A: lost.** 11 bodies with authored inertia: max principal-inertia difference 7.49e+05% (tolerance 1%); centre of mass max 107.0001 mm
- **A-mesh: lost.** 15 bodies with authored inertia: max principal-inertia difference 7.49e+05% (tolerance 1%); centre of mass max 107.0001 mm
- **B: preserved.** 15 bodies with authored inertia: max principal-inertia difference 0.000325% (tolerance 1%); centre of mass max 0.0000 mm
- **C: preserved.** 15 bodies with authored inertia: max principal-inertia difference 0.000325% (tolerance 1%); centre of mass max 0.0000 mm

### Physical properties: friction

- **A: lost.** no material bound (PhysX default 0.5/0.5) → MJCF sliding [1.0] (MuJoCo default 1.0 everywhere). MuJoCo has one coefficient and takes the larger of a pair; PhysX averages static and dynamic separately
- **A-mesh: lost.** Static: USD static 0.80 / dynamic 0.60 → MJCF sliding [1.0]; Item: USD static 0.70 / dynamic 0.55 → MJCF sliding [1.0]; no material bound (PhysX default 0.5/0.5) → MJCF sliding [1.0] (MuJoCo default 1.0 everywhere). MuJoCo has one coefficient and takes the larger of a pair; PhysX averages static and dynamic separately
- **B: lost.** no material bound (PhysX default 0.5/0.5) → MJCF sliding [1.0]; Static: USD static 0.80 / dynamic 0.60 → MJCF sliding [1.0]; Item: USD static 0.70 / dynamic 0.55 → MJCF sliding [1.0] (MuJoCo default 1.0 everywhere). MuJoCo has one coefficient and takes the larger of a pair; PhysX averages static and dynamic separately
- **C: changed.** no material bound (PhysX default 0.5/0.5) → MJCF sliding [1.0]; Static: USD static 0.80 / dynamic 0.60 → MJCF sliding [0.6]; Item: USD static 0.70 / dynamic 0.55 → MJCF sliding [0.55]. MuJoCo has one coefficient and takes the larger of a pair; PhysX averages static and dynamic separately

### Physical properties: restitution

- **A: lost.** USD restitution 0.05 (items) and 0.02 (static); MuJoCo has no restitution coefficient, and no route maps it to solref
- **A-mesh: lost.** USD restitution 0.05 (items) and 0.02 (static); MuJoCo has no restitution coefficient, and no route maps it to solref
- **B: lost.** USD restitution 0.05 (items) and 0.02 (static); MuJoCo has no restitution coefficient, and no route maps it to solref
- **C: lost.** USD restitution 0.05 (items) and 0.02 (static); MuJoCo has no restitution coefficient, and no route maps it to solref

### Joint drives (stiffness, damping, force limit)

- **A: lost.** 0/8 drives; the model has 0 actuators, so the arm cannot hold a pose
- **A-mesh: lost.** 0/8 drives; the model has 0 actuators, so the arm cannot hold a pose
- **B: lost.** 0/8 drives; the model has 0 actuators, so the arm cannot hold a pose
- **C: preserved.** 8/8 USD drives became actuators; gains and force limits max relative difference 5.15e-07 after the degree→radian conversion (arm: USD 400 N·m/deg → 22918.3 N·m/rad)

### Gripper configuration: mimic joint

- **A: lost.** 0/1 PhysX mimic joints became joint equalities; model has 0 equalities
- **A-mesh: lost.** 0/1 PhysX mimic joints became joint equalities; model has 0 equalities
- **B: lost.** 0/1 PhysX mimic joints became joint equalities; model has 0 equalities
- **C: preserved.** 1/1 PhysX mimic joints became joint equalities (polycoef 0, 1)

### Collision filters between robot links

- **A: preserved.** USD: `physxArticulation:enabledSelfCollisions` = False. MJCF: 0/10 neighbouring link pairs and 0/55 robot link pairs in total can collide
- **A-mesh: preserved.** USD: `physxArticulation:enabledSelfCollisions` = False. MJCF: 0/10 neighbouring link pairs and 0/55 robot link pairs in total can collide
- **B: changed.** USD: `physxArticulation:enabledSelfCollisions` = False. MJCF: 1/10 neighbouring link pairs and 43/55 robot link pairs in total can collide
- **C: changed.** USD: `physxArticulation:enabledSelfCollisions` = False. MJCF: 0/10 neighbouring link pairs and 42/55 robot link pairs in total can collide

### Contact settings (multiccd, margin, gap)

- **A: changed.** multiccd on; geom margin [0], gap [0]; USD `physxCollision:contactOffset` 0.001 (items), 0.02 (robot), restOffset 0 — no route reads them
- **A-mesh: changed.** multiccd on; geom margin [0], gap [0]; USD `physxCollision:contactOffset` 0.001 (items), 0.02 (robot), restOffset 0 — no route reads them
- **B: changed.** multiccd on; geom margin [0], gap [0]; USD `physxCollision:contactOffset` 0.001 (items), 0.02 (robot), restOffset 0 — no route reads them
- **C: changed.** multiccd off; geom margin [0], gap [0.1]; USD `physxCollision:contactOffset` 0.001 (items), 0.02 (robot), restOffset 0 — no route reads them

### Scene settings (gravity, step)

- **A: preserved.** gravity (0, 0, -9.81), timestep 0.002 s (MuJoCo default; USD has no step), integrator euler
- **A-mesh: preserved.** gravity (0, 0, -9.81), timestep 0.002 s (MuJoCo default; USD has no step), integrator euler
- **B: preserved.** gravity (0, 0, -9.81), timestep 0.002 s (MuJoCo default; USD has no step), integrator euler
- **C: preserved.** gravity (0, 0, -9.81), timestep 0.002 s (MuJoCo default; USD has no step), integrator implicitfast

### Visual geometry, camera, lights

- **A: changed.** 2 visual-only geoms, 15 meshes, 0 cameras, 0 lights (USD: 2 visual meshes, 1 camera)
- **A-mesh: changed.** 5 visual-only geoms, 33 meshes, 0 cameras, 0 lights (USD: 2 visual meshes, 1 camera)
- **B: preserved.** 5 visual-only geoms, 15 meshes, 1 cameras, 0 lights (USD: 2 visual meshes, 1 camera)
- **C: changed.** 0 visual-only geoms, 10 meshes, 0 cameras, 0 lights (USD: 2 visual meshes, 1 camera)

### Unpatched functional check: pipes at rest for 5 s

- **A: lost.** no pipe body in the model
- **A-mesh: preserved.** 5 s, arm joints frozen: NaN False; pipes sink max 0.19 mm (limit 1), drift max 0.87 mm (limit 2)
- **B: preserved.** 5 s, arm joints frozen: NaN False; pipes sink max 0.21 mm (limit 1), drift max 0.00 mm (limit 2)
- **C: lost.** 5 s, arm joints frozen: NaN False; pipes sink max 9.22 mm (limit 1), drift max 74.93 mm (limit 2)


## Which route is used, and why

**Route C (Newton 1.9.0), followed by the corrections in `scripts/patch_mjcf.py`.**

- It is the only route that carries the joint drives, the mimic joint, the force limits and the friction values across. Without drives the robot cannot be controlled, so Routes A and B would need those written by hand or by a second script.
- Route B (MuJoCo's own USD loader) is the second choice: geometry, masses, inertia, limits and the camera are exact, and it has no dependency other than MuJoCo. It loses drives, mimic joint and friction.
- Route A (Multiverse Parser) loses every primitive shape (pipes, table, bins) unless they are first turned into meshes, then loses masses and drives, and renames objects by leaf name so that two bin floors cannot be told apart. It is not usable for this cell without changes to the parser.

What Route C's output still needs is not in this table: see `models/panda/workcell.patches.json` (10 numbered corrections) and `results/raw/patch_ablation.json` (what happens without each). As exported, Route C's model fails the rest test (pipes sink 9 mm and drift 72 mm in 5 s) and places 0 of 24 pipes; with the corrections it places 24 of 24.

Risks of Route C: Newton is beta software and pins its own MuJoCo version (4.1.0, one behind the 4.2.0 used here); its MJCF export is a side feature of its MuJoCo solver and writes solver settings (multiccd off, contact gap 0.1 m) that are wrong for this cell; it writes no visual geometry, materials, lights or cameras.

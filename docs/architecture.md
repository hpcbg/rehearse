# Architecture

## Principle

One authoritative facility model in OpenUSD. Simulation backends and viewers read it, or read a file generated from it by a script. Nothing downstream is edited by hand.

![Architecture: implemented and planned parts](figures/architecture.png)

The diagram is drawn by `scripts/make_architecture_diagram.py`. Solid boxes are implemented and measured in this repository; dashed boxes are planned.

```
scripts/build_assets.py  ──► assets/<category>/<name>.usda      347 models, assets/catalog.json

configs/npp.yaml             nuclear decommissioning reference facility: areas, buildings, stages, workcells, cameras
scripts/build_facility.py --config configs/npp.yaml
                         ──► scenes/npp/<stage>/areas/*.usda    52 areas and 10 building envelopes per stage
                             scenes/npp/<stage>/facility.usda   references them and the packaging cells
                             results/npp/<stage>-inventory.json, results/npp/<stage>-summary.json

configs/facility.yaml        generic industrial facility (first version): areas, workcells, cameras, seed
scripts/build_facility.py ─► scenes/areas/area_NNN.usda         50 files, one per area
                             scenes/facility/facility.usda      references the areas and the workcell
                             scenes/workcells/wisepack_cell.usda
                             results/facility-inventory.json, results/facility-summary.json
```

There are two facility descriptions. The nuclear decommissioning reference facility is the current one and is described in [npp-facility.md](npp-facility.md) and [intervention-area.md](intervention-area.md). The generic industrial facility is the first version; it is kept, still generates the same inventory, and its measurements stand as recorded. The sections below describe what both share and give the numbers of the generic facility. Where the two differ, the text says so.

## Files

| File | Content |
|---|---|
| `scripts/recipes_npp.py`, `scripts/assets_npp.py` | Area recipes and equipment models of the nuclear facility. They register with the generator and the asset library; the generic facility does not use them. |
| `scenes/npp/<stage>/**` | The nuclear facility, one folder per dismantling stage; `skill/`: skill scenes with the facility parts of a work package; `updates/*.usda`: state layers written by work packages. |
| `assets/**.usda` | One model per file: primitives (boxes, cylinders, spheres, one bend mesh), UsdPreviewSurface materials, coarse collision boxes. Origin on the floor at the footprint centre; pipes and beams start at the origin and run along +X. |
| `scenes/areas/area_NNN.usda` | One logical area in facility coordinates: floor, walls and roof as boxes, lights, and one instanceable reference per placed object. Can be opened alone. |
| `scenes/facility/facility.usda` | References all 50 areas, places the workcell, defines sky, sun, ground, eight cameras, a physics scene and the `view` variant. |
| `scenes/workcells/wisepack_cell.usda` | The one-container WISEPACK reference cell: a reference to the robot-free cell from Phase 0, plus the Franka Panda robot as a payload (Apache 2.0 model from the Isaac Sim asset library), so the scene opens with or without it. |

Units are metres and kilograms, Z up. There is no simulator-specific schema in these files (`tests/test_facility.py` checks the asset files for it).

## Areas

`configs/facility.yaml` lists the areas with id, name, type, rectangle and height. Each type has a recipe in `scripts/build_facility.py` that places objects with a random generator seeded by the facility seed and the area id, so the same configuration always gives the same facility (tested).

The site is a building of 132 m by 84 m with three connected halls in the middle, a row of rooms and a corridor on each side, four platforms inside the halls, and seven outdoor yards:

| Kind | Areas |
|---|---|
| Halls (machinery, pipework, dismantling, robotic cells, staging, sorting, packaging, container filling) | 11 |
| Workshops, preparation, inspection, control, electrical, plant and pump rooms | 13 |
| Stores (tools, components, long material, equipment, packaging material, containers) | 9 |
| Corridors with material routes | 6 |
| Platforms and pipe gallery | 4 |
| Outdoor: loading dock, truck lane, container and dispatch yards, tank farm, utilities, material yard | 7 |

## Object metadata

Every placed object is a prim with these custom attributes, and the same record in `results/facility-inventory.json`:

```
rehearse:id         "component_00042"
rehearse:assetType  "steel_pipe"
rehearse:assetName  "pipe_dn100_l30"
rehearse:areaId     "area_017"
rehearse:state      "installed"          installed, partly_dismantled, dismantled, cut, staged, stored, ...
rehearse:mobility   "fixed"              fixed | movable | mobile
```

```json
{"id": "component_00042", "asset_type": "steel_pipe", "asset_name": "pipe_dn100_l30", "category": "components",
 "area_id": "area_017", "state": "installed", "mobility": "fixed",
 "asset_reference": "assets/components/pipe_dn100_l30.usda", "position_m": [24.3, 26.75, 1.057], "yaw_deg": 0.0}
```

`scripts/export_inventory.py` reads the attributes back from the composed USD and compares them with the JSON. The inventory has no entry without a prim.

What the counts mean:

| Term | Meaning | Count |
|---|---|---|
| Unique asset models | Files in `assets/` that are referenced at least once | 159 of 347 |
| Placed objects | Instanceable references, each with its own id | 16,523 |
| Individually represented components | Placed objects of category `components` | 14,899 |
| Logical inventory entries | Components, containers, equipment and robots (no architecture) | 16,236 |
| Geometry primitives | Primitives drawn, summed over all instances and the building shell | 57,996 |
| Static objects | `mobility = fixed` | 4,848 |
| Movable objects | `mobility = movable` or `mobile`; no rigid body unless an area is activated | 11,675 |
| Dynamic objects in the facility file | Prims with a rigid body | 4 |

Most movable objects are small stored parts: 9,494 of all objects are in state `stored`, mainly cut tubes on the shelves of the four stores.

## Two levels of physics

Simulating every object of the site at once is neither needed nor affordable. The model therefore separates:

- **Static level** (whole facility): every asset has coarse collision boxes. Holders such as baskets, containers and shelves have a floor and walls instead of one solid box, so parts can lie in them. No rigid bodies.
- **Active level** (one area or cell): `scripts/activate_area_physics.py --area area_022` writes a separate layer that references the area and gives its movable objects a rigid body and a mass. The area file is not changed. `--limit N` activates only N objects.

The WISEPACK reference cell is always at the active level: it keeps the physics it had in Phase 0.

Masses in the activated layer come from the bounding box and an assumed density per category (`estimated_mass_kg` in `scripts/usdkit.py`). They are placeholders of the right order of magnitude, not measured values.

In the nuclear facility the choice can be narrowed to one handling class, for example the detached parts that a compact arm may lift: `--areas-dir scenes/npp/<stage>/areas --area npp_036 --handling compact_arm`. `--add-parts N` lays N further detached parts on the floor as a load for measurements; they belong to that layer only and never enter the inventory.

## Dismantling stages and state updates

The nuclear facility is generated once per stage. A plant component keeps its identifier in every stage; when it is removed its prim stays in the file, deactivated, with its metadata. A work package (`scripts/run_work_package.py`) does not regenerate anything. It reads the selected parts from the stage, writes a skill scene with them over the reference cell (`scenes/npp/<stage>/skill/`), runs the skill, and then writes a small USD layer over the stage that changes the state and the position of the parts whose run succeeded, and an inventory that matches. Details: [npp-facility.md](npp-facility.md), [intervention-area.md](intervention-area.md).

## Backends

| Backend | Reads | Used for |
|---|---|---|
| Isaac Sim 6.0.1 | the USD directly, with instancing | rendering, PhysX |
| MuJoCo 4.2.0 | MJCF made by Newton from a flat export | CPU physics |
| MuJoCo Warp | the same MJCF (the workcell in Phase 0, one area of the nuclear facility) | GPU-parallel physics, many independent worlds |
| Newton Viser viewer | a flat export | browser view of the collision model |

Newton's importer does not follow USD instancing, so `scripts/export_area_flat.py` first writes the collision model of an area as explicit prims (USD to USD). Newton then converts that file to MJCF, the same route as in Phase 0. The facility MJCF contains collision boxes only.

## Cameras and the cutaway view

`facility.usda` defines eight cameras under `/Facility/Cameras`: `facility_overview`, `facility_isometric`, `facility_floorplan`, `industrial_hall`, `detailed_work_area`, `wisepack_integration`, `component_staging`, `container_area`.

The variant set `view` on `/Facility` has two values. `full` shows everything. `cutaway` makes the roofs invisible so the interior can be seen from above. The roofs stay in the model.

The nuclear facility has a third value, `section`, which also takes out the south and east outer walls, and its cameras name the view they are meant for. `scripts/render_facility.py` opens the stage afresh for each view: in Isaac Sim 6.0.1 the instanced models were no longer drawn when the view was switched after a first picture.

## What is not modelled

- No robot outside the reference workcell moves. The other manipulators, vehicles and cranes are static display models with no joints.
- The reactor systems of the nuclear facility are inactive shapes: no reactor operation, no fuel behaviour, no radiation transport, no plant operating systems.
- Cutting is not simulated. A dismantling stage shows the parts already detached.
- Pipes are straight runs with flanges, valves and supports. They are not connected into process systems.
- Collision is boxes. A pipe collides as its bounding box.
- No real plant, no real component data, no radiological data.

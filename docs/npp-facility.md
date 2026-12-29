# Nuclear decommissioning reference facility

`configs/npp.yaml` describes a synthetic nuclear power plant that is being dismantled. `scripts/build_facility.py --config configs/npp.yaml` generates it as OpenUSD, once for each dismantling stage. The numbers on this page come from `results/npp/*-summary.json` and are checked by `tests/test_npp.py`.

## What the facility is, and what it is not

The facility has the general character of an older pressurised-water plant with horizontal steam generators, of the generation built in the 1970s: a long turbine hall, an intermediate building with the deaerators and the control rooms, a heavy concrete reactor building with one hall for two units, low annexes, a ventilation stack with red and white bands. General public knowledge of plants of this type was used for that character only: which kinds of equipment exist, roughly how large they are, what such halls look like.

- The layout, every dimension and every component are invented for this project. Nothing was taken from drawings, and the model does not reproduce the Kozloduy site or any other real site, its engineering layout or its security arrangements.
- The reactor systems are inactive shapes. There is no reactor operation, no nuclear fuel behaviour, no radiation transport and no plant operating system in the model.
- The dismantling states are planning abstractions. They are not regulatory or radiological classifications.

## Layout

X runs east, Y north, Z up, in metres. Ten building envelopes hold the outer walls and roofs. Inside and around them are 52 areas, each a USD file of its own.

| Building or zone | Size | Areas |
|---|---|---|
| Turbine hall | 156 x 36 m, 26 m high | four turbine sets, a laydown bay with rail access, two service galleries at 7 m |
| Intermediate building | 156 x 12 m, three storeys | switchgear rooms and two unit control rooms, pipe and cable galleries, deaerator decks |
| Reactor building | 96 x 42 m, 38 m high | ground level: two steam generator compartments with the reactor shafts, a transport corridor with rail access, six strips of pump, vessel, process and ventilation rooms; at 10.5 m: the reactor hall over both units with a central laydown area and hatch, an instrument gallery and a ventilation gallery |
| Workshop annex (west) | 30 x 42 m | segmentation workshop, decontamination bay, material characterisation hall, sorting and packaging hall |
| Auxiliary building (east) | 30 x 42 m | water treatment room, tank room, auxiliary vessel room (the robotic intervention area), ventilation and filter plant |
| Separate buildings | | diesel generator station, cooling water pump house, waste package store, material clearance building, administration building (envelope only) |
| Outdoors | | ventilation stack, rail spur, transformer yard, switchyard, dismantled material yard with a gantry crane, heavy lift hardstand, contractor compound, scrap dispatch area, two yard pipe bridges, cooling water canal and intake |

Main plant equipment of the shut-down plant (stage 0):

| | |
|---|---|
| Inactive reactor vessels | 2, each in a concrete shaft, with a protective cover at hall level |
| Horizontal steam generators (11 m long, 3.2 m diameter) | 12, six per unit |
| Main coolant pumps / main isolation valves | 12 / 12 |
| Pressurisers | 2 |
| Removable floor slabs over the steam generators | 80 |
| Refuelling machines (inactive remote handling equipment) | 2 |
| Turbine sets (high and low pressure casing, generator, condenser) | 4 |
| Deaerator tanks | 8 |
| Transformers / diesel generator sets | 6 / 3 |
| Bridge cranes / outdoor gantry crane | 3 / 1 |
| Pipe pieces, DN 50 to DN 1200 | 3,463 |
| Small-bore pipe pieces and valves, DN 15 to DN 40 | 2,528 |
| Joints and valves on the larger lines | 3,676 |
| Pipe hangers, supports and rack frames | 2,139 |
| Cable tray lengths and brackets | 1,246 |

The small-bore lines (instrument, drain and sampling lines of 21 to 48 mm outer diameter) are there on purpose. Cut into pieces of 0.2 to 0.3 m they weigh less than 1 kg, which a compact arm such as the Franka Panda can pick up.

## Counts

| | Stage 0 | Stage 1 | Stage 2 |
|---|---|---|---|
| Areas / building envelopes | 52 / 10 | 52 / 10 | 52 / 10 |
| Plant components and equipment (same identifiers in every stage) | 14,161 | 14,161 | 14,161 |
| of these removed (kept as inactive prims) | 0 | 2,056 | 6,888 |
| Items introduced by the dismantling project | 1 | 424 | 824 |
| Architecture instances (columns, girders, windows, doors) | 1,049 | 1,049 | 1,049 |
| Inventory entries in total | 15,212 | 15,635 | 16,035 |
| Objects present in the scene | 15,212 | 13,579 | 9,116 |
| Robots, machines and vehicles | 2 | 22 | 45 |
| Asset models used (of 347 in the library) | 176 | 232 | 243 |
| Lights | 251 | 251 | 251 |

The facility has 52 areas and 14,161 individually identified plant components. Every one is a meaningful part of the plant: the stores and yards hold only what the stage of the project puts there. Because the facility is generated from a description file, larger plants and other layouts can be produced with the same generator.

## Dismantling stages

One project, three stages, all from the same description:

| Stage | Title | Areas inactive / awaiting / in dismantling / cleared |
|---|---|---|
| `stage_0_shutdown` | Plant shut down, before dismantling | 52 / 0 / 0 / 0 |
| `stage_1_turbine_hall` | Dismantling of the turbine hall under way | 39 / 5 / 3 / 5 |
| `stage_2_primary_circuit` | Turbine hall half cleared, dismantling of the unit 1 primary circuit under way | 27 / 8 / 9 / 8 |

In stage 2, turbine sets 1 and 2 are gone and their bays serve as a segmentation and buffer area. Sets 3 and 4 are being dismantled. In unit 1 the floor slabs over three steam generators are off, one steam generator hangs from the bridge crane, another lies on a transporter on the hardstand, and the small pipework of the auxiliary vessel room is being cut by a compact arm.

A stage gives every area a phase and, for an area in dismantling, a progress value between 0 and 1:

```yaml
stages:
  stage_2_primary_circuit:
    default: {phase: inactive, fill: 0.65}
    areas:
      npp_016: {phase: dismantling, progress: 0.58, works: true}
      npp_001: {phase: cleared, works: true}
```

Every plant component has a place in the dismantling sequence of its area (small pipework and cable trays early, large vessels late, the building structure last). A component whose place is below the progress value is removed. `works` adds the equipment of the project: scaffolding, enclosures, filter units, lights, consoles, containers, robots and machines. `fill` sets how full the stores and yards are.

### Component states

| State | Meaning in the model |
|---|---|
| `installed` | part of the building that stays (structure, cranes, lighting) |
| `inactive` | plant component, shut down, in place |
| `awaiting_dismantling` | in place, in an area whose dismantling has been released |
| `removed` | taken out. The prim stays in the USD file, deactivated, with its metadata, as the record of what stood there |
| `segmented` | a piece cut from a removed component, or a large component cut into sections |
| `awaiting_transport` | removed and waiting to be moved |
| `packaged` | in a container |
| `in_use` | equipment of the dismantling project |

An area is `inactive`, `awaiting_dismantling`, `dismantling_in_progress` or `cleared_area`.

### Identifiers

A plant component is `<kind>_<area number>_<sequence>`, for example `component_036_0027`, and keeps this identifier in every stage: `tests/test_npp.py` compares the three inventories. Items introduced by the project have their own series with a `t`, for example `equipment_036_t0003`. A detached piece names the component it came from in `rehearse:derivedFrom`.

## Metadata on every object

`rehearse:id`, `assetName`, `assetType` (134 types), `category`, `areaId`, `state`, `mobility` (fixed, movable, mobile), `origin` (plant or project), and where it applies `handling` (`crane` or `compact_arm`), `role`, `loop`, `derivedFrom`, `note`. The inventory JSON of each stage lists the same values, and `scripts/export_inventory.py` reads them back from the USD and compares.

## Robots and handling equipment

The robots are equipment that the dismantling project brings in. They stand where the stage has work for them.

| Kind (stage 2) | Number | Where |
|---|---|---|
| Compact manipulators (one Franka Panda model, five generic 7-axis arms) | 6 | intervention area, sorting and packaging hall, characterisation hall, decontamination bay |
| Rail-mounted manipulators | 4 | pipe racks in the turbine hall and the pipe gallery, steam generator compartment |
| Heavy manipulators on skids | 6 | large pipe and vessel sections |
| Tracked demolition machines | 4 | turbine hall, steam generator compartment, compound |
| Tracked mobile manipulators | 6 | collecting cut pieces |
| Bridge-mounted power manipulator | 1 | over the reactor well of unit 1 |
| Transport platforms, forklifts, rail wagons, a heavy transporter | 18 | corridors, yards, stores |
| Bridge cranes, gantry crane, crawler crane | 5 | halls, yard, hardstand |
| WISEPACK packaging cells (one container each) | 2 | sorting and packaging hall, intervention area |

Only the WISEPACK cell has a working controller. The Franka Panda in the intervention area is the same robot model, placed as a payload. Everything else is a static model: it shows where a machine of that kind would work. The 7-axis arm is a generic stand-in of the size of an xArm 7 (0.7 m reach, 3.5 kg), not the vendor's model.

A compact arm is never shown lifting plant equipment. Parts marked `handling: compact_arm` are checked against an assumed payload of 3 kg and a gripper opening of 80 mm. Steam generators, pumps, slabs and casings are marked `handling: crane`. See [intervention-area.md](intervention-area.md).

## Views

`facility.usda` of each stage has a variant set `view`:

- `full`: everything;
- `cutaway`: all roofs hidden;
- `section`: roofs hidden and the south and east outer walls taken out.

A camera in the configuration may name the view it is meant for; `scripts/render_facility.py` follows it.

## Physics

No plant component has a rigid body in the facility file. Collision shapes are separate from the visual shapes in every asset model. `scripts/activate_area_physics.py` writes a layer over one area in which chosen objects become rigid bodies, and `scripts/export_area_flat.py` turns that into an instance-free stage for the conversion to MuJoCo. The measurements are in [../results/npp-report.md](../results/npp-report.md).

## Generating it

```bash
python scripts/build_assets.py
python scripts/build_facility.py --config configs/npp.yaml                       # all stages
python scripts/build_facility.py --config configs/npp.yaml --stage stage_2_primary_circuit
python tests/test_npp.py
```

Output: `scenes/npp/<stage>/facility.usda`, `scenes/npp/<stage>/areas/*.usda`, `results/npp/<stage>-inventory.json`, `results/npp/<stage>-summary.json`. All three stages take about 23 s.

A different project is a different description: change the phases and progress values, add a stage, move a work area, or change the seed. The recipes for the area types are in `scripts/recipes_npp.py`, the equipment models in `scripts/assets_npp.py`.

## Limitations

- The geometry is built from boxes, cylinders, spheres and swept elbows. It reads as plant equipment at hall scale, not at close range.
- Pipe routes are plausible, not engineered: lines run straight along walls, racks and equipment and do not form closed process systems.
- A removed component disappears as a whole. The cut pieces that appear in bins and baskets are separate objects. Only in the intervention area is each piece linked to the component it came from.
- The collision shapes of large equipment are coarse boxes.
- The administration building is an empty envelope.
- The outdoor pipe bridges and the canal are simple.

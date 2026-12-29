"""Asset models for the nuclear decommissioning reference facility (registered into scripts/build_assets.py).

Everything here is generated from primitives with synthetic dimensions. The models are
geometric representations of the kinds of equipment found in an older pressurised-water
plant with horizontal steam generators. They are not copies of any real component, carry
no engineering data, and the reactor systems are inactive shapes only.
"""
from __future__ import annotations

import math

from build_assets import asset, many, pipe, pipe_ins, elbow, flange, open_box, stair

# nominal size -> outer radius, m (small-bore lines a compact arm can handle, and large plant lines)
SMALL = {15: 0.0107, 25: 0.0168, 40: 0.0241}
LARGE = {400: 0.203, 500: 0.254, 800: 0.406, 1200: 0.61}

# ------------------------------------------------------------------ components: pipework
many("components", "small_bore_pipe", "Small-bore steel pipe, axis along +X from the origin",
     {f"pipe_dn{d}_l{int(l*10):02d}": dict(r=r, l=l) for d, r in SMALL.items() for l in (0.5, 1.0, 2.0)})(pipe)
many("components", "large_bore_pipe", "Large-bore steel pipe, axis along +X from the origin",
     {f"pipe_dn{d}_l{int(l*10):02d}": dict(r=r, l=l) for d, r in LARGE.items() for l in (2.0, 4.0, 6.0)})(pipe)
many("components", "insulated_pipe", "Insulated large-bore pipe with cladding, axis along +X",
     {f"pipe_insulated_dn{d}_l{int(l*10):02d}": dict(r=LARGE[d], l=l) for d in (400, 500) for l in (4.0, 6.0)})(pipe_ins)
many("components", "pipe_elbow", "90 degree pipe bend, from +X to +Y",
     {f"elbow_dn{d}": dict(r=r) for d, r in {**SMALL, **LARGE}.items()})(elbow)
many("components", "flange_pair", "Bolted flange pair on a pipe along X",
     {f"flange_dn{d}": dict(r=r) for d, r in {40: SMALL[40], 400: LARGE[400], 500: LARGE[500], 800: LARGE[800]}.items()})(flange)


@many("components", "insulated_small_pipe", "Small-bore pipe with insulation shells and cladding, axis along +X",
      {f"pipe_insulated_dn{d}_l10": dict(r=SMALL[d]) for d in (25, 40)})
def small_ins(b, r):
    b.cyl(r, 1.0, (0.5, 0, 0), "X", "steel")
    b.cyl(r + 0.03, 0.92, (0.5, 0, 0), "X", "cladding_alu")
    for x in (0.06, 0.5, 0.94):
        b.cyl(r + 0.032, 0.012, (x, 0, 0), "X", "steel_dark", name="band")


@many("components", "globe_valve", "Small globe valve with handwheel, flow along X",
      {f"valve_globe_dn{d}": dict(r=SMALL[d]) for d in (15, 25, 40)})
def globe_valve(b, r):
    b.cyl(r * 1.3, 6 * r, (0, 0, 0), "X", "machine_grey")
    b.sphere(2.2 * r, (0, 0, 0), "machine_grey")
    b.cyl(0.006 + 0.2 * r, 5 * r, (0, 0, 3.5 * r), "Z", "stainless")
    b.cyl(3.2 * r, 0.012, (0, 0, 6 * r), "Z", "red", name="handwheel")


@many("components", "motor_valve", "Motor-operated gate valve for large lines, flow along X",
      {f"valve_motor_dn{d}": dict(r=r) for d, r in {300: 0.162, 400: 0.203, 500: 0.254}.items()})
def motor_valve(b, r):
    b.cyl(r * 1.15, 4.5 * r, (0, 0, 0), "X", "machine_green")
    for x in (-2.25 * r, 2.25 * r):
        b.cyl(r * 1.7, 0.05, (x, 0, 0), "X", "steel_dark")
    b.box((2.0 * r, 2.4 * r, 3.2 * r), (0, 0, 2.0 * r), "machine_green", name="bonnet")
    b.cyl(0.03 + 0.1 * r, 3.0 * r, (0, 0, 5.0 * r), "Z", "stainless", name="stem")
    b.box((1.8 * r, 1.4 * r, 1.4 * r), (0, 0, 7.0 * r), "machine_grey", name="actuator")
    b.cyl(0.55 * r, 1.6 * r, (1.4 * r, 0, 7.0 * r), "X", "machine_grey", name="motor")
    b.cyl(1.1 * r, 0.03, (0, -0.9 * r, 7.0 * r), "Y", "red", name="handwheel")


@asset("components", "pipe_clamp_small", "pipe_support", "Strut bracket with U-bolt for small-bore pipes, pipe passes 0.12 m above the origin along X")
def clamp_small(b):
    b.box((0.04, 0.3, 0.04), (0, 0, 0.02), "galvanised")
    b.box((0.03, 0.03, 0.12), (0, 0, 0.06), "galvanised")
    b.box((0.025, 0.09, 0.008), (0, 0, 0.155), "galvanised", name="u_bolt")


@many("components", "round_duct", "Round ventilation duct, axis along +X from the origin",
      {f"duct_round_d{int(d*10):02d}_l{int(l)}": dict(d=d, l=l) for d in (0.8, 1.4) for l in (3.0, 6.0)})
def round_duct(b, d, l):
    b.cyl(d / 2, l, (l / 2, 0, 0), "X", "galvanised")
    for x in (0.03, l - 0.03):
        b.cyl(d / 2 + 0.03, 0.04, (x, 0, 0), "X", "steel_dark", name="flange")


@asset("components", "instrument_rack", "instrument_rack", "Rack with transmitters and small tubing")
def instrument_rack(b):
    for x in (-0.6, 0.6):
        b.box((0.05, 0.05, 1.8), (x, 0, 0.9), "steel_dark")
    for z in (0.6, 1.1, 1.6):
        b.box((1.25, 0.04, 0.04), (0, 0, z), "steel_dark")
    for k in range(4):
        b.cyl(0.06, 0.12, (-0.45 + 0.3 * k, -0.08, 1.1), "Y", "machine_grey", name="transmitter")
        b.cyl(0.006, 0.9, (-0.45 + 0.3 * k, -0.06, 0.6), "Z", "copper", name="tubing")
    b.box((1.25, 0.03, 0.2), (0, 0, 0.25), "machine_grey", name="manifold")


@asset("components", "junction_box", "junction_box", "Wall junction box with conduit")
def junction_box(b):
    b.box((0.5, 0.2, 0.6), (0, 0, 1.4), "machine_grey")
    b.cyl(0.02, 1.1, (0, 0, 0.55), "Z", "galvanised", name="conduit")


# ------------------------------------------------------------------ components: detached parts a compact arm can handle
@many("components", "cut_bent_tube", "Cut piece of a bent tube, lying flat (detached part, graspable)",
      {"tube_bent_d25": dict(r=0.0168), "tube_bent_d40": dict(r=0.0241)})
def bent_tube(b, r):
    b.elbow(r, 4.0 * r, 90.0, "stainless", segments=6, sides=10)


@many("components", "cut_small_tube", "Cut small-bore tube, axis along +X, centred (detached part, graspable)",
      {f"tube_cut_d{int(d*1000)}_l{int(l*1000)}": dict(d=d, l=l) for d, l in ((0.021, 0.20), (0.034, 0.20), (0.034, 0.30), (0.048, 0.25))})
def cut_small(b, d, l):
    b.cyl(d / 2, l, (0, 0, 0), "X", "steel")


@asset("components", "ibeam_cut_l200", "cut_profile", "Cut piece of a small I-section, 80 mm high, 200 mm long, centred (detached part)")
def ibeam_cut(b):
    b.box((0.2, 0.046, 0.005), (0, 0, 0.0375), "steel_dark")
    b.box((0.2, 0.046, 0.005), (0, 0, -0.0375), "steel_dark")
    b.box((0.2, 0.004, 0.07), (0, 0, 0), "steel_dark")


@asset("components", "sheet_curved_cut", "cut_sheet", "Cut curved sheet panel, about 300 x 200 mm, centred (detached part)")
def curved_sheet(b):
    for k in range(5):
        a = math.radians(-24 + 12 * k)
        b.box((0.3, 0.045, 0.003), (0, 0.2 * math.sin(a), 0.2 * (1 - math.cos(a))), "steel", rot=(math.degrees(a), 0, 0), name="strip")


@asset("components", "sheet_bracket_cut", "cut_sheet", "Cut flat sheet with a welded bracket, 250 x 150 mm (detached part)")
def sheet_bracket(b):
    b.box((0.25, 0.15, 0.004), (0, 0, 0), "steel")
    b.box((0.05, 0.05, 0.04), (0.05, 0, 0.022), "steel_dark", name="bracket")


@asset("components", "insulation_half_shell", "insulation_piece", "Removed insulation half shell with cladding, 0.5 m long (detached part)")
def ins_shell(b):
    for k in range(4):
        a = math.radians(-67.5 + 45 * k)
        b.box((0.5, 0.04, 0.03), (0, 0.055 * math.sin(a), 0.055 * math.cos(a) - 0.02), "insulation_yellow", rot=(-math.degrees(a), 0, 0), name="segment")


@asset("components", "support_bracket_cut", "cut_support", "Removed pipe support bracket (detached part)")
def bracket_cut(b):
    b.box((0.18, 0.04, 0.04), (0, 0, 0), "galvanised")
    b.box((0.04, 0.04, 0.12), (0.07, 0, 0.06), "galvanised")


# ------------------------------------------------------------------ equipment: reactor systems (inactive geometric representations)
@asset("equipment", "reactor_vessel_inactive", "reactor_vessel",
       "Representative inactive reactor pressure vessel, standing in its pit. Synthetic dimensions, empty shell, no internals")
def rpv(b):
    b.cyl(1.9, 9.0, (0, 0, 6.3), "Z", "machine_grey", name="shell")
    b.sphere(1.9, (0, 0, 1.8), "machine_grey", scale=(1, 1, 0.9), name="bottom_head")
    b.cyl(2.25, 0.6, (0, 0, 10.6), "Z", "steel_dark", name="flange")
    for z, n in ((8.6, 6), (7.2, 6)):
        for k in range(n):
            a = 2 * math.pi * (k + (0.5 if z < 8 else 0)) / n
            b.cyl(0.33, 1.1, (2.2 * math.cos(a), 2.2 * math.sin(a), z), "X", "machine_grey", rot=(0, 0, math.degrees(a)), name="nozzle")
    b.cyl(2.05, 0.25, (0, 0, 9.4), "Z", "steel_dark", name="support_ring")


@asset("equipment", "reactor_head_on_stand", "reactor_head", "Representative vessel upper head with drive housings, on a laydown stand (inactive)")
def rpv_head(b):
    b.cyl(2.6, 0.5, (0, 0, 0.25), "Z", "steel_dark", name="stand")
    b.cyl(2.25, 0.6, (0, 0, 0.8), "Z", "steel_dark", name="flange")
    b.sphere(1.9, (0, 0, 1.1), "machine_grey", scale=(1, 1, 0.75), name="dome")
    for ring, n in ((0.0, 1), (0.7, 6), (1.3, 12)):
        for k in range(n):
            a = 2 * math.pi * k / n
            b.cyl(0.09, 2.6, (ring * math.cos(a), ring * math.sin(a), 3.2), "Z", "stainless", name="drive_housing")
    b.cyl(1.7, 0.12, (0, 0, 4.4), "Z", "steel_dark", name="top_frame")
    for k in range(24):
        a = 2 * math.pi * k / 24
        b.cyl(0.07, 0.9, (2.05 * math.cos(a), 2.05 * math.sin(a), 0.95), "Z", "steel", name="stud")


@asset("equipment", "reactor_protective_cover", "reactor_cover", "Protective dome cover over a reactor well, with lifting lugs (inactive)")
def rpv_cover(b):
    b.cyl(3.3, 2.2, (0, 0, 1.1), "Z", "paint_cream", name="skirt")
    b.sphere(3.3, (0, 0, 2.2), "paint_cream", scale=(1, 1, 0.55), name="dome")
    b.cyl(3.4, 0.25, (0, 0, 0.125), "Z", "steel_dark", name="base_ring")
    for k in range(4):
        a = math.pi / 4 + math.pi / 2 * k
        b.box((0.12, 0.4, 0.5), (2.0 * math.cos(a), 2.0 * math.sin(a), 3.6), "red", name="lug")
    for k in range(12):
        a = 2 * math.pi * k / 12
        b.box((0.08, 0.3, 2.0), (3.33 * math.cos(a), 3.33 * math.sin(a), 1.2), "machine_green", rot=(0, 0, math.degrees(a) + 90), name="rib")


@asset("equipment", "reactor_internals_on_stand", "reactor_internals", "Representative core barrel on a laydown stand (inactive, empty)")
def internals(b):
    b.cyl(2.0, 0.4, (0, 0, 0.2), "Z", "steel_dark", name="stand")
    b.cyl(1.55, 7.0, (0, 0, 3.9), "Z", "stainless", name="barrel")
    b.cyl(1.75, 0.3, (0, 0, 7.4), "Z", "stainless", name="flange")
    for z in (1.6, 3.2, 4.8):
        b.cyl(1.57, 0.12, (0, 0, z), "Z", "steel", name="band")
    for k in range(6):
        a = 2 * math.pi * k / 6
        b.cyl(0.3, 0.2, (1.5 * math.cos(a), 1.5 * math.sin(a), 6.2), "X", "black", rot=(0, 0, math.degrees(a)), name="opening")


@asset("equipment", "steam_generator_horizontal", "steam_generator",
       "Representative horizontal steam generator with two collectors and a steam header, on saddles, axis along X (inactive, synthetic dimensions)")
def sg(b):
    L, R, z = 11.0, 1.6, 2.3
    b.cyl(R, L, (0, 0, z), "X", "cladding_alu", name="shell")
    for x in (-L / 2, L / 2):
        b.sphere(R, (x, 0, z), "cladding_alu", scale=(0.45, 1, 1), name="head")
    for x in (-4.2, -2.1, 0, 2.1, 4.2):
        b.cyl(R + 0.03, 0.08, (x, 0, z), "X", "steel_dark", name="band")
    for x in (-0.9, 0.9):
        b.cyl(0.55, 1.5, (x, 0, z + R + 0.5), "Z", "machine_grey", name="collector")
        b.cyl(0.68, 0.25, (x, 0, z + R + 1.3), "Z", "steel_dark", name="collector_cover")
        b.cyl(0.28, 1.6, (x, 0, z - R - 0.4), "Z", "machine_grey", name="primary_nozzle")
    for x in (-4.0, -2.0, 2.0, 4.0):
        b.cyl(0.16, 1.0, (x, 0, z + R + 0.45), "Z", "insulation", name="riser")
    b.cyl(0.24, 9.6, (0, 0.0, z + R + 1.0), "X", "insulation", name="steam_header")
    b.cyl(0.2, 1.4, (4.6, 0.9, z + 0.4), "Y", "machine_grey", name="feedwater_nozzle")
    for x in (-3.4, 3.4):
        b.box((0.6, 3.4, 0.5), (x, 0, 0.25), "concrete_heavy", name="plinth")
        b.box((0.4, 2.8, 0.55), (x, 0, 0.72), "steel_dark", name="saddle")
    b.cyl(0.4, 0.3, (-L / 2 - 0.75, 0, z), "X", "steel_dark", name="manway")


@many("equipment", "steam_generator_section", "Cut ring section of a steam generator shell on timber, axis along X (segmented state)",
      {"sg_section_l15": dict(l=1.5), "sg_section_l25": dict(l=2.5)})
def sg_section(b, l):
    b.cyl(1.6, l, (0, 0, 1.75), "X", "cladding_alu", name="shell")
    for x in (-l / 2 - 0.005, l / 2 + 0.005):
        b.cyl(1.52, 0.012, (x, 0, 1.75), "X", "black", name="open_end")
        b.cyl(1.6, 0.02, (x, 0, 1.75), "X", "rust", name="cut_edge")
    for x in (-l / 2 + 0.2, l / 2 - 0.2):
        b.box((0.2, 2.6, 0.15), (x, 0, 0.075), "wood", name="timber")


@asset("equipment", "main_coolant_pump", "coolant_pump", "Representative vertical main coolant pump with motor (inactive)")
def mcp(b):
    b.cyl(1.1, 1.3, (0, 0, 0.9), "Z", "machine_grey", name="volute")
    b.cyl(0.3, 1.6, (1.4, 0, 0.9), "X", "machine_grey", name="discharge")
    b.cyl(0.3, 1.0, (0, 0, 0.1), "Z", "machine_grey", name="suction")
    b.cyl(0.75, 1.0, (0, 0, 2.0), "Z", "steel_dark", name="seal_housing")
    b.cyl(0.95, 0.2, (0, 0, 2.6), "Z", "steel_dark", name="flange")
    b.cyl(0.85, 2.6, (0, 0, 4.0), "Z", "machine_green", name="motor")
    for k in range(10):
        a = 2 * math.pi * k / 10
        b.box((0.06, 0.12, 2.3), (0.88 * math.cos(a), 0.88 * math.sin(a), 4.0), "machine_green", rot=(0, 0, math.degrees(a)), name="fin")
    b.cyl(0.6, 0.5, (0, 0, 5.55), "Z", "machine_green", name="motor_cap")
    b.box((0.5, 0.4, 0.6), (0.95, 0, 4.6), "machine_grey", name="terminal_box")


@asset("equipment", "main_isolation_valve", "isolation_valve", "Representative large loop isolation valve with electric drive (inactive)")
def miv(b):
    b.cyl(0.36, 1.8, (0, 0, 0.9), "X", "machine_grey", name="body")
    b.box((1.0, 1.1, 1.6), (0, 0, 1.4), "machine_grey", name="bonnet")
    b.cyl(0.5, 0.2, (0, 0, 2.3), "Z", "steel_dark", name="flange")
    b.cyl(0.12, 1.4, (0, 0, 3.0), "Z", "stainless", name="stem")
    b.box((0.9, 0.7, 0.7), (0, 0, 4.0), "machine_green", name="drive")
    b.cyl(0.25, 0.8, (0.8, 0, 4.0), "X", "machine_green", name="motor")
    for x in (-0.3, 0.3):
        b.box((0.3, 1.2, 0.5), (x, 0, 0.25), "concrete_heavy", name="plinth")


@asset("equipment", "pressuriser_vessel", "pressuriser", "Representative vertical pressuriser vessel on a skirt (inactive)")
def pressuriser(b):
    b.cyl(1.0, 1.2, (0, 0, 0.6), "Z", "steel_dark", name="skirt")
    b.cyl(1.2, 8.0, (0, 0, 5.2), "Z", "cladding_alu", name="shell")
    b.sphere(1.2, (0, 0, 9.2), "cladding_alu", scale=(1, 1, 0.7), name="head")
    for z in (2.5, 5.0, 7.5):
        b.cyl(1.23, 0.08, (0, 0, z), "Z", "steel_dark", name="band")
    b.cyl(0.15, 1.2, (0, 0, 10.4), "Z", "insulation", name="relief_line")
    b.cyl(0.12, 1.5, (1.5, 0, 1.6), "X", "insulation", name="surge_line")


@asset("equipment", "refuelling_machine", "remote_handling_bridge",
       "Representative refuelling machine: bridge on floor rails with trolley and mast, span 10 m along Y (inactive remote handling equipment)")
def refuel(b):
    for x in (-1.2, 1.2):
        b.box((0.5, 10.4, 0.7), (x, 0, 2.6), "machine_green", name="girder")
    for y in (-5.0, 5.0):
        b.box((3.4, 0.5, 2.2), (0, y, 1.3), "machine_green", name="leg")
        b.box((3.8, 0.6, 0.3), (0, y, 0.25), "steel_dark", name="bogie")
    b.box((2.6, 2.4, 0.4), (0, 1.0, 3.15), "machine_grey", name="trolley")
    b.box((1.8, 1.6, 2.0), (0, 1.0, 4.35), "paint_cream", name="cabin")
    b.box((1.0, 0.05, 0.8), (0.9, 1.0, 4.6), "glass", name="window")
    b.cyl(0.35, 4.4, (0, 1.0, 1.0), "Z", "stainless", name="mast")
    b.cyl(0.42, 0.5, (0, 1.0, 3.0), "Z", "steel_dark", name="mast_guide")
    for y in (-5.0, 5.0):
        b.box((0.04, 0.04, 1.0), (1.7, y, 2.9), "yellow", name="rail_post")
    b.box((0.04, 10.0, 0.04), (1.7, 0, 3.4), "yellow", name="handrail")


@asset("equipment", "shield_slab", "shield_slab", "Removable heavy concrete floor slab with lifting anchors, 6 x 1.5 x 0.6 m, top at +0.6")
def shield_slab(b):
    b.box((6.0, 1.5, 0.6), (0, 0, 0.3), "concrete_heavy")
    for x in (-2.2, 2.2):
        for y in (-0.45, 0.45):
            b.cyl(0.05, 0.03, (x, y, 0.61), "Z", "steel_dark", name="anchor")


@asset("equipment", "shield_block", "shield_block", "Stackable concrete shielding block, 1.5 x 0.75 x 0.75 m")
def shield_block(b):
    b.box((1.5, 0.75, 0.75), (0, 0, 0.375), "concrete_aged")
    b.box((0.3, 0.3, 0.02), (0, 0, 0.755), "steel_dark", name="anchor_plate")


@asset("equipment", "vessel_bottom_section", "vessel_section",
       "Lower head section of a small vessel hanging in a support frame, lowest point 1.35 m above the floor (intervention mockup element)")
def vessel_bottom(b):
    b.sphere(1.1, (0, 0, 2.45), "machine_grey", name="lower_head")
    b.cyl(1.1, 0.5, (0, 0, 2.7), "Z", "machine_grey", name="shell_ring")
    b.cyl(1.16, 0.06, (0, 0, 2.95), "Z", "rust", name="cut_edge")
    for k, (x, y) in enumerate(((0, 0), (0.45, 0.1), (-0.3, 0.4), (0.1, -0.5))):
        b.cyl(0.03, 0.25, (x, y, 2.45 - math.sqrt(max(0.0, 1.1 ** 2 - x * x - y * y)) - 0.1), "Z", "stainless", name="penetration")
    for x in (-1.3, 1.3):
        for y in (-1.3, 1.3):
            b.box((0.09, 0.09, 3.0), (x, y, 1.5), "alu_profile", name="post")
    for y in (-1.3, 1.3):
        b.box((2.7, 0.09, 0.09), (0, y, 2.95), "alu_profile", name="beam")
    for x in (-1.3, 1.3):
        b.box((0.09, 2.7, 0.09), (x, 0, 2.95), "alu_profile", name="beam")
    b.colliders += [((2.2, 2.2, 1.6), (0, 0, 2.15))] + [((0.09, 0.09, 3.0), (x, y, 1.5)) for x in (-1.3, 1.3) for y in (-1.3, 1.3)]


@many("equipment", "profile_frame", "Aluminium profile frame bay that carries small-bore pipes (intervention mockup element), wide along X",
      {"profile_frame_20x20": dict(w=2.0, h=2.0), "profile_frame_30x20": dict(w=3.0, h=2.0)})
def profile_frame(b, w, h):
    for x in (-w / 2, w / 2):
        b.box((0.045, 0.045, h), (x, 0, h / 2), "alu_profile", name="post")
        b.box((0.3, 0.5, 0.012), (x, 0, 0.006), "alu_profile", name="foot")
    for z in (0.5, 0.9, 1.3, h - 0.02):
        b.box((w, 0.045, 0.045), (0, 0, z), "alu_profile", name="rail")
    b.colliders += [((0.045, 0.045, h), (x, 0, h / 2)) for x in (-w / 2, w / 2)] + [((w, 0.045, 0.045), (0, 0, z)) for z in (0.5, 0.9, 1.3, h - 0.02)]


@many("equipment", "curved_wall_segment", "Curved wall segment of an equipment cell, concave towards +Y (intervention mockup element)",
      {"curved_wall_r3_h25": dict(R=3.0, h=2.5)})
def curved_wall(b, R, h):
    for k in range(7):
        a = math.radians(-45 + 15 * k)
        x, y = R * math.sin(a), R * (1 - math.cos(a))
        b.box((0.82, 0.12, h), (x, -y, h / 2), "concrete_panel", rot=(0, 0, -math.degrees(a)), name="panel")
        b.colliders.append(((0.8, 0.8, h), (x, -y, h / 2)))


# ------------------------------------------------------------------ equipment: turbine hall and conventional plant
@asset("equipment", "turbine_hp_casing", "turbine_casing", "High-pressure turbine casing on its bearing pedestals, axis along X")
def hp(b):
    b.cyl(1.3, 3.6, (0, 0, 1.6), "X", "machine_green", name="casing")
    b.box((3.8, 3.0, 0.25), (0, 0, 1.6), "steel_dark", name="split_flange")
    for x in (-2.4, 2.4):
        b.box((1.0, 1.8, 1.5), (x, 0, 0.75), "machine_grey", name="bearing_pedestal")
        b.cyl(0.5, 1.0, (x, 0, 1.6), "X", "machine_grey", name="bearing_cap")
    for y in (-1.0, 1.0):
        b.cyl(0.3, 1.2, (0.4, y, 3.1), "Z", "insulation", name="steam_inlet")
        b.box((0.9, 0.7, 0.9), (0.4, y, 3.9), "machine_green", name="stop_valve")
    b.box((3.0, 2.6, 0.5), (0, 0, 0.25), "steel_dark", name="base")


@asset("equipment", "turbine_lp_casing", "turbine_casing", "Low-pressure turbine casing with exhaust hood, axis along X")
def lp(b):
    b.box((7.0, 6.0, 1.6), (0, 0, 0.8), "machine_green", name="lower_hood")
    b.cyl(2.6, 6.6, (0, 0, 1.6), "X", "machine_green", name="upper_hood")
    b.box((7.2, 6.2, 0.2), (0, 0, 1.6), "steel_dark", name="split_flange")
    for x in (-2.2, 0, 2.2):
        b.box((0.15, 5.3, 2.7), (x, 0, 2.9), "machine_green", name="rib")
    for x in (-3.9, 3.9):
        b.box((0.9, 1.8, 1.5), (x, 0, 0.75), "machine_grey", name="bearing_pedestal")
        b.cyl(0.55, 0.9, (x, 0, 1.6), "X", "machine_grey", name="bearing_cap")
    for x in (-1.6, 1.6):
        b.cyl(0.25, 0.5, (x, 0, 4.35), "Z", "red", name="relief_diaphragm")


@asset("equipment", "turbine_crossover_pipe", "steam_pipe", "Crossover steam pipe between turbine casings, 9 m along X, 3 m above its origin")
def crossover(b):
    b.cyl(0.5, 9.0, (0, 0, 3.0), "X", "insulation", name="pipe")
    for x in (-4.5, 4.5):
        b.cyl(0.5, 2.0, (x, 0, 2.0), "Z", "insulation", name="drop")
        b.sphere(0.52, (x, 0, 3.0), "insulation", name="bend")
    for x in (-3.0, 0, 3.0):
        b.cyl(0.53, 0.1, (x, 0, 3.0), "X", "galvanised", name="band")


@asset("equipment", "generator_unit", "generator", "Representative turbo-generator with exciter, axis along X")
def generator(b):
    b.cyl(1.9, 8.0, (0, 0, 1.9), "X", "machine_grey", name="stator")
    b.box((8.2, 3.4, 1.4), (0, 0, 0.7), "machine_grey", name="frame")
    for x in (-4.3, 4.3):
        b.cyl(1.3, 0.9, (x, 0, 1.9), "X", "steel_dark", name="end_bell")
    b.box((6.0, 1.6, 0.9), (0, 0, 4.1), "machine_grey", name="cooler_housing")
    b.box((2.6, 1.6, 1.8), (6.4, 0, 0.9), "machine_green", name="exciter")
    b.cyl(0.35, 1.4, (5.2, 0, 1.9), "X", "steel", name="shaft")
    for y in (-1.3, 1.3):
        b.box((0.5, 0.6, 1.4), (-4.9, y, 2.9), "ceramic", name="bushing_box")


@asset("equipment", "condenser_unit", "condenser", "Representative surface condenser with water boxes, tubes along Y")
def condenser(b):
    b.box((7.0, 8.0, 4.4), (0, 0, 2.6), "machine_grey", name="shell")
    for y in (-4.5, 4.5):
        b.box((6.6, 1.0, 4.0), (0, y, 2.6), "machine_green", name="water_box")
        for x in (-1.7, 1.7):
            b.cyl(0.6, 0.4, (x, y + (0.6 if y > 0 else -0.6), 1.6), "Y", "steel_dark", name="cw_nozzle")
    for x in (-2.6, 0, 2.6):
        b.box((0.2, 8.0, 4.5), (x, 0, 2.6), "steel_dark", name="stiffener")
    b.box((6.0, 5.0, 0.8), (0, 0, 5.2), "machine_grey", name="neck")
    for x in (-3.0, 3.0):
        for y in (-3.0, 3.0):
            b.box((0.6, 0.6, 0.4), (x, y, 0.2), "concrete_heavy", name="foot")
    b.cyl(0.9, 1.4, (0, 0, 0.0 + 0.45), "Z", "machine_grey", name="hotwell")


@asset("equipment", "moisture_separator_reheater", "separator_reheater", "Representative horizontal separator-reheater vessel on saddles, axis along X")
def msr(b):
    b.cyl(1.5, 11.0, (0, 0, 2.2), "X", "insulation", name="shell")
    for x in (-5.5, 5.5):
        b.sphere(1.5, (x, 0, 2.2), "insulation", scale=(0.4, 1, 1), name="head")
    for x in (-4, -2, 0, 2, 4):
        b.cyl(1.53, 0.08, (x, 0, 2.2), "X", "galvanised", name="band")
    for x in (-3.5, 3.5):
        b.box((0.5, 2.6, 0.7), (x, 0, 0.35), "steel_dark", name="saddle")
    for x in (-2.5, 2.5):
        b.cyl(0.4, 1.0, (x, 0, 4.0), "Z", "insulation", name="nozzle")


@asset("equipment", "feedwater_heater_vertical", "feedwater_heater", "Representative vertical feedwater heater")
def fwh(b):
    b.cyl(0.9, 0.8, (0, 0, 0.4), "Z", "steel_dark", name="skirt")
    b.cyl(1.0, 6.5, (0, 0, 4.05), "Z", "insulation", name="shell")
    b.sphere(1.0, (0, 0, 7.3), "insulation", scale=(1, 1, 0.6), name="head")
    b.cyl(1.15, 0.2, (0, 0, 1.5), "Z", "steel_dark", name="flange")
    for z in (3.0, 5.0):
        b.cyl(1.03, 0.07, (0, 0, z), "Z", "galvanised", name="band")
    b.cyl(0.2, 0.9, (1.2, 0, 1.1), "X", "machine_grey", name="nozzle")


@asset("equipment", "deaerator_tank", "deaerator", "Representative feedwater storage tank with two deaerator heads, axis along X")
def deaerator(b):
    b.cyl(1.7, 15.0, (0, 0, 2.4), "X", "insulation", name="tank")
    for x in (-7.5, 7.5):
        b.sphere(1.7, (x, 0, 2.4), "insulation", scale=(0.4, 1, 1), name="head")
    for x in (-3.5, 3.5):
        b.cyl(1.1, 3.2, (x, 0, 5.6), "Z", "insulation", name="deaerator_head")
        b.sphere(1.1, (x, 0, 7.2), "insulation", scale=(1, 1, 0.5), name="head_top")
    for x in (-6, -3, 0, 3, 6):
        b.cyl(1.73, 0.08, (x, 0, 2.4), "X", "galvanised", name="band")
    for x in (-5.0, 5.0):
        b.box((0.6, 3.0, 0.7), (x, 0, 0.35), "steel_dark", name="saddle")


@asset("equipment", "feedwater_pump_set", "feedwater_pump", "Representative feedwater pump set: motor, gearbox and pump on a base, axis along X")
def fwp(b):
    b.box((6.5, 1.8, 0.4), (0, 0, 0.2), "concrete_heavy", name="base")
    b.cyl(0.8, 2.4, (-1.8, 0, 1.3), "X", "machine_green", name="motor")
    b.box((1.2, 1.3, 1.3), (0.2, 0, 1.05), "machine_grey", name="gearbox")
    b.cyl(0.55, 2.0, (2.0, 0, 1.1), "X", "machine_grey", name="pump")
    b.cyl(0.22, 1.2, (2.0, 0, 2.1), "Z", "machine_grey", name="discharge")
    b.box((0.6, 0.5, 0.5), (-1.8, 0.9, 1.9), "machine_grey", name="terminal_box")


@asset("equipment", "turbine_rotor_on_stands", "turbine_rotor", "Removed turbine rotor laid on stands, axis along X (removed component)")
def rotor(b):
    b.cyl(0.28, 8.0, (0, 0, 1.6), "X", "steel", name="shaft")
    for k, x in enumerate((-2.4, -1.8, -1.2, -0.6, 0.6, 1.2, 1.8, 2.4)):
        b.cyl(0.55 + 0.18 * (abs(k - 3.5) - 0.5), 0.14, (x, 0, 1.6), "X", "steel_dark", name="disc")
    for x in (-3.4, 3.4):
        b.box((0.5, 1.4, 1.3), (x, 0, 0.65), "yellow", name="stand")


@asset("equipment", "casing_half_on_timber", "turbine_casing", "Removed upper casing half laid upside down on timber (removed component)")
def casing_half(b):
    b.box((6.6, 5.2, 0.2), (0, 0, 2.4), "steel_dark", name="split_flange")
    b.box((6.2, 4.6, 1.4), (0, 0, 1.6), "machine_green", name="hood")
    b.box((5.4, 3.4, 0.7), (0, 0, 0.65), "machine_green", name="crown")
    for x in (-2.5, 2.5):
        b.box((0.3, 5.0, 0.3), (x, 0, 0.15), "wood", name="timber")


@asset("equipment", "transformer_unit", "power_transformer", "Representative unit transformer with radiators, conservator and bushings (inactive)")
def transformer(b):
    b.box((5.0, 2.6, 3.2), (0, 0, 2.0), "machine_grey", name="tank")
    b.box((5.6, 3.2, 0.4), (0, 0, 0.2), "concrete_heavy", name="foundation")
    for y in (-1.75, 1.75):
        for k in range(8):
            b.box((0.08, 0.8, 2.4), (-2.0 + 0.57 * k, y, 2.0), "machine_grey", name="radiator")
    b.cyl(0.45, 3.6, (0, 0, 4.7), "X", "machine_grey", name="conservator")
    for x in (-1.5, 0, 1.5):
        b.cyl(0.12, 1.8, (x, 0.5, 4.5), "Z", "ceramic", name="bushing")
        for k in range(5):
            b.cyl(0.2, 0.05, (x, 0.5, 3.9 + 0.3 * k), "Z", "ceramic", name="shed")
    b.box((0.8, 0.5, 1.2), (2.9, 0, 1.2), "machine_grey", name="control_cabinet")


@asset("equipment", "switchyard_gantry", "switchyard_structure", "Representative lattice gantry with insulator strings, 16 m wide along Y")
def sw_gantry(b):
    for y in (-8.0, 8.0):
        for dx in (-0.5, 0.5):
            b.box((0.12, 0.12, 12.0), (dx, y, 6.0), "galvanised", name="leg")
        for k in range(6):
            b.box((1.5, 0.06, 0.06), (0, y, 1.0 + 2.0 * k), "galvanised", rot=(0, 55 if k % 2 else -55, 0), name="lacing")
    b.box((0.9, 16.4, 0.9), (0, 0, 12.0), "galvanised", name="beam")
    for y in (-5.0, 0, 5.0):
        b.cyl(0.07, 1.8, (0, y, 10.6), "Z", "ceramic", name="insulator")
        b.cyl(0.03, 12.0, (0, y, 9.6), "X", "steel", name="conductor")


@asset("equipment", "diesel_generator_set", "diesel_generator", "Representative emergency diesel generator set (inactive)")
def diesel(b):
    b.box((7.5, 2.2, 0.4), (0, 0, 0.2), "steel_dark", name="base")
    b.box((4.0, 1.5, 1.8), (-1.2, 0, 1.3), "machine_green", name="engine")
    for k in range(8):
        b.box((0.3, 0.3, 0.5), (-2.8 + 0.45 * k, 0, 2.45), "machine_grey", name="cylinder_head")
    b.cyl(1.0, 2.2, (2.3, 0, 1.4), "X", "machine_grey", name="generator")
    b.cyl(0.3, 4.0, (-1.2, 0.9, 3.2), "X", "rust", name="exhaust_manifold")
    b.cyl(0.25, 1.8, (0.8, 0.9, 4.0), "Z", "rust", name="exhaust")
    b.box((1.0, 1.9, 1.9), (-3.6, 0, 1.35), "machine_grey", name="radiator")


@many("equipment", "control_panel_old", "Period control panel section with instruments, standing along X",
      {"control_panel_upright": dict(desk=False), "control_panel_desk": dict(desk=True)})
def panel_old(b, desk):
    if desk:
        b.box((1.6, 0.9, 0.75), (0, 0, 0.375), "paint_cream", name="base")
        b.box((1.6, 0.75, 0.05), (0, -0.05, 0.85), "machine_grey", rot=(18, 0, 0), name="desk")
        b.box((1.6, 0.12, 0.55), (0, 0.38, 1.05), "paint_cream", name="upstand")
        for i in range(6):
            for j in range(2):
                b.cyl(0.035, 0.02, (-0.62 + 0.25 * i, -0.2 + 0.25 * j, 0.86 + 0.08 * j), "Z", "black" if (i + j) % 3 else "red", name="switch")
        for i in range(5):
            b.box((0.16, 0.02, 0.16), (-0.6 + 0.3 * i, 0.31, 1.1), "white", name="meter")
    else:
        b.box((1.6, 0.6, 2.3), (0, 0, 1.15), "paint_cream", name="cabinet")
        b.box((1.5, 0.02, 0.5), (0, -0.31, 0.45), "machine_grey", name="lower_door")
        for j in range(3):
            for i in range(5):
                b.box((0.2, 0.02, 0.2), (-0.56 + 0.28 * i, -0.31, 1.15 + 0.32 * j), "white", name="meter")
        for i in range(8):
            b.box((0.12, 0.02, 0.06), (-0.63 + 0.18 * i, -0.31, 2.12), "red" if i % 3 == 0 else "yellow", name="annunciator")


@asset("equipment", "switchgear_cubicle_old", "switchgear", "Period switchgear cubicle with meters and handles")
def switchgear(b):
    b.box((0.9, 1.4, 2.3), (0, 0, 1.15), "machine_grey")
    b.box((0.8, 0.02, 0.9), (0, -0.71, 0.6), "machine_green", name="door")
    b.box((0.8, 0.02, 0.9), (0, -0.71, 1.65), "machine_green", name="door")
    for x in (-0.2, 0.2):
        b.box((0.14, 0.02, 0.14), (x, -0.725, 1.9), "white", name="meter")
    b.box((0.05, 0.05, 0.25), (0.25, -0.73, 0.7), "black", name="handle")
    b.box((0.9, 1.4, 0.12), (0, 0, 2.36), "steel_dark", name="busbar_cover")


@asset("equipment", "filter_bank_housing", "ventilation_filter", "Representative ventilation filter bank housing with access doors and duct collars")
def filter_bank(b):
    b.box((6.0, 2.4, 3.0), (0, 0, 1.7), "galvanised", name="housing")
    b.box((6.2, 2.6, 0.2), (0, 0, 0.1), "steel_dark", name="base")
    for k in range(4):
        b.box((1.1, 0.04, 2.0), (-2.25 + 1.5 * k, -1.22, 1.6), "machine_grey", name="door")
        b.box((0.05, 0.05, 0.3), (-1.85 + 1.5 * k, -1.26, 1.6), "black", name="handle")
    for x in (-3.3, 3.3):
        b.cyl(0.7, 0.6, (x, 0, 1.9), "X", "galvanised", name="collar")


@asset("equipment", "axial_fan_large", "ventilation_fan", "Representative large exhaust fan with motor on a frame, flow along X")
def axial_fan(b):
    b.cyl(0.9, 1.8, (0, 0, 1.5), "X", "machine_grey", name="casing")
    for x in (-0.95, 0.95):
        b.cyl(0.98, 0.08, (x, 0, 1.5), "X", "steel_dark", name="flange")
    b.box((2.2, 1.6, 0.5), (0, 0, 0.25), "steel_dark", name="frame")
    b.cyl(0.4, 1.0, (0, 1.4, 0.9), "X", "machine_green", name="motor")
    b.box((0.3, 1.2, 1.0), (0.6, 0.8, 1.2), "orange", name="belt_guard")


@many("equipment", "process_vessel", "Representative vertical process vessel on legs (evaporator or ion exchange column), inactive",
      {"ion_exchange_column": dict(r=0.7, h=4.5), "evaporator_vessel": dict(r=1.3, h=7.0)})
def process_vessel(b, r, h):
    for k in range(4):
        a = math.pi / 4 + math.pi / 2 * k
        b.box((0.14, 0.14, 1.2), (0.8 * r * math.cos(a), 0.8 * r * math.sin(a), 0.6), "steel_dark", name="leg")
    b.cyl(r, h - 1.2 - r * 0.5, (0, 0, 1.0 + (h - 1.2 - r * 0.5) / 2), "Z", "machine_grey", name="shell")
    b.sphere(r, (0, 0, h - r * 0.5 - 0.2), "machine_grey", scale=(1, 1, 0.5), name="top")
    b.sphere(r, (0, 0, 1.0), "machine_grey", scale=(1, 1, 0.45), name="bottom")
    b.cyl(r + 0.08, 0.1, (0, 0, h * 0.55), "Z", "steel_dark", name="flange")
    b.cyl(0.08, 0.6, (0, 0, h + 0.05), "Z", "machine_grey", name="vent")
    b.cyl(0.25, 0.1, (r * 0.5, 0, h - 0.25), "Z", "steel_dark", name="manhole")


# ------------------------------------------------------------------ equipment: cranes and heavy lifting
@many("equipment", "bridge_crane_heavy", "Heavy double-girder bridge crane with main and auxiliary hoist and a cab. Origin at girder centre, runway along X",
      {"bridge_crane_heavy_span28": dict(span=28.0), "bridge_crane_heavy_span34": dict(span=34.0)})
def heavy_crane(b, span):
    for x in (-2.2, 2.2):
        b.box((1.0, span, 2.2), (x, 0, 0), "crane_yellow", name="girder")
        b.box((0.05, span, 0.05), (x + (0.6 if x > 0 else -0.6), 0, 2.2), "yellow", name="handrail")
        b.box((0.6, span, 0.04), (x + (0.8 if x > 0 else -0.8), 0, 1.12), "galvanised", name="walkway")
    for y in (-span / 2, span / 2):
        b.box((7.0, 0.9, 1.2), (0, y, -0.4), "crane_yellow", name="end_carriage")
        for x in (-2.8, 2.8):
            b.cyl(0.45, 0.3, (x, y, -1.0), "Y", "steel_dark", name="wheel")
    ty = span * 0.12
    b.box((5.0, 4.5, 1.0), (0, ty, 1.7), "machine_grey", name="trolley")
    b.cyl(0.6, 2.6, (0, ty - 0.8, 2.5), "X", "steel", name="main_drum")
    b.cyl(0.35, 1.6, (0, ty + 1.2, 2.4), "X", "steel", name="aux_drum")
    b.box((1.2, 1.0, 1.0), (1.9, ty - 0.8, 2.6), "machine_green", name="hoist_motor")
    for dx in (-0.25, 0.25):
        b.cyl(0.03, 7.0, (dx, ty - 0.8, -2.3), "Z", "black", name="rope")
    b.box((1.2, 0.8, 1.4), (0, ty - 0.8, -6.3), "crane_yellow", name="hook_block")
    b.box((0.25, 0.25, 0.9), (0, ty - 0.8, -7.4), "steel_dark", name="hook")
    b.box((2.4, 2.0, 2.2), (2.2, -span / 2 + 2.4, -2.2), "paint_cream", name="cab")
    b.box((2.5, 1.6, 0.9), (2.2, -span / 2 + 2.4, -2.0), "glass", name="cab_window")
    b.colliders += [((5.4, span, 2.2), (0, 0, 0)), ((1.2, 0.8, 2.4), (0, ty - 0.8, -6.8))]


@asset("equipment", "gantry_crane_outdoor", "gantry_crane", "Outdoor portal gantry crane on rails, span 22 m along Y, with trolley and hook")
def gantry_crane(b):
    for y in (-11.0, 11.0):
        for x in (-3.5, 3.5):
            b.box((0.5, 0.6, 12.0), (x * 0.75, y, 6.0), "crane_yellow", rot=(0, 9 if x > 0 else -9, 0), name="leg")
        b.box((9.0, 0.8, 0.8), (0, y, 0.6), "crane_yellow", name="bogie_beam")
        b.box((1.6, 0.06, 6.0), (0, y, 7.0), "galvanised", name="ladder")
    for x in (-1.0, 1.0):
        b.box((0.7, 26.0, 1.6), (x, 0, 12.6), "crane_yellow", name="girder")
    b.box((3.4, 3.0, 1.0), (0, 3.0, 13.9), "machine_grey", name="trolley")
    for dx in (-0.2, 0.2):
        b.cyl(0.025, 7.0, (dx, 3.0, 9.9), "Z", "black", name="rope")
    b.box((0.9, 0.6, 1.0), (0, 3.0, 6.0), "crane_yellow", name="hook_block")
    b.box((1.8, 1.6, 2.0), (2.0, -9.0, 10.6), "paint_cream", name="cab")
    b.colliders += [((0.8, 0.8, 12.0), (x, y, 6.0)) for x in (-3.0, 3.0) for y in (-11.0, 11.0)]


@asset("equipment", "crawler_crane", "mobile_crane", "Representative crawler crane with lattice boom raised along +X (static display model)")
def crawler_crane(b):
    for y in (-2.6, 2.6):
        b.box((8.0, 1.1, 1.2), (0, y, 0.6), "rubber", name="track")
    b.box((5.0, 4.2, 0.8), (0, 0, 1.2), "steel_dark", name="car_body")
    b.box((7.0, 3.6, 2.2), (-1.0, 0, 2.9), "crane_yellow", name="upper_works")
    b.box((2.0, 3.8, 1.6), (-5.0, 0, 2.4), "steel_dark", name="counterweight")
    b.box((1.8, 1.2, 2.0), (2.0, -2.2, 3.0), "paint_cream", name="cab")
    L, ang = 38.0, 62.0
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    for dy in (-0.9, 0.9):
        for dz in (-0.7, 0.7):
            b.box((L, 0.14, 0.14), (2.5 + c * L / 2 - s * dz, dy, 3.0 + s * L / 2 + c * dz), "crane_yellow", rot=(0, -ang, 0), name="chord")
    for k in range(18):
        t = (k + 0.5) / 18 * L
        b.box((0.08, 1.9, 0.08), (2.5 + c * t, 0, 3.0 + s * t), "crane_yellow", rot=(0, -ang, 35 if k % 2 else -35), name="lacing")
    tip = (2.5 + c * L, 3.0 + s * L)
    for dx in (-0.15, 0.15):
        b.cyl(0.03, tip[1] - 9.0, (tip[0] + dx, 0, 9.0 + (tip[1] - 9.0) / 2), "Z", "black", name="hoist_rope")
    b.box((0.9, 0.6, 1.2), (tip[0], 0, 8.4), "crane_yellow", name="hook_block")
    b.box((7.0, 0.1, 0.1), (-1.0, 0, 6.5), "steel_dark", rot=(0, 40, 0), name="mast")
    b.colliders += [((8.0, 6.3, 4.0), (0, 0, 2.0))]


@asset("equipment", "lifting_beam", "lifting_beam", "Spreader beam with slings, hangs from a hook; origin at the hook point, load attaches 3.5 m below")
def lifting_beam(b):
    b.box((8.0, 0.4, 0.5), (0, 0, -1.5), "yellow", name="beam")
    for x in (-3.5, 3.5):
        b.cyl(0.03, 2.0, (x, 0, -2.5), "Z", "black", name="sling")
        b.box((3.9, 0.05, 0.05), (x * 0.5, 0, -0.63), "black", rot=(0, 20 if x > 0 else -20, 0), name="top_sling")


@asset("equipment", "wire_saw_frame", "cutting_equipment", "Representative diamond wire saw: drive unit, guide pulleys and frame (dismantling equipment, static)")
def wire_saw(b):
    b.box((1.6, 1.0, 1.2), (0, 0, 0.6), "orange", name="drive_unit")
    b.cyl(0.4, 0.08, (0.2, -0.56, 0.8), "Y", "steel_dark", name="drive_wheel")
    for x in (2.2, 4.2):
        b.box((0.1, 0.1, 3.2), (x, 0, 1.6), "galvanised", name="post")
        b.cyl(0.18, 0.05, (x, -0.1, 3.0), "Y", "steel_dark", name="pulley")
        b.box((0.6, 0.6, 0.02), (x, 0, 0.01), "galvanised", name="foot")
    b.box((2.1, 0.1, 0.1), (3.2, 0, 3.2), "galvanised", name="top_beam")
    b.cyl(0.006, 3.0, (1.2, -0.1, 1.9), "X", "black", rot=(0, -47, 0), name="wire")
    b.box((0.7, 0.5, 0.9), (-1.4, 0, 0.45), "machine_grey", name="hydraulic_pack")


@asset("equipment", "band_saw_large", "cutting_equipment", "Representative large portal band saw for segmenting vessel sections (dismantling equipment, static)")
def band_saw_large(b):
    for x in (-2.6, 2.6):
        b.box((0.6, 0.8, 4.6), (x, 0, 2.3), "orange", name="column")
        b.cyl(0.8, 0.25, (x, -0.55, 3.6), "Y", "steel_dark", name="band_wheel")
    b.box((5.8, 0.7, 0.6), (0, 0, 4.6), "orange", name="bridge")
    b.box((4.4, 0.02, 0.06), (0, -0.56, 2.85), "stainless", name="blade")
    b.box((6.4, 3.0, 0.3), (0, 0.4, 0.15), "steel_dark", name="bed")
    b.box((0.8, 0.6, 1.4), (3.6, 1.0, 0.7), "machine_grey", name="control_cabinet")
    b.colliders += [((0.6, 0.8, 4.6), (x, 0, 2.3)) for x in (-2.6, 2.6)] + [((6.4, 3.0, 0.3), (0, 0.4, 0.15))]


@asset("equipment", "scaffold_bay", "scaffold", "Scaffold bay 2.5 x 1.2 x 2.0 m with deck and guard rails; bays stack")
def scaffold(b):
    for x in (-1.25, 1.25):
        for y in (-0.6, 0.6):
            b.cyl(0.024, 2.0, (x, y, 1.0), "Z", "galvanised", name="standard")
    for y in (-0.6, 0.6):
        b.cyl(0.02, 2.5, (0, y, 1.95), "X", "galvanised", name="ledger")
        b.cyl(0.02, 2.5, (0, y, 0.95), "X", "galvanised", name="guard_rail")
        b.cyl(0.018, 3.1, (0, y, 1.0), "X", "galvanised", rot=(0, 38, 0), name="brace")
    for x in (-1.25, 1.25):
        b.cyl(0.02, 1.2, (x, 0, 1.95), "Y", "galvanised", name="transom")
    b.box((2.5, 1.1, 0.04), (0, 0, 2.0 - 0.02), "wood", name="deck")
    b.box((2.5, 0.02, 0.15), (0, -0.6, 0.12), "wood", name="toe_board")
    b.colliders += [((2.5, 1.2, 0.05), (0, 0, 1.975))]


@many("equipment", "containment_tent", "Temporary enclosure of sheeting on a tube frame with an airlock (dismantling work enclosure)",
      {"containment_tent_6x4": dict(w=6.0, d=4.0), "containment_tent_9x6": dict(w=9.0, d=6.0)})
def tent(b, w, d):
    h = 3.2
    for x in (-w / 2, w / 2):
        for y in (-d / 2, d / 2):
            b.box((0.06, 0.06, h), (x, y, h / 2), "galvanised", name="post")
    b.box((w, d, 0.02), (0, 0, h), "sheeting", name="roof_sheet")
    b.box((w, 0.02, h), (0, d / 2, h / 2), "sheeting", name="wall_sheet")
    for x in (-w / 2, w / 2):
        b.box((0.02, d, h), (x, 0, h / 2), "sheeting", name="wall_sheet")
    b.box((w * 0.55, 0.02, h), (-w * 0.225, -d / 2, h / 2), "sheeting", name="wall_sheet")
    b.box((w * 0.45, 0.02, 0.9), (w * 0.275, -d / 2, h - 0.45), "sheeting", name="wall_sheet")
    b.box((1.6, 1.6, 2.3), (w * 0.3, -d / 2 - 0.8, 1.15), "sheeting_yellow", name="airlock")
    b.box((w, d, 0.01), (0, 0, 0.005), "sheeting_yellow", name="floor_sheet")
    b.cyl(0.2, 2.0, (-w / 2 - 1.0, d / 4, 2.4), "X", "sheeting", name="exhaust_hose")
    b.colliders += [((0.06, 0.06, h), (x, y, h / 2)) for x in (-w / 2, w / 2) for y in (-d / 2, d / 2)]


@asset("equipment", "mobile_filter_unit", "filter_unit", "Mobile exhaust filter unit on wheels (temporary ventilation)")
def mobile_filter(b):
    b.box((1.6, 0.8, 1.3), (0, 0, 0.85), "machine_grey", name="housing")
    for x in (-0.6, 0.6):
        for y in (-0.3, 0.3):
            b.cyl(0.08, 0.06, (x, y, 0.1), "Y", "rubber", name="castor")
    b.cyl(0.2, 0.4, (-1.0, 0, 1.0), "X", "sheeting", name="inlet")
    b.cyl(0.25, 0.5, (0.5, 0, 1.75), "Z", "galvanised", name="fan")
    b.box((0.3, 0.02, 0.3), (0.3, -0.41, 1.1), "black", name="gauge_panel")


@asset("equipment", "floodlight_tripod", "temporary_light", "Temporary floodlight on a tripod")
def floodlight(b):
    b.cyl(0.02, 2.2, (0, 0, 1.1), "Z", "yellow", name="mast")
    for k in range(3):
        a = 2 * math.pi * k / 3
        b.cyl(0.012, 0.9, (0.3 * math.cos(a), 0.3 * math.sin(a), 0.3), "Z", "yellow", rot=(40 * math.sin(a), -40 * math.cos(a), 0), name="leg")
    for y in (-0.25, 0.25):
        b.box((0.08, 0.35, 0.25), (0, y, 2.3), "black", name="lamp_head")
        b.box((0.01, 0.3, 0.2), (0.045, y, 2.3), "lamp", name="lamp")


@asset("equipment", "site_distribution_board", "temporary_power", "Temporary site power distribution board on a stand")
def site_board(b):
    b.box((0.7, 0.3, 0.9), (0, 0, 1.05), "red", name="cabinet")
    for x in (-0.3, 0.3):
        b.box((0.05, 0.5, 0.6), (x, 0, 0.3), "galvanised", name="stand")
    b.cyl(0.02, 1.5, (0.8, 0, 0.02), "X", "orange", name="cable")


@asset("equipment", "site_cabin", "site_cabin", "Site cabin, 6 x 2.4 m, with door and windows (contractor facility)")
def site_cabin(b):
    b.box((6.0, 2.4, 2.6), (0, 0, 1.45), "wall_panel", name="body")
    b.box((6.1, 2.5, 0.15), (0, 0, 2.82), "machine_grey", name="roof")
    b.box((0.9, 0.03, 2.0), (-2.0, -1.21, 1.2), "blue", name="door")
    for x in (0.2, 1.9):
        b.box((1.1, 0.03, 0.9), (x, -1.21, 1.7), "glass", name="window")
    for x in (-2.8, 2.8):
        b.box((0.2, 2.4, 0.15), (x, 0, 0.075), "steel_dark", name="skid")


@asset("equipment", "remote_operation_console", "operator_console", "Remote operation console with screens and hand controllers")
def console(b):
    b.box((2.4, 0.9, 0.75), (0, 0, 0.375), "machine_grey", name="desk")
    for k in range(3):
        b.box((0.7, 0.04, 0.42), (-0.75 + 0.75 * k, 0.3, 1.15), "black", rot=(-8, 0, 0), name="screen")
        b.box((0.06, 0.06, 0.2), (-0.75 + 0.75 * k, 0.32, 0.85), "steel_dark", name="stand")
    for x in (-0.4, 0.4):
        b.box((0.16, 0.16, 0.05), (x, -0.2, 0.775), "black", name="controller_base")
        b.cyl(0.02, 0.14, (x, -0.2, 0.87), "Z", "black", name="stick")
    b.box((0.5, 0.5, 0.45), (0, -0.9, 0.225), "blue", name="seat")
    b.box((0.5, 0.08, 0.5), (0, -1.14, 0.65), "blue", name="backrest")


@asset("equipment", "tool_stand_interchangeable", "tool_stand",
       "Stand with interchangeable end-effector tools for a compact arm: shears, circular saw, gripper, 3D sensor, measuring probe")
def tool_stand(b):
    b.box((1.2, 0.4, 0.04), (0, 0, 0.9), "alu_profile", name="shelf")
    for x in (-0.55, 0.55):
        b.box((0.045, 0.045, 0.9), (x, 0, 0.45), "alu_profile", name="leg")
        b.box((0.3, 0.5, 0.012), (x, 0, 0.006), "alu_profile", name="foot")
    for k in range(5):
        b.cyl(0.04, 0.03, (-0.44 + 0.22 * k, 0, 0.935), "Z", "steel_dark", name="tool_flange")
    b.box((0.06, 0.03, 0.14), (-0.44, 0, 1.02), "orange", name="shears")
    b.box((0.05, 0.1, 0.03), (-0.44, 0, 1.1), "steel_dark", name="shear_jaws")
    b.cyl(0.07, 0.012, (-0.22, 0, 1.04), "Y", "stainless", name="saw_blade")
    b.box((0.07, 0.07, 0.07), (-0.22, 0.05, 0.99), "orange", name="saw_motor")
    b.box((0.09, 0.04, 0.05), (0, 0, 0.975), "black", name="gripper")
    for y in (-0.03, 0.03):
        b.box((0.02, 0.01, 0.07), (0, y, 1.03), "black", name="finger")
    b.box((0.12, 0.05, 0.04), (0.22, 0, 0.97), "white", name="sensor_3d")
    b.cyl(0.02, 0.14, (0.44, 0, 1.02), "Z", "yellow", name="probe")


@asset("equipment", "parts_bin_open", "parts_bin", "Open bin for detached parts, inner 600 x 400 x 200 mm, on a low stand; rim 0.62 m above the floor")
def parts_bin(b):
    open_box(b, 0.62, 0.42, 0.21, 0.01, "machine_grey", z0=0.4)
    for x in (-0.25, 0.25):
        for y in (-0.15, 0.15):
            b.box((0.04, 0.04, 0.4), (x, y, 0.2), "alu_profile", name="leg")


@asset("equipment", "sorting_table", "sorting_station", "Sorting table with a raised rim and three sorting trays, 1.6 x 0.8 m, top at 0.75 m")
def sorting_table(b):
    b.box((1.6, 0.8, 0.04), (0, 0, 0.73), "stainless", name="top")
    for x in (-0.7, 0.7):
        for y in (-0.32, 0.32):
            b.box((0.05, 0.05, 0.71), (x, y, 0.355), "alu_profile", name="leg")
    for k in range(3):
        for dx, dy, sx, sy in ((0, 0.11, 0.4, 0.01), (0, -0.11, 0.4, 0.01), (0.2, 0, 0.01, 0.23), (-0.2, 0, 0.01, 0.23)):
            b.box((sx, sy, 0.06), (-0.52 + 0.52 * k + dx, 0.2 + dy, 0.78), ("blue", "green", "yellow")[k], name="tray")
    b.colliders += [((1.6, 0.8, 0.75), (0, 0, 0.375))]


@asset("equipment", "robot_pedestal_mobile", "robot_base", "Mobile pedestal for a compact arm: wheeled base with outriggers and a mounting plate 0.75 m above the floor")
def pedestal(b):
    b.box((0.7, 0.7, 0.25), (0, 0, 0.2), "machine_grey", name="base")
    b.box((0.25, 0.25, 0.45), (0, 0, 0.525), "alu_profile", name="column")
    b.box((0.3, 0.3, 0.02), (0, 0, 0.74), "steel_dark", name="plate")
    for x in (-0.3, 0.3):
        for y in (-0.3, 0.3):
            b.cyl(0.06, 0.05, (x, y, 0.06), "Y", "rubber", name="castor")
            b.cyl(0.02, 0.2, (x * 1.25, y * 1.25, 0.1), "Z", "steel_dark", name="outrigger")
    b.box((0.25, 0.4, 0.3), (-0.48, 0, 0.3), "black", name="controller")


@asset("equipment", "clearance_measurement_chamber", "measurement_station",
       "Representative measurement chamber with a roller conveyor passing through it (generic material characterisation station)")
def chamber(b):
    b.box((2.2, 2.0, 0.5), (0, 0, 2.15), "machine_grey", name="top")
    for y in (-0.85, 0.85):
        b.box((2.2, 0.3, 1.9), (0, y, 0.95), "machine_grey", name="side")
    b.box((5.0, 0.9, 0.12), (0, 0, 0.7), "steel_dark", name="conveyor_frame")
    for k in range(16):
        b.cyl(0.04, 0.8, (-2.35 + 0.313 * k, 0, 0.78), "Y", "galvanised", name="roller")
    for x in (-2.3, 2.3):
        for y in (-0.4, 0.4):
            b.box((0.06, 0.06, 0.64), (x, y, 0.32), "steel_dark", name="leg")
    b.box((0.5, 0.3, 1.4), (1.5, -1.3, 0.7), "paint_cream", name="operator_panel")
    b.colliders += [((2.2, 2.0, 0.5), (0, 0, 2.15)), ((5.0, 0.9, 0.82), (0, 0, 0.41))] + [((2.2, 0.3, 1.9), (0, y, 0.95)) for y in (-0.85, 0.85)]


@asset("equipment", "packaging_station", "packaging_station", "Container packaging station: roller bed, filling frame and lid handling gantry")
def packaging_station(b):
    b.box((3.0, 1.6, 0.3), (0, 0, 0.15), "steel_dark", name="roller_bed")
    for k in range(9):
        b.cyl(0.05, 1.5, (-1.3 + 0.325 * k, 0, 0.33), "Y", "galvanised", name="roller")
    for x in (-1.6, 1.6):
        for y in (-1.1, 1.1):
            b.box((0.1, 0.1, 3.0), (x, y, 1.5), "yellow", name="post")
    for y in (-1.1, 1.1):
        b.box((3.3, 0.1, 0.15), (0, y, 3.0), "yellow", name="beam")
    b.box((0.15, 2.3, 0.15), (0.4, 0, 3.0), "yellow", name="bridge")
    b.box((0.3, 0.3, 0.3), (0.4, 0, 2.8), "machine_grey", name="hoist")
    b.cyl(0.01, 0.8, (0.4, 0, 2.25), "Z", "black", name="chain")
    b.colliders += [((3.0, 1.6, 0.38), (0, 0, 0.19))]


# ------------------------------------------------------------------ containers
@asset("containers", "concrete_container", "heavy_container", "Representative reinforced concrete waste container with lid, 1.7 m cube")
def conc_container(b):
    b.box((1.7, 1.7, 1.5), (0, 0, 0.75), "concrete_panel", name="body")
    b.box((1.74, 1.74, 0.2), (0, 0, 1.6), "concrete_aged", name="lid")
    for x in (-0.6, 0.6):
        for y in (-0.6, 0.6):
            b.cyl(0.05, 0.06, (x, y, 1.73), "Z", "steel_dark", name="lifting_anchor")
    b.box((0.5, 0.01, 0.3), (0, -0.855, 1.0), "yellow", name="label")


@asset("containers", "iso_container_20ft_open", "transport_container", "20 ft half-height open-top container for scrap metal")
def iso20(b):
    open_box(b, 6.06, 2.44, 1.3, 0.06, "blue", z0=0.15)
    for x in (-2.9, 2.9):
        for y in (-1.15, 1.15):
            b.box((0.16, 0.16, 1.5), (x, y, 0.75), "steel_dark", name="corner_post")
    for k in range(9):
        b.box((0.04, 0.02, 1.1), (-2.4 + 0.6 * k, -1.23, 0.85), "blue", name="rib")
        b.box((0.04, 0.02, 1.1), (-2.4 + 0.6 * k, 1.23, 0.85), "blue", name="rib")


@asset("containers", "big_bag", "flexible_container", "Flexible bulk bag, about 0.9 m cube, filled")
def big_bag(b):
    b.box((0.9, 0.9, 0.85), (0, 0, 0.425), "sheeting", name="bag")
    b.box((0.75, 0.75, 0.12), (0, 0, 0.9), "sheeting", name="top")
    for x in (-0.4, 0.4):
        for y in (-0.4, 0.4):
            b.box((0.05, 0.05, 0.25), (x, y, 1.0), "blue", name="loop")


@asset("containers", "sorting_tray_small", "sorting_tray", "Small open tray for sorted parts, inner 400 x 300 x 120 mm")
def tray(b):
    open_box(b, 0.42, 0.32, 0.13, 0.008, "green")


# ------------------------------------------------------------------ robots and transport (generic static display models, not products)
@asset("robots", "compact_arm_7axis", "compact_manipulator",
       "Generic compact 7-axis arm of the 0.7 m reach, 3.5 kg payload class (static display model, not a product), base at the origin")
def compact_arm(b):
    b.cyl(0.063, 0.13, (0, 0, 0.065), "Z", "white", name="base")
    b.cyl(0.055, 0.14, (0, 0, 0.2), "Z", "white", name="link1")
    b.cyl(0.055, 0.13, (0, 0, 0.267), "Y", "steel_dark", name="joint2")
    b.cyl(0.045, 0.29, (0.05, 0, 0.4), "Z", "white", rot=(0, 20, 0), name="link2")
    b.cyl(0.05, 0.12, (0.1, 0, 0.54), "Y", "steel_dark", name="joint4")
    b.cyl(0.04, 0.3, (0.23, 0, 0.6), "X", "white", rot=(0, -22, 0), name="link3")
    b.cyl(0.042, 0.1, (0.37, 0, 0.655), "Y", "steel_dark", name="joint6")
    b.cyl(0.035, 0.1, (0.41, 0, 0.6), "Z", "white", name="wrist")
    b.box((0.08, 0.06, 0.05), (0.41, 0, 0.525), "black", name="gripper")
    for y in (-0.03, 0.03):
        b.box((0.015, 0.01, 0.06), (0.41, y, 0.47), "black", name="finger")


@asset("robots", "mobile_manipulator_tracked", "mobile_manipulator",
       "Generic tracked carrier with a compact arm, camera mast and tool tray (static display model)")
def tracked_manip(b):
    for y in (-0.38, 0.38):
        b.box((1.3, 0.2, 0.32), (0, y, 0.16), "rubber", name="track")
    b.box((1.1, 0.56, 0.28), (0, 0, 0.3), "yellow", name="chassis")
    b.box((0.4, 0.4, 0.25), (0.25, 0, 0.565), "machine_grey", name="turret")
    b.cyl(0.06, 0.4, (0.3, 0, 0.88), "Z", "white", rot=(0, 18, 0), name="arm_link")
    b.cyl(0.05, 0.45, (0.55, 0, 1.08), "X", "white", rot=(0, -12, 0), name="arm_link")
    b.box((0.09, 0.07, 0.14), (0.78, 0, 1.0), "black", name="tool")
    b.cyl(0.02, 0.8, (-0.4, 0.15, 0.85), "Z", "black", name="mast")
    b.box((0.12, 0.16, 0.1), (-0.4, 0.15, 1.3), "black", name="camera")
    b.box((0.35, 0.4, 0.08), (-0.3, -0.05, 0.48), "machine_grey", name="tool_tray")


@asset("robots", "demolition_machine_tracked", "demolition_machine",
       "Generic remote-controlled tracked demolition machine with a three-part arm and a hydraulic shear (static display model)")
def demolition(b):
    for y in (-0.55, 0.55):
        b.box((1.9, 0.3, 0.45), (0, y, 0.225), "rubber", name="track")
    b.box((1.7, 0.85, 0.5), (0, 0, 0.55), "yellow", name="chassis")
    for x in (-1.0, 1.0):
        for y in (-0.9, 0.9):
            b.box((0.7, 0.1, 0.1), (x * 1.1, y * 0.85, 0.25), "steel_dark", rot=(0, 0, 35 if x * y > 0 else -35), name="outrigger")
            b.box((0.25, 0.25, 0.04), (x * 1.38, y * 1.05, 0.02), "steel_dark", name="pad")
    b.cyl(0.4, 0.25, (0.2, 0, 0.92), "Z", "steel_dark", name="slew_ring")
    b.box((0.9, 0.7, 0.6), (-0.2, 0, 1.3), "yellow", name="power_pack")
    b.box((1.7, 0.22, 0.26), (0.9, 0, 1.75), "yellow", rot=(0, -48, 0), name="boom")
    b.box((1.6, 0.2, 0.22), (2.1, 0, 2.3), "yellow", rot=(0, 10, 0), name="stick")
    b.box((1.0, 0.18, 0.2), (3.1, 0, 1.85), "yellow", rot=(0, 55, 0), name="tool_arm")
    b.box((0.5, 0.25, 0.45), (3.45, 0, 1.3), "steel_dark", name="shear_body")
    for dz in (-0.12, 0.12):
        b.box((0.5, 0.08, 0.08), (3.75, 0, 1.2 + dz), "steel", rot=(0, 20 if dz > 0 else -20, 0), name="shear_jaw")
    b.cyl(0.06, 1.1, (1.2, 0.18, 1.55), "X", "stainless", rot=(0, -35, 0), name="cylinder")


@asset("robots", "rail_mounted_manipulator", "rail_manipulator",
       "Generic manipulator on a temporary floor rail, 8 m travel along X, with carriage, column and arm (static display model)")
def rail_manip(b):
    for y in (-0.35, 0.35):
        b.box((8.0, 0.08, 0.1), (0, y, 0.05), "steel_dark", name="rail")
    for k in range(9):
        b.box((0.15, 1.0, 0.04), (-4.0 + k, 0, 0.02), "galvanised", name="tie")
    b.box((1.2, 0.9, 0.35), (-1.0, 0, 0.3), "orange", name="carriage")
    b.cyl(0.25, 1.6, (-1.0, 0, 1.25), "Z", "machine_grey", name="column")
    b.cyl(0.2, 0.5, (-1.0, 0, 2.1), "Y", "orange", name="shoulder")
    b.box((1.5, 0.2, 0.22), (-0.35, 0, 2.45), "orange", rot=(0, -28, 0), name="upper_arm")
    b.cyl(0.15, 0.4, (0.3, 0, 2.8), "Y", "orange", name="elbow")
    b.box((1.4, 0.16, 0.18), (0.95, 0, 2.5), "orange", rot=(0, 25, 0), name="forearm")
    b.box((0.2, 0.2, 0.35), (1.6, 0, 2.05), "steel_dark", name="tool")
    b.cyl(0.1, 0.02, (1.6, 0, 1.86), "Y", "stainless", name="saw_blade")
    b.box((7.6, 0.12, 0.06), (0, 0.6, 0.03), "black", name="cable_chain")
    b.colliders += [((8.0, 1.0, 0.1), (0, 0, 0.05)), ((1.2, 0.9, 2.2), (-1.0, 0, 1.1))]


@asset("robots", "heavy_manipulator_skid", "heavy_manipulator",
       "Generic heavy-duty arm on a transportable skid with lifting eyes and its control cabinet (static display model, introduced for dismantling)")
def heavy_skid(b):
    b.box((3.0, 2.0, 0.25), (0, 0, 0.125), "steel_dark", name="skid")
    for x in (-1.4, 1.4):
        for y in (-0.9, 0.9):
            b.cyl(0.06, 0.12, (x, y, 0.31), "Z", "yellow", name="lifting_eye")
    b.cyl(0.42, 0.5, (0.3, 0, 0.5), "Z", "steel_dark", name="base")
    b.cyl(0.32, 0.7, (0.3, 0, 1.0), "Y", "orange", name="shoulder")
    b.box((0.3, 0.26, 1.7), (0.55, 0, 1.8), "orange", rot=(0, 18, 0), name="upper_arm")
    b.cyl(0.24, 0.55, (0.82, 0, 2.6), "Y", "orange", name="elbow")
    b.box((1.7, 0.22, 0.24), (1.6, 0, 2.45), "orange", rot=(0, 12, 0), name="forearm")
    b.cyl(0.14, 0.35, (2.4, 0, 2.2), "Y", "steel_dark", name="wrist")
    b.box((0.3, 0.3, 0.45), (2.45, 0, 1.9), "steel_dark", name="tool")
    b.box((0.7, 0.6, 1.5), (-1.0, 0.5, 1.0), "machine_grey", name="control_cabinet")
    b.cyl(0.3, 0.4, (-1.0, -0.5, 0.55), "Y", "black", name="cable_reel")
    b.colliders += [((3.0, 2.0, 0.25), (0, 0, 0.125)), ((1.0, 1.0, 2.6), (0.4, 0, 1.4))]


@asset("robots", "bridge_power_manipulator", "remote_handling_manipulator",
       "Generic telescopic-mast manipulator hanging from a trolley beam, for work inside a pit; origin at the beam, arm 7 m below (static display model)")
def power_manip(b):
    b.box((7.0, 0.5, 0.5), (0, 0, 0), "crane_yellow", name="beam")
    b.box((1.2, 1.0, 0.6), (0, 0, 0.1), "machine_grey", name="trolley")
    b.cyl(0.28, 3.0, (0, 0, -1.7), "Z", "stainless", name="mast_outer")
    b.cyl(0.2, 3.0, (0, 0, -4.4), "Z", "stainless", name="mast_inner")
    b.cyl(0.22, 0.4, (0, 0, -6.0), "Y", "orange", name="shoulder")
    b.box((1.0, 0.16, 0.18), (0.45, 0, -6.3), "orange", rot=(0, 35, 0), name="arm")
    b.box((0.7, 0.14, 0.14), (1.1, 0, -6.75), "orange", rot=(0, 15, 0), name="forearm")
    b.box((0.2, 0.2, 0.3), (1.45, 0, -7.0), "steel_dark", name="tool")


@asset("robots", "transport_platform_heavy", "mobile_transport_platform", "Generic low-bed mobile transport platform for containers, 3 x 2 m (static display model)")
def platform_heavy(b):
    b.box((3.0, 2.0, 0.35), (0, 0, 0.35), "yellow", name="deck")
    for x in (-1.1, 0, 1.1):
        for y in (-0.85, 0.85):
            b.cyl(0.18, 0.25, (x, y, 0.18), "Y", "rubber", name="wheel")
    b.box((0.2, 1.6, 0.25), (1.55, 0, 0.45), "black", name="bumper")
    b.cyl(0.05, 0.12, (1.3, 0.8, 0.6), "Z", "orange", name="beacon")
    b.colliders += [((3.0, 2.0, 0.53), (0, 0, 0.265))]


@asset("robots", "spmt_transporter", "heavy_transporter", "Generic self-propelled modular transporter, 14 m, with power pack (static display model)")
def spmt(b):
    b.box((14.0, 3.0, 0.5), (0, 0, 1.15), "machine_grey", name="deck")
    for k in range(8):
        for y in (-1.1, 1.1):
            b.cyl(0.4, 0.5, (-6.1 + 1.74 * k, y, 0.4), "Y", "rubber", name="wheel")
            b.box((0.3, 0.3, 0.5), (-6.1 + 1.74 * k, y, 0.75), "steel_dark", name="bogie")
    b.box((2.2, 2.6, 1.3), (8.1, 0, 1.25), "yellow", name="power_pack")
    b.colliders += [((14.0, 3.0, 1.4), (0, 0, 0.7))]


@asset("robots", "rail_flat_wagon", "rail_wagon", "Generic flat rail wagon, 12 m (static display model)")
def wagon(b):
    b.box((12.0, 2.8, 0.3), (0, 0, 1.15), "rust", name="deck")
    for x in (-4.2, 4.2):
        b.box((2.4, 2.0, 0.5), (x, 0, 0.75), "steel_dark", name="bogie")
        for dx in (-0.8, 0.8):
            for y in (-0.75, 0.75):
                b.cyl(0.45, 0.14, (x + dx, y, 0.45), "Y", "steel_dark", name="wheel")
    for x in (-6.1, 6.1):
        for y in (-0.9, 0.9):
            b.cyl(0.2, 0.3, (x, y, 1.1), "X", "steel_dark", name="buffer")
    b.colliders += [((12.0, 2.8, 1.3), (0, 0, 0.65))]


# ------------------------------------------------------------------ architecture: older power plant
@many("architecture", "rail_track", "Rail track section along X: two rails on sleepers",
      {"rail_track_12m": dict(l=12.0)})
def track(b, l):
    for y in (-0.7175, 0.7175):
        b.box((l, 0.07, 0.15), (0, y, 0.16), "steel_dark", name="rail")
    for k in range(int(l / 0.6)):
        b.box((0.24, 2.4, 0.1), (-l / 2 + 0.3 + 0.6 * k, 0, 0.05), "concrete_aged", name="sleeper")


@asset("architecture", "roof_monitor_12m", "roof_monitor", "Glazed roof monitor (lantern), 12 m along X, 4 m wide, sits on the roof")
def monitor(b):
    b.box((12.0, 4.0, 0.2), (0, 0, 2.1), "bitumen", name="top")
    for y in (-1.95, 1.95):
        b.box((12.0, 0.08, 1.4), (0, y, 1.3), "glass_block", name="glazing")
        b.box((12.0, 0.12, 0.6), (0, y, 0.3), "concrete_panel", name="upstand")
    for x in (-6.0, -2.0, 2.0, 6.0):
        b.box((0.15, 4.0, 2.0), (x, 0, 1.0), "concrete_panel", name="frame")


@many("architecture", "window_grid", "Steel-framed industrial window with glazing bars, in a wall plane along X; origin at the sill centre",
      {"window_grid_5x3": dict(w=5.0, h=3.0), "window_grid_5x6": dict(w=5.0, h=6.0), "window_grid_2x2": dict(w=2.0, h=2.0)})
def window_grid(b, w, h):
    b.box((w, 0.06, h), (0, 0, h / 2), "glass_block", name="glazing")
    nx, nz = int(w / 1.0), int(h / 1.0)
    for i in range(nx + 1):
        b.box((0.05, 0.1, h), (-w / 2 + i * w / nx, 0, h / 2), "machine_green", name="mullion")
    for j in range(nz + 1):
        b.box((w, 0.1, 0.05), (0, 0, j * h / nz), "machine_green", name="transom")


@asset("architecture", "door_shielded", "shielded_door", "Heavy steel door with handwheel in a thick frame; in a wall plane along X, origin at floor centre")
def door_shielded(b):
    b.box((1.9, 0.5, 0.25), (0, 0, 2.35), "concrete_heavy", name="lintel")
    for x in (-0.85, 0.85):
        b.box((0.2, 0.5, 2.25), (x, 0, 1.125), "machine_grey", name="frame")
    b.box((1.5, 0.22, 2.2), (0, -0.05, 1.1), "machine_green", name="leaf")
    b.cyl(0.22, 0.04, (0.2, -0.19, 1.15), "Y", "red", name="handwheel")
    for z in (0.5, 1.8):
        b.box((0.3, 0.1, 0.12), (-0.72, -0.2, z), "steel_dark", name="hinge")
    b.box((0.5, 0.02, 0.35), (0, -0.17, 1.75), "yellow", name="sign")


@asset("architecture", "gate_transport_6x6", "transport_gate", "Large steel transport gate, two leaves standing open; in a wall plane along X, origin at floor centre")
def gate(b):
    for x, r in ((-3.1, 80), (3.1, -80)):
        b.box((3.0, 0.15, 6.0), (x + (-0.4 if x < 0 else 0.4), -1.5, 3.0), "machine_green", rot=(0, 0, r), name="leaf")
    b.box((6.6, 0.5, 0.4), (0, 0, 6.2), "concrete_heavy", name="lintel")


@many("architecture", "column_concrete_large", "Large reinforced concrete column with a crane corbel",
      {"column_concrete_h20": dict(h=20.0), "column_concrete_h26": dict(h=26.0), "column_concrete_h10": dict(h=10.0)})
def column_large(b, h):
    b.box((0.9, 0.9, h), (0, 0, h / 2), "concrete_aged")
    if h > 12:
        b.box((0.9, 1.6, 0.8), (0, 0.35, h - 9.4), "concrete_aged", name="corbel")


@many("architecture", "roof_girder", "Precast concrete roof girder spanning along Y, origin at mid-span soffit",
      {"roof_girder_span30": dict(span=30.0), "roof_girder_span36": dict(span=36.0)})
def roof_girder(b, span):
    b.box((0.5, span, 0.4), (0, 0, 0.2), "concrete_aged", name="bottom_flange")
    b.box((0.18, span, 1.5), (0, 0, 1.15), "concrete_aged", name="web")
    b.box((0.6, span, 0.25), (0, 0, 2.0), "concrete_aged", name="top_flange")
    for k in range(int(span / 3)):
        b.box((0.3, 0.2, 1.5), (0, -span / 2 + 1.5 + 3 * k, 1.15), "concrete_aged", name="stiffener")


@asset("architecture", "crane_runway_girder_12m", "crane_rail", "Heavy crane runway girder with rail, 12 m along X")
def runway(b):
    b.box((12.0, 0.7, 1.4), (0, 0, 0.7), "concrete_aged", name="girder")
    b.box((12.0, 0.12, 0.15), (0, 0, 1.475), "steel_dark", name="rail")


@asset("architecture", "ventilation_stack", "ventilation_stack", "Representative ventilation stack, 80 m, with banding, platforms and a ladder (synthetic)")
def stack(b):
    n, H = 10, 80.0
    for k in range(n):
        r = 3.2 - 1.3 * (k + 0.5) / n
        b.cyl(r, H / n, (0, 0, H / n * (k + 0.5)), "Z", "stack_red" if (k >= 4 and k % 2 == 0) else ("white" if k >= 4 else "concrete_aged"), name="shaft")
    for z in (30.0, 55.0, 77.0):
        r = 3.2 - 1.3 * z / H
        b.cyl(r + 0.9, 0.12, (0, 0, z), "Z", "galvanised", name="platform")
        b.cyl(r + 0.9, 0.05, (0, 0, z + 1.1), "Z", "galvanised", name="rail")
    b.box((0.5, 0.08, 76.0), (0, -2.85, 39.0), "galvanised", rot=(-0.95, 0, 0), name="ladder")
    b.cyl(3.6, 0.6, (0, 0, 0.3), "Z", "concrete_heavy", name="base")
    b.colliders += [((6.4, 6.4, 80.0), (0, 0, 40.0))]


@asset("architecture", "footbridge_enclosed_12m", "footbridge", "Enclosed elevated walkway section, 12 m along X, floor 6 m above the ground, on two trestles")
def footbridge(b):
    b.box((12.0, 2.6, 0.3), (0, 0, 6.0), "concrete_panel", name="floor")
    b.box((12.0, 2.6, 0.2), (0, 0, 8.7), "bitumen", name="roof")
    for y in (-1.25, 1.25):
        b.box((12.0, 0.1, 1.0), (0, y, 6.6), "concrete_panel", name="parapet")
        b.box((12.0, 0.06, 1.5), (0, y, 7.85), "glass_block", name="glazing")
    for x in (-5.0, 5.0):
        for y in (-1.0, 1.0):
            b.box((0.4, 0.4, 5.85), (x, y, 2.925), "concrete_aged", name="trestle_leg")
        b.box((0.5, 2.6, 0.5), (x, 0, 5.6), "concrete_aged", name="trestle_head")


@asset("architecture", "pendant_lamp_old", "light_fitting", "Period enamel pendant luminaire (geometry only)")
def pendant(b):
    b.cyl(0.01, 1.0, (0, 0, 0.5), "Z", "black", name="rod")
    b.cone(0.35, 0.25, (0, 0, -0.1), "Z", "machine_green", name="shade")
    b.sphere(0.1, (0, 0, -0.2), "lamp", name="bulb")


@asset("architecture", "wall_stripe_marker", "wall_sign", "Wall-mounted area sign board")
def wall_sign(b):
    b.box((1.2, 0.03, 0.8), (0, 0, 2.2), "white", name="board")
    b.box((1.2, 0.032, 0.15), (0, 0, 2.5), "blue", name="header")


@asset("architecture", "floor_hatch_frame", "floor_hatch", "Steel-framed floor opening with removable guard rail, 4 x 3 m")
def hatch(b):
    for y in (-1.5, 1.5):
        b.box((4.0, 0.15, 0.1), (0, y, 0.05), "yellow", name="curb")
        b.box((4.0, 0.04, 0.04), (0, y, 1.05), "yellow", name="rail")
    for x in (-2.0, 2.0):
        b.box((0.15, 3.0, 0.1), (x, 0, 0.05), "yellow", name="curb")
        b.box((0.04, 3.0, 0.04), (x, 0, 1.05), "yellow", name="rail")
        for y in (-1.5, 1.5):
            b.box((0.04, 0.04, 1.05), (x, y, 0.525), "yellow", name="post")


many("architecture", "stair", "Straight steel stair flight rising along +X from the origin, with handrails", {"stair_h7": dict(h=7.0)})(stair)


@asset("architecture", "turbine_pedestal", "turbine_foundation",
       "Reinforced concrete turbine foundation table: deck 31 x 10 m with its top 7 m above the floor, on columns, long axis along X")
def pedestal_table(b):
    b.box((31.0, 10.0, 1.2), (0, 0, 6.4), "concrete_aged", name="deck")
    for x in (-14.5, -7.6, 2.6, 8.5, 14.5):
        for y in (-4.3, 4.3):
            b.box((1.2, 1.2, 5.8), (x, y, 2.9), "concrete_aged", name="column")
    for y in (-4.95, 4.95):
        b.box((31.0, 0.06, 0.06), (0, y, 8.1), "yellow", name="handrail")
        for k in range(11):
            b.box((0.06, 0.06, 1.1), (-15.0 + 3.0 * k, y, 7.55), "yellow", name="post")
    b.colliders += [((31.0, 10.0, 1.2), (0, 0, 6.4))] + [((1.2, 1.2, 5.8), (x, y, 2.9)) for x in (-14.5, -7.6, 2.6, 8.5, 14.5) for y in (-4.3, 4.3)]

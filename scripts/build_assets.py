"""Build the REHEARSE asset library: procedural, original, generic industrial models.

    python scripts/build_assets.py          -> assets/<category>/<name>.usda, assets/catalog.json

Every model here is generated from primitives by this script. Nothing is copied
from a third party, so the whole library can be published with the repository.
Each asset carries one box collider (purpose "guide") for coarse static collision.
"""
from __future__ import annotations

import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, UsdGeom, UsdPhysics
from usdkit import ROOT, Builder, new_stage, set_meta

REG = []


def asset(category, name, asset_type, desc):
    def deco(fn):
        REG.append((category, name, asset_type, desc, fn))
        return fn
    return deco


def many(category, asset_type, desc, variants):
    """Register one builder for several named dimension variants."""
    def deco(fn):
        for name, kw in variants.items():
            REG.append((category, name, asset_type, desc, (lambda b, kw=kw: fn(b, **kw))))
        return fn
    return deco


DN = {50: 0.030, 80: 0.045, 100: 0.057, 150: 0.084, 200: 0.110, 300: 0.162}      # nominal size -> outer radius, m

# ------------------------------------------------------------------ components: pipework
@many("components", "steel_pipe", "Straight steel pipe, axis along +X from the origin",
      {f"pipe_dn{d}_l{int(l*10):02d}": dict(r=r, l=l) for d, r in DN.items() for l in (1.0, 2.0, 3.0, 6.0)})
def pipe(b, r, l):
    b.cyl(r, l, (l / 2, 0, 0), "X", "steel")


@many("components", "insulated_pipe", "Insulated pipe with cladding, axis along +X",
      {f"pipe_insulated_dn{d}_l{int(l*10):02d}": dict(r=DN[d], l=l) for d in (100, 200, 300) for l in (3.0, 6.0)})
def pipe_ins(b, r, l):
    b.cyl(r + 0.05, l, (l / 2, 0, 0), "X", "insulation")
    for x in (0.02, l / 2, l - 0.02):
        b.cyl(r + 0.055, 0.03, (x, 0, 0), "X", "galvanised")


@many("components", "pipe_elbow", "90 degree pipe bend, from +X to +Y",
      {f"elbow_dn{d}": dict(r=r) for d, r in DN.items()})
def elbow(b, r):
    b.elbow(r, 3.0 * r, 90.0, "steel")


@many("components", "pipe_tee", "Pipe tee, run along X, branch along +Y",
      {f"tee_dn{d}": dict(r=r) for d, r in DN.items()})
def tee(b, r):
    b.cyl(r, 6 * r, (0, 0, 0), "X", "steel")
    b.cyl(r, 3 * r, (0, 1.5 * r, 0), "Y", "steel")


@many("components", "flange_pair", "Bolted flange pair on a pipe along X",
      {f"flange_dn{d}": dict(r=r) for d, r in DN.items()})
def flange(b, r):
    for x in (-0.012, 0.012):
        b.cyl(r * 1.75, 0.022, (x, 0, 0), "X", "steel_dark")
    for k in range(8):
        a = 2 * math.pi * k / 8
        b.cyl(0.008 + r * 0.05, 0.075, (0, 1.45 * r * math.cos(a), 1.45 * r * math.sin(a)), "X", "galvanised", name="bolt")


@many("components", "gate_valve", "Gate valve with handwheel, flow along X",
      {f"valve_gate_dn{d}": dict(r=DN[d]) for d in (80, 100, 150, 200, 300)})
def gate_valve(b, r):
    b.cyl(r * 1.1, 5 * r, (0, 0, 0), "X", "blue")
    for x in (-2.5 * r, 2.5 * r):
        b.cyl(r * 1.75, 0.03, (x, 0, 0), "X", "steel_dark")
    b.box((2.2 * r, 2.2 * r, 3.0 * r), (0, 0, 2.0 * r), "blue")
    b.cyl(0.02 + 0.1 * r, 4 * r, (0, 0, 5.2 * r), "Z", "stainless")
    b.cyl(2.4 * r, 0.03, (0, 0, 7.2 * r), "Z", "red", name="handwheel")


@many("components", "ball_valve", "Ball valve with lever, flow along X",
      {f"valve_ball_dn{d}": dict(r=DN[d]) for d in (50, 80, 100)})
def ball_valve(b, r):
    b.sphere(1.6 * r, (0, 0, 0), "steel_dark")
    b.cyl(r, 5 * r, (0, 0, 0), "X", "steel_dark")
    b.box((6 * r, 0.03, 0.012), (1.5 * r, 0, 2.1 * r), "yellow", name="lever")


@many("components", "pipe_support", "Floor-standing pipe support with saddle",
      {f"pipe_support_h{int(h*10):02d}": dict(h=h) for h in (0.5, 1.0, 2.0, 3.0)})
def pipe_support(b, h):
    b.box((0.30, 0.30, 0.015), (0, 0, 0.0075), "steel_dark")
    b.box((0.10, 0.10, h - 0.04), (0, 0, h / 2), "galvanised")
    b.box((0.12, 0.45, 0.04), (0, 0, h - 0.02), "galvanised")


@many("components", "pipe_rack_frame", "Pipe rack portal frame with tiers every metre; pipes lie on the tiers, rack runs along X",
      {"pipe_rack_frame_w5_t3": dict(w=5.0, tiers=3), "pipe_rack_frame_w5_t4": dict(w=5.0, tiers=4), "pipe_rack_frame_w5_t2": dict(w=5.0, tiers=2)})
def rack_frame(b, w, tiers):
    h = tiers + 0.0
    for y in (-w / 2, w / 2):
        b.box((0.16, 0.16, h), (0, y, h / 2), "steel_dark", name="post")
        b.box((0.4, 0.4, 0.02), (0, y, 0.01), "steel_dark", name="base_plate")
    for k in range(tiers):
        b.box((0.12, w, 0.14), (0, 0, k + 1.0 - 0.07), "steel_dark", name="tier")


@asset("components", "pipe_hanger", "pipe_hanger", "Rod hanger with clamp, hangs 1 m below its origin")
def pipe_hanger(b):
    b.cyl(0.008, 1.0, (0, 0, -0.5), "Z", "galvanised")
    b.box((0.05, 0.36, 0.02), (0, 0, -1.0), "galvanised")


@many("components", "structural_beam", "I-section steel beam, axis along +X from the origin",
      {f"beam_i{h}_l{int(l)}": dict(h=h / 1000.0, l=l) for h in (200, 300, 450) for l in (3.0, 6.0, 12.0)})
def ibeam(b, h, l):
    w, tf, tw = h * 0.5, h * 0.06, h * 0.035
    b.box((l, w, tf), (l / 2, 0, h / 2 - tf / 2), "steel_dark")
    b.box((l, w, tf), (l / 2, 0, -h / 2 + tf / 2), "steel_dark")
    b.box((l, tw, h - 2 * tf), (l / 2, 0, 0), "steel_dark")


@many("components", "hollow_section", "Square hollow steel section, axis along +X",
      {f"hollow_{int(s*1000)}_l{int(l)}": dict(s=s, l=l) for s in (0.08, 0.15) for l in (3.0, 6.0)})
def hollow(b, s, l):
    b.box((l, s, s), (l / 2, 0, 0), "steel")


@many("components", "steel_plate", "Flat steel plate lying on the floor",
      {f"plate_{int(a*10):02d}x{int(c*10):02d}": dict(a=a, c=c) for a, c in ((1.0, 0.5), (2.0, 1.0), (3.0, 1.5))})
def plate(b, a, c):
    b.box((a, c, 0.012), (0, 0, 0.006), "steel")


@many("components", "cladding_panel", "Profiled cladding panel, standing",
      {"panel_cladding_2x1": dict(w=2.0, h=1.0), "panel_cladding_3x1": dict(w=3.0, h=1.0)})
def panel(b, w, h):
    b.box((w, 0.04, h), (0, 0, h / 2), "galvanised")
    for k in range(int(w / 0.25)):
        b.box((0.06, 0.02, h), (-w / 2 + 0.125 + 0.25 * k, 0.03, h / 2), "galvanised", name="rib")


@many("components", "ventilation_duct", "Rectangular ventilation duct, axis along +X from the origin",
      {f"duct_{int(w*100)}x{int(h*100)}_l{int(l)}": dict(w=w, h=h, l=l) for w, h in ((0.6, 0.4), (1.0, 0.6)) for l in (2.0, 4.0)})
def duct(b, w, h, l):
    b.box((l, w, h), (l / 2, 0, 0), "galvanised")
    for x in (0.02, l - 0.02):
        b.box((0.04, w + 0.06, h + 0.06), (x, 0, 0), "galvanised", name="joint")


@many("components", "duct_elbow", "Rectangular duct elbow, from +X to +Y",
      {"duct_elbow_60x40": dict(w=0.6, h=0.4), "duct_elbow_100x60": dict(w=1.0, h=0.6)})
def duct_elbow(b, w, h):
    b.box((w, w, h), (w / 2, 0, 0), "galvanised")
    b.box((w, w, h), (w / 2, w, 0), "galvanised")


@asset("components", "duct_grille", "duct_grille", "Supply grille below a duct")
def grille(b):
    b.box((0.6, 0.6, 0.05), (0, 0, 0), "white")
    for k in range(5):
        b.box((0.56, 0.02, 0.06), (0, -0.24 + 0.12 * k, 0), "galvanised", name="vane")


@many("components", "cable_tray", "Cable tray with cables, axis along +X from the origin",
      {"cable_tray_30_l3": dict(w=0.3, l=3.0), "cable_tray_60_l3": dict(w=0.6, l=3.0)})
def cable_tray(b, w, l):
    b.box((l, w, 0.006), (l / 2, 0, 0), "galvanised")
    for y in (-w / 2, w / 2):
        b.box((l, 0.006, 0.08), (l / 2, y, 0.04), "galvanised")
    n = int(w / 0.06)
    for k in range(n):
        b.cyl(0.018, l, (l / 2, -w / 2 + 0.04 + k * (w - 0.08) / max(1, n - 1), 0.025), "X",
              ("black", "rubber", "blue", "orange")[k % 4], name="cable")


@asset("components", "cable_tray_bracket", "tray_bracket", "Wall or ceiling bracket for trays")
def tray_bracket(b):
    b.box((0.05, 0.7, 0.05), (0, 0, 0), "galvanised")
    b.cyl(0.008, 0.8, (0, 0.3, 0.4), "Z", "galvanised")
    b.cyl(0.008, 0.8, (0, -0.3, 0.4), "Z", "galvanised")


@many("components", "cut_tube", "Cut tube segment of graspable size (WISEPACK part class), axis along +X, centred",
      {f"tube_cut_d{int(d*1000)}_l{int(l*1000)}": dict(d=d, l=l) for d, l in ((0.04, 0.15), (0.05, 0.15), (0.05, 0.20), (0.06, 0.25), (0.07, 0.25))})
def cut_tube(b, d, l):
    b.cyl(d / 2, l, (0, 0, 0), "X", "stainless")


@many("components", "cut_plate", "Cut sheet-metal piece, centred",
      {"plate_cut_30x20": dict(a=0.3, c=0.2), "plate_cut_50x30": dict(a=0.5, c=0.3)})
def cut_plate(b, a, c):
    b.box((a, c, 0.006), (0, 0, 0), "steel")


@asset("components", "bolt_box", "small_parts_box", "Open box with small parts")
def bolt_box(b):
    b.box((0.4, 0.3, 0.02), (0, 0, 0.01), "blue")
    for x, y, sx, sy in ((0.19, 0, 0.02, 0.3), (-0.19, 0, 0.02, 0.3), (0, 0.14, 0.4, 0.02), (0, -0.14, 0.4, 0.02)):
        b.box((sx, sy, 0.15), (x, y, 0.085), "blue")
    b.box((0.34, 0.24, 0.06), (0, 0, 0.05), "steel_dark", name="parts")


# ------------------------------------------------------------------ equipment
@many("equipment", "vertical_tank", "Vertical cylindrical tank on legs",
      {"tank_vertical_d15_h3": dict(r=0.75, h=3.0), "tank_vertical_d25_h5": dict(r=1.25, h=5.0), "tank_vertical_d35_h7": dict(r=1.75, h=7.0)})
def vtank(b, r, h):
    leg = 0.6
    b.cyl(r, h, (0, 0, leg + h / 2), "Z", "stainless")
    b.sphere(r, (0, 0, leg + h), "stainless", scale=(1, 1, 0.35))
    b.sphere(r, (0, 0, leg), "stainless", scale=(1, 1, 0.35))
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        b.box((0.12, 0.12, leg + 0.3), (0.85 * r * math.cos(a), 0.85 * r * math.sin(a), (leg + 0.3) / 2), "steel_dark", name="leg")
    b.cyl(0.25, 0.25, (0, 0, leg + h + 0.38 * r), "Z", "steel_dark", name="manway")
    b.cyl(0.08, 0.5, (r + 0.2, 0, leg + 0.5), "X", "steel", name="nozzle")
    for k in range(3):
        b.cyl(r + 0.012, 0.05, (0, 0, leg + h * (k + 1) / 4), "Z", "steel_dark", name="band")


@many("equipment", "horizontal_tank", "Horizontal cylindrical vessel on saddles, axis along X",
      {"tank_horizontal_d12_l4": dict(r=0.6, l=4.0), "tank_horizontal_d20_l6": dict(r=1.0, l=6.0)})
def htank(b, r, l):
    z = r + 0.5
    b.cyl(r, l, (0, 0, z), "X", "white")
    for x in (-l / 2, l / 2):
        b.sphere(r, (x, 0, z), "white", scale=(0.4, 1, 1))
    for x in (-l / 3, l / 3):
        b.box((0.25, 1.6 * r, 0.5 + 0.3 * r), (x, 0, (0.5 + 0.3 * r) / 2), "steel_dark", name="saddle")
    b.cyl(0.22, 0.3, (0, 0, z + r + 0.1), "Z", "steel_dark", name="manway")
    b.cyl(0.07, 0.4, (l / 4, 0, z + r + 0.15), "Z", "steel", name="nozzle")


@many("equipment", "heat_exchanger", "Shell-and-tube heat exchanger, axis along X",
      {"heat_exchanger_l3": dict(l=3.0, r=0.35), "heat_exchanger_l5": dict(l=5.0, r=0.5)})
def hx(b, l, r):
    z = r + 0.6
    b.cyl(r, l, (0, 0, z), "X", "green")
    for x in (-l / 2 - 0.15, l / 2 + 0.15):
        b.cyl(r * 1.05, 0.3, (x, 0, z), "X", "steel_dark", name="head")
    for x in (-l / 2, l / 2):
        b.cyl(r * 1.3, 0.05, (x, 0, z), "X", "steel_dark", name="flange")
    for x in (-l / 3, l / 3):
        b.box((0.2, 1.4 * r, 0.6), (x, 0, 0.3), "steel_dark", name="saddle")
        b.cyl(0.09, 0.35, (x, 0, z + r + 0.15), "Z", "steel", name="nozzle")


@many("equipment", "pump_unit", "Centrifugal pump with motor on a base frame",
      {"pump_unit_small": dict(s=0.7), "pump_unit_large": dict(s=1.2)})
def pump(b, s):
    b.box((1.6 * s, 0.6 * s, 0.12 * s), (0, 0, 0.06 * s), "steel_dark")
    b.cyl(0.22 * s, 0.7 * s, (0.4 * s, 0, 0.38 * s), "X", "blue", name="motor")
    for k in range(6):
        b.cyl(0.235 * s, 0.02 * s, (0.15 * s + 0.1 * s * k, 0, 0.38 * s), "X", "blue", name="fin")
    b.cyl(0.28 * s, 0.22 * s, (-0.35 * s, 0, 0.40 * s), "X", "green", name="casing")
    b.cyl(0.09 * s, 0.4 * s, (-0.35 * s, 0, 0.80 * s), "Z", "green", name="discharge")
    b.cyl(0.10 * s, 0.3 * s, (-0.62 * s, 0, 0.40 * s), "X", "green", name="suction")
    b.cyl(0.06 * s, 0.25 * s, (-0.08 * s, 0, 0.38 * s), "X", "orange", name="coupling_guard")


@asset("equipment", "fan_unit", "fan_unit", "Centrifugal fan with motor and duct outlet")
def fan(b):
    b.box((1.8, 1.2, 0.15), (0, 0, 0.075), "steel_dark")
    b.cyl(0.7, 0.5, (-0.2, 0, 0.9), "Y", "galvanised", name="scroll")
    b.box((0.7, 0.5, 0.6), (-0.2, 0, 1.75), "galvanised", name="outlet")
    b.cyl(0.25, 0.6, (0.55, 0, 0.45), "Y", "blue", name="motor")


@asset("equipment", "filter_housing", "filter_housing", "Filter housing with access doors")
def filt(b):
    b.box((2.4, 1.2, 2.0), (0, 0, 1.15), "galvanised")
    for x in (-0.6, 0.6):
        b.box((1.0, 0.03, 1.6), (x, 0.61, 1.15), "white", name="door")
        b.box((0.05, 0.04, 0.3), (x + 0.4, 0.64, 1.15), "black", name="handle")
    for x in (-1.0, 1.0):
        for y in (-0.5, 0.5):
            b.box((0.1, 0.1, 0.15), (x, y, 0.075), "steel_dark", name="foot")


@many("equipment", "electrical_cabinet", "Electrical cabinet",
      {"cabinet_electrical_1door": dict(w=0.8), "cabinet_electrical_3door": dict(w=2.4)})
def cabinet(b, w):
    b.box((w, 0.6, 2.0), (0, 0, 1.1), "white")
    b.box((w, 0.6, 0.1), (0, 0, 0.05), "steel_dark", name="plinth")
    n = max(1, round(w / 0.8))
    for k in range(n):
        x = -w / 2 + 0.4 + 0.8 * k
        b.box((0.74, 0.02, 1.9), (x, 0.31, 1.1), "wall_panel", name="door")
        b.box((0.03, 0.03, 0.15), (x + 0.3, 0.33, 1.1), "black", name="handle")
        b.box((0.12, 0.02, 0.08), (x, 0.33, 1.75), "red", name="label")


@asset("equipment", "control_desk", "control_desk", "Operator desk with screens")
def desk(b):
    b.box((2.0, 0.9, 0.05), (0, 0, 0.75), "white")
    for x in (-0.9, 0.9):
        b.box((0.06, 0.8, 0.73), (x, 0, 0.365), "steel_dark")
    for x in (-0.6, 0.0, 0.6):
        b.box((0.55, 0.03, 0.34), (x, 0.25, 1.05), "black", name="screen")
        b.box((0.06, 0.06, 0.15), (x, 0.27, 0.85), "steel_dark", name="stand")
    b.box((0.45, 0.16, 0.02), (0, -0.15, 0.785), "black", name="keyboard")


@asset("equipment", "compressor_skid", "compressor_skid", "Compressor package on a skid")
def compressor(b):
    b.box((3.0, 1.4, 0.2), (0, 0, 0.1), "steel_dark")
    b.box((1.6, 1.1, 1.3), (-0.5, 0, 0.85), "blue")
    b.cyl(0.4, 1.4, (1.0, 0, 0.9), "Z", "stainless", name="receiver")
    b.sphere(0.4, (1.0, 0, 1.6), "stainless", scale=(1, 1, 0.4))
    b.cyl(0.05, 1.2, (0.3, 0.3, 1.2), "X", "copper", name="line")


@asset("equipment", "hydraulic_unit", "hydraulic_unit", "Hydraulic power unit")
def hpu(b):
    b.box((1.2, 0.8, 0.7), (0, 0, 0.45), "orange")
    b.cyl(0.18, 0.5, (0, 0, 1.05), "Z", "blue", name="motor")
    for x in (-0.5, 0.5):
        for y in (-0.3, 0.3):
            b.box((0.08, 0.08, 0.1), (x, y, 0.05), "steel_dark")
    b.cyl(0.06, 0.3, (0.4, 0.2, 0.95), "Z", "steel", name="filter")


@many("equipment", "equipment_housing", "Generic machine housing with access panels",
      {"housing_2x1": dict(w=2.0, d=1.0, h=1.6), "housing_3x2": dict(w=3.0, d=2.0, h=2.2), "housing_4x2": dict(w=4.0, d=2.0, h=2.8)})
def housing(b, w, d, h):
    b.box((w, d, h), (0, 0, h / 2 + 0.1), "wall_blue")
    b.box((w + 0.1, d + 0.1, 0.1), (0, 0, 0.05), "steel_dark", name="base")
    n = int(w)
    for k in range(n):
        x = -w / 2 + (k + 0.5) * w / n
        b.box((w / n - 0.1, 0.02, h * 0.6), (x, d / 2 + 0.01, h * 0.5), "white", name="panel")
    b.box((w * 0.5, d * 0.5, 0.25), (0, 0, h + 0.22), "galvanised", name="top_unit")
    b.cyl(0.03, 0.4, (w / 2 - 0.15, d / 2 - 0.15, h + 0.3), "Z", "yellow", name="beacon")


@asset("equipment", "machine_frame_dismantling", "dismantling_frame", "Open steel frame holding installed pipework for dismantling")
def dframe(b):
    for x in (-1.5, 1.5):
        for y in (-0.75, 0.75):
            b.box((0.12, 0.12, 2.4), (x, y, 1.2), "steel_dark", name="post")
    for z in (0.9, 2.34):
        for y in (-0.75, 0.75):
            b.box((3.12, 0.1, 0.1), (0, y, z), "steel_dark", name="rail")
        for x in (-1.5, 1.5):
            b.box((0.1, 1.5, 0.1), (x, 0, z), "steel_dark", name="tie")
    for k, y in enumerate((-0.4, 0.0, 0.4)):
        b.cyl(0.05 + 0.015 * k, 3.4, (0, y, 1.6), "X", "steel", name="installed_pipe")
        b.box((0.06, 0.16, 0.2), (-1.0, y, 1.5), "galvanised", name="clamp")
        b.box((0.06, 0.16, 0.2), (1.0, y, 1.5), "galvanised", name="clamp")


@many("equipment", "workbench", "Steel workbench",
      {"workbench_2m": dict(w=2.0), "workbench_3m": dict(w=3.0)})
def bench(b, w):
    b.box((w, 0.8, 0.05), (0, 0, 0.875), "wood")
    for x in (-w / 2 + 0.05, w / 2 - 0.05):
        for y in (-0.35, 0.35):
            b.box((0.06, 0.06, 0.85), (x, y, 0.425), "steel_dark", name="leg")
    b.box((w - 0.1, 0.7, 0.03), (0, 0, 0.2), "steel", name="shelf")
    b.box((0.5, 0.6, 0.45), (w / 2 - 0.35, 0, 0.6), "blue", name="drawers")
    b.box((0.18, 0.12, 0.14), (-w / 2 + 0.3, 0.25, 0.97), "steel_dark", name="vice")


@asset("equipment", "tool_cabinet", "tool_cabinet", "Tool cabinet with drawers")
def toolcab(b):
    b.box((1.0, 0.5, 1.9), (0, 0, 0.95), "blue")
    for k in range(6):
        b.box((0.9, 0.02, 0.24), (0, 0.26, 0.25 + 0.28 * k), "wall_blue", name="drawer")
        b.box((0.3, 0.02, 0.02), (0, 0.28, 0.33 + 0.28 * k), "stainless", name="handle")


@asset("equipment", "band_saw_station", "cutting_station", "Band saw cutting station with roller table")
def saw(b):
    b.box((1.2, 0.8, 0.8), (0, 0, 0.4), "green")
    b.box((0.25, 0.9, 1.0), (0, 0, 1.3), "green", name="saw_frame")
    b.cyl(0.3, 0.08, (0, -0.35, 1.45), "X", "steel_dark", name="wheel")
    b.cyl(0.3, 0.08, (0, 0.35, 1.45), "X", "steel_dark", name="wheel")
    b.box((0.15, 0.2, 0.25), (0.35, 0, 0.92), "steel_dark", name="vice")
    for side in (-1, 1):
        b.box((2.0, 0.6, 0.06), (side * 1.6, 0, 0.77), "galvanised", name="roller_table")
        for k in range(8):
            b.cyl(0.03, 0.56, (side * (0.72 + 0.25 * k), 0, 0.82), "Y", "stainless", name="roller")
        for x in (0.75, 2.45):
            b.box((0.05, 0.5, 0.74), (side * x, 0, 0.37), "steel_dark", name="leg")
    b.box((0.3, 0.2, 0.4), (-0.3, -0.5, 1.2), "white", name="control")


@asset("equipment", "plasma_cutting_table", "cutting_station", "Cutting table with gantry and extraction")
def cutting_table(b):
    b.box((3.2, 1.8, 0.7), (0, 0, 0.35), "steel_dark")
    for k in range(15):
        b.box((0.01, 1.7, 0.08), (-1.4 + 0.2 * k, 0, 0.74), "rust", name="slat")
    b.box((0.25, 2.2, 0.2), (0.3, 0, 1.25), "yellow", name="gantry")
    for y in (-1.0, 1.0):
        b.box((0.2, 0.12, 0.6), (0.3, y, 0.95), "yellow", name="gantry_leg")
        b.box((3.4, 0.08, 0.08), (0, y, 0.68), "stainless", name="rail")
    b.box((0.15, 0.15, 0.35), (0.3, 0.2, 1.0), "black", name="torch")
    b.cyl(0.15, 1.5, (-1.8, 0.6, 1.45), "Z", "galvanised", name="extraction")


@asset("equipment", "welding_table", "welding_table", "Welding and fixture table")
def weld_table(b):
    b.box((2.0, 1.0, 0.1), (0, 0, 0.85), "steel_dark")
    for x in (-0.9, 0.9):
        for y in (-0.4, 0.4):
            b.box((0.08, 0.08, 0.8), (x, y, 0.4), "steel_dark")
    b.box((0.4, 0.3, 0.6), (1.4, 0, 0.3), "red", name="power_source")
    b.cyl(0.11, 1.3, (1.4, 0.45, 0.65), "Z", "steel", name="gas_bottle")


@asset("equipment", "inspection_table", "inspection_station", "Inspection table with measuring arm and lamp")
def insp_table(b):
    b.box((2.0, 1.2, 0.12), (0, 0, 0.84), "black")
    for x in (-0.9, 0.9):
        for y in (-0.5, 0.5):
            b.box((0.08, 0.08, 0.78), (x, y, 0.39), "steel")
    b.cyl(0.05, 0.5, (-0.8, 0.4, 1.15), "Z", "white", name="arm_base")
    b.box((0.7, 0.05, 0.05), (-0.45, 0.4, 1.4), "white", name="arm_link")
    b.box((0.05, 0.05, 0.4), (-0.1, 0.4, 1.2), "white", name="arm_probe")
    b.box((0.06, 0.06, 1.2), (0.9, -0.5, 1.5), "steel", name="lamp_post")
    b.box((0.6, 0.25, 0.06), (0.6, -0.5, 2.1), "lamp", name="lamp")


@asset("equipment", "measurement_portal", "measurement_station", "Portal frame with sensor heads over a roller conveyor")
def portal(b):
    for x in (-1.2, 1.2):
        b.box((0.15, 0.15, 2.6), (x, 0, 1.3), "white")
    b.box((2.55, 0.15, 0.15), (0, 0, 2.6), "white")
    for x in (-0.6, 0.0, 0.6):
        b.box((0.2, 0.2, 0.25), (x, 0, 2.4), "black", name="sensor_head")
    for z in (0.8, 1.5):
        b.box((0.1, 0.2, 0.25), (-1.08, 0, z), "black", name="sensor_head")
        b.box((0.1, 0.2, 0.25), (1.08, 0, z), "black", name="sensor_head")
    b.box((0.3, 0.3, 1.2), (1.8, 0.6, 0.6), "white", name="console")


@asset("equipment", "camera_mast", "camera_mast", "Mast with a camera head (generic RGB-D camera stand)")
def cam_mast(b):
    b.box((0.5, 0.5, 0.03), (0, 0, 0.015), "steel_dark")
    b.cyl(0.03, 2.2, (0, 0, 1.1), "Z", "black")
    b.box((0.5, 0.04, 0.04), (0.25, 0, 2.2), "black")
    b.box((0.1, 0.18, 0.05), (0.5, 0, 2.16), "white", name="camera")


@many("equipment", "shelving", "Industrial shelving bay (empty)",
      {"shelving_heavy_27x11x30": dict(w=2.7, d=1.1, h=3.0, n=3), "shelving_heavy_27x11x60": dict(w=2.7, d=1.1, h=6.0, n=5),
       "shelving_light_20x06x20": dict(w=2.0, d=0.6, h=2.0, n=4)})
def shelving(b, w, d, h, n):
    post = "blue" if d > 0.8 else "galvanised"
    for x in (-w / 2, w / 2):
        for y in (-d / 2, d / 2):
            b.box((0.09, 0.07, h), (x, y, h / 2), post, name="upright")
        for k in range(int(h / 0.9)):
            b.box((0.03, d, 0.03), (x, 0, 0.45 + 0.9 * k), post, name="brace")
    for k in range(n):
        z = 0.15 + k * (h - 0.4) / max(1, n - 1) if d > 0.8 else 0.1 + k * (h - 0.2) / (n - 1)
        for y in (-d / 2, d / 2):
            b.box((w, 0.05, 0.12 if d > 0.8 else 0.04), (0, y, z), "orange" if d > 0.8 else "galvanised", name="beam")
        b.box((w - 0.1, d, 0.02), (0, 0, z + 0.07 if d > 0.8 else z + 0.03), "galvanised" if d > 0.8 else "white", name="deck")
        b.colliders.append(((w, d, 0.04), (0, 0, z + 0.06 if d > 0.8 else z + 0.02)))


@asset("equipment", "cantilever_rack", "cantilever_rack", "Cantilever rack for long material (empty)")
def cantilever(b):
    for x in (-2.0, 0.0, 2.0):
        b.box((0.2, 0.2, 3.0), (x, 0, 1.5), "blue", name="column")
        b.box((0.2, 1.6, 0.15), (x, 0.3, 0.075), "blue", name="base")
        for z in (0.7, 1.4, 2.1, 2.8):
            b.box((0.1, 1.0, 0.1), (x, 0.6, z), "orange", name="arm")
    b.box((4.0, 0.06, 0.06), (0, 0, 2.9), "blue", name="tie")


@asset("equipment", "pallet", "pallet", "Wooden pallet 1.2 x 0.8 m")
def pallet(b):
    for y in (-0.35, 0.0, 0.35):
        b.box((1.2, 0.1, 0.1), (0, y, 0.05), "wood", name="runner")
    for k in range(5):
        b.box((0.14, 0.8, 0.022), (-0.53 + 0.265 * k, 0, 0.111), "wood", name="board")


@asset("equipment", "cable_reel", "cable_reel", "Cable drum on its side")
def reel(b):
    for y in (-0.4, 0.4):
        b.cyl(0.7, 0.05, (0, y, 0.7), "Y", "wood")
    b.cyl(0.35, 0.75, (0, 0, 0.7), "Y", "black", name="cable")


@asset("equipment", "gas_bottle_rack", "gas_bottle_rack", "Rack with six gas cylinders")
def bottles(b):
    b.box((1.4, 0.6, 0.05), (0, 0, 0.025), "steel_dark")
    b.box((1.4, 0.04, 1.2), (0, 0.3, 0.6), "steel_dark", name="back")
    for k in range(6):
        x = -0.55 + 0.22 * k
        b.cyl(0.1, 1.4, (x, 0, 0.75), "Z", ("blue", "red", "green")[k % 3], name="bottle")
        b.cyl(0.04, 0.12, (x, 0, 1.51), "Z", "steel_dark", name="cap")
    b.box((1.4, 0.02, 0.04), (0, -0.12, 1.0), "yellow", name="chain")


@many("equipment", "overhead_crane", "Bridge crane: girder, end carriages, trolley and hook. Origin at girder centre, rails along X",
      {"overhead_crane_span24": dict(span=24.0), "overhead_crane_span30": dict(span=30.0), "overhead_crane_span10": dict(span=10.0)})
def crane(b, span):
    for x in (-0.6, 0.6):
        b.box((0.4, span, 0.9), (x, 0, 0), "yellow", name="girder")
    for y in (-span / 2, span / 2):
        b.box((3.2, 0.4, 0.5), (0, y, -0.2), "yellow", name="end_carriage")
    b.box((1.6, 1.4, 0.7), (0, span * 0.15, 0.6), "steel_dark", name="trolley")
    b.cyl(0.25, 1.0, (0, span * 0.15, 0.6), "X", "steel", name="drum")
    b.cyl(0.015, 5.0, (0, span * 0.15, -2.4), "Z", "black", name="rope")
    b.box((0.3, 0.2, 0.5), (0, span * 0.15, -5.0), "yellow", name="hook_block")


@many("equipment", "roller_conveyor", "Roller conveyor section, transport along X",
      {"conveyor_roller_l3": dict(l=3.0), "conveyor_roller_l6": dict(l=6.0)})
def conveyor(b, l):
    for y in (-0.4, 0.4):
        b.box((l, 0.05, 0.12), (0, y, 0.7), "galvanised", name="side")
    for k in range(int(l / 0.15)):
        b.cyl(0.03, 0.76, (-l / 2 + 0.075 + 0.15 * k, 0, 0.74), "Y", "stainless", name="roller")
    for k in range(int(l / 1.5) + 1):
        x = -l / 2 + 0.1 + k * (l - 0.2) / max(1, int(l / 1.5))
        for y in (-0.38, 0.38):
            b.box((0.06, 0.06, 0.66), (x, y, 0.33), "steel_dark", name="leg")


@asset("equipment", "scissor_lift_table", "lift_table", "Scissor lift table")
def lift(b):
    b.box((2.0, 1.0, 0.1), (0, 0, 0.05), "blue")
    b.box((2.0, 1.0, 0.08), (0, 0, 0.9), "blue")
    for y in (-0.4, 0.4):
        b.box((2.0, 0.05, 0.08), (0, y, 0.48), "yellow", rot=(0, 24, 0), name="arm")
        b.box((2.0, 0.05, 0.08), (0, y, 0.48), "yellow", rot=(0, -24, 0), name="arm")


@asset("equipment", "hand_trolley", "trolley", "Platform trolley with push handle")
def trolley(b):
    b.box((1.2, 0.7, 0.05), (0, 0, 0.22), "blue")
    for x in (-0.5, 0.5):
        for y in (-0.28, 0.28):
            b.cyl(0.09, 0.05, (x, y, 0.09), "Y", "rubber", name="wheel")
    for y in (-0.3, 0.3):
        b.cyl(0.015, 0.8, (-0.58, y, 0.65), "Z", "steel")
    b.cyl(0.015, 0.6, (-0.58, 0, 1.05), "Y", "steel")


@asset("equipment", "safety_barrier", "safety_barrier", "Safety barrier segment, 2 m, along X")
def barrier(b):
    for x in (-0.95, 0.95):
        b.box((0.08, 0.08, 1.1), (x, 0, 0.55), "yellow")
        b.box((0.2, 0.2, 0.01), (x, 0, 0.005), "yellow")
    for z in (0.5, 1.0):
        b.box((1.9, 0.05, 0.08), (0, 0, z), "yellow")


@asset("equipment", "safety_fence_panel", "safety_fence", "Machine guarding fence panel, 2 m wide and 2 m high, along X")
def fence(b):
    for x in (-1.0, 1.0):
        b.box((0.05, 0.05, 2.0), (x, 0, 1.0), "yellow", name="post")
    for z in (0.15, 1.95):
        b.box((1.95, 0.03, 0.03), (0, 0, z), "black")
    for k in range(13):
        b.box((0.008, 0.008, 1.8), (-0.9 + 0.15 * k, 0, 1.05), "black", name="wire")
    for k in range(7):
        b.box((1.9, 0.008, 0.008), (0, 0, 0.3 + 0.27 * k), "black", name="wire")


@asset("equipment", "bollard", "bollard", "Protective bollard")
def bollard(b):
    b.cyl(0.08, 1.0, (0, 0, 0.5), "Z", "yellow")
    b.cyl(0.082, 0.1, (0, 0, 0.8), "Z", "black")


@asset("equipment", "wall_extinguisher", "fire_extinguisher", "Extinguisher on a floor stand")
def ext(b):
    b.box((0.3, 0.3, 0.02), (0, 0, 0.01), "red")
    b.cyl(0.08, 0.5, (0, 0, 0.3), "Z", "red")
    b.cyl(0.03, 0.1, (0, 0, 0.6), "Z", "black")


@asset("equipment", "sign_board", "sign_board", "Area sign on a post")
def sign(b):
    b.cyl(0.03, 2.2, (0, 0, 1.1), "Z", "galvanised")
    b.box((0.9, 0.03, 0.5), (0, 0, 2.2), "blue")
    b.box((0.7, 0.035, 0.12), (0, 0, 2.28), "white", name="text_band")


@asset("equipment", "highbay_light", "light_fitting", "High-bay luminaire (geometry only; the light source is added by the scene)")
def highbay(b):
    b.cyl(0.25, 0.18, (0, 0, 0), "Z", "steel_dark")
    b.cyl(0.22, 0.02, (0, 0, -0.1), "Z", "lamp", name="lens")
    b.cyl(0.01, 0.6, (0, 0, 0.39), "Z", "black", name="suspension")


@asset("equipment", "strip_light", "light_fitting", "Linear luminaire, 1.5 m along X")
def strip(b):
    b.box((1.5, 0.12, 0.06), (0, 0, 0), "white")
    b.box((1.45, 0.1, 0.01), (0, 0, -0.035), "lamp", name="lens")


# ------------------------------------------------------------------ containers
def hollow_colliders(b, w, d, h, z0=0.0, t=0.03):
    """Floor and four walls instead of one solid box, so parts can lie inside."""
    b.colliders += [((w, d, 0.03), (0, 0, z0 + 0.015)),
                    ((t, d, h), (-w / 2 + t / 2, 0, z0 + h / 2)), ((t, d, h), (w / 2 - t / 2, 0, z0 + h / 2)),
                    ((w, t, h), (0, -d / 2 + t / 2, z0 + h / 2)), ((w, t, h), (0, d / 2 - t / 2, z0 + h / 2))]


def open_box(b, w, d, h, t, mat, z0=0.0):
    hollow_colliders(b, w, d, h, z0, max(t, 0.008))
    if z0 > 0:
        b.colliders.append(((w, d, z0), (0, 0, z0 / 2)))
    b.box((w, d, t), (0, 0, z0 + t / 2), mat, name="floor")
    for x in (-w / 2 + t / 2, w / 2 - t / 2):
        b.box((t, d, h), (x, 0, z0 + h / 2), mat, name="wall")
    for y in (-d / 2 + t / 2, d / 2 - t / 2):
        b.box((w - 2 * t, t, h), (0, y, z0 + h / 2), mat, name="wall")


@asset("containers", "waste_container_small", "packing_container", "Open packing container, inner 300 x 220 x 150 mm (WISEPACK reference size)")
def cont_small(b):
    open_box(b, 0.316, 0.236, 0.158, 0.008, "turquoise")


@many("containers", "waste_container", "Open-top steel container on skids",
      {"waste_container_12x08": dict(w=1.2, d=0.8, h=0.8), "waste_container_17x13": dict(w=1.7, d=1.3, h=1.1), "waste_container_20x15": dict(w=2.0, d=1.5, h=1.3)})
def cont(b, w, d, h):
    open_box(b, w, d, h, 0.03, "turquoise", z0=0.12)
    for x in (-w / 2 + 0.15, w / 2 - 0.15):
        b.box((0.12, d, 0.12), (x, 0, 0.06), "steel_dark", name="skid")
    for x in (-w / 2, w / 2):
        for y in (-d / 2, d / 2):
            b.box((0.1, 0.1, h + 0.1), (x - math.copysign(0.02, x), y - math.copysign(0.02, y), 0.12 + (h + 0.1) / 2), "steel_dark", name="corner")
    b.box((w * 0.3, 0.01, h * 0.25), (0, -d / 2 - 0.005, 0.12 + h * 0.6), "white", name="label")


@many("containers", "lidded_container", "Closed steel container with lid and lifting lugs",
      {"container_lidded_12x08": dict(w=1.2, d=0.8, h=0.9), "container_lidded_17x13": dict(w=1.7, d=1.3, h=1.2)})
def cont_lid(b, w, d, h):
    b.box((w, d, h), (0, 0, 0.12 + h / 2), "yellow")
    b.box((w + 0.06, d + 0.06, 0.06), (0, 0, 0.15 + h), "steel_dark", name="lid")
    for x in (-w / 2 + 0.15, w / 2 - 0.15):
        b.box((0.12, d, 0.12), (x, 0, 0.06), "steel_dark", name="skid")
    for x in (-w / 2 + 0.1, w / 2 - 0.1):
        for y in (-d / 2 + 0.1, d / 2 - 0.1):
            b.box((0.08, 0.03, 0.1), (x, y, 0.23 + h), "steel_dark", name="lug")
    b.box((w * 0.3, 0.01, h * 0.25), (0, -d / 2 - 0.005, 0.12 + h * 0.6), "white", name="label")
    for z in (0.3, 0.7):
        b.box((w + 0.02, d + 0.02, 0.04), (0, 0, 0.12 + h * z), "steel_dark", name="rib")


@asset("containers", "drum_200l", "drum", "200 litre steel drum")
def drum(b):
    b.cyl(0.29, 0.88, (0, 0, 0.44), "Z", "yellow")
    for z in (0.02, 0.3, 0.58, 0.86):
        b.cyl(0.3, 0.025, (0, 0, z), "Z", "steel_dark", name="hoop")


@asset("containers", "drum_pallet", "drum_pallet", "Four 200 litre drums on a pallet")
def drum_pallet(b):
    pallet(b)
    for x in (-0.3, 0.3):
        for y in (-0.2, 0.2):
            b.cyl(0.19, 0.88, (x, y, 0.56), "Z", "blue", name="drum")
            b.cyl(0.195, 0.02, (x, y, 0.99), "Z", "steel_dark", name="hoop")


@asset("containers", "transport_container_10ft", "transport_container", "10 ft transport container")
def iso10(b):
    b.box((3.0, 2.4, 2.6), (0, 0, 1.3), "blue")
    for k in range(12):
        b.box((0.06, 2.44, 2.4), (-1.38 + 0.25 * k, 0, 1.3), "blue", name="corrugation")
    for x in (-1.5, 1.5):
        for y in (-1.2, 1.2):
            b.box((0.16, 0.16, 2.62), (x - math.copysign(0.07, x), y - math.copysign(0.07, y), 1.31), "steel_dark", name="corner_post")
    for y in (-0.6, 0.6):
        b.box((0.02, 1.1, 2.3), (1.51, y, 1.3), "wall_blue", name="door")
        b.cyl(0.02, 2.3, (1.53, y * 0.5, 1.3), "Z", "galvanised", name="lock_bar")


@many("containers", "crate", "Wooden transport crate",
      {"crate_10x08": dict(w=1.0, d=0.8, h=0.7), "crate_16x10": dict(w=1.6, d=1.0, h=1.0)})
def crate(b, w, d, h):
    b.box((w, d, h), (0, 0, h / 2 + 0.1), "wood")
    for x in (-w / 2 + 0.1, w / 2 - 0.1):
        b.box((0.1, d, 0.1), (x, 0, 0.05), "wood", name="skid")
    for z in (0.2, h):
        b.box((w + 0.03, d + 0.03, 0.08), (0, 0, z), "wood", name="batten")


@asset("containers", "stillage", "stillage", "Post stillage for long parts")
def stillage(b):
    b.colliders += [((2.4, 1.0, 0.2), (0, 0, 0.1))] + [((0.08, 0.08, 1.0), (x, y, 0.5)) for x in (-1.15, 1.15) for y in (-0.45, 0.45)]
    b.box((2.4, 1.0, 0.08), (0, 0, 0.16), "blue")
    for x in (-1.15, 1.15):
        for y in (-0.45, 0.45):
            b.box((0.08, 0.08, 1.0), (x, y, 0.5), "blue", name="post")
    for x in (-0.8, 0.8):
        b.box((0.1, 1.0, 0.12), (x, 0, 0.06), "blue", name="foot")


@asset("containers", "mesh_basket", "mesh_basket", "Wire mesh pallet cage")
def basket(b):
    hollow_colliders(b, 1.2, 0.8, 0.8, 0.115, 0.01)
    b.colliders.append(((1.2, 0.8, 0.115), (0, 0, 0.0575)))        # feet, as one block
    b.box((1.2, 0.8, 0.03), (0, 0, 0.13), "galvanised")
    for x in (-0.6, 0.6):
        for y in (-0.4, 0.4):
            b.box((0.04, 0.04, 0.95), (x, y, 0.475), "galvanised", name="post")
    for z in (0.35, 0.6, 0.92):
        for y in (-0.4, 0.4):
            b.box((1.2, 0.015, 0.015), (0, y, z), "galvanised", name="wire")
        for x in (-0.6, 0.6):
            b.box((0.015, 0.8, 0.015), (x, 0, z), "galvanised", name="wire")
    for k in range(7):
        for y in (-0.4, 0.4):
            b.box((0.01, 0.01, 0.8), (-0.45 + 0.15 * k, y, 0.52), "galvanised", name="wire")


@asset("containers", "wheeled_bin", "wheeled_bin", "Wheeled tipping skip")
def skip(b):
    open_box(b, 1.4, 0.9, 0.7, 0.02, "green", z0=0.25)
    for x in (-0.5, 0.5):
        for y in (-0.35, 0.35):
            b.cyl(0.1, 0.06, (x, y, 0.1), "Y", "rubber", name="wheel")
    b.box((1.2, 0.7, 0.06), (0, 0, 0.22), "steel_dark", name="chassis")


# ------------------------------------------------------------------ robots (generic, static display models)
@many("robots", "fixed_manipulator", "Generic six-axis industrial manipulator on a pedestal (static display model, not a product)",
      {"generic_arm_medium": dict(s=1.0), "generic_arm_large": dict(s=1.6)})
def arm(b, s):
    b.box((0.6 * s, 0.6 * s, 0.5 * s), (0, 0, 0.25 * s), "steel_dark", name="pedestal")
    b.cyl(0.2 * s, 0.25 * s, (0, 0, 0.62 * s), "Z", "orange", name="base")
    b.cyl(0.16 * s, 0.36 * s, (0, 0, 0.85 * s), "Y", "orange", name="shoulder")
    b.box((0.16 * s, 0.14 * s, 0.75 * s), (0.12 * s, 0, 1.18 * s), "orange", rot=(0, 20, 0), name="upper_arm")
    b.cyl(0.12 * s, 0.3 * s, (0.25 * s, 0, 1.52 * s), "Y", "orange", name="elbow")
    b.box((0.7 * s, 0.12 * s, 0.12 * s), (0.58 * s, 0, 1.50 * s), "orange", rot=(0, 12, 0), name="forearm")
    b.cyl(0.07 * s, 0.2 * s, (0.92 * s, 0, 1.43 * s), "Y", "steel_dark", name="wrist")
    b.cyl(0.05 * s, 0.14 * s, (0.98 * s, 0, 1.33 * s), "Z", "steel_dark", name="flange")
    b.box((0.16 * s, 0.05 * s, 0.03 * s), (0.98 * s, 0, 1.25 * s), "black", name="gripper_body")
    for y in (-0.06 * s, 0.06 * s):
        b.box((0.03 * s, 0.015 * s, 0.1 * s), (0.98 * s, y, 1.19 * s), "black", name="finger")


@asset("robots", "gantry_robot", "gantry_manipulator", "Generic gantry manipulator over a 4 x 3 m working area (static display model)")
def gantry(b):
    for x in (-2.0, 2.0):
        for y in (-1.5, 1.5):
            b.box((0.15, 0.15, 3.0), (x, y, 1.5), "white", name="column")
    for y in (-1.5, 1.5):
        b.box((4.3, 0.18, 0.2), (0, y, 3.0), "white", name="rail")
    b.box((0.25, 3.2, 0.25), (0.6, 0, 3.15), "orange", name="bridge")
    b.box((0.4, 0.4, 0.3), (0.6, 0.4, 3.2), "steel_dark", name="carriage")
    b.box((0.14, 0.14, 1.6), (0.6, 0.4, 2.3), "stainless", name="z_axis")
    b.box((0.3, 0.1, 0.1), (0.6, 0.4, 1.45), "black", name="tool")


@asset("robots", "mobile_robot_agv", "mobile_robot", "Generic low-profile autonomous transport vehicle (static display model)")
def agv(b):
    b.box((1.4, 0.9, 0.25), (0, 0, 0.2), "orange")
    b.box((1.2, 0.8, 0.03), (0, 0, 0.34), "steel_dark", name="deck")
    for x in (-0.5, 0.5):
        for y in (-0.42, 0.42):
            b.cyl(0.1, 0.06, (x, y, 0.1), "Y", "rubber", name="wheel")
    b.cyl(0.06, 0.08, (0.6, 0, 0.39), "Z", "black", name="scanner")
    b.cyl(0.03, 0.3, (-0.6, 0.35, 0.5), "Z", "yellow", name="beacon")


@asset("robots", "mobile_manipulator", "mobile_manipulator", "Generic mobile base carrying a small manipulator (static display model)")
def mobile_manip(b):
    agv(b)
    b.cyl(0.1, 0.2, (0, 0, 0.45), "Z", "white", name="arm_base")
    b.box((0.09, 0.09, 0.45), (0.05, 0, 0.75), "white", rot=(0, 15, 0), name="arm_link")
    b.box((0.4, 0.08, 0.08), (0.28, 0, 0.98), "white", name="arm_link")
    b.box((0.06, 0.06, 0.18), (0.48, 0, 0.88), "black", name="tool")


@asset("robots", "inspection_crawler", "inspection_robot", "Generic tracked inspection vehicle with a camera mast (static display model)")
def crawler(b):
    b.box((0.7, 0.4, 0.16), (0, 0, 0.16), "yellow")
    for y in (-0.25, 0.25):
        b.box((0.8, 0.1, 0.2), (0, y, 0.1), "rubber", name="track")
    b.cyl(0.02, 0.6, (0.1, 0, 0.54), "Z", "black", name="mast")
    b.box((0.12, 0.16, 0.1), (0.1, 0, 0.87), "black", name="camera")


@asset("robots", "forklift_generic", "material_handling_vehicle", "Generic counterbalance lift truck (static display model)")
def forklift(b):
    b.box((1.8, 1.1, 0.7), (0, 0, 0.6), "yellow")
    b.box((0.6, 1.1, 0.5), (-0.6, 0, 1.2), "steel_dark", name="counterweight")
    for x in (-0.6, 0.65):
        for y in (-0.5, 0.5):
            b.cyl(0.28, 0.2, (x, y, 0.28), "Y", "rubber", name="wheel")
    for x, y in ((0.4, -0.5), (0.4, 0.5), (-0.5, -0.5), (-0.5, 0.5)):
        b.box((0.06, 0.06, 1.2), (x, y, 1.55), "black", name="cab_post")
    b.box((1.0, 1.1, 0.05), (-0.05, 0, 2.15), "black", name="cab_roof")
    for y in (-0.35, 0.35):
        b.box((0.1, 0.1, 2.4), (1.0, y, 1.3), "steel_dark", name="mast")
        b.box((1.1, 0.12, 0.05), (1.6, y, 0.15), "steel_dark", name="fork")
    b.box((0.08, 0.9, 0.6), (1.06, 0, 0.5), "steel_dark", name="carriage")


@asset("robots", "pallet_truck", "material_handling_vehicle", "Hand pallet truck")
def ptruck(b):
    for y in (-0.22, 0.22):
        b.box((1.15, 0.16, 0.06), (0.35, y, 0.1), "red", name="fork")
    b.box((0.25, 0.55, 0.35), (-0.3, 0, 0.25), "red")
    b.cyl(0.02, 1.0, (-0.45, 0, 0.8), "Z", "black", name="tiller")
    b.cyl(0.02, 0.35, (-0.45, 0, 1.3), "Y", "black", name="handle")


# ------------------------------------------------------------------ architecture
@many("architecture", "column", "Building column",
      {"column_steel_h8": dict(h=8.0, steel=True), "column_steel_h14": dict(h=14.0, steel=True), "column_concrete_h8": dict(h=8.0, steel=False)})
def column(b, h, steel):
    if steel:
        b.box((0.4, 0.03, h), (0, 0.185, h / 2), "steel_dark"); b.box((0.4, 0.03, h), (0, -0.185, h / 2), "steel_dark")
        b.box((0.02, 0.34, h), (0, 0, h / 2), "steel_dark")
        b.box((0.6, 0.6, 0.04), (0, 0, 0.02), "steel_dark", name="base_plate")
    else:
        b.box((0.5, 0.5, h), (0, 0, h / 2), "concrete")
    b.box((0.52 if not steel else 0.42, 0.52 if not steel else 0.42, 1.2), (0, 0, 0.6), "yellow", name="protection")


@many("architecture", "roof_truss", "Roof truss spanning along Y, origin at mid-span bottom chord",
      {"roof_truss_span30": dict(span=30.0), "roof_truss_span18": dict(span=18.0), "roof_truss_span24": dict(span=24.0)})
def truss(b, span):
    depth = span / 15.0
    b.box((0.2, span, 0.2), (0, 0, 0), "steel_dark", name="bottom_chord")
    b.box((0.2, span, 0.2), (0, 0, depth), "steel_dark", name="top_chord")
    n = int(span / 3)
    for k in range(n + 1):
        y = -span / 2 + k * span / n
        b.box((0.12, 0.12, depth), (0, y, depth / 2), "steel_dark", name="post")
    for k in range(n):
        y = -span / 2 + (k + 0.5) * span / n
        ang = math.degrees(math.atan2(depth, span / n)) * (1 if k % 2 == 0 else -1)
        b.box((0.1, math.hypot(span / n, depth), 0.1), (0, y, depth / 2), "steel_dark", rot=(ang, 0, 0), name="diagonal")


@many("architecture", "door", "Door in a wall plane along X; origin at floor centre",
      {"door_personnel": dict(w=1.0, h=2.1, mat="wall_blue"), "door_double": dict(w=2.4, h=2.6, mat="wall_blue"),
       "door_roller_4x4": dict(w=4.0, h=4.0, mat="galvanised"), "door_roller_6x5": dict(w=6.0, h=5.0, mat="galvanised")})
def door(b, w, h, mat):
    b.box((w, 0.08, h), (0, 0, h / 2), mat)
    b.box((w + 0.2, 0.3, 0.12), (0, 0, h + 0.06), "steel_dark", name="lintel")
    for x in (-w / 2 - 0.05, w / 2 + 0.05):
        b.box((0.1, 0.3, h), (x, 0, h / 2), "yellow" if w > 3 else "steel_dark", name="frame")
    if w > 3:
        for k in range(int(h / 0.25)):
            b.box((w, 0.1, 0.03), (0, 0, 0.125 + 0.25 * k), "galvanised", name="slat")
        b.cyl(0.2, w + 0.2, (0, 0, h + 0.3), "X", "galvanised", name="roller_box")
    else:
        b.box((0.03, 0.14, 0.15), (w / 2 - 0.12 if w < 2 else 0.1, 0, 1.05), "stainless", name="handle")
        b.box((0.35, 0.1, 0.5), (0 if w < 2 else -w / 4, 0, 1.6), "glass", name="window")


@many("architecture", "platform", "Steel platform module with grating deck; origin at floor centre",
      {"platform_3x3_h3": dict(w=3.0, d=3.0, h=3.0), "platform_6x3_h3": dict(w=6.0, d=3.0, h=3.0), "platform_6x3_h5": dict(w=6.0, d=3.0, h=5.0)})
def platform(b, w, d, h):
    b.box((w, d, 0.05), (0, 0, h), "galvanised", name="deck")
    for x in (-w / 2 + 0.1, w / 2 - 0.1):
        b.box((0.2, d, 0.25), (x, 0, h - 0.15), "steel_dark", name="beam")
        for y in (-d / 2 + 0.1, d / 2 - 0.1):
            b.box((0.16, 0.16, h - 0.27), (x, y, (h - 0.27) / 2), "steel_dark", name="post")
    for y in (-d / 2 + 0.1, d / 2 - 0.1):
        b.box((w, 0.12, 0.2), (0, y, h - 0.13), "steel_dark", name="beam")
    for x in (-w / 2 + 0.1, w / 2 - 0.1):
        b.box((0.06, math.hypot(d - 0.2, h * 0.5), 0.06), (x, 0, h * 0.7), "steel_dark", rot=(math.degrees(math.atan2(h * 0.5, d - 0.2)), 0, 0), name="brace")


@many("architecture", "stair", "Straight steel stair flight rising along +X from the origin, with handrails",
      {"stair_h3": dict(h=3.0), "stair_h5": dict(h=5.0)})
def stair(b, h):
    n = int(round(h / 0.19))
    run = 0.27 * n
    ang = math.degrees(math.atan2(h, run))
    for y in (-0.5, 0.5):
        b.box((math.hypot(run, h), 0.03, 0.25), (run / 2, y, h / 2), "steel_dark", rot=(0, -ang, 0), name="stringer")
        b.box((math.hypot(run, h), 0.04, 0.04), (run / 2, y, h / 2 + 1.0), "yellow", rot=(0, -ang, 0), name="handrail")
        for k in range(0, n + 1, 3):
            b.box((0.04, 0.04, 1.0), (0.27 * k, y, h * k / n + 0.5), "yellow", name="baluster")
    for k in range(n):
        b.box((0.27, 1.0, 0.03), (0.27 * (k + 0.5), 0, h * (k + 1) / n), "galvanised", name="tread")


@many("architecture", "railing", "Guard railing along X, centred, 1.1 m high",
      {"railing_3m": dict(l=3.0), "railing_6m": dict(l=6.0)})
def railing(b, l):
    n = int(l / 1.5)
    for k in range(n + 1):
        b.box((0.04, 0.04, 1.1), (-l / 2 + k * l / n, 0, 0.55), "yellow", name="post")
    for z in (0.55, 1.08):
        b.box((l, 0.04, 0.04), (0, 0, z), "yellow", name="rail")
    b.box((l, 0.01, 0.1), (0, 0, 0.05), "yellow", name="toe_board")


@asset("architecture", "ladder_cage_h6", "ladder", "Fixed ladder with safety cage, 6 m")
def ladder(b):
    for y in (-0.25, 0.25):
        b.box((0.04, 0.04, 6.0), (0, y, 3.0), "yellow", name="rail")
    for k in range(20):
        b.cyl(0.012, 0.5, (0, 0, 0.3 + 0.29 * k), "Y", "galvanised", name="rung")
    for k in range(5):
        b.box((0.7, 0.03, 0.03), (0.35, 0.35, 2.4 + 0.8 * k), "yellow", name="hoop")
        b.box((0.7, 0.03, 0.03), (0.35, -0.35, 2.4 + 0.8 * k), "yellow", name="hoop")
        b.box((0.03, 0.7, 0.03), (0.7, 0, 2.4 + 0.8 * k), "yellow", name="hoop")


@asset("architecture", "crane_rail_6m", "crane_rail", "Crane runway beam with bracket, 6 m along X")
def crane_rail(b):
    b.box((6.0, 0.3, 0.6), (0, 0, 0), "steel_dark")
    b.box((6.0, 0.08, 0.08), (0, 0, 0.34), "steel", name="rail")


@asset("architecture", "window_strip_6m", "window", "Clerestory window strip, 6 m along X")
def window(b):
    b.box((6.0, 0.06, 1.2), (0, 0, 0), "glass")
    for k in range(5):
        b.box((0.06, 0.1, 1.2), (-3.0 + 1.5 * k, 0, 0), "steel_dark", name="mullion")


@asset("architecture", "floor_marking_arrow", "floor_marking", "Painted route arrow on the floor")
def arrow(b):
    b.box((1.2, 0.3, 0.004), (0, 0, 0.002), "floor_route")
    b.box((0.5, 0.12, 0.004), (0.55, 0.17, 0.002), "floor_route", rot=(0, 0, -35))
    b.box((0.5, 0.12, 0.004), (0.55, -0.17, 0.002), "floor_route", rot=(0, 0, 35))


def main():
    catalog = []
    for category, name, asset_type, desc, fn in REG:
        rel = f"assets/{category}/{name}.usda"
        stage, root = new_stage(os.path.join(ROOT, rel))
        b = Builder(stage, "/Asset/Geometry")
        b.colliders = []
        UsdGeom.Xform.Define(stage, "/Asset/Geometry")
        fn(b)
        lo, hi = b.bounds()
        size = [round(hi[k] - lo[k], 4) for k in range(3)]
        # Coarse collision: the bounding box, or a few boxes for assets that hold other parts.
        # Plain UsdPhysics on plain cubes, so every backend can read it.
        boxes = b.colliders or [(size, [(lo[k] + hi[k]) / 2 for k in range(3)])]
        UsdGeom.Scope.Define(stage, "/Asset/Collision")
        for k, (bs, bp) in enumerate(boxes):
            col = UsdGeom.Cube.Define(stage, f"/Asset/Collision/box_{k:02d}")
            col.CreateSizeAttr(1.0)
            col.CreatePurposeAttr(UsdGeom.Tokens.guide)
            xf = UsdGeom.Xformable(col)
            xf.AddTranslateOp().Set(Gf.Vec3d(*bp))
            xf.AddScaleOp().Set(Gf.Vec3f(*[max(v, 0.002) for v in bs]))
            UsdPhysics.CollisionAPI.Apply(col.GetPrim())
        root.SetDocumentation(desc)
        set_meta(root, assetName=name, assetType=asset_type, category=category, generator="scripts/build_assets.py",
                 licence="original REHEARSE work")
        UsdGeom.ModelAPI(root).SetExtentsHint([Gf.Vec3f(*lo), Gf.Vec3f(*hi)])
        stage.GetRootLayer().Save()
        catalog.append({"name": name, "category": category, "asset_type": asset_type, "file": rel, "description": desc,
                        "bbox_min_m": lo, "bbox_max_m": hi, "size_m": size, "geometry_prims": b.n, "collision_boxes": len(boxes),
                        "origin": "procedural, scripts/build_assets.py", "licence": "original REHEARSE work"})
    json.dump({"units": "metres, kilograms, Z up", "count": len(catalog), "assets": catalog},
              open(os.path.join(ROOT, "assets", "catalog.json"), "w"), indent=1)
    by = {}
    for c in catalog:
        by[c["category"]] = by.get(c["category"], 0) + 1
    print(f"{len(catalog)} asset models written: {by}; {sum(c['geometry_prims'] for c in catalog)} primitives")


if __name__ == "__main__":
    # Run through the importable module, so that scripts/assets_npp.py registers into the same list.
    import build_assets as _lib
    import assets_npp  # noqa: F401  (nuclear decommissioning reference facility models)
    _lib.main()

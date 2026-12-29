"""Generate the REHEARSE representative facility as OpenUSD from configs/facility.yaml.

    python scripts/build_facility.py [--config configs/facility.yaml] [--only area_022]

Writes  scenes/areas/<area_id>.usda        one file per logical area, in facility coordinates
        scenes/facility/facility.usda      references every area; cameras; sky; cutaway variant
        scenes/workcells/wisepack_cell.usda  the one-container WISEPACK reference cell, by reference
        results/facility-inventory.json    every placed object with id, type, area, state, mobility
        results/facility-summary.json      counts and generation time

The facility is synthetic and generic. It does not reproduce any real plant.
Every object is a reference to a model in assets/ (instanceable), so the same
few hundred models make up the whole site.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
from usdkit import ROOT, Builder, new_stage, place, set_meta

CATALOG = {a["name"]: a for a in json.load(open(os.path.join(ROOT, "assets", "catalog.json")))["assets"]}
PREFIX = {"components": "component", "containers": "container", "equipment": "equipment", "robots": "robot", "architecture": "arch"}
COUNTER = {k: 0 for k in PREFIX.values()}
INVENTORY: list[dict] = []
DNS = (50, 80, 100, 150, 200, 300)
DN_R = {50: 0.030, 80: 0.045, 100: 0.057, 150: 0.084, 200: 0.110, 300: 0.162}


# Dismantling states of a component. They are simulation abstractions for planning, not regulatory or radiological classes.
STATES = ("installed", "inactive", "awaiting_dismantling", "removed", "segmented", "awaiting_transport", "packaged", "in_use")
AREA_STATES = {"inactive": "inactive", "awaiting": "awaiting_dismantling", "dismantling": "dismantling_in_progress", "cleared": "cleared_area"}
OUT = {"areas": os.path.join(ROOT, "scenes", "areas"), "facility": os.path.join(ROOT, "scenes", "facility", "facility.usda"),
       "results": os.path.join(ROOT, "results", "facility"), "staged": False}


class Ctx:
    def __init__(self, stage, area, seed, density, plan=None):
        self.stage, self.area, self.density = stage, area, density
        self.rng = random.Random(f"{seed}-{area['id']}")
        self.rng2 = random.Random(f"{seed}-{area['id']}-project")     # for equipment introduced by the dismantling project
        plan = plan or {}
        self.phase = plan.get("phase", "inactive")                    # inactive | awaiting | dismantling | cleared
        self.progress = float(plan.get("progress", 0.0))               # share of the plant components already removed
        self.fill = float(plan.get("fill", 0.0))                       # how full stores and yards are at this stage
        self.plan = plan
        self.seq = {}
        self.x0, self.y0, self.x1, self.y1 = area["rect"]
        self.h = area.get("height", 6)
        self.z0 = float(area.get("level", 0.0))
        self.shell = Builder(stage, "/Area/Architecture/Shell")
        self.roof = Builder(stage, "/Area/Roof")
        self.nlights = 0

    # -- placement of one asset instance, with metadata and an inventory entry
    def put(self, name, x, y, z=0.0, yaw=0.0, rot=None, state="installed", mobility="fixed", group=None, **extra):
        a = CATALOG[name]
        kind = PREFIX[a["category"]]
        origin = extra.pop("origin", None)
        if OUT["staged"]:       # ids are counted per area and per origin, so a plant component keeps its id in every stage
            key = (kind, origin or "plant")
            self.seq[key] = self.seq.get(key, 0) + 1
            oid = f"{kind}_{self.area['id'][-3:]}_{'t' if origin == 'project' else ''}{self.seq[key]:04d}"
            extra["origin"] = origin or "plant"
        else:
            COUNTER[kind] += 1
            oid = f"{kind}_{COUNTER[kind]:05d}"
        group = group or a["category"].capitalize()
        prim = place(self.stage, f"/Area/{group}/{oid}", a["file"], (x, y, self.z0 + z), yaw=yaw, rot=rot)
        set_meta(prim, id=oid, assetType=a["asset_type"], assetName=name, areaId=self.area["id"], state=state, mobility=mobility, **extra)
        INVENTORY.append({"id": oid, "asset_type": a["asset_type"], "asset_name": name, "category": a["category"],
                          "area_id": self.area["id"], "state": state, "mobility": mobility,
                          "asset_reference": a["file"], "position_m": [round(x, 3), round(y, 3), round(self.z0 + z, 3)],
                          "yaw_deg": round(float(yaw), 2) if rot is None else None, **extra})
        return prim

    def plant(self, name, x, y, z=0.0, order=None, **kw):
        """A component of the original plant. Its state follows the area's phase in the chosen stage.
        A removed component stays in the model as an inactive prim, so the record of what stood there is kept."""
        r = self.rng.random()                      # always drawn, so that every stage places the same plant
        r = r if order is None else order
        state = {"inactive": "inactive", "awaiting": "awaiting_dismantling", "cleared": "removed"}.get(self.phase)
        if state is None:
            state = "removed" if r < self.progress else "awaiting_dismantling"
        kw.setdefault("mobility", "fixed")
        prim = self.put(name, x, y, z, state=state, origin="plant", **kw)
        if state == "removed":
            prim.SetActive(False)
        return prim

    def intro(self, name, x, y, z=0.0, state="in_use", **kw):
        """Equipment or material introduced by the dismantling project (robots, tents, containers, cut pieces)."""
        kw.setdefault("mobility", "movable")
        return self.put(name, x, y, z, state=state, origin="project", **kw)

    def n(self, count):
        return max(1, int(round(count * self.density)))

    def light(self, x, y, z, w=3.0, d=1.2, intensity=9000.0, fixture="highbay_light"):
        self.nlights += 1
        L = UsdLux.RectLight.Define(self.stage, f"/Area/Lights/light_{self.nlights:03d}")
        L.CreateWidthAttr(w); L.CreateHeightAttr(d); L.CreateIntensityAttr(intensity * 0.4)
        L.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.9))
        UsdGeom.Xformable(L).AddTranslateOp().Set(Gf.Vec3d(x, y, self.z0 + z))
        if fixture:
            self.put(fixture, x, y, z + 0.25, group="Architecture/Fixtures")


def off(x, y, yaw, dx, dy):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return x + c * dx - s * dy, y + s * dx + c * dy


# ----------------------------------------------------------------------------- building shell
def wall_x(c, x0, x1, y, h, openings=(), mat="wall_panel", t=0.25, z0=0.0):
    """Wall along X at y. openings: (centre x, width, height)."""
    cuts = sorted(openings)
    x = x0
    for cx, w, oh in cuts:
        if cx - w / 2 > x:
            c.shell.box((cx - w / 2 - x, t, h), ((x + cx - w / 2) / 2, y, z0 + h / 2), mat, name="wall")
        if oh < h:
            c.shell.box((w, t, h - oh), (cx, y, z0 + oh + (h - oh) / 2), mat, name="wall")
        x = cx + w / 2
    if x1 > x:
        c.shell.box((x1 - x, t, h), ((x + x1) / 2, y, z0 + h / 2), mat, name="wall")


def wall_y(c, y0, y1, x, h, openings=(), mat="wall_panel", t=0.25, z0=0.0):
    cuts = sorted(openings)
    y = y0
    for cy, w, oh in cuts:
        if cy - w / 2 > y:
            c.shell.box((t, cy - w / 2 - y, h), (x, (y + cy - w / 2) / 2, z0 + h / 2), mat, name="wall")
        if oh < h:
            c.shell.box((t, w, h - oh), (x, cy, z0 + oh + (h - oh) / 2), mat, name="wall")
        y = cy + w / 2
    if y1 > y:
        c.shell.box((t, y1 - y, h), (x, (y + y1) / 2, z0 + h / 2), mat, name="wall")


def shell(c):
    a = c.area
    x0, y0, x1, y1, h = c.x0, c.y0, c.x1, c.y1, c.h
    cx, cy, w, d = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    t = a["type"]
    if a.get("level"):                                   # elevated area: built from platform modules by its recipe
        return
    if a.get("outdoor"):
        c.shell.box((w, d, 0.2), (cx, cy, -0.1), "concrete_dark", name="apron")
        return
    floor = {"corridor": "concrete", "control_room": "wall_blue", "electrical_room": "concrete"}.get(t, "floor_epoxy")
    c.shell.box((w, d, 0.3), (cx, cy, -0.15), floor, name="floor")
    walls = a.get("walls", "")
    door = a.get("door")
    hall = a.get("hall")
    if hall:                                             # hall bay: 14 m high, opening to each corridor, columns, trusses
        if "s" in walls:
            wall_x(c, x0, x1, y0, h, [(cx, 5.0, 5.0)], "wall_panel")
        if "n" in walls:
            wall_x(c, x0, x1, y1, h, [(cx, 5.0, 5.0)], "wall_panel")
        if "w" in walls:
            wall_y(c, y0, y1, x0, h, [(cy, 6.0, 5.0)], "wall_panel")
        if "e" in walls:
            wall_y(c, y0, y1, x1, h, [(cy, 6.0, 5.0)], "wall_panel")
        if "W" in walls:                                 # partition between two halls, with a wide passage
            wall_y(c, y0, y1, x0, h, [(cy, 9.0, 8.0)], "wall_blue")
        for y in (y0 + 0.45, y1 - 0.45):
            for x in (x0, x1) if x1 >= 132 else (x0,):
                c.put("column_steel_h14", min(max(x, 0.35), 131.65), y, 0, group="Architecture/Structure")
        for k, x in enumerate((x0 + 3.0, x0 + 9.0)):
            c.put("roof_truss_span30", x, cy, h - 2.0, group="Architecture/Structure")
        for y in (y0 + 2.0, y1 - 2.0):                   # crane runway
            for x in (x0 + 3.0, x0 + 9.0):
                c.put("crane_rail_6m", x, y, 9.5, group="Architecture/Structure")
        for y, wy in ((y0 + 0.2, 0), (y1 - 0.2, 0)):     # clerestory windows above the corridor roofs
            for x in (x0 + 3.0, x0 + 9.0):
                c.put("window_strip_6m", x, y, 9.0, group="Architecture/Fixtures")
        for x in (x0 + 3.0, x0 + 9.0):
            for y in (y0 + 6.0, y0 + 15.0, y0 + 24.0):
                c.light(x, y, h - 2.6, 2.0, 2.0, 30000.0)
        c.roof.box((w, d, 0.25), (cx, cy, h + 0.125), "roof", name="roof")
        return
    if t == "corridor":
        for k in range(int(w / 11)):
            c.light(x0 + 5.5 + 11 * k, cy, h - 0.3, 3.0, 0.4, 14000.0, fixture="strip_light")
        if "w" in walls:
            wall_y(c, y0, y1, x0, h, [(cy, 2.4, 2.6)])
            c.put("door_double", x0, cy, 0, yaw=90, group="Architecture/Doors")
        if "e" in walls:
            wall_y(c, y0, y1, x1, h, [(cy, 2.4, 2.6)])
            c.put("door_double", x1, cy, 0, yaw=90, group="Architecture/Doors")
        c.roof.box((w, d, 0.25), (cx, cy, h + 0.125), "roof", name="roof")
        return
    # enclosed room: back wall, side walls, corridor wall with a door
    dw, dh, dname = (4.0, 4.0, "door_roller_4x4") if t in ("shelving_store", "container_storage", "long_store", "equipment_store", "preparation", "robot_workshop", "cutting_workshop") else (2.4, 2.6, "door_double")
    if "s" in walls:
        wall_x(c, x0, x1, y0, h)
    if "n" in walls:
        wall_x(c, x0, x1, y1, h)
    if door == "n":
        wall_x(c, x0, x1, y1, h, [(cx, dw, dh)])
        c.put(dname, cx - (dw + 0.6 if dname.startswith("door_roller") else 0), y1 - (0.0 if dname.startswith("door_roller") else 0.0), 0, group="Architecture/Doors", state="open" if dname.startswith("door_roller") else "closed") if not dname.startswith("door_roller") else None
    if door == "s":
        wall_x(c, x0, x1, y0, h, [(cx, dw, dh)])
        c.put(dname, cx, y0, 0, group="Architecture/Doors", state="closed") if not dname.startswith("door_roller") else None
    if "w" in walls:
        wall_y(c, y0, y1, x0, h)
    if "e" in walls:
        wall_y(c, y0, y1, x1, h, mat="wall_panel")
    for x in (x0 + w * 0.3, x0 + w * 0.7):
        for y in (y0 + d * 0.28, y0 + d * 0.72):
            c.light(x, y, h - 0.4, 2.4, 0.6, 16000.0, fixture="strip_light")
    c.put("wall_extinguisher", x0 + 0.6, (y1 - 0.6) if door == "n" else (y0 + 0.6), 0, group="Equipment")
    c.roof.box((w, d, 0.25), (cx, cy, h + 0.125), "roof", name="roof")


# ----------------------------------------------------------------------------- reusable arrangements
def pipe_run(c, x, y, z, length, dn, along="x", state="installed", supports="floor", valves=True):
    """A pipe line made of segments, flanges at the joints, supports, and sometimes a valve."""
    yaw = 0 if along == "x" else 90
    pos, k = 0.0, 0
    ux, uy = (1, 0) if along == "x" else (0, 1)
    while pos <= length - 1.0 + 1e-6:
        seg = max(s for s in (1.0, 2.0, 3.0, 6.0) if s <= length - pos + 1e-6)
        if seg >= 3.0 and c.rng.random() < 0.25:
            seg = 3.0
        name = f"pipe_dn{dn}_l{int(seg*10):02d}"
        if dn in (100, 200, 300) and seg >= 3.0 and c.rng.random() < 0.2:
            name = f"pipe_insulated_dn{dn}_l{int(seg*10):02d}"
        c.put(name, x + ux * pos, y + uy * pos, z, yaw=yaw, state=state, group="Components/Pipework", line=f"{c.area['id']}_L{int(x*10)}_{int(y*10)}_{int(z*10)}")
        if pos > 0:
            if valves and dn != 50 and c.rng.random() < 0.18:
                vn = f"valve_gate_dn{dn}" if dn >= 80 else "valve_ball_dn50"
                c.put(vn, x + ux * pos, y + uy * pos, z, yaw=yaw, state=state, group="Components/Pipework")
            else:
                c.put(f"flange_dn{dn}", x + ux * pos, y + uy * pos, z, yaw=yaw, state=state, group="Components/Pipework")
        mid = pos + seg / 2
        if supports == "floor" and z <= 3.2:
            hs = min((0.5, 1.0, 2.0, 3.0), key=lambda v: abs(v - (z - DN_R[dn])))
            c.put(f"pipe_support_h{int(hs*10):02d}", x + ux * mid, y + uy * mid, z - DN_R[dn] - hs, yaw=yaw, state=state, group="Components/Supports")
        elif supports == "hanger":
            c.put("pipe_hanger", x + ux * mid, y + uy * mid, z + 1.0 - DN_R[dn] + 0.02, yaw=yaw, state=state, group="Components/Supports")
        pos += seg
        k += 1


def pipe_rack(c, x, y, length, along="x", levels=(1.0, 2.0, 3.0), lanes=8, state="installed"):
    """Several parallel lines lying on the tiers of portal frames placed every 3 m."""
    tiers = int(round(max(levels)))
    yaw = 0 if along == "x" else 90
    nf = int(length / 3) + 1
    for k in range(nf):
        o = 0.15 + k * (length - 0.3) / max(1, nf - 1)
        c.put(f"pipe_rack_frame_w5_t{tiers}", x + (o if along == "x" else 0), y + (0 if along == "x" else o), 0, yaw=yaw, state=state, group="Components/Supports")
    for z in levels:
        for i in range(lanes):
            dn = c.rng.choice(DNS)
            o = (i - (lanes - 1) / 2) * 0.55
            xx, yy = (x, y + o) if along == "x" else (x + o, y)
            pipe_run(c, xx, yy, z + DN_R[dn], length, dn, along, state, supports=None)


def fill_shelf(c, x, y, yaw, w, d, levels, kinds, state="stored"):
    """Put stored items on the decks of a shelving bay."""
    for z in levels:
        kind = c.rng.choice(kinds)
        if kind == "pipes":
            dn = c.rng.choice((50, 80, 100, 150))
            r = DN_R[dn]
            ncol = int((d - 0.1) / (2 * r + 0.01))
            for i in range(min(ncol, c.n(12))):
                px, py = off(x, y, yaw, -w / 2 + 0.2, -d / 2 + 0.08 + r + i * (2 * r + 0.012))
                c.put(f"pipe_dn{dn}_l20", px, py, z + r, yaw=yaw, state=state, mobility="movable", group="Components/Stored")
        elif kind == "tubes":
            nj = 4 if d > 0.8 else 2
            for i in range(c.n(16)):
                for j in range(nj):
                    t = c.rng.choice(("tube_cut_d40_l150", "tube_cut_d50_l150", "tube_cut_d50_l200", "tube_cut_d60_l250", "tube_cut_d70_l250"))
                    px, py = off(x, y, yaw, -w / 2 + 0.3 + i * (w - 0.6) / max(1, c.n(16) - 1), -d / 2 + 0.16 + j * (d - 0.32) / (nj - 1))
                    c.put(t, px, py, z + 0.04, yaw=yaw + 90, state=state, mobility="movable", group="Components/Stored")
        elif kind == "boxes":
            for i in range(c.n(5) * (2 if d > 0.8 else 1)):
                px, py = off(x, y, yaw, -w / 2 + 0.35 + (i % c.n(5)) * (w - 0.7) / max(1, c.n(5) - 1), 0 if d < 0.8 else (-0.25 + 0.5 * (i // c.n(5))))
                c.put("bolt_box", px, py, z, yaw=yaw + c.rng.choice((0, 90)), state=state, mobility="movable", group="Components/Stored")
        elif kind == "plates":
            for i in range(c.n(6)):
                px, py = off(x, y, yaw, 0, 0)
                c.put("plate_10x05" if d < 0.9 else "plate_20x10", px, py, z + 0.013 * i, yaw=yaw, state=state, mobility="movable", group="Components/Stored")
        elif kind == "fittings":
            for i in range(c.n(6) if d < 0.8 else c.n(10)):
                dn = c.rng.choice(DNS[:5])
                px, py = off(x, y, yaw, -w / 2 + 0.3 + (i % 5) * (w - 0.6) / 4, (-0.25 + 0.5 * (i // 5)) if d > 0.8 else 0.0)
                nm = c.rng.choice((f"elbow_dn{dn}", f"tee_dn{dn}", f"flange_dn{dn}", f"valve_gate_dn{dn}" if dn >= 80 else "valve_ball_dn50"))
                c.put(nm, px, py, z + DN_R[dn] * (1.8 if nm.startswith("flange") else 1.0), yaw=yaw, state=state, mobility="movable", group="Components/Stored")
        elif kind == "containers":
            for i in range(2):
                px, py = off(x, y, yaw, -w / 4 + i * w / 2, 0)
                c.put(c.rng.choice(("crate_10x08", "mesh_basket")), px, py, z, yaw=yaw, state=state, mobility="movable", group="Containers")


def shelving_rows(c, name, rows_x, y_a, y_b, kinds, along="y", gap=2.75):
    a = CATALOG[name]
    w, d, h = a["size_m"]
    levels = {"shelving_heavy_27x11x30": (0.23, 1.53, 2.83), "shelving_heavy_27x11x60": (0.23, 1.63, 3.03, 4.43, 5.83),
              "shelving_light_20x06x20": (0.14, 0.74, 1.34, 1.94)}[name]
    for x in rows_x:
        y = y_a + w / 2
        while y + w / 2 <= y_b:
            c.put(name, x, y, 0, yaw=90, group="Equipment/Storage")
            fill_shelf(c, x, y, 90, 2.7 if "heavy" in name else 2.0, 1.1 if "heavy" in name else 0.6, levels, kinds)
            y += gap if "heavy" in name else 2.1


def stillage_with_pipes(c, x, y, yaw, state="staged"):
    c.put("stillage", x, y, 0, yaw=yaw, state=state, mobility="movable", group="Containers")
    dn = c.rng.choice((80, 100, 150))
    r = DN_R[dn]
    for layer in range(c.n(2)):
        for i in range(int(0.8 / (2 * r + 0.01))):
            px, py = off(x, y, yaw, -1.0, -0.38 + r + i * (2 * r + 0.012))
            c.put(f"pipe_dn{dn}_l20", px, py, 0.2 + r + layer * (2 * r + 0.005), yaw=yaw, state=state, mobility="movable", group="Components/Staged")


def basket_with_tubes(c, x, y, yaw, state="staged", n=48):
    c.put("mesh_basket", x, y, 0, yaw=yaw, state=state, mobility="movable", group="Containers")
    for i in range(c.n(n)):
        t = c.rng.choice(("tube_cut_d40_l150", "tube_cut_d50_l150", "tube_cut_d50_l200", "tube_cut_d60_l250", "tube_cut_d70_l250"))
        px, py = off(x, y, yaw, -0.4 + 0.27 * (i % 4), -0.255 + 0.255 * ((i // 4) % 3))
        c.put(t, px, py, 0.19 + 0.075 * (i // 12), yaw=yaw + 90, state=state, mobility="movable", group="Components/Staged")


def pallet_stack(c, x, y, yaw, what="boxes", state="staged"):
    c.put("pallet", x, y, 0, yaw=yaw, state=state, mobility="movable", group="Equipment/Handling")
    if what == "boxes":
        for i in range(2):
            for j in range(2):
                px, py = off(x, y, yaw, -0.3 + 0.6 * i, -0.2 + 0.4 * j)
                c.put("bolt_box", px, py, 0.125, yaw=yaw, state=state, mobility="movable", group="Components/Staged")
    elif what == "plates":
        for i in range(c.n(8)):
            c.put("plate_10x05", x, y, 0.125 + 0.013 * i, yaw=yaw, state=state, mobility="movable", group="Components/Staged")
    elif what == "fittings":
        for i in range(c.n(6)):
            dn = c.rng.choice((80, 100, 150))
            px, py = off(x, y, yaw, -0.4 + 0.4 * (i % 3), -0.2 + 0.4 * (i // 3))
            c.put(c.rng.choice((f"elbow_dn{dn}", f"tee_dn{dn}", f"valve_gate_dn{dn}")), px, py, 0.125 + DN_R[dn], yaw=yaw, state=state, mobility="movable", group="Components/Staged")


def fenced_cell(c, x, y, w, d, robot="generic_arm_medium", content="cutting", yaw=0):
    """A guarded robot cell: fence, robot, work table or fixture, containers."""
    for k in range(int(w / 2)):
        c.put("safety_fence_panel", x - w / 2 + 1 + 2 * k, y + d / 2, 0, group="Equipment/Guarding")
        if k != int(w / 4):
            c.put("safety_fence_panel", x - w / 2 + 1 + 2 * k, y - d / 2, 0, group="Equipment/Guarding")
    for k in range(int(d / 2)):
        c.put("safety_fence_panel", x - w / 2, y - d / 2 + 1 + 2 * k, 0, yaw=90, group="Equipment/Guarding")
        c.put("safety_fence_panel", x + w / 2, y - d / 2 + 1 + 2 * k, 0, yaw=90, group="Equipment/Guarding")
    c.put(robot, x - 0.8, y, 0, yaw=0, state="in_service", group="Robots")
    if content == "cutting":
        c.put("machine_frame_dismantling", x + 1.4, y, 0, yaw=90, state="in_work", group="Equipment")
        c.put("waste_container_12x08", x - 0.6, y - d / 2 + 1.0, 0, state="filling", mobility="movable")
        basket_with_tubes(c, x + 0.4, y - d / 2 + 1.0, 0, state="cut", n=18)
    elif content == "packing":
        c.put("workbench_2m", x + 0.6, y, 0, yaw=90, group="Equipment")
        c.put("waste_container_small", x + 0.55, y + 0.5, 0.9, state="filling", mobility="movable")
        for i in range(c.n(6)):
            c.put(c.rng.choice(("tube_cut_d50_l150", "tube_cut_d50_l200", "tube_cut_d40_l150")), x + 0.6, y - 0.7 + 0.11 * i, 0.93, state="staged", mobility="movable", group="Components/Staged")
        c.put("camera_mast", x + 1.6, y + 0.9, 0, yaw=200, group="Equipment")
        c.put("waste_container_12x08", x - 0.4, y - d / 2 + 1.0, 0, state="filling", mobility="movable")
    elif content == "inspection":
        c.put("inspection_table", x + 0.9, y, 0, yaw=90, group="Equipment")
        c.put("camera_mast", x + 1.6, y + 1.0, 0, yaw=200, group="Equipment")
    c.put("cabinet_electrical_1door", x - w / 2 + 0.6, y + d / 2 - 0.5, 0, yaw=180, group="Equipment")
    c.put("sign_board", x + w / 2 + 0.4, y - d / 2 - 0.4, 0, group="Equipment")


def route(c, along="x"):
    """Floor arrows of a material handling route through the area."""
    cx, cy = (c.x0 + c.x1) / 2, (c.y0 + c.y1) / 2
    n = int(((c.x1 - c.x0) if along == "x" else (c.y1 - c.y0)) / 4)
    for k in range(n):
        if along == "x":
            c.put("floor_marking_arrow", c.x0 + 2 + 4 * k, cy, 0.0, group="Architecture/Markings")
        else:
            c.put("floor_marking_arrow", cx, c.y0 + 2 + 4 * k, 0.0, yaw=90, group="Architecture/Markings")


def services(c, z_tray=None, z_duct=None, along="x"):
    """Overhead cable trays and ducts along the area."""
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    if c.area.get("hall") and along == "x":          # service headers under the crane runway, on hangers
        for o, dn in ((1.2, 100), (1.6, 80), (2.0, 50)):
            pipe_run(c, x0, y1 - o, 7.2, x1 - x0, dn, "x", supports="hanger", valves=False)
            pipe_run(c, x0, y0 + o, 7.2, x1 - x0, dn, "x", supports="hanger", valves=False)
    L = (x1 - x0) if along == "x" else (y1 - y0)
    if z_tray:
        for k in range(int(L / 3)):
            for o in (0.6,):
                if along == "x":
                    c.put("cable_tray_60_l3", x0 + 3 * k, y1 - o, z_tray, group="Components/Services")
                    c.put("cable_tray_bracket", x0 + 3 * k + 1.5, y1 - o, z_tray - 0.03, group="Components/Supports")
                else:
                    c.put("cable_tray_30_l3", x1 - o, y0 + 3 * k, z_tray, yaw=90, group="Components/Services")
                    c.put("cable_tray_bracket", x1 - o, y0 + 3 * k + 1.5, z_tray - 0.03, yaw=90, group="Components/Supports")
    if z_duct:
        for k in range(int(L / 4)):
            if along == "x":
                c.put("duct_60x40_l4", x0 + 4 * k, y0 + 0.8, z_duct, group="Components/Services")
                if k % 2 == 0:
                    c.put("duct_grille", x0 + 4 * k + 2, y0 + 0.8, z_duct - 0.23, group="Components/Services")
            else:
                c.put("duct_60x40_l4", x0 + 0.8, y0 + 4 * k, z_duct, yaw=90, group="Components/Services")
                if k % 2 == 0:
                    c.put("duct_grille", x0 + 0.8, y0 + 4 * k + 2, z_duct - 0.23, group="Components/Services")


# ----------------------------------------------------------------------------- area recipes
def r_workshop(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(3):
        c.put("workbench_3m", x0 + 2.2 + 3.6 * k, y0 + 0.9, 0, yaw=0, group="Equipment")
        for i in range(c.n(4)):
            c.put(c.rng.choice(("valve_ball_dn50", "flange_dn80", "elbow_dn50", "tee_dn50", "valve_gate_dn80")), x0 + 1.3 + 3.6 * k + 0.5 * i, y0 + 0.9, 1.0, yaw=c.rng.uniform(0, 180), state="in_repair", mobility="movable", group="Components/Staged")
    for k in range(4):
        c.put("tool_cabinet", x0 + 0.5, y0 + 4 + 1.3 * k, 0, yaw=-90, group="Equipment")
    c.put("welding_table", x0 + 4.0, y0 + 8.0, 0, group="Equipment")
    c.put("band_saw_station", x0 + 7.5, y0 + 12.5, 0, group="Equipment")
    c.put("hydraulic_unit", x1 - 1.2, y0 + 5.0, 0, group="Equipment")
    c.put("gas_bottle_rack", x1 - 1.0, y0 + 9.0, 0, yaw=90, group="Equipment")
    c.put("scissor_lift_table", x0 + 4.0, y0 + 13.0, 0, group="Equipment")
    c.put("hand_trolley", x1 - 2.5, y1 - 2.5, 0, yaw=40, mobility="movable", group="Equipment/Handling")
    shelving_rows(c, "shelving_light_20x06x20", (x1 - 0.6,), y0 + 10.5, y1 - 2.2, ("boxes", "fittings", "tubes"))
    pallet_stack(c, x0 + 8.5, y0 + 5.5, 10, "fittings")
    services(c, z_tray=5.0, z_duct=5.2)


def r_cutting_workshop(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    c.put("plasma_cutting_table", x0 + 3.5, y0 + 4.0, 0, group="Equipment")
    c.put("band_saw_station", x0 + 6.0, y0 + 9.0, 0, group="Equipment")
    c.put("band_saw_station", x0 + 6.0, y0 + 12.5, 0, group="Equipment")
    c.put("fan_unit", x1 - 1.6, y0 + 1.5, 0, group="Equipment")
    for k in range(3):
        stillage_with_pipes(c, x0 + 2.0 + 3.0 * k, y0 + 15.5, 0, "awaiting_cut")
    for k in range(3):
        basket_with_tubes(c, x1 - 1.2, y0 + 5.5 + 2.0 * k, 90, "cut")
    for i in range(c.n(5)):
        c.put("plate_cut_50x30", x0 + 3.0 + 0.3 * (i % 3), y0 + 3.8 + 0.35 * (i // 3), 0.79, state="cut", mobility="movable", group="Components/Staged")
    c.put("generic_arm_medium", x0 + 8.3, y0 + 4.0, 0, yaw=180, state="in_service", group="Robots")
    c.put("waste_container_12x08", x0 + 9.5, y0 + 7.0, 0, state="filling", mobility="movable")
    services(c, z_tray=5.0, z_duct=5.2)


def r_shelving_store(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    high = c.h >= 8
    rack = "shelving_heavy_27x11x60" if high else "shelving_heavy_27x11x30"
    shelving_rows(c, rack, (x0 + 1.0, x0 + 4.4, x0 + 5.6, x0 + 9.0, x0 + 10.2), y0 + 1.0, y1 - 4.5 if c.area.get("door") == "s" else y1 - 1.0 if False else (y1 - 4.5), ("pipes", "tubes", "boxes", "fittings", "plates", "containers"))
    c.put("pallet_truck", x0 + 6.8, (y0 + 2.5) if c.area.get("door") == "s" else (y1 - 2.5), 0, yaw=70, mobility="movable", group="Robots")
    services(c, z_tray=c.h - 0.9)


def r_long_store(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for x in (x0 + 1.2, x0 + 6.0):
        for y in (y0 + 6.5, y0 + 11.5, y0 + 16.5, y0 + 21.0):
            c.put("cantilever_rack", x + 1.2, y, 0, yaw=0, group="Equipment/Storage")
            for z in (0.75, 1.45, 2.15, 2.85):
                kind = c.rng.choice(("pipe", "pipe", "beam", "hollow"))
                for i in range(c.n(6)):
                    yy = y + 0.2 + 0.15 * i
                    if kind == "pipe":
                        dn = c.rng.choice((50, 80, 100))
                        c.put(f"pipe_dn{dn}_l30", x - 0.3, yy, z + DN_R[dn], state="stored", mobility="movable", group="Components/Stored")
                    elif kind == "beam" and i < 3:
                        c.put("beam_i200_l3", x - 0.3, y + 0.3 + 0.25 * i, z + 0.1, state="stored", mobility="movable", group="Components/Stored")
                    elif kind == "hollow":
                        c.put("hollow_80_l3", x - 0.3, yy, z + 0.04, state="stored", mobility="movable", group="Components/Stored")
    services(c, z_tray=c.h - 0.9)


def r_equipment_store(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    names = ("pump_unit_small", "pump_unit_large", "housing_2x1", "hydraulic_unit", "compressor_skid", "fan_unit", "heat_exchanger_l3", "cable_reel", "tank_vertical_d15_h3", "filter_housing")
    k = 0
    for x in (x0 + 2.2, x0 + 6.0, x0 + 9.8):
        for y in (y0 + 6.0, y0 + 10.0, y0 + 14.0, y0 + 18.0, y0 + 21.5):
            if x == x0 + 6.0 and y < y0 + 9:
                continue
            c.put(names[k % len(names)], x, y, 0, yaw=c.rng.choice((0, 90, 180)), state="stored", group="Equipment")
            k += 1
    for k in range(3):
        pallet_stack(c, x0 + 2.0 + 1.6 * k, y0 + 1.8, 0, c.rng.choice(("fittings", "boxes")), "stored")
    services(c, z_tray=c.h - 0.9)


def r_preparation(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    s = c.area.get("door") == "s"
    c.put("conveyor_roller_l6", x0 + 4.0, y0 + 9.0, 0, group="Equipment")
    c.put("conveyor_roller_l3", x0 + 8.6, y0 + 9.0, 0, group="Equipment")
    c.put("scissor_lift_table", x0 + 3.0, y0 + 5.5 if not s else y0 + 13.5, 0, group="Equipment")
    c.put("workbench_3m", x0 + 6.0, (y0 + 0.8) if not s else (y1 - 0.8), 0, group="Equipment")
    c.put("housing_2x1", x1 - 1.6, y0 + 4.0, 0, yaw=90, group="Equipment")
    for i in range(c.n(6)):
        c.put(c.rng.choice(("pipe_dn80_l10", "pipe_dn100_l10", "pipe_dn50_l10")), x0 + 1.5 + 0.9 * i, y0 + 9.0, 0.86, yaw=90, state="in_preparation", mobility="movable", group="Components/Staged")
    for k in range(3):
        basket_with_tubes(c, x0 + 2.0 + 2.2 * k, (y1 - 3.0) if not s else (y0 + 7.5), 0, "in_preparation")
    for k in range(2):
        stillage_with_pipes(c, x0 + 3.0 + 4.5 * k, (y0 + 13.5) if not s else (y1 - 3.5), 0, "in_preparation")
    c.put("mobile_robot_agv", x1 - 2.0, y0 + 12.0, 0, yaw=90, state="in_service", mobility="mobile", group="Robots")
    services(c, z_tray=c.h - 0.9, z_duct=c.h - 0.7)


def r_inspection(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    s = c.area.get("door") == "s"
    c.put("measurement_portal", x0 + 6.0, y0 + 9.0, 0, group="Equipment")
    c.put("conveyor_roller_l6", x0 + 6.0, y0 + 9.0, 0, yaw=90, group="Equipment")
    for k in range(2):
        c.put("inspection_table", x0 + 2.5 + 6.5 * k, (y0 + 2.5) if not s else (y1 - 2.5), 0, group="Equipment")
        c.put("camera_mast", x0 + 1.2 + 6.5 * k, (y0 + 3.6) if not s else (y1 - 3.6), 0, group="Equipment")
        for i in range(c.n(4)):
            c.put(c.rng.choice(("tube_cut_d50_l200", "tube_cut_d60_l250", "plate_cut_30x20")), x0 + 2.0 + 6.5 * k + 0.3 * i, (y0 + 2.5) if not s else (y1 - 2.5), 0.94, state="in_inspection", mobility="movable", group="Components/Staged")
    c.put("control_desk", x1 - 1.6, y0 + 9.0, 0, yaw=90, group="Equipment")
    c.put("cabinet_electrical_3door", x0 + 1.6, (y1 - 0.6) if not s else (y0 + 0.6), 0, yaw=180 if not s else 0, group="Equipment")
    fenced_cell(c, x0 + 6.0, (y0 + 14.0) if not s else (y0 + 4.5), 6.0, 4.0, "generic_arm_medium", "inspection")
    c.put("inspection_crawler", x0 + 2.0, y0 + 11.5, 0, yaw=30, state="in_service", mobility="mobile", group="Robots")
    services(c, z_tray=c.h - 0.9, z_duct=c.h - 0.7)


def r_control_room(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(4):
        c.put("control_desk", x0 + 2.2 + 2.5 * k, y0 + 6.0, 0, yaw=180, group="Equipment")
        c.put("control_desk", x0 + 2.2 + 2.5 * k, y0 + 11.0, 0, yaw=180, group="Equipment")
    for k in range(4):
        c.put("cabinet_electrical_3door", x0 + 1.6 + 2.6 * k, y0 + 0.6, 0, group="Equipment")
    services(c, z_tray=5.0)


def r_electrical_room(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for y in (y0 + 3.0, y0 + 7.0, y0 + 11.0):
        for k in range(4):
            c.put("cabinet_electrical_3door", x0 + 1.8 + 2.6 * k, y, 0, group="Equipment")
    for k in range(3):
        c.put("cable_reel", x0 + 2.0 + 2.2 * k, y0 + 15.0, 0, yaw=90, state="stored", mobility="movable", group="Equipment")
    services(c, z_tray=5.0)
    services(c, z_tray=4.5, along="y")


def r_plant_room(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(2):
        c.put("fan_unit", x0 + 2.5 + 5.5 * k, y0 + 3.0, 0, group="Equipment")
        c.put("filter_housing", x0 + 2.5 + 5.5 * k, y0 + 7.5, 0, group="Equipment")
        for j in range(3):
            c.put("duct_100x60_l2", x0 + 2.5 + 5.5 * k, y0 + 9.0 + 2 * j, 2.6, yaw=90, group="Components/Services")
        c.put("duct_elbow_100x60", x0 + 2.5 + 5.5 * k, y0 + 15.0, 2.6, yaw=90, group="Components/Services")
    c.put("compressor_skid", x0 + 6.0, y0 + 15.5, 0, group="Equipment")
    c.put("cabinet_electrical_3door", x1 - 1.6, y0 + 0.6, 0, group="Equipment")
    pipe_run(c, x0 + 1.0, y0 + 12.0, 1.0, 10.0, 100, "x")
    services(c, z_tray=5.0, z_duct=4.6)


def r_pump_room(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(4):
        y = y0 + 2.5 + 3.6 * k
        c.put("pump_unit_large" if k % 2 == 0 else "pump_unit_small", x0 + 3.0, y, 0, group="Equipment")
        pipe_run(c, x0 + 4.2, y, 1.0, 6.0, 150 if k % 2 == 0 else 100, "x")
        c.put("pump_unit_small", x0 + 8.5, y + 1.6, 0, yaw=180, group="Equipment")
    pipe_run(c, x1 - 1.2, y0 + 1.0, 2.0, 15.0, 200, "y")
    pipe_run(c, x1 - 1.9, y0 + 1.0, 2.0, 15.0, 150, "y")
    c.put("tank_vertical_d15_h3", x0 + 1.6, y1 - 2.0, 0, group="Equipment")
    c.put("cabinet_electrical_1door", x0 + 0.6, y0 + 9.0, 0, yaw=-90, group="Equipment")
    services(c, z_tray=5.0)


def r_corridor(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    route(c, "x")
    services(c, z_tray=4.9, z_duct=5.1)
    for z, dn in ((4.4, 100), (4.4, 80), (4.0, 150), (3.6, 50), (3.6, 200), (4.0, 300)):
        pipe_run(c, x0 + 0.2, y1 - 1.3 - 0.45 * (DNS.index(dn) % 3), z, x1 - x0 - 0.4, dn, "x", supports="hanger", valves=False)
    for k in range(int((x1 - x0) / 11)):
        c.put("bollard", x0 + 5.5 + 11 * k, y0 + 0.5, 0, group="Equipment/Guarding")
        c.put("bollard", x0 + 5.5 + 11 * k, y1 - 0.5, 0, group="Equipment/Guarding")
    c.put("mobile_robot_agv", x0 + 14.0, (y0 + y1) / 2 - 1.2, 0, state="in_service", mobility="mobile", group="Robots")
    c.put("hand_trolley", x1 - 9.0, y0 + 1.2, 0, mobility="movable", group="Equipment/Handling")
    c.put("sign_board", x0 + 21.0, y0 + 0.6, 0, group="Equipment")


def r_machinery(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    if "vessel" in c.area["name"].lower():
        c.put("tank_vertical_d35_h7", cx - 2.5, y0 + 8.0, 0, group="Equipment")
        c.put("tank_vertical_d25_h5", cx + 3.0, y0 + 8.5, 0, group="Equipment")
        c.put("tank_vertical_d25_h5", cx + 3.0, y0 + 13.5, 0, group="Equipment")
        c.put("tank_horizontal_d20_l6", cx - 1.5, y0 + 16.0, 0, group="Equipment")
        c.put("tank_vertical_d15_h3", cx - 4.0, y0 + 20.5, 0, group="Equipment")
        c.put("tank_vertical_d15_h3", cx - 1.5, y0 + 20.5, 0, group="Equipment")
        c.put("housing_3x2", cx + 3.0, y0 + 20.0, 0, group="Equipment")
        for k, (dn, y) in enumerate(((200, y0 + 5.0), (150, y0 + 11.0), (100, y0 + 18.5))):
            pipe_run(c, x0 + 0.8, y, 1.0 + 0.0 * k, 10.5, dn, "x")
        pipe_run(c, cx + 5.2, y0 + 5.0, 2.0, 18.0, 150, "y")
        pipe_run(c, cx - 5.2, y0 + 5.0, 3.0, 18.0, 200, "y")
    else:
        for k in range(3):
            c.put("heat_exchanger_l5", cx, y0 + 6.5 + 3.4 * k, 0, group="Equipment")
            pipe_run(c, x0 + 0.5, y0 + 6.5 + 3.4 * k + 1.2, 2.0, 11.0, 150, "x")
        for k in range(2):
            c.put("heat_exchanger_l3", cx - 2.5 + 5.0 * k, y0 + 17.5, 0, yaw=90, group="Equipment")
        c.put("compressor_skid", cx - 2.5, y0 + 22.0, 0, group="Equipment")
        c.put("housing_4x2", cx + 3.0, y0 + 22.0, 0, group="Equipment")
        pipe_run(c, cx + 5.2, y0 + 5.0, 3.0, 18.0, 200, "y")
        pipe_run(c, cx - 5.2, y0 + 5.0, 3.0, 18.0, 100, "y")
    for k in range(3):
        c.put("pump_unit_large", x0 + 2.5 + 3.5 * k, y0 + 3.0, 0, group="Equipment")
    c.put("cabinet_electrical_3door", x0 + 2.0, y1 - 7.0, 0, yaw=180, group="Equipment")
    c.put("ladder_cage_h6", cx - 4.6, y0 + 8.0, 0, group="Architecture/Access")
    for k in range(4):
        c.put("safety_barrier", x0 + 2.0 + 2.6 * k, y0 + 25.0, 0, group="Equipment/Guarding")
    route(c, "y") if False else None
    services(c, z_tray=8.5, z_duct=8.0)


def r_pipework(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    for y in (y0 + 5.5, y0 + 11.5, y0 + 17.5):
        pipe_rack(c, x0 + 0.3, y, 11.4, "x", levels=(1.0, 2.0, 3.0, 4.0), lanes=c.n(8))
    if "pump" in c.area["name"].lower():
        for k in range(4):
            c.put("pump_unit_small" if k % 2 else "pump_unit_large", x0 + 2.0 + 2.7 * k, y0 + 21.5, 0, yaw=90, group="Equipment")
            c.put("valve_gate_dn150", x0 + 2.0 + 2.7 * k, y0 + 23.0, 1.0, yaw=90, group="Components/Pipework")
            pipe_run(c, x0 + 2.0 + 2.7 * k, y0 + 23.4, 1.0, 2.0, 150, "y", supports=None)
    else:
        pipe_rack(c, cx, y0 + 21.0, 5.0, "y", levels=(1.0, 2.0), lanes=c.n(8))
    c.put("cabinet_electrical_1door", x1 - 0.7, y0 + 3.0, 0, yaw=90, group="Equipment")
    for k in range(4):
        c.put("safety_barrier", x0 + 2.0 + 2.6 * k, y0 + 25.0, 0, group="Equipment/Guarding")
    services(c, z_tray=8.5, z_duct=8.0)


def r_dismantling(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    first = c.area["name"].endswith("1")
    # installed pipework being taken apart: the south part still installed, the north part already removed and staged
    pipe_rack(c, x0 + 0.5, y0 + 6.0, 11.0, "x", levels=(1.0, 2.0, 3.0), lanes=c.n(8), state="installed")
    pipe_rack(c, x0 + 0.5, y0 + 10.5, 5.0 if first else 8.0, "x", levels=(1.0, 2.0), lanes=c.n(8), state="partly_dismantled")
    for k in range(2):
        c.put("machine_frame_dismantling", x0 + 3.0 + 5.5 * k, y0 + 14.5, 0, state="in_work", group="Equipment")
    c.put("band_saw_station", cx, y0 + 18.0, 0, group="Equipment")
    c.put("generic_arm_large", cx - 3.5, y0 + 14.5, 0, yaw=0, state="in_service", group="Robots")
    c.put("generic_arm_large", cx + 2.2, y0 + 14.5, 0, yaw=0, state="in_service", group="Robots") if first else c.put("gantry_robot", cx + 2.5, y0 + 18.0, 0, state="in_service", group="Robots")
    c.put("mobile_manipulator", x0 + 2.0, y0 + 20.5, 0, yaw=20, state="in_service", mobility="mobile", group="Robots")
    for k in range(3):
        stillage_with_pipes(c, x0 + 2.0 + 3.6 * k, y0 + 22.5, 0, "dismantled")
    for k in range(3):
        basket_with_tubes(c, x0 + 1.5 + 1.8 * k, y0 + 25.0, 0, "cut")
    c.put("waste_container_17x13", x1 - 1.6, y0 + 22.5, 0, yaw=90, state="filling", mobility="movable")
    c.put("waste_container_17x13", x1 - 1.6, y0 + 25.0, 0, yaw=90, state="empty", mobility="movable")
    c.put("scissor_lift_table", x1 - 2.0, y0 + 12.0, 0, yaw=90, group="Equipment")
    c.put("hydraulic_unit", x1 - 1.0, y0 + 15.5, 0, group="Equipment")
    for k in range(4):
        c.put("safety_barrier", x0 + 2.0 + 2.6 * k, y0 + 3.2, 0, group="Equipment/Guarding")
    c.put("overhead_crane_span24", cx, (y0 + y1) / 2, 10.6, group="Equipment") if first else None
    c.put("cabinet_electrical_3door", x0 + 2.0, y0 + 27.5, 0, yaw=0, group="Equipment") if False else None
    services(c, z_tray=8.5, z_duct=8.0)


def r_robotic_cells(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    fenced_cell(c, cx - 0.5, y0 + 6.5, 8.0, 5.0, "generic_arm_large", "cutting")
    fenced_cell(c, cx - 0.5, y0 + 13.5, 8.0, 5.0, "generic_arm_large", "cutting")
    fenced_cell(c, cx - 0.5, y0 + 20.5, 8.0, 5.0, "generic_arm_medium", "inspection")
    c.put("gantry_robot", cx, y0 + 26.0, 0, state="in_service", group="Robots")
    c.put("conveyor_roller_l6", cx, y0 + 26.0, 0, group="Equipment")
    c.put("mobile_robot_agv", x1 - 1.2, y0 + 10.0, 0, yaw=90, state="in_service", mobility="mobile", group="Robots")
    c.put("overhead_crane_span24", cx, (y0 + y1) / 2 + 2.0, 10.6, group="Equipment")
    services(c, z_tray=8.5, z_duct=8.0)


def r_staging(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for i in range(3):
        for j in range(6):
            x, y = x0 + 2.2 + 3.4 * i, y0 + 5.0 + 2.7 * j
            what = c.rng.choice(("stillage", "stillage", "basket", "pallet"))
            if what == "stillage":
                stillage_with_pipes(c, x, y, 0, "staged")
            elif what == "basket":
                basket_with_tubes(c, x - 0.7, y, 0, "staged"); basket_with_tubes(c, x + 0.7, y, 0, "staged")
            else:
                pallet_stack(c, x - 0.7, y, 0, c.rng.choice(("boxes", "plates", "fittings"))); pallet_stack(c, x + 0.7, y, 0, c.rng.choice(("boxes", "plates", "fittings")))
    for k in range(3):
        c.put("beam_i300_l6", x0 + 1.0, y0 + 21.5 + 0.5 * k, 0.15, state="staged", mobility="movable", group="Components/Staged")
        c.put("hollow_150_l6", x0 + 1.0, y0 + 23.5 + 0.3 * k, 0.075, state="staged", mobility="movable", group="Components/Staged")
    c.put("forklift_generic", x1 - 2.0, y0 + 23.0, 0, yaw=120, state="in_service", mobility="mobile", group="Robots")
    c.put("mobile_robot_agv", x1 - 1.3, y0 + 8.0, 0, yaw=90, state="in_service", mobility="mobile", group="Robots")
    c.put("sign_board", x0 + 0.8, y0 + 3.6, 0, group="Equipment")
    route(c, "y") if False else None
    services(c, z_tray=8.5, z_duct=8.0)


def r_sorting(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    c.put("conveyor_roller_l6", cx, y0 + 7.0, 0, yaw=90, group="Equipment")
    c.put("conveyor_roller_l6", cx, y0 + 13.0, 0, yaw=90, group="Equipment")
    c.put("conveyor_roller_l6", cx, y0 + 19.0, 0, yaw=90, group="Equipment")
    c.put("measurement_portal", cx, y0 + 10.0, 0, yaw=90, group="Equipment")
    for j in range(c.n(14)):
        c.put(c.rng.choice(("tube_cut_d50_l200", "tube_cut_d60_l250", "tube_cut_d70_l250", "tube_cut_d40_l150")), cx + c.rng.uniform(-0.2, 0.2), y0 + 4.6 + 1.2 * j, 0.81, yaw=c.rng.choice((0, 90)), state="in_sorting", mobility="movable", group="Components/Staged")
    for side in (-1, 1):
        for j in range(5):
            y = y0 + 6.0 + 3.6 * j
            c.put("waste_container_12x08", cx + side * 2.6, y, 0, yaw=90, state="filling", mobility="movable")
            basket_with_tubes(c, cx + side * 4.4, y, 90, "sorted", n=24)
        c.put("generic_arm_medium", cx + side * 1.3, y0 + 9.0, 0, yaw=90 - side * 90, state="in_service", group="Robots")
        c.put("generic_arm_medium", cx + side * 1.3, y0 + 16.5, 0, yaw=90 - side * 90, state="in_service", group="Robots")
    c.put("control_desk", x0 + 1.5, y0 + 25.0, 0, yaw=0, group="Equipment")
    c.put("cabinet_electrical_3door", x0 + 4.5, y0 + 26.0, 0, yaw=0, group="Equipment")
    c.put("overhead_crane_span24", cx, (y0 + y1) / 2 - 3.0, 10.6, group="Equipment")
    services(c, z_tray=8.5, z_duct=8.0)


def r_wisepack_cells(c):
    """Packaging cells. The WISEPACK reference cell itself is referenced from the facility file."""
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    # guarding and infeed around the reference cell at (114, 33)
    for k in range(3):
        c.put("safety_fence_panel", cx - 2.0 + 2.0 * k, y0 + 12.0, 0, group="Equipment/Guarding")
    for k in range(3):
        c.put("safety_fence_panel", cx - 3.0, y0 + 7.0 + 2.0 * k, 0, yaw=90, group="Equipment/Guarding")
    c.put("camera_mast", cx + 1.3, y0 + 10.6, 0, yaw=250, group="Equipment")
    c.put("control_desk", cx + 3.6, y0 + 6.2, 0, yaw=90, group="Equipment")
    c.put("cabinet_electrical_1door", cx - 2.4, y0 + 11.4, 0, yaw=180, group="Equipment")
    basket_with_tubes(c, cx - 1.9, y0 + 7.4, 0, "awaiting_packing", n=24)
    c.put("lidded_container" if False else "container_lidded_12x08", cx + 3.4, y0 + 10.4, 0, state="packed", mobility="movable")
    c.put("waste_container_12x08", cx + 3.4, y0 + 8.9, 0, state="empty", mobility="movable")
    c.put("sign_board", cx + 4.9, y0 + 4.6, 0, group="Equipment")
    # two further packaging cells with generic manipulators
    fenced_cell(c, cx - 0.5, y0 + 17.0, 8.0, 5.0, "generic_arm_medium", "packing")
    fenced_cell(c, cx - 0.5, y0 + 24.0, 8.0, 5.0, "generic_arm_medium", "packing")
    c.put("mobile_robot_agv", x0 + 1.2, y0 + 14.0, 0, yaw=90, state="in_service", mobility="mobile", group="Robots")
    services(c, z_tray=8.5, z_duct=8.0)


def r_container_handling(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    cx = (x0 + x1) / 2
    for i in range(3):
        for j in range(4):
            x, y = x0 + 2.0 + 2.6 * i, y0 + 5.5 + 2.2 * j
            c.put("waste_container_17x13" if (i + j) % 3 else "container_lidded_17x13", x, y, 0, yaw=90, state=c.rng.choice(("filled", "filled", "filling", "empty")), mobility="movable")
    c.put("measurement_portal", cx + 2.5, y0 + 17.0, 0, group="Equipment")
    c.put("conveyor_roller_l6", cx + 2.5, y0 + 17.0, 0, yaw=90, group="Equipment")
    for i in range(3):
        for j in range(2):
            c.put("container_lidded_17x13", x0 + 2.0 + 2.6 * i, y0 + 21.5 + 2.4 * j, 0, yaw=90, state="closed_for_dispatch", mobility="movable")
            c.put("container_lidded_17x13", x0 + 2.0 + 2.6 * i, y0 + 21.5 + 2.4 * j, 1.36, yaw=90, state="closed_for_dispatch", mobility="movable") if j == 1 else None
    c.put("forklift_generic", x1 - 2.6, y0 + 9.0, 0, yaw=200, state="in_service", mobility="mobile", group="Robots")
    c.put("overhead_crane_span24", cx, (y0 + y1) / 2 + 3.0, 10.6, group="Equipment")
    c.put("drum_pallet", x1 - 1.5, y0 + 24.0, 0, state="stored", mobility="movable")
    c.put("drum_pallet", x1 - 1.5, y0 + 25.6, 0, state="stored", mobility="movable")
    services(c, z_tray=8.5, z_duct=8.0)


def r_container_storage(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    kinds = ("container_lidded_17x13", "container_lidded_12x08", "waste_container_17x13")
    for i in range(4):
        x = x0 + 1.6 + 2.9 * i
        if i in (1, 2) and False:
            continue
        for j in range(int((y1 - y0 - 8.5) / 1.75)):
            y = y0 + 6.5 + 1.75 * j
            kind = kinds[(i + c.rng.randint(0, 1)) % 2] if j % 5 else kinds[2]
            levels = c.rng.choice((1, 2, 2, 3)) if kind.startswith("container_lidded") else 1
            hh = CATALOG[kind]["size_m"][2]
            for l in range(levels):
                c.put(kind, x, y, l * (hh - 0.02), yaw=0 if "17x13" in kind else 0, state="stored", mobility="movable", stack_level=l)
    for k in range(3):
        c.put("drum_pallet", x0 + 1.5 + 1.5 * k, y0 + 3.6, 0, state="stored", mobility="movable")
    c.put("pallet_truck", x1 - 2.0, y0 + 3.0, 0, yaw=140, mobility="movable", group="Robots")
    services(c, z_tray=c.h - 0.9)


def r_robot_workshop(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    c.put("generic_arm_medium", x0 + 3.0, y0 + 9.0, 0, state="in_maintenance", group="Robots")
    c.put("generic_arm_large", x0 + 8.0, y0 + 9.5, 0, state="in_maintenance", group="Robots")
    c.put("mobile_manipulator", x0 + 3.0, y0 + 14.5, 0, state="in_maintenance", mobility="mobile", group="Robots")
    c.put("inspection_crawler", x0 + 6.0, y0 + 14.0, 0, state="in_maintenance", mobility="mobile", group="Robots")
    c.put("mobile_robot_agv", x0 + 9.0, y0 + 15.0, 0, state="charging", mobility="mobile", group="Robots")
    c.put("mobile_robot_agv", x0 + 9.0, y0 + 17.0, 0, state="charging", mobility="mobile", group="Robots")
    for k in range(3):
        c.put("workbench_3m", x0 + 2.2 + 3.6 * k, y1 - 0.9, 0, yaw=180, group="Equipment")
    for k in range(3):
        c.put("tool_cabinet", x0 + 0.5, y0 + 17 + 1.3 * k, 0, yaw=-90, group="Equipment")
    c.put("cabinet_electrical_3door", x1 - 0.6, y0 + 12.0, 0, yaw=90, group="Equipment")
    shelving_rows(c, "shelving_light_20x06x20", (x1 - 0.6,), y0 + 15.0, y1 - 2.2, ("boxes", "fittings"))
    services(c, z_tray=c.h - 0.9)


def r_mezzanine(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    L = c.z0
    c.z0 = 0.0
    along_x = (x1 - x0) >= (y1 - y0)
    n = int((x1 - x0) / 6)
    for k in range(n):
        c.put("platform_6x3_h5", x0 + 3 + 6 * k, (y0 + y1) / 2, 0, group="Architecture/Access")
        side = y1 if y0 < 30 else y0             # open side faces into the hall
        c.put("railing_6m", x0 + 3 + 6 * k, side, L, group="Architecture/Access")
    c.put("stair_h5", x0 + 0.5, (y1 + 0.6) if y0 < 30 else (y0 - 0.6), 0, group="Architecture/Access")
    c.put("stair_h5", x1 - 8.0, (y1 + 0.6) if y0 < 30 else (y0 - 0.6), 0, group="Architecture/Access")
    c.z0 = L
    if c.area["type"] == "mezzanine_pipes":
        for o, dn in ((0.7, 200), (1.3, 150), (1.8, 100), (2.25, 80)):
            pipe_run(c, x0 + 0.3, y0 + o + 0.4, 0.5 + DN_R[dn], x1 - x0 - 0.6, dn, "x")
        for k in range(n):
            c.put("cabinet_electrical_1door", x0 + 3 + 6 * k, y1 - 0.75, 0.03, yaw=180, group="Equipment") if k % 3 == 0 else None
    else:
        for k in range(0, n, 2):
            c.put("cabinet_electrical_1door", x0 + 3 + 6 * k, (y0 + 0.75) if y0 < 30 else (y1 - 0.75), 0.03, yaw=0 if y0 < 30 else 180, group="Equipment")
        c.put("control_desk", (x0 + x1) / 2, (y0 + 1.0) if y0 < 30 else (y1 - 1.0), 0.03, yaw=180 if y0 < 30 else 0, group="Equipment")


def r_loading_dock(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(3):
        c.put("transport_container_10ft", x0 + 6.0, y0 + 5.0 + 4.5 * k, 0, state="awaiting_loading", mobility="movable")
    for i in range(2):
        for j in range(4):
            c.put("container_lidded_17x13", x1 - 6.0 - 2.4 * i, y0 + 19.0 + 1.8 * j, 0, state="awaiting_dispatch", mobility="movable")
    c.put("forklift_generic", x1 - 8.0, y0 + 13.0, 0, yaw=30, state="in_service", mobility="mobile", group="Robots")
    for k in range(6):
        c.put("bollard", x1 - 1.0, y0 + 9.0 + 2.4 * k, 0, group="Equipment/Guarding")
    route(c, "x")
    for k in range(3):
        pallet_stack(c, x1 - 4.0, y0 + 4.0 + 1.6 * k, 0, "boxes", "received")


def r_truck_lane(c):
    route(c, "y")
    for k in range(5):
        c.put("bollard", c.x1 - 0.8, c.y0 + 3.0 + 4.5 * k, 0, group="Equipment/Guarding")
    c.put("transport_container_10ft", c.x0 + 6.0, c.y0 + 8.0, 0, yaw=90, state="empty", mobility="movable")
    c.put("sign_board", c.x1 - 2.0, c.y0 + 1.5, 0, group="Equipment")


def r_container_yard(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    nx, ny = int((x1 - x0 - 6) / 4.2), int((y1 - y0 - 4) / 3.4)
    for i in range(nx):
        for j in range(ny):
            if (i + j) % 4 == 3:
                continue
            x, y = x0 + 4.0 + 4.2 * i, y0 + 3.0 + 3.4 * j
            c.put("transport_container_10ft", x, y, 0, state="stored", mobility="movable")
            if c.rng.random() < 0.35:
                c.put("transport_container_10ft", x, y, 2.62, state="stored", mobility="movable", stack_level=1)
    c.put("forklift_generic", x1 - 3.0, y0 + 4.0, 0, yaw=160, state="in_service", mobility="mobile", group="Robots")


def r_tank_farm(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for i in range(2):
        for j in range(3):
            c.put("tank_vertical_d35_h7" if j != 1 else "tank_vertical_d25_h5", x0 + 7.0 + 9.0 * i, y0 + 6.0 + 9.0 * j, 0, group="Equipment")
    for j in range(3):
        pipe_run(c, x0 + 1.0, y0 + 10.5 + 9.0 * j - 9.0 + 0.0, 1.0, 22.0, 200, "x")
    pipe_run(c, x0 + 2.0, y0 + 2.0, 2.0, 26.0, 300, "y")
    pipe_run(c, x0 + 2.8, y0 + 2.0, 2.0, 26.0, 150, "y")
    for k in range(4):
        c.put("pump_unit_large", x0 + 20.0, y0 + 4.0 + 6.5 * k, 0, yaw=90, group="Equipment")


def r_utilities_yard(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(3):
        c.put("compressor_skid", x0 + 5.0, y0 + 5.0 + 6.0 * k, 0, group="Equipment")
        c.put("tank_horizontal_d20_l6", x0 + 15.0, y0 + 5.0 + 6.0 * k, 0, group="Equipment")
    c.put("fan_unit", x0 + 5.0, y0 + 24.0, 0, group="Equipment")
    c.put("filter_housing", x0 + 10.0, y0 + 24.0, 0, group="Equipment")
    for k in range(2):
        c.put("gas_bottle_rack", x0 + 20.0, y0 + 22.0 + 3.0 * k, 0, group="Equipment")
    pipe_run(c, x0 + 1.0, y0 + 2.0, 3.0, 26.0, 150, "y")
    pipe_run(c, x0 + 1.6, y0 + 2.0, 3.0, 26.0, 100, "y")


def r_material_yard(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for i in range(3):
        for k in range(c.n(6)):
            for l in range(2):
                c.put("beam_i450_l12" if i == 0 else "beam_i300_l6", x0 + 3.0 + 0.0, y0 + 3.0 + 6.0 * i + 0.5 * k, 0.25 + 0.5 * l, state="stored", mobility="movable", group="Components/Stored")
    for i in range(2):
        for k in range(c.n(8)):
            for l in range(3):
                c.put("pipe_dn300_l60", x0 + 17.0, y0 + 3.0 + 7.0 * i + 0.34 * k + 0.17 * (l % 2), 0.17 + 0.29 * l, state="stored", mobility="movable", group="Components/Stored")
    for k in range(4):
        c.put("cable_reel", x0 + 4.0 + 2.2 * k, y1 - 3.0, 0, state="stored", mobility="movable", group="Equipment")
    for k in range(4):
        c.put("wheeled_bin", x0 + 16.0 + 2.0 * k, y1 - 3.0, 0, state="in_use", mobility="movable")
    for k in range(c.n(6)):
        c.put("plate_30x15", x0 + 9.0, y0 + 19.0, 0.013 * k, state="stored", mobility="movable", group="Components/Stored")


RECIPES = {
    "workshop": r_workshop, "cutting_workshop": r_cutting_workshop, "shelving_store": r_shelving_store, "long_store": r_long_store,
    "equipment_store": r_equipment_store, "preparation": r_preparation, "inspection": r_inspection, "control_room": r_control_room,
    "electrical_room": r_electrical_room, "plant_room": r_plant_room, "pump_room": r_pump_room, "corridor": r_corridor,
    "machinery": r_machinery, "pipework": r_pipework, "dismantling": r_dismantling, "robotic_cells": r_robotic_cells,
    "staging": r_staging, "sorting": r_sorting, "wisepack_cells": r_wisepack_cells, "container_handling": r_container_handling,
    "container_storage": r_container_storage, "robot_workshop": r_robot_workshop, "mezzanine": r_mezzanine, "mezzanine_pipes": r_mezzanine,
    "loading_dock": r_loading_dock, "truck_lane": r_truck_lane, "container_yard": r_container_yard, "tank_farm": r_tank_farm,
    "utilities_yard": r_utilities_yard, "material_yard": r_material_yard,
}


# ----------------------------------------------------------------------------- files
def build_area(area, cfg, plan=None):
    path = os.path.join(OUT["areas"], f"{area['id']}.usda")
    stage, root = new_stage(path, "Area", kind="group")
    for scope in ("Architecture", "Architecture/Shell", "Roof"):
        UsdGeom.Xform.Define(stage, f"/Area/{scope}")
    UsdGeom.Scope.Define(stage, "/Area/Lights")
    set_meta(root, id=area["id"], name=area["name"], areaType=area["type"], hall=area.get("hall"), outdoor=bool(area.get("outdoor", False)),
             level=float(area.get("level", 0.0)), rect=json.dumps(area["rect"]), height=float(area.get("height", 0)),
             areaState=AREA_STATES[(plan or {}).get("phase", "inactive")] if OUT["staged"] else None)
    c = Ctx(stage, area, cfg["seed"], float(cfg.get("density", 1.0)), plan)
    c.cfg = cfg
    n0 = len(INVENTORY)
    recipe = RECIPES[area["type"]]
    if not getattr(recipe, "own_shell", False):
        shell(c)
    recipe(c)
    for prim in stage.GetPrimAtPath("/Area/Architecture/Shell").GetChildren():      # floors and walls are static colliders
        if prim.IsA(UsdGeom.Cube):
            UsdPhysics.CollisionAPI.Apply(prim)
    stage.GetRootLayer().Save()
    return {"id": area["id"], "name": area["name"], "type": area["type"], "rect": area["rect"], "height": area.get("height", 0),
            "level": area.get("level", 0.0), "outdoor": bool(area.get("outdoor", False)), "hall": area.get("hall"),
            "file": os.path.relpath(path, ROOT), "objects": len(INVENTORY) - n0, "shell_prims": c.shell.n + c.roof.n, "lights": c.nlights,
            **({"state": AREA_STATES[c.phase]} if OUT["staged"] else {})}


def look_at(eye, target, up=(0, 0, 1)):
    e, t, u = Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(*up)
    return Gf.Matrix4d().SetLookAt(e, t, u).GetInverse()


def build_workcell_scene(cfg):
    """scenes/workcells/wisepack_cell.usda: the Phase 0 one-container cell, by reference, ready to sit in the facility."""
    cell_rel = "experiments/interoperability/models/panda_1bin/cell_only_neutral.usda"
    robot_rel = "experiments/interoperability/local_assets/panda_1bin/workcell_flat.usda"
    path = os.path.join(ROOT, "scenes", "workcells", "wisepack_cell.usda")
    stage, root = new_stage(path, "Workcell", kind="assembly")
    d = os.path.dirname(path)
    cell = UsdGeom.Xform.Define(stage, "/Workcell/Cell").GetPrim()
    cell.GetReferences().AddReference(os.path.relpath(os.path.join(ROOT, cell_rel), d))
    for name in ("GroundPlane", "DomeLight", "KeyLight", "DemoCamera", "PhysicsScene"):   # the facility provides these
        stage.OverridePrim(f"/Workcell/Cell/{name}").SetActive(False)
    robot = UsdGeom.Xform.Define(stage, "/Workcell/Robot").GetPrim()
    # The robot is the Franka Panda from the Isaac Sim asset library (Apache 2.0) as exported by Phase 0.
    # It is a payload, so the facility can be opened with or without it (see docs/asset-provenance.md).
    robot.GetPayloads().AddPayload(os.path.relpath(os.path.join(ROOT, robot_rel), d), "/World/Panda")
    set_meta(root, id="workcell_wisepack", workcellType="wisepack_packaging_cell", containers=1,
             source="experiments/interoperability (Phase 0, one-container reference cell)",
             robotAsset="Franka Panda from the Isaac Sim asset library, Apache 2.0, payload")
    stage.GetRootLayer().Save()
    return {"file": os.path.relpath(path, ROOT), "cell_reference": cell_rel, "robot_payload": robot_rel,
            "robot_payload_present": os.path.exists(os.path.join(ROOT, robot_rel))}


def build_facility(cfg, areas, stage_name=None, buildings=()):
    path = OUT["facility"]
    stage, root = new_stage(path, "Facility", kind="assembly")
    d = os.path.dirname(path)
    set_meta(root, name=cfg["name"], areas=len(areas), generator="scripts/build_facility.py", dismantlingStage=stage_name)
    UsdGeom.Xform.Define(stage, "/Facility/Areas")
    for a in areas:
        p = UsdGeom.Xform.Define(stage, f"/Facility/Areas/{a['id']}").GetPrim()
        p.GetReferences().AddReference(os.path.relpath(os.path.join(ROOT, a["file"]), d))
    if buildings:                                     # building envelopes: outer walls and roofs around several areas
        UsdGeom.Xform.Define(stage, "/Facility/Buildings")
        for b in buildings:
            p = UsdGeom.Xform.Define(stage, f"/Facility/Buildings/{b['id']}").GetPrim()
            p.GetReferences().AddReference(os.path.relpath(os.path.join(ROOT, b["file"]), d))
    # ground and sky
    env = Builder(stage, "/Facility/Environment")
    UsdGeom.Xform.Define(stage, "/Facility/Environment")
    g = cfg.get("ground", {"size": [520, 440], "centre": [66, 46], "material": "asphalt"})
    env.box((g["size"][0], g["size"][1], 0.2), (g["centre"][0], g["centre"][1], -0.42), g["material"], name="ground")
    dome = UsdLux.DomeLight.Define(stage, "/Facility/Environment/Sky")
    dome.CreateIntensityAttr(260.0); dome.CreateColorAttr(Gf.Vec3f(0.80, 0.88, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/Facility/Environment/Sun")
    sun.CreateIntensityAttr(1100.0); sun.CreateAngleAttr(1.2); sun.CreateColorAttr(Gf.Vec3f(1.0, 0.95, 0.86))
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(52, 0, 35))
    # workcells
    UsdGeom.Xform.Define(stage, "/Facility/Workcells")
    wcs = []
    for w in cfg.get("workcells", []):
        if stage_name and w.get("stages") and stage_name not in w["stages"]:
            continue
        p = UsdGeom.Xform.Define(stage, f"/Facility/Workcells/{w['id']}").GetPrim()
        p.GetReferences().AddReference(os.path.relpath(os.path.join(ROOT, w["scene"]), d))
        xf = UsdGeom.Xformable(p)
        xf.AddTranslateOp().Set(Gf.Vec3d(*w["position"])); xf.AddRotateZOp().Set(float(w.get("yaw", 0)))
        set_meta(p, id=w["id"], areaId=w["area"], workcellType="wisepack_packaging_cell", state="in_service")
        wcs.append({"id": w["id"], "area_id": w["area"], "type": "wisepack_packaging_cell", "scene": w["scene"], "position_m": w["position"]})
    # cameras
    UsdGeom.Scope.Define(stage, "/Facility/Cameras")
    for name, cam in cfg["cameras"].items():
        c = UsdGeom.Camera.Define(stage, f"/Facility/Cameras/{name}")
        c.CreateFocalLengthAttr(float(cam.get("focal", 24))); c.CreateHorizontalApertureAttr(36.0); c.CreateVerticalApertureAttr(20.25)
        c.CreateClippingRangeAttr(Gf.Vec2f(0.1, 2000.0))
        UsdGeom.Xformable(c).AddTransformOp().Set(look_at(cam["eye"], cam["target"], cam.get("up", (0, 0, 1))))
        set_meta(c.GetPrim(), view=cam.get("view"))
    # cutaway: a variant that hides every roof (and nothing else). The geometry itself is unchanged.
    vs = root.GetVariantSets().AddVariantSet("view")
    vs.AddVariant("full")
    vs.AddVariant("cutaway")
    vs.SetVariantSelection("cutaway")
    with vs.GetVariantEditContext():
        for a in areas:
            if not a["outdoor"] and (OUT["staged"] or not a["level"]):
                over = stage.OverridePrim(f"/Facility/Areas/{a['id']}/Roof")
                UsdGeom.Imageable(over).CreateVisibilityAttr("invisible")
        for b in buildings:
            UsdGeom.Imageable(stage.OverridePrim(f"/Facility/Buildings/{b['id']}/Roof")).CreateVisibilityAttr("invisible")
    if buildings:                                     # sectional view: roofs hidden, south and east outer walls taken out
        vs.AddVariant("section")
        vs.SetVariantSelection("section")
        with vs.GetVariantEditContext():
            for a in areas:
                if not a["outdoor"]:
                    UsdGeom.Imageable(stage.OverridePrim(f"/Facility/Areas/{a['id']}/Roof")).CreateVisibilityAttr("invisible")
            for b in buildings:
                UsdGeom.Imageable(stage.OverridePrim(f"/Facility/Buildings/{b['id']}/Roof")).CreateVisibilityAttr("invisible")
                # The cut walls are deactivated, not hidden: Isaac Sim 6.0.1 stopped drawing every instance of the
                # scene when only some instances of a shared model (the windows) were made invisible.
                stage.OverridePrim(f"/Facility/Buildings/{b['id']}/Cut").SetActive(False)
    vs.SetVariantSelection("full")
    # physics scene for the two-level fidelity model: present, but only prims with a rigid body take part
    scene = UsdPhysics.Scene.Define(stage, "/Facility/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)
    stage.GetRootLayer().Save()
    return os.path.relpath(path, ROOT), wcs


def generate(cfg, config_path, stage_name=None):
    """One facility: the plain layout, or one dismantling stage of a staged project."""
    t0 = time.perf_counter()
    INVENTORY.clear()
    for k in COUNTER:
        COUNTER[k] = 0
    st = {}
    if stage_name:
        st = cfg["stages"][stage_name]
        base = os.path.join(ROOT, "scenes", cfg["output"], stage_name)
        OUT.update(areas=os.path.join(base, "areas"), facility=os.path.join(base, "facility.usda"),
                   results=os.path.join(ROOT, "results", cfg["output"], stage_name), staged=True)
    plan = lambda aid: {**st.get("default", {}), **(st.get("areas", {}) or {}).get(aid, {})}
    areas = [build_area(ar, cfg, plan(ar["id"])) for ar in cfg["areas"]]
    buildings = [build_area({**b, "type": "building", "name": b["name"]}, cfg, st.get("default", {})) for b in cfg.get("buildings", [])]
    wc = build_workcell_scene(cfg)
    fac, wcs = build_facility(cfg, areas, stage_name, buildings)
    gen_s = time.perf_counter() - t0
    used = sorted({e["asset_name"] for e in INVENTORY if e["asset_name"] in CATALOG})
    by = lambda key: {k: sum(1 for e in INVENTORY if e[key] == k) for k in sorted({e[key] for e in INVENTORY})}
    present = [e for e in INVENTORY if e["state"] != "removed"]
    geom = sum(CATALOG[e["asset_name"]]["geometry_prims"] for e in present if e["asset_name"] in CATALOG) + sum(ar["shell_prims"] for ar in areas + buildings)
    logical = [e for e in INVENTORY if e["category"] in ("components", "containers", "equipment", "robots")]
    summary = {
        "name": cfg["name"], "config": os.path.relpath(config_path, ROOT), "seed": cfg["seed"], "density": cfg.get("density", 1.0),
        "generation_time_s": round(gen_s, 2), "facility_file": fac,
        "areas": len(areas), "areas_by_type": {t: sum(1 for ar in areas if ar["type"] == t) for t in sorted({ar["type"] for ar in areas})},
        "asset_models_in_library": len(CATALOG), "unique_asset_models_used": len(used),
        "placed_object_instances": len(INVENTORY), "instances_by_category": by("category"),
        "individually_represented_components": sum(1 for e in INVENTORY if e["category"] == "components"),
        "containers": sum(1 for e in INVENTORY if e["category"] == "containers"),
        "equipment_items": sum(1 for e in INVENTORY if e["category"] == "equipment"),
        "robots_and_vehicles": {k: v for k, v in by("asset_type").items() if any(e["category"] == "robots" and e["asset_type"] == k for e in INVENTORY)},
        "logical_inventory_entries": len(logical),
        "architecture_instances": sum(1 for e in INVENTORY if e["category"] == "architecture"),
        "shell_primitives_floors_walls_roofs": sum(ar["shell_prims"] for ar in areas + buildings),
        "geometry_instances_primitives_and_meshes": geom,
        "lights": sum(ar["lights"] for ar in areas) + 2,
        "objects_by_mobility": by("mobility"), "objects_by_state": by("state"),
        "static_objects": sum(1 for e in INVENTORY if e["mobility"] == "fixed"),
        "movable_objects_no_physics_by_default": sum(1 for e in INVENTORY if e["mobility"] != "fixed"),
        "workcells": wcs, "wisepack_cell": wc, "cameras": list(cfg["cameras"]),
    }
    if stage_name:
        plant = [e for e in INVENTORY if e.get("origin") == "plant" and e["category"] in ("components", "equipment")]
        summary.update({
            "stage": stage_name, "stage_title": st.get("title", ""), "buildings": len(buildings),
            "areas_by_state": {k: sum(1 for ar in areas if ar["state"] == k) for k in sorted({ar["state"] for ar in areas})},
            "plant_components_and_equipment": len(plant),
            "plant_items_by_state": {k: sum(1 for e in plant if e["state"] == k) for k in sorted({e["state"] for e in plant})},
            "project_items_introduced": sum(1 for e in INVENTORY if e.get("origin") == "project"),
            "objects_present_in_the_scene": len(present),
            "state_note": "States are simulation abstractions for planning. They are not regulatory or radiological classifications. "
                          "A removed item stays in the USD as an inactive prim with its identifier."})
    else:
        summary.update({
            "objects_with_dynamic_physics_enabled_in_the_facility_file": 4,
            "dynamic_physics_note": "Only the four pipes of the WISEPACK reference cell carry a rigid body in the facility file. "
                                    "scripts/activate_area_physics.py gives the movable objects of one area rigid bodies in a separate layer."})
    os.makedirs(os.path.dirname(OUT["results"]), exist_ok=True)
    json.dump({"facility": cfg["name"], **({"stage": stage_name} if stage_name else {}), "units": "metres", "areas": areas,
               **({"buildings": buildings} if buildings else {}), "workcells": wcs, "objects": INVENTORY},
              open(OUT["results"] + "-inventory.json", "w"), indent=0)
    json.dump(summary, open(OUT["results"] + "-summary.json", "w"), indent=1)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(ROOT, "configs", "facility.yaml"))
    ap.add_argument("--density", type=float, default=None)
    ap.add_argument("--stage", default="all", help="for a staged project: one stage name, or all")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    if a.density:
        cfg["density"] = a.density
    hide = ("objects_by_state", "workcells", "wisepack_cell", "cameras", "areas_by_type", "dynamic_physics_note", "state_note", "robots_and_vehicles")
    stages = [None] if "stages" not in cfg else (list(cfg["stages"]) if a.stage == "all" else [a.stage])
    for st in stages:
        summary = generate(cfg, a.config, st)
        print(json.dumps({k: v for k, v in summary.items() if k not in hide}, indent=1))


import recipes_npp  # noqa: E402,F401  (area recipes of the nuclear decommissioning reference facility; registers into RECIPES)

if __name__ == "__main__":
    import build_facility as _gen      # run through the importable module, so the recipes share one inventory
    _gen.main()

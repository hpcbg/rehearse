"""Area recipes of the nuclear decommissioning reference facility (configs/npp.yaml).

The facility is synthetic. Its character follows older pressurised-water plants with
horizontal steam generators: a long turbine hall, an intermediate building, a heavy
reactor building with a common hall for two units, annexes, a ventilation stack. The
layout, the dimensions and every component are invented for this project. Nothing here
reconstructs a real site, and the reactor systems are inactive shapes.

Every recipe places the original plant with Ctx.plant(), whose state follows the area's
phase in the chosen dismantling stage, and the equipment of the dismantling project with
Ctx.intro(). The same plant component keeps its identifier in every stage.
"""
from __future__ import annotations

import math
import os

import build_facility as F
from build_facility import CATALOG, INVENTORY, RECIPES, wall_x, wall_y
from pxr import Gf, Sdf, UsdGeom, UsdPhysics
from usdkit import ROOT, Builder, set_meta

R = {15: 0.0107, 25: 0.0168, 40: 0.0241, 50: 0.030, 80: 0.045, 100: 0.057, 150: 0.084, 200: 0.110, 300: 0.162,
     400: 0.203, 500: 0.254, 800: 0.406, 1200: 0.61}
YAW = {(1, 0): 0, (0, 1): 90, (-1, 0): 180, (0, -1): 270}
PANDA = "experiments/interoperability/local_assets/panda_1bin/workcell_flat.usda"      # Franka Panda, Apache 2.0
# Assumed handling limits of a compact arm of the Franka Panda class (see docs/intervention-area.md).
ARM_PAYLOAD_KG, ARM_REACH_M, GRIPPER_OPENING_M = 3.0, 0.855, 0.08


def own(fn):
    fn.own_shell = True
    return fn


def lens(dn):
    return (0.5, 1.0, 2.0) if dn < 50 else (2.0, 4.0, 6.0) if dn >= 400 else (1.0, 2.0, 3.0, 6.0)


def valve_name(dn):
    for n in (f"valve_globe_dn{dn}", f"valve_gate_dn{dn}", f"valve_motor_dn{dn}", "valve_ball_dn50" if dn == 50 else ""):
        if n in CATALOG:
            return n
    return None


def line(c, pts, dn, z, order=None, ins=0.0, valve=0.1, sup=None, project=None, group="Components/Pipework"):
    """A pipe line along axis-parallel points: pieces, joints or valves, bends, supports.
    project=None places plant components; otherwise equipment of the project in that state."""
    rng = c.rng if project is None else c.rng2

    def put(name, x, y, zz, **k):
        k.setdefault("group", group)
        if project is None:
            return c.plant(name, x, y, zz, order=order, **k)
        return c.intro(name, x, y, zz, state=project, **k)

    r, n, L = R[dn], len(pts), lens(dn)
    rb = 3 * r
    for i in range(n - 1):
        (ax, ay), (bx, by) = pts[i], pts[i + 1]
        d = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / d, (by - ay) / d
        yaw = YAW[(round(ux), round(uy))]
        s0, s1 = (rb if i > 0 else 0.0), d - (rb if i < n - 2 else 0.0)
        if s1 - s0 < L[0]:
            s0, s1 = 0.0, d
        pos, k = s0, 0
        while s1 - pos > 1e-6:
            fit = [v for v in L if v <= s1 - pos + 1e-6]
            seg = max(fit) if fit else L[0]
            start = pos if fit else max(0.0, s1 - seg)          # the last piece ends at the end and overlaps the one before
            name = f"pipe_dn{dn}_l{int(seg * 10):02d}"
            if ins and rng.random() < ins and name.replace("pipe_dn", "pipe_insulated_dn") in CATALOG:
                name = name.replace("pipe_dn", "pipe_insulated_dn")
            x, y = ax + ux * start, ay + uy * start
            put(name, x, y, z, yaw=yaw)
            if k > 0:
                v = valve_name(dn)
                if v and rng.random() < valve:
                    put(v, x, y, z, yaw=yaw)
                elif f"flange_dn{dn}" in CATALOG:
                    put(f"flange_dn{dn}", x, y, z, yaw=yaw)
            mx, my = ax + ux * (start + seg / 2), ay + uy * (start + seg / 2)
            if sup == "floor" and z <= 3.4:
                hs = min((0.5, 1.0, 2.0, 3.0), key=lambda v: abs(v - (z - r)))
                put(f"pipe_support_h{int(hs * 10):02d}", mx, my, z - r - hs, yaw=yaw, group="Components/Supports")
            elif sup == "hanger":
                put("pipe_hanger", mx, my, z + 1.0 - r + 0.02, yaw=yaw, group="Components/Supports")
            elif sup == "clamp":
                put("pipe_clamp_small", mx, my, z - 0.12 - r, yaw=yaw, group="Components/Supports")
            pos, k = start + seg, k + 1
        if i < n - 2:
            cx2, cy2 = pts[i + 2]
            d2 = math.hypot(cx2 - bx, cy2 - by)
            left = ux * (cy2 - by) / d2 - uy * (cx2 - bx) / d2 > 0
            ex, ey = bx - ux * rb, by - uy * rb
            if left:
                put(f"elbow_dn{dn}", ex, ey, z, yaw=yaw)
            else:
                put(f"elbow_dn{dn}", ex, ey, z, rot=(180, 0, yaw))


def rack(c, x, y, length, along="x", tiers=3, lanes=8, dns=(50, 80, 100, 150, 200), order=0.1, z0=0.0, ins=0.12):
    yaw = 0 if along == "x" else 90
    nf = int(length / 3) + 1
    for k in range(nf):
        o = 0.15 + k * (length - 0.3) / max(1, nf - 1)
        c.plant(f"pipe_rack_frame_w5_t{tiers}", x + (o if along == "x" else 0), y + (0 if along == "x" else o), z0,
                order=order + 0.04, yaw=yaw, group="Components/Supports")
    for t in range(1, tiers + 1):
        for i in range(lanes):
            dn = c.rng.choice(dns)
            o = (i - (lanes - 1) / 2) * (4.4 / lanes)
            pts = [(x, y + o), (x + length, y + o)] if along == "x" else [(x + o, y), (x + o, y + length)]
            line(c, pts, dn, z0 + t + R[dn], order=order, ins=ins, valve=0.07)


def small_bore(c, runs, order=0.1, valve=0.18, sup="clamp", group="Components/SmallBore"):
    """Instrument, drain and sampling lines of small bore: runs of (points, dn, height)."""
    for i, (pts, dn, z) in enumerate(runs):
        line(c, pts, dn, z, order=order + 0.004 * i, valve=valve, sup=sup, group=group)


def bridge_posts(c, x, y, length, along, z, pitch=6.0):
    for k in range(int(length / pitch) + 1):
        px, py = (x + k * pitch, y) if along == "x" else (x, y + k * pitch)
        for o in (-2.3, 2.3):
            c.shell.box((0.3, 0.3, z), (px + (0 if along == "x" else o), py + (o if along == "x" else 0), z / 2), "steel_dark", name="post")
        c.shell.box((0.3, 5.0, 0.3) if along == "x" else (5.0, 0.3, 0.3), (px, py, z - 0.15), "steel_dark", name="cross_beam")


def trays(c, x, y, z, length, along="x", order=0.06, w=60):
    yaw = 0 if along == "x" else 90
    for k in range(int(length / 3)):
        px, py = (x + 3 * k, y) if along == "x" else (x, y + 3 * k)
        c.plant(f"cable_tray_{w}_l3", px, py, z, order=order, yaw=yaw, group="Components/Electrical")
        c.plant("cable_tray_bracket", px, py, z, order=order, yaw=yaw, group="Components/Electrical")


def slab(c, x0, y0, x1, y1, top=0.0, t=0.4, mat="floor_grey", name="floor", holes=()):
    """Floor slab with its top at `top` above the area level. holes: rectangles left open."""
    xs = sorted({x0, x1, *[v for h in holes for v in (h[0], h[2]) if x0 < v < x1]})
    ys = sorted({y0, y1, *[v for h in holes for v in (h[1], h[3]) if y0 < v < y1]})
    for i in range(len(xs) - 1):
        run = None
        for j in range(len(ys) - 1):
            mx, my = (xs[i] + xs[i + 1]) / 2, (ys[j] + ys[j + 1]) / 2
            solid = not any(h[0] < mx < h[2] and h[1] < my < h[3] for h in holes)
            if solid and run is None:
                run = ys[j]
            if run is not None and (not solid or j == len(ys) - 2):
                end = ys[j + 1] if solid else ys[j]
                c.shell.box((xs[i + 1] - xs[i], end - run, t), ((xs[i] + xs[i + 1]) / 2, (run + end) / 2, c.z0 + top - t / 2), mat, name=name)
                run = None


def wall(c, side, h, mat="paint_cream", t=0.3, openings=(), dado="paint_green", z0=0.0, rect=None, b=None):
    x0, y0, x1, y1 = rect or (c.x0, c.y0, c.x1, c.y1)
    zb = c.z0 + z0
    keep, c.shell = c.shell, (b or c.shell)
    if side in "sn":
        y = y0 + t / 2 if side == "s" else y1 - t / 2
        wall_x(c, x0, x1, y, h, list(openings), mat, t, zb)
        if dado and not openings:
            c.shell.box((x1 - x0, 0.02, 1.6), ((x0 + x1) / 2, y + (t / 2 + 0.01) * (1 if side == "s" else -1), zb + 0.8), dado, name="dado")
    else:
        x = x0 + t / 2 if side == "w" else x1 - t / 2
        wall_y(c, y0, y1, x, h, list(openings), mat, t, zb)
        if dado and not openings:
            c.shell.box((0.02, y1 - y0, 1.6), (x + (t / 2 + 0.01) * (1 if side == "w" else -1), (y0 + y1) / 2, zb + 0.8), dado, name="dado")
    c.shell = keep


def lamps(c, nx, ny, z, intensity=40000.0, fixture="highbay_light", size=2.0, margin=0.18):
    w, d = c.x1 - c.x0, c.y1 - c.y0
    for i in range(nx):
        for j in range(ny):
            fx = 0.5 if nx == 1 else margin + (1 - 2 * margin) * i / (nx - 1)
            fy = 0.5 if ny == 1 else margin + (1 - 2 * margin) * j / (ny - 1)
            c.light(c.x0 + w * fx, c.y0 + d * fy, z, size, size, intensity, fixture)


def scaffold(c, x, y, nx, nz, yaw=0, ny=1):
    """Scaffolding of nx by ny bays and nz lifts, introduced for the work."""
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                px, py = F.off(x, y, yaw, 2.5 * i, 1.2 * j)
                c.intro("scaffold_bay", px, py, 2.0 * k, yaw=yaw, group="Equipment/Temporary")


def cut_parts(c, x, y, yaw, n, state="segmented", holder="mesh_basket", kinds=None, z=0.19):
    """Detached parts in a holder. Every part is small and light enough for a compact arm."""
    kinds = kinds or ("tube_cut_d34_l200", "tube_cut_d34_l300", "tube_cut_d48_l250", "tube_cut_d21_l200", "tube_bent_d25", "tube_bent_d40",
                      "ibeam_cut_l200", "sheet_bracket_cut", "sheet_curved_cut", "tube_cut_d50_l150", "tube_cut_d50_l200")
    if holder:
        c.intro(holder, x, y, 0, state="in_use", yaw=yaw, group="Containers")
    for i in range(n):
        name = c.rng2.choice(kinds)
        px, py = F.off(x, y, yaw, -0.4 + 0.2 * (i % 5), -0.24 + 0.16 * ((i // 5) % 4))
        c.intro(name, px, py, z + 0.07 * (i // 20) + (0.03 if "sheet" in name else 0.045), state=state, yaw=yaw + c.rng2.choice((0, 90, 35, -20)),
                group="Components/Detached", handling="compact_arm")


def panda(c, x, y, z, yaw, rid, role):
    """The Franka Panda model of the WISEPACK cell (Apache 2.0), as a payload on a prim of its own."""
    path = f"/Area/Robots/{rid}"
    p = UsdGeom.Xform.Define(c.stage, path).GetPrim()
    xf = UsdGeom.Xformable(p)
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, c.z0 + z))
    xf.AddRotateZOp().Set(float(yaw))
    rob = UsdGeom.Xform.Define(c.stage, path + "/Robot").GetPrim()
    rob.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(0, 0, 0))    # the exported model stands 0.4 m above its origin
    d = os.path.dirname(c.stage.GetRootLayer().realPath)
    rob.GetPayloads().AddPayload(os.path.relpath(os.path.join(ROOT, PANDA), d), "/World/Panda")
    meta = dict(id=rid, assetType="compact_manipulator", assetName="franka_panda", areaId=c.area["id"], state="in_use", mobility="movable",
                origin="project", role=role, payloadKg=ARM_PAYLOAD_KG, reachM=ARM_REACH_M)
    set_meta(p, **meta)
    INVENTORY.append({"id": rid, "asset_type": "compact_manipulator", "asset_name": "franka_panda", "category": "robots", "area_id": c.area["id"],
                      "state": "in_use", "mobility": "movable", "asset_reference": None, "payload": PANDA, "position_m": [round(x, 3), round(y, 3), round(c.z0 + z, 3)],
                      "yaw_deg": float(yaw), "origin": "project", "role": role})


# ----------------------------------------------------------------------------- building envelopes
@own
def r_building(c):
    a = c.area
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, a["height"]
    w, d = x1 - x0, y1 - y0
    mat, t = a.get("wall", "concrete_panel"), 0.5
    UsdGeom.Xform.Define(c.stage, "/Area/Cut")
    cut = Builder(c.stage, "/Area/Cut")                              # south and east walls: hidden in the sectional view
    gates = a.get("gates", {})
    cut_sides, inner = a.get("cut", "se"), a.get("inner", "")       # inner: a wall shared with the next building
    for side in a.get("sides", "snwe"):
        b = cut if side in cut_sides else c.shell
        wall(c, side, H, mat, t, [tuple(g[:3]) for g in gates.get(side, [])], dado=None, rect=(x0 - t, y0 - t, x1 + t, y1 + t), b=b)
        if a.get("plinth", True) and side not in inner:              # darker base course
            keep, c.shell = c.shell, b
            if side in "sn" and not gates.get(side):
                yy = y0 - t - 0.03 if side == "s" else y1 + t + 0.03
                c.shell.box((w + 2 * t, 0.06, 1.2), ((x0 + x1) / 2, yy, 0.6), "concrete_heavy", name="plinth")
            if side in "we" and not gates.get(side):
                xx = x0 - t - 0.03 if side == "w" else x1 + t + 0.03
                c.shell.box((0.06, d + 2 * t, 1.2), (xx, (y0 + y1) / 2, 0.6), "concrete_heavy", name="plinth")
            c.shell = keep
        pitch = a.get("pilasters", 0)
        if pitch and side not in inner:                              # precast facade ribs
            n = int(round((w if side in "sn" else d) / pitch))
            for k in range(n + 1):
                if side in "sn":
                    px, py = x0 + k * w / n, (y0 - t - 0.2 if side == "s" else y1 + t + 0.2)
                else:
                    px, py = (x0 - t - 0.2 if side == "w" else x1 + t + 0.2), y0 + k * d / n
                if any(abs((px if side in "sn" else py) - g[0]) < g[1] / 2 for g in gates.get(side, [])):
                    continue
                b.box((0.7, 0.4, H) if side in "sn" else (0.4, 0.7, H), (px, py, H / 2), "concrete_aged", name="pilaster")
        for band in a.get("windows", []):
            if side not in band.get("sides", "snwe"):
                continue
            wa = CATALOG[band["asset"]]["size_m"][0]
            n = int((w if side in "sn" else d) / band["pitch"])
            grp = "Cut/Windows" if side in cut_sides else "Architecture/Windows"
            for k in range(n):
                o = (k + 0.5) * (w if side in "sn" else d) / n
                if any(abs(o + (x0 if side in "sn" else y0) - g[0]) < g[1] / 2 + wa / 2 for g in gates.get(side, [])) and band["z"] < 8:
                    continue
                for face in (-1, 1):                                 # outside and inside face of the wall
                    if side == "s":
                        c.put(band["asset"], x0 + o, y0 - t / 2 + face * (t / 2 + 0.04), band["z"], group=grp)
                    elif side == "n":
                        c.put(band["asset"], x0 + o, y1 + t / 2 + face * (t / 2 + 0.04), band["z"], group=grp)
                    elif side == "w":
                        c.put(band["asset"], x0 - t / 2 + face * (t / 2 + 0.04), y0 + o, band["z"], yaw=90, group=grp)
                    else:
                        c.put(band["asset"], x1 + t / 2 + face * (t / 2 + 0.04), y0 + o, band["z"], yaw=90, group=grp)
    for side, gs in gates.items():
        for g in gs:
            if len(g) > 3 and g[3]:
                gx, gy = (g[0], y0 - t if side == "s" else y1 + t) if side in "sn" else (x0 - t if side == "w" else x1 + t, g[0])
                c.put(g[3], gx, gy, 0, yaw={"s": 0, "n": 180, "w": 270, "e": 90}[side], group="Cut/Doors" if side in cut_sides else "Architecture/Doors")
    c.roof.box((w + 2 * t + 0.6, d + 2 * t + 0.6, 0.4), ((x0 + x1) / 2, (y0 + y1) / 2, H + 0.2), a.get("roof", "bitumen"), name="roof")
    for yy in (y0 - t - 0.2, y1 + t + 0.2):
        c.roof.box((w + 2 * t + 0.6, 0.25, 0.9), ((x0 + x1) / 2, yy, H + 0.75), "concrete_aged", name="parapet")
    for xx in (x0 - t - 0.2, x1 + t + 0.2):
        c.roof.box((0.25, d + 2 * t + 0.6, 0.9), (xx, (y0 + y1) / 2, H + 0.75), "concrete_aged", name="parapet")
    if a.get("monitors"):
        n = int(w / 18)
        for k in range(n):
            c.put("roof_monitor_12m", x0 + (k + 0.5) * w / n, (y0 + y1) / 2, H + 0.4, group="Roof/Monitors")
    if a.get("upper"):                                               # a higher central part, as on a reactor building
        u = a["upper"]
        c.roof.box((u[2] - u[0], u[3] - u[1], u[4]), ((u[0] + u[2]) / 2, (u[1] + u[3]) / 2, H + 0.4 + u[4] / 2), "concrete_panel", name="upper_part")
    if a.get("floors"):                                              # plain storeys of a building without modelled rooms
        for z in a["floors"]:
            c.shell.box((w, d, 0.3), ((x0 + x1) / 2, (y0 + y1) / 2, z - 0.15), "floor_grey", name="storey")
    for prim in c.stage.GetPrimAtPath("/Area/Cut").GetChildren():
        if prim.IsA(UsdGeom.Cube):
            UsdPhysics.CollisionAPI.Apply(prim)


# ----------------------------------------------------------------------------- turbine hall
def hall_structure(c, H, crane=None, girder="roof_girder_span36", crane_state="installed"):
    """Columns on both long sides, crane runway, roof girders, lights. The bay runs along X."""
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    col = "column_concrete_h26"
    for x in [x0 + 12 * k for k in range(int((x1 - x0) / 12) + 1)]:
        if x < x1 - 0.1 or c.area.get("last"):
            c.put(col, x, y0 + 0.45, 0, group="Architecture/Structure")
            c.put(col, x, y1 - 0.45, 0, yaw=180, group="Architecture/Structure")
    for x in [x0 + 6 + 12 * k for k in range(int((x1 - x0) / 12))]:
        c.put("crane_runway_girder_12m", x, y0 + 1.0, 15.45, group="Architecture/Structure")
        c.put("crane_runway_girder_12m", x, y1 - 1.0, 15.45, group="Architecture/Structure")
    for x in [x0 + 3 + 6 * k for k in range(int((x1 - x0) / 6))]:
        c.put(girder, x, (y0 + y1) / 2, H - 2.25, group="Roof/Structure")
    if crane:
        c.put(crane[0], crane[1], (y0 + y1) / 2, 18.45, state=crane_state, group="Equipment/Cranes", **({"origin": "plant"} if F.OUT["staged"] else {}))
    lamps(c, max(2, int((x1 - x0) / 12)), 3, H - 3.0, 70000.0, size=2.5)


@own
def r_turbine_bay(c):
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    xc, yc = x0 + 18.0, y0 + 15.0
    slab(c, x0, y0, x1, y1, mat="floor_ochre")
    hall_structure(c, H, crane=("bridge_crane_heavy_span34", x0 + 8.0) if c.area.get("crane") else None)
    g = "Equipment/Turbine"
    c.plant("turbine_pedestal", xc, yc, 0, order=0.97, group="Architecture/Foundations")
    c.plant("turbine_hp_casing", xc - 10.5, yc, 7.0, order=0.62, group=g)
    c.plant("turbine_lp_casing", xc - 2.5, yc, 7.0, order=0.72, group=g)
    c.plant("generator_unit", xc + 6.5, yc, 7.0, order=0.8, group=g)
    c.plant("turbine_crossover_pipe", xc - 6.5, yc, 8.2, order=0.5, group=g)
    c.plant("condenser_unit", xc - 2.5, yc, 0, order=0.9, group=g)
    for k, dx in enumerate((-8.5, 7.5)):
        c.plant("moisture_separator_reheater", xc + dx, y0 + 5.2, 0, order=0.42 + 0.03 * k, group=g)
    for k in range(4):
        c.plant("feedwater_heater_vertical", x0 + 5.0 + 4.2 * k, y1 - 8.5, 0, order=0.35 + 0.02 * k, group=g)
    c.plant("feedwater_pump_set", x0 + 27.0, y1 - 8.0, 0, order=0.38, group=g)
    c.plant("feedwater_pump_set", x0 + 27.0, y1 - 11.5, 0, order=0.4, group=g)
    for k in range(3):
        c.plant("pump_unit_large", xc - 12 + 2.6 * k, yc - 7.2, 0, order=0.3, yaw=90, group=g)
    # steam, circulating water and auxiliary lines
    for dy in (-1.0, 1.0):
        line(c, [(xc - 10.1 + dy, y1 - 0.2), (xc - 10.1 + dy, yc + 1.0)], 500, 12.0, order=0.46, ins=1.0, valve=0.0)
    for dx in (-1.7, 1.7):
        line(c, [(xc - 2.5 + dx, yc - 5.2), (xc - 2.5 + dx, y0 + 0.4)], 1200, 1.6, order=0.86, valve=0.0)
        line(c, [(xc - 2.5 + dx, yc + 5.2), (xc - 2.5 + dx, yc + 11.0)], 1200, 1.6, order=0.86, valve=0.0)
    line(c, [(xc - 8.5, y0 + 6.8), (xc - 8.5, yc - 6.0), (xc - 4.5, yc - 6.0)], 800, 4.4, order=0.44, valve=0.0)
    line(c, [(x0 + 3.0, y1 - 6.5), (x0 + 20.0, y1 - 6.5), (x0 + 20.0, y1 - 10.0), (x0 + 24.0, y1 - 10.0)], 300, 1.0, order=0.33, ins=0.5, sup="floor")
    line(c, [(x0 + 3.0, y1 - 10.6), (x0 + 19.0, y1 - 10.6)], 400, 2.4, order=0.34, ins=0.6, sup="floor", valve=0.15)
    for k, dy in enumerate((-5.8, 5.8)):                             # oil and service lines hung below the foundation deck
        for j, dn in enumerate((50, 80, 100)):
            line(c, [(xc - 14.0, yc + dy + 0.3 * j * (1 if dy > 0 else -1)), (xc + 14.0, yc + dy + 0.3 * j * (1 if dy > 0 else -1))], dn, 5.2,
                 order=0.2, sup="hanger", valve=0.12)
    rack(c, x0 + 0.5, y0 + 2.9, 35.0, "x", tiers=4, lanes=7, order=0.12)
    trays(c, x0 + 0.5, y1 - 1.5, 9.0, 33.0, order=0.08)
    trays(c, x0 + 0.5, y1 - 2.2, 9.4, 33.0, order=0.08, w=30)
    for k in range(6):
        c.plant("cabinet_electrical_3door", xc + 3.0 + 2.6 * k, y0 + 9.5, 0, order=0.25, group="Equipment/Electrical")
    for k in range(4):
        c.plant("instrument_rack", xc - 13 + 3.5 * k, yc + 7.4, 0, order=0.15, group="Components/Instruments")
    # lubricating oil unit and small-bore lines at the foundation
    c.plant("tank_horizontal_d12_l4", xc + 11.0, yc - 8.6, 0, order=0.32, group=g, note="oil tank")
    c.plant("heat_exchanger_l5", xc + 4.5, yc - 8.8, 0, order=0.3, group=g, note="oil cooler")
    for k in range(2):
        c.plant("pump_unit_small", xc + 7.6 + 1.4 * k, yc - 7.4, 0, order=0.28, group=g)
    line(c, [(xc + 1.0, yc - 7.6), (xc + 13.0, yc - 7.6)], 100, 0.9, order=0.24, sup="floor", valve=0.2)
    line(c, [(xc + 1.0, yc - 8.0), (xc + 13.0, yc - 8.0)], 80, 1.3, order=0.24, sup="floor", valve=0.2)
    small_bore(c, [([(xc - 14.5, yc + sy * (5.25 + 0.09 * j)), (xc + 14.5, yc + sy * (5.25 + 0.09 * j))], dn, 1.2 + 0.45 * j)
                   for sy in (-1, 1) for j, dn in enumerate((25, 15, 40, 25))], order=0.16, sup=None)
    small_bore(c, [([(xc - 15.2 + 30.4 * i, yc - 4.0), (xc - 15.2 + 30.4 * i, yc + 4.0)], dn, 1.6 + 0.5 * j) for i in (0, 1) for j, dn in enumerate((25, 40))],
               order=0.17, sup=None)
    for k in range(5):                                               # handrails round the turbine deck
        for sy in (-1, 1):
            c.plant("railing_6m", xc - 12.4 + 6.2 * k, yc + sy * 4.95, 7.0, order=0.82, group="Architecture/Access")
    for k in range(3):
        c.plant("junction_box", xc - 9.0 + 9.0 * k, yc - 5.4, 0, order=0.14, group="Components/Instruments")
        c.plant("junction_box", xc - 9.0 + 9.0 * k, yc + 5.4, 0, order=0.14, yaw=180, group="Components/Instruments")
    c.put("stair_h7", xc - 15.6 - 9.95, yc - 3.5, 0, group="Architecture/Access")
    c.put("stair_h7", xc + 15.6 + 9.95, yc + 3.5, 0, yaw=180, group="Architecture/Access")
    if c.plan.get("works"):
        p = c.progress
        if c.phase == "dismantling":
            scaffold(c, xc - 13.5, yc - 6.2, 4, 4)
            scaffold(c, xc + 2.0, yc + 5.2, 4, 4)
            c.intro("rail_mounted_manipulator", x0 + 18.0, y0 + 6.6, 0, group="Robots", role="cutting pipework on the rack")
            c.intro("demolition_machine_tracked", xc - 9.0, yc + 9.0, 0, yaw=200, group="Robots", role="cutting and pulling out pipework")
            c.intro("heavy_manipulator_skid", xc + 9.0, yc - 8.5, 0, yaw=90, group="Robots", role="holding and cutting large parts")
            c.intro("remote_operation_console", x0 + 3.5, yc - 2.0, 0, yaw=90, group="Equipment/Temporary")
            for k in range(3):
                c.intro("iso_container_20ft_open", x0 + 5.0 + 7.5 * k, y0 + 11.0 if k else y0 + 12.5, 0, state="in_use" if k else "awaiting_transport", group="Containers")
            for k in range(4):
                c.intro("floodlight_tripod", x0 + 4.0 + 9.0 * k, yc + 9.5, 0, yaw=250, group="Equipment/Temporary")
            c.intro("site_distribution_board", x0 + 2.0, y0 + 8.0, 0, group="Equipment/Temporary")
            if p > 0.45:
                c.intro("casing_half_on_timber", x1 - 6.5, y0 + 10.0, 0, state="awaiting_transport", yaw=90, group="Equipment/Removed", handling="crane")
            if p > 0.6:
                c.intro("turbine_rotor_on_stands", x1 - 7.0, yc + 12.0, 0, state="awaiting_transport", group="Equipment/Removed", handling="crane")
            cut_parts(c, x0 + 14.0, y0 + 9.2, 0, 16, holder="mesh_basket")
            cut_parts(c, x0 + 16.0, y0 + 9.2, 0, 12, holder="mesh_basket")
        elif c.phase == "cleared":                                   # the cleared bay serves as a temporary segmentation and buffer area
            c.intro("band_saw_large", xc - 6.0, yc, 0, group="Equipment/Temporary")
            for k in range(3):
                c.intro("sg_section_l25" if k % 2 else "sg_section_l15", xc + 3.0 + 5.0 * k, yc + 1.0, 0, state="segmented", group="Equipment/Removed", handling="crane")
            c.intro("heavy_manipulator_skid", xc - 6.0, yc - 5.5, 0, yaw=90, group="Robots", role="guiding the cut on a vessel section")
            c.intro("containment_tent_9x6", xc - 6.0, yc + 9.5, 0, group="Equipment/Temporary")
            c.intro("mobile_filter_unit", xc - 12.5, yc + 11.0, 0, group="Equipment/Temporary")
            for i in range(4):
                for j in range(3):
                    c.intro("iso_container_20ft_open" if j == 0 else "container_lidded_17x13", x0 + 5.0 + (7.0 if j == 0 else 2.4) * i, y0 + 5.0 + 4.0 * j, 0,
                            state="packaged" if j else "awaiting_transport", group="Containers")
            c.intro("transport_platform_heavy", xc + 10.0, y0 + 8.0, 0, yaw=30, state="in_use", mobility="mobile", group="Robots", role="moving containers")
            c.intro("forklift_generic", xc + 2.0, y0 + 9.0, 0, yaw=120, mobility="mobile", group="Robots")
            for k in range(4):
                c.intro("safety_barrier", xc - 11.0 + 2.2 * k, yc - 9.0, 0, group="Equipment/Temporary")


@own
def r_th_laydown(c):
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    xc = (x0 + x1) / 2
    slab(c, x0, y0, x1, y1, mat="floor_grey")
    hall_structure(c, H)
    for k in range(3):
        c.put("rail_track_12m", xc, y0 + 6 + 12 * k, 0, yaw=90, group="Architecture/Rail")
    c.plant("lifting_beam", xc - 3.5, y1 - 6.0, 4.0, order=0.99, yaw=90, group="Equipment/Lifting")
    for k in range(3):
        c.plant("cabinet_electrical_3door", x0 + 1.2, y1 - 4.0 - 2.6 * k, 0, order=0.3, yaw=90, group="Equipment/Electrical")
    if c.plan.get("works"):
        c.intro("rail_flat_wagon", xc, y0 + 9.0, 0.23, yaw=90, state="in_use", mobility="mobile", group="Robots")
        c.intro("casing_half_on_timber", xc, y0 + 9.0, 1.53, state="awaiting_transport", yaw=90, group="Equipment/Removed", handling="crane")
        c.intro("turbine_rotor_on_stands", xc + 0.2, y0 + 24.0, 0, state="awaiting_transport", yaw=90, group="Equipment/Removed", handling="crane")
        for k in range(3):
            c.intro("safety_barrier", x0 + 1.5, y0 + 18 + 2.2 * k, 0, yaw=90, group="Equipment/Temporary")


@own
def r_th_gallery(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    c.shell.box((x1 - x0, y1 - y0, 0.12), ((x0 + x1) / 2, (y0 + y1) / 2, c.z0 - 0.06), "galvanised", name="deck")
    for k in range(int((x1 - x0) / 6)):
        c.shell.box((0.3, y1 - y0, 0.5), (x0 + 3 + 6 * k, (y0 + y1) / 2, c.z0 - 0.37), "steel_dark", name="beam")
        c.shell.box((0.3, 0.3, c.z0 - 0.6), (x0 + 3 + 6 * k, y0 + 0.3, (c.z0 - 0.6) / 2), "steel_dark", name="post")
        c.put("railing_6m", x0 + 3 + 6 * k, y0 + 0.05, 0, group="Architecture/Access")
    for j, dn in enumerate((150, 100, 80, 80, 50, 200)):
        line(c, [(x0 + 0.5, y1 - 0.9 - 0.45 * j), (x1 - 0.5, y1 - 0.9 - 0.45 * j)], dn, 0.5 + 0.3 * (j % 2), order=0.18, ins=0.2, sup="floor", valve=0.14)
    trays(c, x0 + 0.5, y0 + 1.2, 2.6, x1 - x0 - 1.0, order=0.1)
    for k in range(int((x1 - x0) / 9)):
        c.plant("instrument_rack" if k % 2 else "junction_box", x0 + 4.5 + 9 * k, y0 + 2.0, 0, order=0.14, group="Components/Instruments")
    c.put("stair_h7", x0 + 2.0, y0 - 0.6, -c.z0, group="Architecture/Access")
    lamps(c, max(2, int((x1 - x0) / 14)), 1, 5.0, 15000.0, "strip_light", 1.5)


# ----------------------------------------------------------------------------- intermediate building
def storey(c, floor_mat="floor_green", h=None, partitions=(), lights=(4, 1), inten=16000.0, wall_mat="paint_cream"):
    """One storey inside a building envelope: floor slab, ceiling lights, optional partitions across the long axis."""
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    slab(c, x0, y0, x1, y1, mat=floor_mat, t=0.5)
    for px in partitions:
        wall_y(c, y0, y1, px, (h or c.h) - 0.6, [((y0 + y1) / 2, 2.4, 2.6)], wall_mat, 0.25, c.z0)
    lamps(c, lights[0], lights[1], (h or c.h) - 0.9, inten, "pendant_lamp_old", 1.6)


@own
def r_switchgear(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    storey(c, "floor_grey", lights=(5, 1))
    n = int((x1 - x0 - 6) / 1.0)
    for k in range(n):
        c.plant("switchgear_cubicle_old", x0 + 3.5 + 1.0 * k, y0 + 3.2, 0, order=0.5, group="Equipment/Electrical")
        c.plant("switchgear_cubicle_old", x0 + 3.5 + 1.0 * k, y1 - 3.2, 0, order=0.55, yaw=180, group="Equipment/Electrical")
    for y in (y0 + 3.2, y1 - 3.2, (y0 + y1) / 2):
        trays(c, x0 + 1.0, y, 5.0, x1 - x0 - 2.0, order=0.3)
    for k in range(4):
        c.plant("cabinet_electrical_3door", x0 + 6 + 11 * k, y1 - 0.8, 0, order=0.45, yaw=180, group="Equipment/Electrical")
    if c.plan.get("works") and c.phase == "dismantling":
        c.intro("mobile_manipulator_tracked", x0 + 8.0, (y0 + y1) / 2, 0, mobility="mobile", group="Robots", role="removing cables and small cabinets")
        cut_parts(c, x0 + 11.0, (y0 + y1) / 2, 0, 10)
        c.intro("site_distribution_board", x0 + 2.0, (y0 + y1) / 2, 0, group="Equipment/Temporary")


@own
def r_control_room(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    storey(c, "floor_green", partitions=(x0 + 0.15, x1 - 0.15), lights=(4, 2), inten=12000.0)
    xc = (x0 + x1) / 2
    n = int((x1 - x0 - 5) / 1.62)
    for k in range(n):
        c.plant("control_panel_upright", x0 + 2.8 + 1.62 * k, y1 - 1.4, 0, order=0.4, group="Equipment/Control")
    for k in range(n - 4):
        c.plant("control_panel_desk", x0 + 6.0 + 1.62 * k, y1 - 5.2, 0, order=0.45, yaw=0, group="Equipment/Control")
    for k in range(n):                                               # relay cabinets behind the panel wall
        if k % 2 == 0:
            c.plant("cabinet_electrical_1door", x0 + 2.8 + 1.62 * k, y1 - 3.0, 0, order=0.38, yaw=180, group="Equipment/Electrical")
    for k in range(3):
        c.plant("control_desk", xc - 5 + 5 * k, y0 + 3.6, 0, order=0.5, yaw=180, group="Equipment/Control")
    for k in range(6):
        c.plant("cabinet_electrical_1door", x0 + 1.6, y0 + 2.0 + 1.0 * k, 0, order=0.35, yaw=90, group="Equipment/Electrical")
    trays(c, x0 + 1.0, y1 - 0.8, 5.2, x1 - x0 - 2.0, order=0.3)
    c.put("wall_stripe_marker", xc, y0 + 0.35, 0, group="Architecture/Fixtures")


@own
def r_pipe_gallery(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    storey(c, "floor_grey", lights=(6, 1), inten=14000.0)
    rack(c, x0 + 1.0, y0 + 3.4, x1 - x0 - 2.0, "x", tiers=3, lanes=8, order=0.25)
    rack(c, x0 + 1.0, y1 - 3.4, x1 - x0 - 2.0, "x", tiers=3, lanes=8, dns=(80, 100, 150, 200, 300), order=0.3, z0=0)
    for k in range(int((x1 - x0) / 12)):
        c.plant("valve_motor_dn300", x0 + 6 + 12 * k, (y0 + y1) / 2, 0.6, order=0.28, yaw=90, group="Components/Pipework")
        c.plant("instrument_rack", x0 + 9 + 12 * k, (y0 + y1) / 2 + 0.2, 0, order=0.2, yaw=90, group="Components/Instruments")
    trays(c, x0 + 1.0, (y0 + y1) / 2 - 0.6, 5.2, x1 - x0 - 2.0, order=0.15)
    if c.plan.get("works") and c.phase == "dismantling":
        c.intro("rail_mounted_manipulator", x0 + 14.0, (y0 + y1) / 2 - 0.2, 0, group="Robots", role="cutting pipework on the rack")
        c.intro("mobile_manipulator_tracked", x0 + 24.0, (y0 + y1) / 2, 0, yaw=180, mobility="mobile", group="Robots", role="collecting cut pieces")
        for k in range(3):
            cut_parts(c, x0 + 27.0 + 1.6 * k, (y0 + y1) / 2 + 0.3, 90, 14)
        c.intro("floodlight_tripod", x0 + 6.0, (y0 + y1) / 2, 0, group="Equipment/Temporary")


@own
def r_deaerator_deck(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    storey(c, "floor_grey", lights=(5, 1), inten=30000.0)
    yc = (y0 + y1) / 2
    n = int((x1 - x0) / 19)
    for k in range(n):
        xx = x0 + 10.5 + 19 * k
        c.plant("deaerator_tank", xx, yc + 1.0, 0, order=0.7 + 0.03 * k, group="Equipment/Feedwater")
        line(c, [(xx - 6.0, yc - 3.0), (xx + 6.0, yc - 3.0)], 300, 1.2, order=0.4, ins=0.6, sup="floor", valve=0.2)
        c.put("platform_6x3_h5", xx, yc - 3.6, 0, group="Architecture/Access")
        small_bore(c, [([(xx - 7.0, yc + 3.6 + 0.12 * j), (xx + 7.0, yc + 3.6 + 0.12 * j)], dn, 0.8 + 0.4 * j) for j, dn in enumerate((40, 25, 15))], order=0.3, sup=None)
        c.plant("instrument_rack", xx + 7.6, yc + 2.0, 0, order=0.25, yaw=90, group="Components/Instruments")
    line(c, [(x0 + 1.0, y0 + 1.0), (x1 - 1.0, y0 + 1.0)], 400, 2.2, order=0.45, ins=1.0, sup="floor", valve=0.1)
    line(c, [(x0 + 1.0, y1 - 0.9), (x1 - 1.0, y1 - 0.9)], 200, 1.4, order=0.35, ins=0.4, sup="floor", valve=0.12)
    trays(c, x0 + 1.0, y0 + 2.0, 6.0, x1 - x0 - 2.0, order=0.2)


# ----------------------------------------------------------------------------- reactor building, ground level
def heavy_walls(c, sides, h, doors=None, t=1.0):
    doors = doors or {}
    for s in sides:
        wall(c, s, h, "concrete_heavy", t, doors.get(s, ()), dado=None)


@own
def r_sg_compartment(c):
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
    slab(c, x0, y0, x1, y1, mat="floor_grey", t=1.0)
    heavy_walls(c, "snwe", H, {"s": [(xc - 12, 2.0, 2.4)], "e" if c.area.get("door_side", "e") == "e" else "w": [(yc + 10, 2.0, 2.4)]})
    c.put("door_shielded", xc - 12, y0 + 0.5, 0, group="Architecture/Doors")
    for s, (px, py, sx, sy) in {"s": (xc, yc - 4.9, 10.6, 0.8), "n": (xc, yc + 4.9, 10.6, 0.8), "w": (xc - 4.9, yc, 0.8, 9.0), "e": (xc + 4.9, yc, 0.8, 9.0)}.items():
        c.shell.box((sx, sy, H + 0.5), (px, py, (H + 0.5) / 2), "concrete_heavy", name="reactor_shaft")
    c.plant("reactor_vessel_inactive", xc, yc, -1.0, order=0.99, group="Equipment/Reactor", handling="crane")
    g = "Equipment/Primary"
    for k, sx in enumerate((-1, 1)):
        for j in range(3):                                           # three loops on each side of the shaft
            sgx = xc + sx * (7.6 + 4.2 * j)
            loop = 3 * k + j + 1
            c.plant("steam_generator_horizontal", sgx, yc, 1.2, order=0.55 + 0.05 * (j + 3 * k), yaw=90, group=g, handling="crane", loop=loop)
            for py in (yc - 3.4, yc + 3.4):
                c.shell.box((2.4, 0.8, 1.2), (sgx, py, 0.6), "concrete_heavy", name="sg_plinth")
            pyp = yc + (11.0 if j % 2 == 0 else -11.0) * (1 if k == 0 else -1)
            c.plant("main_coolant_pump", sgx, pyp, 0, order=0.42 + 0.02 * j, group=g, handling="crane", loop=loop)
            c.plant("main_isolation_valve", sgx - sx * 1.9, yc + (pyp - yc) * 0.68, 0, order=0.36, yaw=90, group=g, handling="crane", loop=loop)
            # loop pipes: from the shaft to the steam generator, on to the pump
            line(c, [(xc + sx * 5.3, yc + (j - 1) * 1.6), (sgx - sx * 1.0, yc + (j - 1) * 1.6)], 500, 1.0, order=0.3, valve=0.0)
            line(c, [(sgx, yc + (pyp - yc) * 0.15), (sgx, pyp - (1.6 if pyp > yc else -1.6))], 500, 1.0, order=0.31, valve=0.0)
    for k, sx in enumerate((-1, 1)):                                 # blow-down and instrument lines beside every steam generator
        for j in range(3):
            sgx = xc + sx * (7.6 + 4.2 * j)
            small_bore(c, [([(sgx + sx * 1.85, yc - 5.2), (sgx + sx * 1.85, yc + 5.2)], 25, 0.9), ([(sgx + sx * 1.95, yc - 5.2), (sgx + sx * 1.95, yc + 5.2)], 15, 1.5),
                           ([(sgx - sx * 1.85, yc - 4.0), (sgx - sx * 1.85, yc + 4.0)], 40, 0.6)], order=0.2 + 0.03 * (j + 3 * k), sup=None)
            c.plant("junction_box", sgx, yc - 6.6, 0, order=0.16, group="Components/Instruments")
    c.plant("pressuriser_vessel", xc + 3.2, yc + 11.5, 0, order=0.6, group=g, handling="crane")
    for k, yy in enumerate((y0 + 1.6, y1 - 1.6)):                    # small-bore and auxiliary lines along the walls
        for j, dn in enumerate((25, 40, 50, 80, 25, 40, 100)):
            line(c, [(x0 + 1.6, yy + (0.22 * j if k == 0 else -0.22 * j)), (x1 - 1.6, yy + (0.22 * j if k == 0 else -0.22 * j))], dn, 2.4 + 0.35 * (j % 3),
                 order=0.12 + 0.01 * j, sup="hanger", valve=0.12)
    for k, xx in enumerate((x0 + 1.6, x1 - 1.6)):
        for j, dn in enumerate((40, 50, 80, 150)):
            line(c, [(xx + (0.3 * j if k == 0 else -0.3 * j), y0 + 2.5), (xx + (0.3 * j if k == 0 else -0.3 * j), y1 - 2.5)], dn, 3.2 + 0.3 * j,
                 order=0.14, sup="hanger", valve=0.1, ins=0.3)
    trays(c, x0 + 1.5, y0 + 1.3, 6.5, x1 - x0 - 3.0, order=0.06)
    trays(c, x0 + 1.5, y1 - 1.3, 6.5, x1 - x0 - 3.0, order=0.06)
    for k, sx in enumerate((-1, 1)):                                 # service platforms over the steam generators
        for j in range(2):
            c.plant("platform_6x3_h5", xc + sx * 11.8, yc - 9.0 + 18.0 * j, 0, order=0.26, yaw=0, group="Architecture/Access")
        c.plant("stair_h5", xc + sx * 16.4, y0 + 2.2 if sx < 0 else y1 - 2.2, 0, order=0.26, yaw=0 if sx < 0 else 180, group="Architecture/Access")
        for j in range(3):
            c.plant("instrument_rack", xc + sx * (7.0 + 4.0 * j), y0 + 1.8, 0, order=0.1, group="Components/Instruments")
    for i in range(3):
        for j in range(2):
            c.light(x0 + 6 + 12 * i, y0 + 7 + 16 * j, H - 0.8, 2.0, 2.0, 130000.0, "highbay_light")
    if c.plan.get("works") and c.phase == "dismantling":
        sx = -1
        scaffold(c, xc - 17.0, yc - 8.6, 5, 3)
        scaffold(c, xc - 17.0, yc + 7.6, 5, 3)
        c.intro("wire_saw_frame", xc - 9.5, yc - 10.5, 0, group="Equipment/Temporary", role="cutting a loop pipe")
        c.intro("rail_mounted_manipulator", xc + 11.5, yc - 9.3, 0, group="Robots", role="cutting small-bore lines and supports")
        c.intro("heavy_manipulator_skid", xc + 6.5, yc + 9.0, 0, yaw=200, group="Robots", role="holding large pipe sections during cutting")
        c.intro("demolition_machine_tracked", xc - 6.0, yc + 10.5, 0, yaw=160, group="Robots", role="removing insulation and supports")
        c.intro("mobile_manipulator_tracked", xc + 13.0, yc + 12.0, 0, yaw=-90, mobility="mobile", group="Robots", role="collecting cut pieces")
        c.intro("containment_tent_6x4", xc + 13.5, yc - 12.0, 0, group="Equipment/Temporary")
        for k in range(2):
            c.intro("mobile_filter_unit", xc + 8.5 + 1.9 * k, yc - 13.0, 0, group="Equipment/Temporary")
        for k in range(4):
            c.intro("floodlight_tripod", x0 + 3.0 + 9.5 * k, y0 + 2.6, 0, yaw=80, group="Equipment/Temporary")
        for k in range(3):
            cut_parts(c, xc + 9.0 + 1.5 * k, yc + 12.6, 0, 18)
        for k in range(3):
            c.intro("container_lidded_17x13", x0 + 3.0, yc - 3.0 + 2.0 * k, 0, state="packaged" if k else "in_use", group="Containers")
        c.intro("site_distribution_board", x0 + 2.2, y1 - 3.0, 0, group="Equipment/Temporary")


@own
def r_transport_corridor(c):
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    xc = (x0 + x1) / 2
    slab(c, x0, y0, x1, y1, mat="floor_grey", t=1.0)
    for k in range(3):
        c.put("rail_track_12m", xc, y1 - 6 - 12 * k, 0, yaw=90, group="Architecture/Rail")
    for k in range(4):
        c.light(xc, y0 + 5 + 10.5 * k, H - 0.8, 2.0, 2.0, 50000.0)
    line(c, [(x0 + 0.8, y0 + 1.0), (x0 + 0.8, y1 - 1.0)], 150, 6.0, order=0.2, sup="hanger", valve=0.1)
    line(c, [(x1 - 0.8, y0 + 1.0), (x1 - 0.8, y1 - 1.0)], 100, 6.0, order=0.2, sup="hanger", valve=0.1)
    trays(c, x0 + 0.7, y0 + 1.0, 7.0, y1 - y0 - 2.0, along="y", order=0.1)
    for k in range(6):
        c.plant("shield_block", x1 - 1.4, y0 + 8.0 + 0.8 * k, 0, order=0.9, yaw=90, group="Equipment/Shielding", handling="crane")
        c.plant("shield_block", x1 - 1.4, y0 + 8.0 + 0.8 * k, 0.75, order=0.9, yaw=90, group="Equipment/Shielding", handling="crane")
    if c.plan.get("works"):
        c.intro("rail_flat_wagon", xc, y1 - 12.0, 0.23, yaw=90, state="in_use", mobility="mobile", group="Robots")
        for k in range(3):
            c.intro("concrete_container", xc, y1 - 15.5 + 3.4 * k, 1.53, state="awaiting_transport", group="Containers", handling="crane")
        c.intro("transport_platform_heavy", xc - 1.5, y0 + 14.0, 0, yaw=90, mobility="mobile", group="Robots", role="moving containers to the wagon")
        c.intro("container_lidded_17x13", xc - 1.5, y0 + 14.0, 0.53, state="packaged", group="Containers")
        for k in range(2):
            c.intro("remote_operation_console", x0 + 2.2, y0 + 20.0 + 4.0 * k, 0, yaw=90, group="Equipment/Temporary")


@own
def r_service_rooms(c):
    """A strip of rooms beside the compartments: pumps, small vessels, valves, ventilation, small-bore lines."""
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    along = "x" if (x1 - x0) > (y1 - y0) else "y"
    L = (x1 - x0) if along == "x" else (y1 - y0)
    slab(c, x0, y0, x1, y1, mat="floor_ochre", t=1.0)
    n = max(1, int(L / 10.5))
    kind = c.area.get("content", "pumps")
    for k in range(1, n):
        if along == "x":
            wall_y(c, y0, y1, x0 + k * L / n, H - 0.5, [((y0 + y1) / 2, 1.6, 2.3)], "paint_cream", 0.3, c.z0)
        else:
            wall_x(c, x0, x1, y0 + k * L / n, H - 0.5, [((x0 + x1) / 2, 1.6, 2.3)], "paint_cream", 0.3, c.z0)
    for k in range(n):
        o = (k + 0.5) * L / n
        px, py = (x0 + o, (y0 + y1) / 2) if along == "x" else ((x0 + x1) / 2, y0 + o)
        c.light(px, py, 4.5, 1.6, 1.6, 22000.0, "pendant_lamp_old")
        yaw = 0 if along == "x" else 90
        if kind == "pumps":
            for j in range(2):
                qx, qy = F.off(px, py, yaw, -2.5 + 5.0 * j, -1.2)
                c.plant("pump_unit_large", qx, qy, 0, order=0.4, yaw=yaw, group="Equipment/Process")
            qx, qy = F.off(px, py, yaw, 0.0, 1.4)
            c.plant("tank_horizontal_d12_l4", qx, qy, 0, order=0.6, yaw=yaw, group="Equipment/Process")
        elif kind == "ventilation":
            qx, qy = F.off(px, py, yaw, -1.0, 0.6)
            c.plant("filter_bank_housing", qx, qy, 0, order=0.5, yaw=yaw, group="Equipment/Ventilation")
            qx, qy = F.off(px, py, yaw, 3.6, -0.6)
            c.plant("axial_fan_large", qx, qy, 0, order=0.45, yaw=yaw, group="Equipment/Ventilation")
        else:
            for j in range(3):
                qx, qy = F.off(px, py, yaw, -3.0 + 3.0 * j, 1.5)
                c.plant("ion_exchange_column" if j % 2 else "tank_vertical_d15_h3", qx, qy, 0, order=0.5, group="Equipment/Process")
            qx, qy = F.off(px, py, yaw, 0, -1.8)
            c.plant("instrument_rack", qx, qy, 0, order=0.2, yaw=yaw, group="Components/Instruments")
    for j, dn in enumerate((25, 40, 50, 80, 100, 40, 25)):               # lines run through all rooms of the strip
        o = 0.5 + 0.22 * j
        pts = [(x0 + 0.6, y1 - o), (x1 - 0.6, y1 - o)] if along == "x" else [(x1 - o, y0 + 0.6), (x1 - o, y1 - 0.6)]
        line(c, pts, dn, 2.6 + 0.4 * (j % 3), order=0.15 + 0.01 * j, sup="hanger", valve=0.14, ins=0.2)
    if kind == "ventilation":
        pts = [(x0 + 1.0, y0 + 1.2), (x1 - 1.0, y0 + 1.2)] if along == "x" else [(x0 + 1.2, y0 + 1.0), (x0 + 1.2, y1 - 1.0)]
        (ax, ay), (bx, by) = pts
        for k in range(int(L / 6) - 1):
            c.plant("duct_round_d08_l6", ax + (6 * k if along == "x" else 0), ay + (0 if along == "x" else 6 * k), 6.5, order=0.3, yaw=0 if along == "x" else 90,
                    group="Components/Ventilation")
    if along == "x":
        trays(c, x0 + 0.6, y0 + 0.7, 5.5, L - 1.2, order=0.08)
    else:
        trays(c, x0 + 0.7, y0 + 0.6, 5.5, L - 1.2, along="y", order=0.08)
    if c.plan.get("works") and c.phase == "dismantling":
        px, py = (x0 + L / (2 * n), (y0 + y1) / 2) if along == "x" else ((x0 + x1) / 2, y0 + L / (2 * n))
        c.intro("mobile_manipulator_tracked", px, py - (0.3 if along == "x" else 0), 0, yaw=90, mobility="mobile", group="Robots", role="cutting small-bore lines")
        cut_parts(c, px + (2.5 if along == "x" else 0), py + (0 if along == "x" else 2.5), 0, 14)
        c.intro("floodlight_tripod", px - (2.5 if along == "x" else 0), py - (0 if along == "x" else 2.5), 0, group="Equipment/Temporary")


# ----------------------------------------------------------------------------- reactor building, operating level
def slab_fields(c):
    """Positions of the removable slab fields over the steam generator rows, in hall coordinates."""
    u = c.area["unit_rect"]                                          # compartment below: [x0, y0, x1, y1]
    xc, yc = (u[0] + u[2]) / 2, (u[1] + u[3]) / 2
    return xc, yc, [(xc - 17.0, yc - 7.5, xc - 5.0, yc + 7.5), (xc + 5.0, yc - 7.5, xc + 17.0, yc + 7.5)]


@own
def r_reactor_hall(c):
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    xc, yc, fields = slab_fields(c)
    well = (xc - 4.0, yc - 4.0, xc + 4.0, yc + 4.0)
    slab(c, x0, y0, x1, y1, mat="floor_green", t=0.6, holes=[well] + fields)
    for f in fields:                                                 # removable slabs, 6 x 1.5 m, two columns of ten
        for i in range(2):
            for j in range(10):
                c.plant("shield_slab", f[0] + 3.0 + 6.0 * i, f[1] + 0.75 + 1.5 * j, -0.6, order=0.05 + 0.03 * (9 - abs(j - 4.5)) + (0.0 if f[0] < xc else 0.45),
                        group="Equipment/Slabs", handling="crane")
    c.plant("reactor_protective_cover", xc, yc, 0, order=0.5, group="Equipment/Reactor", handling="crane")
    for k in range(4):                                               # well curb
        a = k * 90
        px, py = F.off(xc, yc, a, 4.15, 0)
        c.shell.box((0.3, 8.6, 0.25) if k % 2 == 0 else (8.6, 0.3, 0.25), (px, py, c.z0 + 0.125), "yellow", name="curb")
    # storage pool beside the well: drained, lined and partly covered (representation only)
    px0 = xc - 5.0
    py0 = y1 - 9.0
    c.shell.box((10.0, 5.0, 0.04), (px0 + 5.0, py0 + 2.5, c.z0 + 0.02), "stainless", name="pool_liner")
    for (sx, sy, ox, oy) in ((10.6, 0.3, 5.0, -0.15), (10.6, 0.3, 5.0, 5.15), (0.3, 5.0, -0.15, 2.5), (0.3, 5.0, 10.15, 2.5)):
        c.shell.box((sx, sy, 0.5), (px0 + ox, py0 + oy, c.z0 + 0.25), "concrete_heavy", name="pool_curb")
    for k in range(4):
        c.plant("plate_30x15", px0 + 1.6 + 2.3 * k, py0 + 2.5, 0.5, order=0.4, yaw=90, group="Equipment/Reactor", mobility="fixed")
    for k in range(3):
        c.plant("railing_3m", px0 + 1.8 + 3.2 * k, py0 - 0.5, 0, order=0.42, group="Architecture/Access")
    small_bore(c, [([(x0 + 1.2, y1 - 0.8 - 0.12 * j), (x1 - 1.2, y1 - 0.8 - 0.12 * j)], dn, 1.0 + 0.4 * j) for j, dn in enumerate((25, 40, 15))], order=0.22, sup=None)
    c.plant("refuelling_machine", xc, y1 - 6.5, 0, order=0.55, yaw=90, group="Equipment/RemoteHandling", handling="crane")
    side = -1 if c.area.get("mirror") else 1
    c.plant("reactor_head_on_stand", xc + side * 0, y0 + 5.0, 0, order=0.65, group="Equipment/Reactor", handling="crane")
    c.plant("reactor_internals_on_stand", xc - side * 9.0, y0 + 4.2, 0, order=0.75, group="Equipment/Reactor", handling="crane")
    hall_structure(c, H, crane=("bridge_crane_heavy_span28", xc + (-7.6 if c.plan.get("lift") else -14.0)) if c.area.get("crane") else None, girder="roof_girder_span30")
    for k in range(int((x1 - x0) / 6)):
        c.plant("cabinet_electrical_1door" if k % 3 else "junction_box", x0 + 3 + 6 * k, y0 + 1.4, 0, order=0.3, group="Equipment/Electrical")
    trays(c, x0 + 1.0, y1 - 1.6, 6.0, x1 - x0 - 2.0, order=0.1)
    line(c, [(x0 + 1.0, y0 + 1.9), (x1 - 1.0, y0 + 1.9)], 100, 3.0, order=0.2, sup="floor", valve=0.1)
    if c.plan.get("works") and c.phase == "dismantling":
        f = fields[0]                                                # the west slab field is open
        if c.plan.get("lift"):                                       # a steam generator on its way out through the open field
            hy = yc + 28 * 0.12 - 0.8                                 # under the main hoist of the bridge crane
            c.intro("lifting_beam", xc - 7.6, hy, 10.65, state="in_use", yaw=90, group="Equipment/Lifting")
            c.intro("steam_generator_horizontal", xc - 7.6, hy, 1.95, state="awaiting_transport", yaw=90,
                    group="Equipment/Removed", handling="crane", note="lifted out of the compartment below")
        for k in range(4):
            c.intro("safety_barrier", f[0] - 0.6, f[1] + 2.0 + 3.4 * k, 0, yaw=90, group="Equipment/Temporary")
            c.intro("safety_barrier", f[2] + 0.6, f[1] + 2.0 + 3.4 * k, 0, yaw=90, group="Equipment/Temporary")
        if c.progress > 0.55:
            c.intro("bridge_power_manipulator", xc, yc, 9.0, state="in_use", group="Robots", role="working inside the reactor well")
        c.intro("containment_tent_6x4", xc + 13.0, y0 + 4.0, 0, group="Equipment/Temporary")
        for k in range(2):
            c.intro("mobile_filter_unit", xc + 18.5, y0 + 3.0 + 2.0 * k, 0, group="Equipment/Temporary")
        c.intro("mobile_manipulator_tracked", xc - 15.0, y0 + 5.6, 0, yaw=40, mobility="mobile", group="Robots", role="surveying and collecting small parts")
        c.intro("transport_platform_heavy", xc + 17.0, y1 - 6.0, 0, yaw=90, mobility="mobile", group="Robots", role="moving containers to the hatch")
        c.intro("container_lidded_17x13", xc + 17.0, y1 - 6.0, 0.53, state="packaged", group="Containers")
        for k in range(4):
            c.intro("container_lidded_12x08", x1 - 3.0, y0 + 4.0 + 1.6 * k, 0, state="packaged" if k < 2 else "in_use", group="Containers")
        for k in range(3):
            c.intro("floodlight_tripod", xc - 8.0 + 8.0 * k, yc - 9.5, 0, yaw=90, group="Equipment/Temporary")
        c.intro("remote_operation_console", x0 + 4.0, y1 - 4.0, 0, yaw=0, group="Equipment/Temporary")
        cut_parts(c, xc - 17.5, y0 + 3.2, 0, 16)


@own
def r_hall_central(c):
    x0, y0, x1, y1, H = c.x0, c.y0, c.x1, c.y1, c.h
    xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
    hatch = (xc - 3.5, yc - 5.0, xc + 3.5, yc + 5.0)
    slab(c, x0, y0, x1, y1, mat="floor_green", t=0.6, holes=[hatch])
    for k in range(3):
        c.put("railing_3m", hatch[0] - 0.1, hatch[1] + 1.6 + 3.3 * k, 0, yaw=90, group="Architecture/Access")
        c.put("railing_3m", hatch[2] + 0.1, hatch[1] + 1.6 + 3.3 * k, 0, yaw=90, group="Architecture/Access")
    for k in range(2):
        c.put("railing_3m", xc - 1.7 + 3.4 * k, hatch[1] - 0.1, 0, group="Architecture/Access")
        c.put("railing_3m", xc - 1.7 + 3.4 * k, hatch[3] + 0.1, 0, group="Architecture/Access")
    hall_structure(c, H, girder="roof_girder_span30")
    c.plant("lifting_beam", xc, y0 + 4.0, 4.2, order=0.99, group="Equipment/Lifting")
    for k in range(4):
        c.plant("tool_cabinet", x0 + 1.5 + 1.2 * k, y1 - 1.2, 0, order=0.5, yaw=180, group="Equipment")
    if c.plan.get("works"):
        for k in range(4):
            c.intro("shield_slab", xc - 1.0, y1 - 7.0, 0.62 * k, state="awaiting_transport", yaw=0, group="Equipment/Removed", handling="crane",
                    note="removed floor slabs stacked for transport")
        c.intro("concrete_container", xc - 1.5, y0 + 8.5, 0, state="packaged", group="Containers", handling="crane")
        c.intro("concrete_container", xc + 1.5, y0 + 8.5, 0, state="in_use", group="Containers", handling="crane")


@own
def r_upper_gallery(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    L = x1 - x0
    slab(c, x0, y0, x1, y1, mat="floor_ochre", t=0.5)
    inner = "n" if c.area.get("hall_side", "n") == "n" else "s"
    wall(c, inner, 6.0, "paint_cream", 0.3, [(x0 + 8 + 16 * k, 2.4, 2.6) for k in range(int(L / 16))])
    n = int(L / 12)
    for k in range(n):
        px = x0 + 6 + 12 * k
        c.light(px, (y0 + y1) / 2, 5.0, 1.6, 1.6, 20000.0, "pendant_lamp_old")
        if c.area.get("content") == "ventilation":
            c.plant("filter_bank_housing" if k % 2 else "fan_unit", px, (y0 + y1) / 2 + (0.8 if inner == "s" else -0.8), 0, order=0.5, group="Equipment/Ventilation")
            c.plant("duct_round_d08_l6", px - 3.0, (y0 + y1) / 2, 4.6, order=0.3, group="Components/Ventilation")
        else:
            for j in range(3):
                c.plant("cabinet_electrical_3door" if j else "control_panel_upright", px - 2.8 + 2.7 * j, y0 + 0.9 if inner == "n" else y1 - 0.9, 0, order=0.45,
                        yaw=0 if inner == "n" else 180, group="Equipment/Electrical")
            c.plant("instrument_rack", px + 3.6, (y0 + y1) / 2, 0, order=0.2, yaw=90, group="Components/Instruments")
    for j, dn in enumerate((25, 40, 50, 80)):
        yy = (y0 + 0.5 + 0.2 * j) if inner == "s" else (y1 - 0.5 - 0.2 * j)
        line(c, [(x0 + 0.6, yy), (x1 - 0.6, yy)], dn, 3.0 + 0.3 * j, order=0.15, sup="hanger", valve=0.12)
    trays(c, x0 + 0.6, (y0 + y1) / 2 + 1.2, 5.2, L - 1.2, order=0.08)


# ----------------------------------------------------------------------------- annexes
def old_workshop(c, order=0.5):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    for k in range(4):
        c.plant(("housing_3x2", "housing_2x1", "housing_4x2", "housing_3x2")[k], x0 + 5.0 + 6.2 * k, y1 - 2.4, 0, order=order, group="Equipment/Workshop")
    for k in range(3):
        c.plant("workbench_3m", x0 + 4.0 + 4.0 * k, y0 + 1.2, 0, order=order - 0.1, group="Equipment/Workshop")
        c.plant("tool_cabinet", x0 + 17.0 + 1.2 * k, y0 + 0.9, 0, order=order - 0.1, group="Equipment/Workshop")
    line(c, [(x0 + 1.0, y1 - 0.7), (x1 - 1.0, y1 - 0.7)], 80, 4.0, order=0.2, sup="hanger", valve=0.1)
    line(c, [(x0 + 1.0, y1 - 1.0), (x1 - 1.0, y1 - 1.0)], 50, 4.3, order=0.2, sup="hanger", valve=0.1)
    trays(c, x0 + 1.0, y0 + 0.7, 5.0, x1 - x0 - 2.0, order=0.1)


def annex_room(c, floor="floor_ochre", doors=True):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    slab(c, x0, y0, x1, y1, mat=floor, t=0.5)
    if c.area.get("partition", "n") and c.area.get("partition") != "none":
        wall(c, c.area.get("partition", "n"), c.h - 0.5, "paint_cream", 0.3, [((x0 + x1) / 2, 4.0, 4.5)])
    lamps(c, 3, 2, c.h - 1.2, 75000.0, "highbay_light", 1.8)


@own
def r_segmentation(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c)
    old_workshop(c)
    if c.plan.get("works"):
        c.intro("band_saw_station", x0 + 7.0, y0 + 5.2, 0, group="Equipment/Cutting")
        c.intro("plasma_cutting_table", x0 + 15.0, y0 + 5.6, 0, group="Equipment/Cutting")
        c.intro("heavy_manipulator_skid", x0 + 21.5, y0 + 5.4, 0, yaw=180, group="Robots", role="feeding the cutting table")
        c.intro("machine_frame_dismantling", x0 + 25.5, y0 + 5.0, 0, yaw=90, state="in_use", group="Equipment/Cutting")
        for k in range(3):
            cut_parts(c, x0 + 4.0 + 1.6 * k, y0 + 8.4, 0, 20)
        c.intro("mobile_filter_unit", x0 + 18.5, y0 + 8.6, 0, group="Equipment/Temporary")
        c.intro("waste_container_20x15", x0 + 11.0, y0 + 8.4, 0, state="in_use", group="Containers")


@own
def r_decontamination(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c, "floor_green")
    for k in range(3):
        c.plant("tank_vertical_d15_h3", x0 + 3.0 + 3.0 * k, y1 - 2.2, 0, order=0.6, group="Equipment/Process")
    for k in range(2):
        c.plant("pump_unit_small", x0 + 13.0 + 2.0 * k, y1 - 1.6, 0, order=0.4, group="Equipment/Process")
    line(c, [(x0 + 1.0, y1 - 0.8), (x1 - 1.0, y1 - 0.8)], 50, 3.4, order=0.2, sup="hanger", valve=0.15)
    line(c, [(x0 + 1.0, y1 - 1.1), (x1 - 1.0, y1 - 1.1)], 80, 3.8, order=0.2, sup="hanger", valve=0.15)
    if c.plan.get("works"):
        c.intro("containment_tent_9x6", x0 + 20.5, y0 + 5.6, 0, group="Equipment/Temporary")
        for k in range(2):
            c.intro("mobile_filter_unit", x0 + 13.6, y0 + 3.6 + 2.0 * k, 0, group="Equipment/Temporary")
        for k in range(3):
            c.intro("waste_container_17x13", x0 + 3.5 + 2.4 * k, y0 + 3.0, 0, state="in_use", group="Containers", note="wash basin for parts")
        c.intro("compact_arm_7axis", x0 + 20.5, y0 + 5.0, 0.76, group="Robots", role="cleaning parts inside the enclosure", payloadKg=3.5, reachM=0.7)
        c.intro("robot_pedestal_mobile", x0 + 20.5, y0 + 5.0, 0, group="Equipment/Temporary")
        c.intro("sorting_table", x0 + 21.6, y0 + 5.0, 0, yaw=90, group="Equipment/Temporary")
        for k in range(4):
            c.intro("drum_200l", x0 + 11.0, y0 + 2.0 + 0.8 * k, 0, state="packaged" if k < 2 else "in_use", group="Containers")


@own
def r_characterization(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c, "floor_green")
    old_workshop(c, 0.45)
    if c.plan.get("works"):
        for k in range(2):
            c.intro("clearance_measurement_chamber", x0 + 8.0 + 11.0 * k, y0 + 5.4, 0, group="Equipment/Measurement")
            c.intro("conveyor_roller_l3", x0 + 12.3 + 11.0 * k, y0 + 5.4, 0, group="Equipment/Measurement")
            c.intro("mesh_basket", x0 + 8.0 + 11.0 * k, y0 + 5.4, 0.82, state="segmented", group="Containers", note="batch in measurement")
        c.intro("inspection_table", x0 + 3.2, y0 + 8.0, 0, group="Equipment/Measurement")
        c.intro("measurement_portal", x0 + 26.0, y0 + 5.6, 0, yaw=90, group="Equipment/Measurement")
        c.intro("robot_pedestal_mobile", x0 + 3.2, y0 + 6.6, 0, group="Equipment/Temporary")
        c.intro("compact_arm_7axis", x0 + 3.2, y0 + 6.6, 0.76, yaw=90, group="Robots", role="presenting parts to the measuring head", payloadKg=3.5, reachM=0.7)
        for k in range(4):
            cut_parts(c, x0 + 15.0 + 1.5 * k, y0 + 8.6, 0, 12, state="segmented" if k < 2 else "awaiting_transport")
        for k in range(3):
            c.intro("camera_mast", x0 + 6.0 + 9.0 * k, y0 + 3.4, 0, yaw=90, group="Equipment/Measurement")


@own
def r_sorting_packaging(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c, "floor_green")
    for k in range(4):
        c.plant("shelving_heavy_27x11x30", x0 + 3.0 + 3.0 * k, y1 - 1.1, 0, order=0.5, group="Equipment/Storage")
    trays(c, x0 + 1.0, y0 + 0.7, 5.0, x1 - x0 - 2.0, order=0.1)
    if c.plan.get("works"):
        for k in range(2):                                           # two sorting stations with compact arms
            sx = x0 + 5.0 + 6.0 * k
            c.intro("sorting_table", sx, y0 + 3.2, 0, group="Equipment/Sorting")
            c.intro("parts_bin_open", sx - 1.3, y0 + 3.2, 0, yaw=90, group="Equipment/Sorting")
            c.intro("robot_pedestal_mobile", sx - 0.55, y0 + 4.1, 0, group="Equipment/Temporary")
            c.intro("compact_arm_7axis", sx - 0.55, y0 + 4.1, 0.76, yaw=-70, group="Robots", role="sorting detached parts", payloadKg=3.5, reachM=0.7)
            cut_parts(c, sx - 1.3, y0 + 3.2, 90, 10, holder=None, z=0.42)
            for j in range(3):
                c.intro("sorting_tray_small", sx - 0.52 + 0.52 * j, y0 + 2.2, 0, state="in_use", group="Containers")
            c.intro("camera_mast", sx + 1.2, y0 + 4.3, 0, yaw=200, group="Equipment/Sorting")
        for k in range(2):
            c.intro("packaging_station", x0 + 22.0, y0 + 2.6 + 4.4 * k, 0, group="Equipment/Packaging")
            c.intro("container_lidded_12x08", x0 + 22.0, y0 + 2.6 + 4.4 * k, 0.38, state="in_use", group="Containers")
        for k in range(int(6 * c.fill) + 1):
            c.intro("container_lidded_12x08", x0 + 26.5, y0 + 1.5 + 1.2 * k, 0, state="packaged", group="Containers")
        c.intro("transport_platform_heavy", x0 + 16.5, y0 + 7.6, 0, mobility="mobile", group="Robots", role="moving packed containers")
        c.intro("concrete_container", x0 + 27.0, y0 + 9.0 if (y1 - y0) > 10.2 else y1 - 1.2, 0, state="in_use", group="Containers", handling="crane")
        c.intro("remote_operation_console", x0 + 2.4, y0 + 8.0, 0, yaw=90, group="Equipment/Temporary")


@own
def r_water_treatment(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c)
    for k in range(2):
        c.plant("evaporator_vessel", x0 + 4.5 + 5.0 * k, y0 + 4.0, 0, order=0.7, group="Equipment/Process", handling="crane")
    for k in range(6):
        c.plant("ion_exchange_column", x0 + 15.0 + 2.4 * k, y0 + 3.0, 0, order=0.55, group="Equipment/Process", handling="crane")
    for k in range(3):
        c.plant("heat_exchanger_l5", x0 + 5.0 + 7.5 * k, y1 - 4.0, 0, order=0.5, group="Equipment/Process")
        c.plant("pump_unit_large", x0 + 9.0 + 7.5 * k, y1 - 3.6, 0, order=0.4, group="Equipment/Process")
    for j, dn in enumerate((50, 80, 100, 150, 50, 80)):
        line(c, [(x0 + 1.0, y0 + 6.2 + 0.3 * j), (x1 - 1.0, y0 + 6.2 + 0.3 * j)], dn, 2.6 + 0.3 * (j % 3), order=0.2 + 0.01 * j, sup="hanger", valve=0.15, ins=0.3)
    for k in range(4):
        line(c, [(x0 + 15.0 + 4.8 * k, y0 + 4.0), (x0 + 15.0 + 4.8 * k, y0 + 6.0)], 50, 3.0, order=0.25, valve=0.3)
    c.put("platform_6x3_h3", x0 + 7.0, y0 + 1.7, 0, group="Architecture/Access")
    small_bore(c, [([(x0 + 1.0, y0 + 0.7 + 0.12 * j), (x1 - 1.0, y0 + 0.7 + 0.12 * j)], dn, 0.9 + 0.35 * j) for j, dn in enumerate((25, 40, 15, 25))], order=0.18, sup=None)
    small_bore(c, [([(x0 + 1.0, y1 - 0.7 - 0.12 * j), (x1 - 1.0, y1 - 0.7 - 0.12 * j)], dn, 0.9 + 0.35 * j) for j, dn in enumerate((40, 25, 15))], order=0.2, sup=None)
    for k in range(4):
        c.plant("instrument_rack", x0 + 4.0 + 7.0 * k, y0 + 9.4, 0, order=0.15, group="Components/Instruments")


@own
def r_tank_room(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c)
    for k in range(3):
        c.plant("tank_vertical_d35_h7", x0 + 3.2 + 4.4 * k, y1 - 3.4, 0, order=0.7, group="Equipment/Process", handling="crane")
    for k in range(2):
        c.plant("tank_horizontal_d20_l6", x0 + 4.5 + 7.0 * k, y0 + 3.0, 0, order=0.6, group="Equipment/Process", handling="crane")
    for j, dn in enumerate((50, 80, 100, 150)):
        line(c, [(x0 + 1.0, y0 + 6.0 + 0.35 * j), (x1 - 1.0, y0 + 6.0 + 0.35 * j)], dn, 1.0 + 0.25 * j, order=0.25, sup="floor", valve=0.2)
    for k in range(3):
        c.plant("pump_unit_small", x0 + 3.0 + 4.0 * k, y0 + 8.5, 0, order=0.4, group="Equipment/Process")
    small_bore(c, [([(x0 + 0.7 + 0.12 * j, y0 + 1.0), (x0 + 0.7 + 0.12 * j, y1 - 1.0)], dn, 0.9 + 0.35 * j) for j, dn in enumerate((25, 40, 15, 25))], order=0.2, sup=None)
    trays(c, x0 + 1.0, y0 + 0.8, 5.0, x1 - x0 - 2.0, order=0.1)


@own
def r_intervention(c):
    """The detailed robotic intervention area: a small vessel room with small-bore pipework.
    Sized so that it could be rebuilt as a non-radioactive mock-up around a compact arm."""
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c, "floor_grey")
    ox, oy = x0 + 5.0, y0 + 9.5                                      # centre of the vessel
    c.put("curved_wall_r3_h25", ox, oy + 2.6, 0, group="Architecture/Cell")
    c.put("curved_wall_r3_h25", ox - 2.6, oy, 0, yaw=90, group="Architecture/Cell")
    c.plant("vessel_bottom_section", ox, oy, 0, order=0.97, group="Equipment/Vessel", handling="crane")
    # pipe support frames in front of the vessel, within reach of an arm standing between them
    frames = [(ox + 0.2, oy - 2.2, 0), (ox + 2.4, oy - 0.3, 90)]
    for k, (fx, fy, fyaw) in enumerate(frames):
        c.plant("profile_frame_30x20" if k == 0 else "profile_frame_20x20", fx, fy, 0, order=0.9, yaw=fyaw, group="Equipment/Frames")
    lines = []                                                       # (points, dn, height, order): the work packages of this area
    for j, (dn, z) in enumerate(((25, 0.60), (15, 0.78), (40, 1.00), (25, 1.18), (15, 1.40), (25, 1.58))):
        r = R[dn]
        yy = oy - 2.2 - 0.06 - r - 0.03 * (j % 2)
        lines.append(([(ox - 1.3, yy), (ox + 1.7, yy)], dn, z, 0.10 + 0.12 * j))
    for j, (dn, z) in enumerate(((25, 0.66), (40, 0.95), (15, 1.22), (25, 1.46))):
        xx = ox + 2.4 + 0.06 + R[dn]
        lines.append(([(xx, oy - 1.3), (xx, oy + 0.7)], dn, z, 0.16 + 0.14 * j))
    for pts, dn, z, order in lines:
        line(c, pts, dn, z, order=order, valve=0.35, sup="clamp", ins=0.0, group="Components/SmallBore")
    for k, (px, py, top) in enumerate(((ox, oy, 1.1), (ox + 0.45, oy + 0.1, 1.2), (ox + 0.1, oy - 0.5, 1.2))):   # drain lines below the vessel
        c.plant("pipe_dn25_l10" if k else "pipe_dn40_l10", px, py, top - 1.0 + 0.1, order=0.3 + 0.1 * k, rot=(0, -90, 0), group="Components/SmallBore")
        c.plant("valve_globe_dn25" if k else "valve_globe_dn40", px, py, 0.55, order=0.3 + 0.1 * k, rot=(0, -90, 0), group="Components/SmallBore")
    for k in range(4):                                               # insulated pieces on the upper frame rail
        c.plant("pipe_insulated_dn25_l10" if k % 2 else "pipe_insulated_dn40_l10", ox - 1.3 + 1.0 * (k % 3), oy - 2.2 + (0.12 if k < 3 else -0.12), 1.82, order=0.05 + 0.02 * k,
                group="Components/SmallBore")
    c.plant("tank_vertical_d15_h3", x1 - 2.6, y1 - 2.4, 0, order=0.8, group="Equipment/Process", handling="crane")
    c.plant("tank_vertical_d15_h3", x1 - 5.2, y1 - 2.4, 0, order=0.8, group="Equipment/Process", handling="crane")
    for j, dn in enumerate((50, 80)):
        line(c, [(x0 + 1.0, y1 - 0.7 - 0.3 * j), (x1 - 1.0, y1 - 0.7 - 0.3 * j)], dn, 3.2, order=0.6, sup="hanger", valve=0.15)
    trays(c, x0 + 1.0, y0 + 0.7, 4.5, x1 - x0 - 2.0, order=0.7)
    if c.plan.get("works"):
        rx, ry = ox + 0.2, oy - 2.95                                 # position A: in front of the long frame, 0.65 m from its pipes
        bx, by = rx + 0.85, ry - 0.05
        c.intro("robot_pedestal_mobile", rx, ry, 0, group="Equipment/Temporary", role="robot position A")
        panda(c, rx, ry, 0.75, 90, "robot_" + c.area["id"][-3:] + "_panda_a", "cartography, measuring and cutting small-bore pipework with interchangeable tools")
        c.intro("tool_stand_interchangeable", rx - 0.9, ry - 0.05, 0, yaw=90, group="Equipment/Tools")
        c.intro("parts_bin_open", bx, by, 0, yaw=90, group="Equipment/Sorting", role="bin for detached parts")
        for k in range(2):
            c.intro("camera_mast", ox - 2.0 + 4.8 * k, oy - 4.3, 0, yaw=60 + 60 * k, group="Equipment/Sensors")
            c.intro("floodlight_tripod", ox - 2.9 + 6.9 * k, oy - 4.8 + 1.2 * k, 0, yaw=60 + 60 * k, group="Equipment/Temporary")
        # parts already detached: one bin entry for each piece of plant pipework that this stage has removed
        removed = [e for e in INVENTORY if e["area_id"] == c.area["id"] and e.get("origin") == "plant" and e["state"] == "removed"
                   and e["asset_type"] in ("small_bore_pipe", "insulated_small_pipe", "globe_valve", "pipe_support", "pipe_elbow")]
        kinds = {"small_bore_pipe": ("tube_cut_d34_l200", "tube_cut_d21_l200", "tube_cut_d34_l300", "tube_cut_d48_l250"), "pipe_elbow": ("tube_bent_d25", "tube_bent_d40"),
                 "insulated_small_pipe": ("insulation_half_shell",), "pipe_support": ("support_bracket_cut",), "globe_valve": ("sheet_bracket_cut",)}
        slots = [(bx - 0.12 + 0.12 * ((i // 3) % 3), by - 0.2 + 0.2 * (i % 3), 0.43 + 0.055 * (i // 9)) for i in range(18)]
        table = [(x0 + 10.6 + 0.24 * (i % 6), y0 + 5.6 - 0.25 + 0.17 * ((i // 6) % 4), 0.775) for i in range(24)]
        n_bin = 0
        for i, e in enumerate(removed):
            name = c.rng2.choice(kinds[e["asset_type"]])
            in_bin = n_bin < len(slots) and i % 2 == 0
            px, py, pz = slots[n_bin] if in_bin else table[(i - n_bin) % len(table)]
            n_bin += in_bin
            c.intro(name, px, py, pz + (0.03 if "sheet" in name or "bracket" in name else 0.0), state="segmented", yaw=c.rng2.choice((0, 90, 30, -40)),
                    group="Components/Detached", handling="compact_arm", derivedFrom=e["id"])
        # sorting and packaging next to it
        c.intro("sorting_table", x0 + 11.2, y0 + 5.6, 0, group="Equipment/Sorting")
        c.intro("robot_pedestal_mobile", x0 + 11.2, y0 + 6.6, 0, group="Equipment/Temporary", role="robot position B")
        c.intro("compact_arm_7axis", x0 + 11.2, y0 + 6.6, 0.76, yaw=-90, group="Robots", role="sorting detached parts by type", payloadKg=3.5, reachM=0.7)
        for j in range(2):
            c.intro("sorting_tray_small", x0 + 12.4, y0 + 5.2 + 0.5 * j, 0, state="in_use", group="Containers")
        c.intro("container_lidded_12x08", x0 + 13.6, y0 + 5.0, 0, state="in_use", yaw=90, group="Containers", note="receives the filled small containers")
        c.intro("remote_operation_console", x0 + 2.6, y0 + 2.4, 0, yaw=20, group="Equipment/Temporary")
        c.intro("site_distribution_board", x0 + 1.4, y0 + 5.0, 0, group="Equipment/Temporary")
        c.intro("mobile_filter_unit", x0 + 1.8, y1 - 2.0, 0, group="Equipment/Temporary")
        for k in range(3):
            c.intro("safety_barrier", x0 + 1.6 + 2.2 * k, y0 + 3.0, 0, group="Equipment/Temporary")


@own
def r_vent_plant(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    annex_room(c)
    for k in range(4):
        c.plant("filter_bank_housing", x0 + 4.5 + 7.0 * k, y0 + 3.2, 0, order=0.9, group="Equipment/Ventilation")
    for k in range(3):
        c.plant("axial_fan_large", x0 + 6.0 + 8.0 * k, y1 - 4.5, 0, order=0.9, yaw=90, group="Equipment/Ventilation")
        c.plant("duct_round_d14_l3", x0 + 6.0 + 8.0 * k, y1 - 3.4, 1.5, order=0.9, yaw=90, group="Components/Ventilation")
    for k in range(4):
        c.plant("duct_round_d14_l6", x0 + 1.5 + 6.0 * k, y0 + 6.4, 5.0, order=0.9, group="Components/Ventilation")
    for k in range(5):
        c.plant("cabinet_electrical_3door", x0 + 3.0 + 2.6 * k, y1 - 0.9, 0, order=0.9, yaw=180, group="Equipment/Electrical")
    for k in range(4):
        c.plant("duct_round_d08_l6", x0 + 1.5 + 6.0 * k, y0 + 1.2, 6.5, order=0.9, group="Components/Ventilation")
        c.plant("duct_round_d08_l6", x0 + 1.5 + 6.0 * k, y1 - 6.8, 6.5, order=0.9, group="Components/Ventilation")
    small_bore(c, [([(x0 + 1.0, y0 + 0.7 + 0.12 * j), (x1 - 1.0, y0 + 0.7 + 0.12 * j)], dn, 1.0 + 0.4 * j) for j, dn in enumerate((25, 15))], order=0.9, sup=None)
    trays(c, x0 + 1.0, y1 - 1.6, 5.5, x1 - x0 - 2.0, order=0.9)


# ----------------------------------------------------------------------------- outdoor areas and separate buildings
def apron(c, mat="concrete_dark"):
    c.shell.box((c.x1 - c.x0, c.y1 - c.y0, 0.2), ((c.x0 + c.x1) / 2, (c.y0 + c.y1) / 2, -0.1), mat, name="apron")


@own
def r_stack_area(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c)
    xc, yc = (x0 + x1) / 2, y1 - 8.0
    c.put("ventilation_stack", xc, yc, 0, group="Architecture/Stack")
    for k in range(int((yc - 3.2 - y0) / 3)):
        c.plant("duct_round_d14_l3", xc, y0 + 3.0 * k, 6.0, order=0.95, yaw=90, group="Components/Ventilation")
        if k % 2 == 0:
            c.plant("pipe_support_h30", xc, y0 + 1.5 + 3.0 * k, 0, order=0.95, group="Components/Supports")
            c.plant("pipe_support_h20", xc, y0 + 1.5 + 3.0 * k, 3.0, order=0.95, group="Components/Supports")


@own
def r_rail_spur(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c, "gravel")
    xc = (x0 + x1) / 2
    for k in range(int((y1 - y0) / 12)):
        c.put("rail_track_12m", xc, y0 + 6 + 12 * k, 0, yaw=90, group="Architecture/Rail")
    c.plant("rail_flat_wagon", xc, y1 - 10.0, 0.23, order=2.0, yaw=90, group="Robots", mobility="mobile")
    if c.plan.get("works"):
        c.intro("rail_flat_wagon", xc, y0 + 22.0, 0.23, yaw=90, mobility="mobile", group="Robots")
        for k in range(int(3 * min(1.0, c.fill * 2))):
            c.intro("concrete_container", xc, y0 + 18.5 + 3.4 * k, 1.53, state="awaiting_transport", group="Containers", handling="crane")


@own
def r_diesel_station(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    slab(c, x0, y0, x1, y1, mat="floor_ochre", t=0.5)
    for k in range(3):
        c.plant("diesel_generator_set", x0 + 6.0, y0 + 4.5 + 7.5 * k, 0, order=0.5 + 0.1 * k, group="Equipment/Power", handling="crane")
        c.plant("cabinet_electrical_3door", x0 + 14.0, y0 + 4.5 + 7.5 * k, 0, order=0.4, yaw=90, group="Equipment/Electrical")
        c.plant("tank_horizontal_d12_l4", x0 + 21.0, y0 + 4.5 + 7.5 * k, 0, order=0.45, group="Equipment/Power")
        line(c, [(x0 + 9.5, y0 + 5.6 + 7.5 * k), (x0 + 19.0, y0 + 5.6 + 7.5 * k)], 50, 0.6, order=0.3, sup="floor", valve=0.3)
    lamps(c, 2, 2, c.h - 1.0, 25000.0, "pendant_lamp_old", 1.6)


@own
def r_pump_house(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    slab(c, x0, y0, x1, y1, mat="floor_grey", t=0.5)
    for k in range(4):
        px = x0 + 7.0 + 11.5 * k
        c.plant("feedwater_pump_set", px, y0 + 8.0, 0, order=0.6 + 0.05 * k, yaw=90, group="Equipment/CoolingWater", handling="crane")
        line(c, [(px, y0 + 11.0), (px, y1 - 0.5)], 1200, 1.6, order=0.7, valve=0.0)
        c.plant("valve_motor_dn500", px + 2.6, y0 + 12.0, 0.6, order=0.5, group="Components/Pipework")
        c.plant("housing_3x2", px, y0 + 2.4, 0, order=0.8, group="Equipment/CoolingWater", note="screen housing")
    c.put("overhead_crane_span10", x0 + 12.0, (y0 + y1) / 2, c.h - 2.5, state="installed", group="Equipment/Cranes", **({"origin": "plant"} if F.OUT["staged"] else {}))
    lamps(c, 3, 1, c.h - 1.0, 40000.0, "highbay_light", 2.0)


@own
def r_transformer_yard(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c, "gravel")
    n = int((x1 - x0) / 36)
    for k in range(n):
        px = x0 + 18 + 36 * k
        c.plant("transformer_unit", px, y1 - 8.0, 0, order=0.5 + 0.1 * (k % 4), group="Equipment/Power", handling="crane")
        for dx in (-5.0, 5.0):
            c.shell.box((0.4, 7.0, 6.5), (px + dx, y1 - 8.0, 3.25), "concrete_aged", name="fire_wall")
        c.plant("switchyard_gantry", px, y0 + 6.0, 0, order=0.7, yaw=90, group="Equipment/Power")
        c.plant("cabinet_electrical_3door", px + 8.0, y1 - 3.0, 0, order=0.4, group="Equipment/Electrical")
    for k in range(int((x1 - x0) / 12)):
        c.put("safety_fence_panel", x0 + 6 + 12 * k, y0 + 0.5, 0, group="Equipment/Guarding")


@own
def r_switchyard(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c, "gravel")
    for i in range(int((x1 - x0) / 18)):
        for j in range(2):
            c.plant("switchyard_gantry", x0 + 9 + 18 * i, y0 + 8 + 14 * j, 0, order=0.8, yaw=90, group="Equipment/Power")
        if i % 2 == 0:
            c.plant("transformer_unit", x0 + 9 + 18 * i, y1 - 5.0, 0, order=0.85, group="Equipment/Power", handling="crane")


@own
def r_waste_store(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    slab(c, x0, y0, x1, y1, mat="floor_grey", t=0.5)
    lamps(c, 4, 3, c.h - 1.0, 45000.0, "highbay_light", 2.0)
    rows, cols = 7, 12
    total = int(rows * cols * c.fill)
    for i in range(total):                                           # the store fills up as the project advances
        r_, q = i % rows, i // rows
        c.intro("concrete_container" if q % 3 else "container_lidded_17x13", x0 + 5.0 + 3.4 * q, y0 + 4.0 + 4.2 * r_, 0, state="packaged", group="Containers", handling="crane")
    for k in range(int(8 * c.fill)):
        c.intro("drum_pallet", x1 - 4.0, y0 + 4.0 + 2.0 * k, 0, state="packaged", group="Containers")
    c.put("forklift_generic", x0 + 3.0, y1 - 4.0, 0, yaw=-60, mobility="mobile", group="Robots", **({"origin": "project"} if F.OUT["staged"] else {}))
    if c.fill > 0:
        c.intro("transport_platform_heavy", x0 + 6.0, y1 - 3.0, 0, mobility="mobile", group="Robots", role="bringing containers in")


@own
def r_clearance_building(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    slab(c, x0, y0, x1, y1, mat="floor_green", t=0.5)
    lamps(c, 3, 2, c.h - 1.0, 30000.0, "highbay_light", 1.8)
    for k in range(5):
        c.plant("shelving_heavy_27x11x30", x0 + 4.0 + 3.0 * k, y1 - 1.2, 0, order=0.5, yaw=180, group="Equipment/Storage")
    if c.plan.get("works"):
        for k in range(2):
            c.intro("clearance_measurement_chamber", x0 + 9.0, y0 + 7.0 + 9.0 * k, 0, group="Equipment/Measurement")
            c.intro("conveyor_roller_l6", x0 + 14.8, y0 + 7.0 + 9.0 * k, 0, group="Equipment/Measurement")
        for k in range(int(10 * c.fill) + 2):
            c.intro("big_bag" if k % 3 == 0 else "mesh_basket", x1 - 4.0 - 1.6 * (k % 4), y0 + 3.0 + 1.6 * (k // 4), 0, state="awaiting_transport", group="Containers")
        c.intro("forklift_generic", x0 + 20.0, y0 + 12.0, 0, yaw=200, mobility="mobile", group="Robots")


@own
def r_material_yard(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c)
    xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
    for k in range(int((x1 - x0) / 12)):
        for y in (yc - 11.0, yc + 11.0):
            c.put("rail_track_12m", x0 + 6 + 12 * k, y, 0, group="Architecture/Rail")
    c.put("gantry_crane_outdoor", xc - 6.0, yc, 0.3, state="installed", group="Equipment/Cranes", **({"origin": "plant"} if F.OUT["staged"] else {}))
    f = c.fill
    if f > 0:
        for k in range(int(4 * min(1, f * 1.6))):
            c.intro("turbine_rotor_on_stands", x0 + 8.0 + 10.0 * k, yc + 4.0, 0, state="awaiting_transport", group="Equipment/Removed", handling="crane")
        for k in range(int(4 * min(1, f * 1.6))):
            c.intro("casing_half_on_timber", x0 + 8.0 + 10.0 * k, yc - 5.0, 0, state="awaiting_transport", group="Equipment/Removed", handling="crane")
        if c.plan.get("sg_out"):
            for k in range(int(c.plan["sg_out"])):
                c.intro("steam_generator_horizontal", x1 - 9.0, yc - 6.0 + 6.0 * k, 0, state="awaiting_transport", group="Equipment/Removed", handling="crane")
        for k in range(int(8 * f)):
            c.intro("iso_container_20ft_open", x0 + 5.0 + 7.0 * (k % 6), y0 + 3.0 + 3.2 * (k // 6), 0, state="awaiting_transport", group="Containers")
        for k in range(int(6 * f)):
            for j in range(4):
                c.intro("pipe_dn800_l60" if k % 2 else "pipe_dn500_l60", x0 + 4.0 + 7.0 * k, y1 - 3.0 - 1.0 * j, R[800 if k % 2 else 500], state="awaiting_transport",
                        group="Components/Removed", handling="crane")


@own
def r_hardstand(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c)
    xc = (x0 + x1) / 2
    if c.plan.get("works"):
        c.intro("crawler_crane", xc - 2.0, y0 + 12.0, 0.0, yaw=75, group="Equipment/Lifting", role="heavy lifts at the annex and the yard")
        if c.plan.get("sg_out"):
            c.intro("spmt_transporter", xc - 2.0, y1 - 12.0, 0, yaw=90, mobility="mobile", group="Robots", role="moving a steam generator to the yard")
            c.intro("steam_generator_horizontal", xc - 2.0, y1 - 13.0, 1.4, yaw=90, state="awaiting_transport", group="Equipment/Removed", handling="crane")
        for k in range(4):
            c.intro("safety_barrier", x0 + 1.5, y0 + 4.0 + 2.2 * k, 0, yaw=90, group="Equipment/Temporary")


@own
def r_contractor_compound(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c, "gravel")
    if c.plan.get("works"):
        for k in range(6):
            c.intro("site_cabin", x0 + 5.0 + 7.0 * (k % 4), y1 - 3.0 - 4.0 * (k // 4), 0, group="Equipment/Site")
        for k in range(3):
            c.intro("transport_container_10ft", x0 + 3.0 + 4.0 * k, y0 + 3.0, 0, state="in_use", group="Containers", note="tool store")
            c.intro("gas_bottle_rack", x1 - 3.0, y0 + 3.0 + 2.0 * k, 0, group="Equipment/Site")
            c.intro("cable_reel", x0 + 18.0 + 2.0 * k, y0 + 3.0, 0, group="Equipment/Site")
        c.intro("demolition_machine_tracked", x0 + 6.0, y0 + 12.0, 0, yaw=20, state="awaiting_transport", group="Robots", role="parked, in reserve")
        c.intro("mobile_manipulator_tracked", x0 + 12.0, y0 + 12.0, 0, yaw=-30, state="awaiting_transport", mobility="mobile", group="Robots", role="parked, in reserve")
        c.intro("forklift_generic", x0 + 18.0, y0 + 12.0, 0, yaw=90, mobility="mobile", group="Robots")
        c.intro("transport_platform_heavy", x0 + 24.0, y0 + 12.0, 0, mobility="mobile", group="Robots", role="parked, in reserve")


@own
def r_scrap_dispatch(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    apron(c)
    for k in range(int(10 * c.fill)):
        c.intro("iso_container_20ft_open", x0 + 5.0 + 7.0 * (k % 6), y0 + 4.0 + 4.0 * (k // 6), 0, state="awaiting_transport", group="Containers")
    for k in range(int(6 * c.fill)):
        c.intro("wheeled_bin", x1 - 3.0, y0 + 3.0 + 1.6 * k, 0, state="awaiting_transport", group="Containers")
    if c.fill > 0:
        c.intro("forklift_generic", x0 + 20.0, y1 - 6.0, 0, yaw=160, mobility="mobile", group="Robots")


@own
def r_pipe_bridge(c):
    """An outdoor pipe bridge on steel posts between two buildings."""
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    along = "x" if (x1 - x0) > (y1 - y0) else "y"
    L = (x1 - x0) if along == "x" else (y1 - y0)
    z = c.area.get("clearance", 5.5)
    bx, by = (x0, (y0 + y1) / 2) if along == "x" else ((x0 + x1) / 2, y0)
    bridge_posts(c, bx + (0.15 if along == "x" else 0), by + (0 if along == "x" else 0.15), L - 0.3, along, z, pitch=(L - 0.3) / max(1, int(L / 6)))
    rack(c, bx, by, L, along, tiers=3, lanes=7, dns=(50, 80, 100, 150, 200, 300), order=0.6, z0=z, ins=0.5)
    trays(c, bx - (0 if along == "x" else 2.0), by - (2.0 if along == "x" else 0), z + 3.6, L, along=along, order=0.5)


@own
def r_canal(c):
    x0, y0, x1, y1 = c.x0, c.y0, c.x1, c.y1
    c.shell.box((x1 - x0, y1 - y0 - 4.0, 0.1), ((x0 + x1) / 2, (y0 + y1) / 2, -0.9), "water", name="water")
    for y in (y0 + 1.0, y1 - 1.0):
        c.shell.box((x1 - x0, 2.0, 1.2), ((x0 + x1) / 2, y, -0.4), "concrete_aged", name="bank")
    ix = c.area.get("intake_x", (x0 + x1) / 2)
    c.shell.box((30.0, 3.0, 3.0), (ix, y1 + 0.5, 0.5), "concrete_aged", name="intake_structure")
    for k in range(4):
        c.plant("housing_2x1", ix - 10.0 + 6.6 * k, y1 + 0.5, 2.0, order=0.8, group="Equipment/CoolingWater", note="intake screen drive")
    c.shell.box((6.0, y1 - y0, 0.5), (x1 - 30.0, (y0 + y1) / 2, 0.05), "concrete_aged", name="bridge")


_NEW = {
    "building": r_building, "turbine_bay": r_turbine_bay, "th_laydown": r_th_laydown, "th_gallery": r_th_gallery,
    "switchgear": r_switchgear, "unit_control_room": r_control_room, "pipe_gallery": r_pipe_gallery, "deaerator_deck": r_deaerator_deck,
    "sg_compartment": r_sg_compartment, "transport_corridor": r_transport_corridor, "service_rooms": r_service_rooms,
    "reactor_hall": r_reactor_hall, "hall_central": r_hall_central, "upper_gallery": r_upper_gallery,
    "segmentation_workshop": r_segmentation, "decontamination": r_decontamination, "characterization": r_characterization,
    "sorting_packaging": r_sorting_packaging, "water_treatment": r_water_treatment, "tank_room": r_tank_room,
    "intervention_area": r_intervention, "ventilation_plant": r_vent_plant, "stack_area": r_stack_area, "rail_spur": r_rail_spur,
    "diesel_station": r_diesel_station, "pump_house": r_pump_house, "transformer_yard": r_transformer_yard, "switchyard": r_switchyard,
    "waste_store": r_waste_store, "clearance_building": r_clearance_building, "dismantled_material_yard": r_material_yard,
    "heavy_lift_hardstand": r_hardstand, "contractor_compound": r_contractor_compound, "scrap_dispatch": r_scrap_dispatch, "cooling_canal": r_canal, "yard_pipe_bridge": r_pipe_bridge,
}
_clash = set(_NEW) & set(RECIPES)
assert not _clash, f"area types already used by the generic facility: {_clash}"
RECIPES.update(_NEW)

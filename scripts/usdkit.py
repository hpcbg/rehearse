"""Small helpers for writing REHEARSE assets and scenes with OpenUSD (pxr only).

Conventions for every file this project writes:
  * metres, kilograms, Z up, right-handed;
  * an asset's origin is on the floor, at the centre of its footprint (pipes and
    beams: at the centre of one end, axis along +X);
  * shapes are USD primitives or convex meshes, so that the files stay
    convertible to Newton and MuJoCo (see experiments/interoperability);
  * no simulator-specific schema (no physx*, no MuJoCo attributes).
"""
from __future__ import annotations

import math
import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# name: (base colour, metallic, roughness)
PALETTE = {
    "steel": ((0.56, 0.58, 0.60), 0.9, 0.45),
    "steel_dark": ((0.27, 0.29, 0.31), 0.8, 0.55),
    "stainless": ((0.76, 0.78, 0.80), 1.0, 0.25),
    "galvanised": ((0.68, 0.70, 0.69), 0.7, 0.5),
    "rust": ((0.45, 0.27, 0.17), 0.3, 0.85),
    "concrete": ((0.48, 0.48, 0.46), 0.0, 0.9),
    "concrete_dark": ((0.36, 0.37, 0.36), 0.0, 0.9),
    "asphalt": ((0.16, 0.17, 0.18), 0.0, 0.95),
    "floor_epoxy": ((0.36, 0.42, 0.40), 0.0, 0.4),
    "floor_route": ((0.80, 0.68, 0.16), 0.0, 0.5),
    "wall_panel": ((0.70, 0.71, 0.69), 0.0, 0.8),
    "wall_blue": ((0.30, 0.42, 0.55), 0.0, 0.7),
    "roof": ((0.50, 0.52, 0.54), 0.4, 0.6),
    "yellow": ((0.93, 0.72, 0.08), 0.1, 0.5),
    "orange": ((0.90, 0.42, 0.10), 0.1, 0.5),
    "red": ((0.72, 0.13, 0.11), 0.1, 0.5),
    "blue": ((0.12, 0.33, 0.62), 0.1, 0.5),
    "green": ((0.16, 0.47, 0.30), 0.1, 0.5),
    "turquoise": ((0.10, 0.72, 0.72), 0.0, 0.5),
    "white": ((0.90, 0.90, 0.88), 0.0, 0.6),
    "black": ((0.06, 0.06, 0.07), 0.0, 0.6),
    "rubber": ((0.10, 0.10, 0.10), 0.0, 0.95),
    "wood": ((0.62, 0.47, 0.30), 0.0, 0.8),
    "glass": ((0.55, 0.70, 0.75), 0.0, 0.1),
    "copper": ((0.72, 0.45, 0.25), 1.0, 0.35),
    "insulation": ((0.85, 0.85, 0.80), 0.2, 0.6),
    "lamp": ((1.0, 0.97, 0.88), 0.0, 0.3),
    # older power plant: aged concrete, painted walls and floors, period machinery colours
    "concrete_aged": ((0.50, 0.48, 0.43), 0.0, 0.95),
    "concrete_panel": ((0.58, 0.56, 0.51), 0.0, 0.9),
    "concrete_heavy": ((0.38, 0.38, 0.36), 0.0, 0.95),
    "paint_green": ((0.30, 0.44, 0.37), 0.0, 0.6),
    "paint_cream": ((0.76, 0.72, 0.58), 0.0, 0.7),
    "floor_ochre": ((0.46, 0.27, 0.20), 0.0, 0.45),
    "floor_green": ((0.24, 0.36, 0.30), 0.0, 0.45),
    "floor_grey": ((0.40, 0.41, 0.40), 0.0, 0.5),
    "machine_green": ((0.27, 0.42, 0.36), 0.2, 0.5),
    "machine_grey": ((0.42, 0.48, 0.52), 0.2, 0.5),
    "cladding_alu": ((0.70, 0.70, 0.66), 0.6, 0.45),
    "insulation_yellow": ((0.74, 0.66, 0.44), 0.0, 0.8),
    "crane_yellow": ((0.78, 0.60, 0.14), 0.1, 0.6),
    "stack_red": ((0.66, 0.15, 0.11), 0.0, 0.8),
    "water": ((0.08, 0.22, 0.26), 0.0, 0.08),
    "sheeting": ((0.90, 0.90, 0.86), 0.0, 0.5),
    "sheeting_yellow": ((0.88, 0.78, 0.20), 0.0, 0.5),
    "glass_block": ((0.56, 0.66, 0.63), 0.0, 0.25),
    "brick": ((0.50, 0.30, 0.23), 0.0, 0.9),
    "bitumen": ((0.17, 0.17, 0.18), 0.0, 0.9),
    "gravel": ((0.42, 0.41, 0.37), 0.0, 1.0),
    "grass": ((0.24, 0.31, 0.17), 0.0, 1.0),
    "alu_profile": ((0.74, 0.75, 0.76), 0.8, 0.35),
    "ceramic": ((0.50, 0.30, 0.22), 0.0, 0.3),
}


def new_stage(path: str, root: str = "Asset", kind: str = "component") -> tuple[Usd.Stage, Usd.Prim]:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    stage = Usd.Stage.CreateNew(path) if not os.path.exists(path) else Usd.Stage.Open(path)
    stage.GetRootLayer().Clear()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    prim = UsdGeom.Xform.Define(stage, f"/{root}").GetPrim()
    stage.SetDefaultPrim(prim)
    Usd.ModelAPI(prim).SetKind(kind)
    return stage, prim


def material(stage: Usd.Stage, scope: str, name: str) -> UsdShade.Material:
    """UsdPreviewSurface material, created once per stage under `scope`/Looks."""
    path = f"{scope}/Looks/{name}"
    prim = stage.GetPrimAtPath(path)
    if prim:
        return UsdShade.Material(prim)
    UsdGeom.Scope.Define(stage, f"{scope}/Looks")
    colour, metallic, rough = PALETTE[name]
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*colour))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    if name == "glass":
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.35)
    if name == "lamp":
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(4.0, 3.8, 3.4))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


class Builder:
    """Adds primitives under one root prim. Positions are in the root's frame."""

    def __init__(self, stage: Usd.Stage, root: str) -> None:
        self.stage, self.root, self.n = stage, root, 0
        self.lo = [math.inf] * 3
        self.hi = [-math.inf] * 3

    def _name(self, base: str) -> str:
        self.n += 1
        return f"{self.root}/{base}_{self.n:03d}"

    def _finish(self, geom, mat: str, pos, rot=None, scale=None, half=None) -> Usd.Prim:
        xf = UsdGeom.Xformable(geom)
        xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        if rot:
            xf.AddRotateXYZOp().Set(Gf.Vec3f(*rot))
        if scale:
            xf.AddScaleOp().Set(Gf.Vec3f(*scale))
        colour = PALETTE[mat][0]
        geom.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(material(self.stage, self.root, mat))
        if half is not None:       # loose axis-aligned bound for the inventory (rotation ignored unless 90 deg)
            h = half
            if rot:
                rx, ry, rz = (abs(round(a / 90.0)) % 2 for a in rot)
                if rx: h = (h[0], h[2], h[1])
                if ry: h = (h[2], h[1], h[0])
                if rz: h = (h[1], h[0], h[2])
            for k in range(3):
                self.lo[k] = min(self.lo[k], pos[k] - h[k])
                self.hi[k] = max(self.hi[k], pos[k] + h[k])
        return geom.GetPrim()

    def box(self, size, pos=(0, 0, 0), mat="steel", rot=None, name="box"):
        g = UsdGeom.Cube.Define(self.stage, self._name(name))
        g.CreateSizeAttr(1.0)
        g.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
        return self._finish(g, mat, pos, rot, size, half=tuple(s / 2 for s in size))

    def cyl(self, radius, height, pos=(0, 0, 0), axis="Z", mat="steel", rot=None, name="cyl"):
        g = UsdGeom.Cylinder.Define(self.stage, self._name(name))
        g.CreateRadiusAttr(radius); g.CreateHeightAttr(height); g.CreateAxisAttr(axis)
        e = {"X": (height / 2, radius, radius), "Y": (radius, height / 2, radius), "Z": (radius, radius, height / 2)}[axis]
        g.CreateExtentAttr([tuple(-v for v in e), e])
        return self._finish(g, mat, pos, rot, half=e)

    def sphere(self, radius, pos=(0, 0, 0), mat="steel", scale=None, name="sph"):
        g = UsdGeom.Sphere.Define(self.stage, self._name(name))
        g.CreateRadiusAttr(radius)
        g.CreateExtentAttr([(-radius,) * 3, (radius,) * 3])
        s = scale or (1, 1, 1)
        return self._finish(g, mat, pos, None, scale, half=tuple(radius * k for k in s))

    def cone(self, radius, height, pos=(0, 0, 0), axis="Z", mat="steel", name="cone"):
        g = UsdGeom.Cone.Define(self.stage, self._name(name))
        g.CreateRadiusAttr(radius); g.CreateHeightAttr(height); g.CreateAxisAttr(axis)
        e = {"X": (height / 2, radius, radius), "Y": (radius, height / 2, radius), "Z": (radius, radius, height / 2)}[axis]
        g.CreateExtentAttr([tuple(-v for v in e), e])
        return self._finish(g, mat, pos, half=e)

    def elbow(self, radius, bend_radius, angle_deg=90.0, mat="steel", segments=8, sides=12, name="elbow"):
        """Pipe bend as one mesh: starts at the origin along +X and turns towards +Y."""
        pts, counts, idx = [], [], []
        for i in range(segments + 1):
            a = math.radians(angle_deg) * i / segments
            cx, cy = bend_radius * math.sin(a), bend_radius * (1 - math.cos(a))
            nx, ny = -math.sin(a), math.cos(a)             # points away from the bend centre
            for j in range(sides):
                t = 2 * math.pi * j / sides
                off = radius * math.cos(t)
                pts.append(Gf.Vec3f(cx - nx * off, cy - ny * off, radius * math.sin(t)))
        for i in range(segments):
            for j in range(sides):
                a0, a1 = i * sides + j, i * sides + (j + 1) % sides
                counts.append(4); idx += [a0, a1, a1 + sides, a0 + sides]
        g = UsdGeom.Mesh.Define(self.stage, self._name(name))
        g.CreatePointsAttr(pts); g.CreateFaceVertexCountsAttr(counts); g.CreateFaceVertexIndicesAttr(idx)
        g.CreateSubdivisionSchemeAttr("none")
        xs, ys, zs = [p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts]
        g.CreateExtentAttr([(min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))])
        prim = self._finish(g, mat, (0, 0, 0))
        for k, (a, b) in enumerate(((min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs)))):
            self.lo[k] = min(self.lo[k], a); self.hi[k] = max(self.hi[k], b)
        return prim

    def bounds(self):
        return [round(v, 4) for v in self.lo], [round(v, 4) for v in self.hi]


def set_meta(prim: Usd.Prim, **meta) -> None:
    """REHEARSE metadata as plain custom attributes in the `rehearse:` namespace."""
    for key, value in meta.items():
        if value is None:
            continue
        t = (Sdf.ValueTypeNames.Bool if isinstance(value, bool) else Sdf.ValueTypeNames.Int if isinstance(value, int)
             else Sdf.ValueTypeNames.Double if isinstance(value, float) else Sdf.ValueTypeNames.String)
        prim.CreateAttribute(f"rehearse:{key}", t, custom=True).Set(value if not isinstance(value, (list, tuple, dict)) else str(value))


def place(stage: Usd.Stage, path: str, asset: str, pos, yaw=0.0, rot=None, instanceable=True, anchor_dir: str | None = None) -> Usd.Prim:
    """Reference an asset file at `path`. `asset` is relative to the repository root."""
    prim = UsdGeom.Xform.Define(stage, path).GetPrim()
    layer_dir = os.path.dirname(stage.GetRootLayer().realPath)
    rel = os.path.relpath(os.path.join(ROOT, asset), layer_dir)
    prim.GetReferences().AddReference(rel if rel.startswith(".") else "./" + rel)
    if instanceable:
        prim.SetInstanceable(True)
    xf = UsdGeom.Xformable(prim)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if rot is not None:
        xf.AddRotateXYZOp().Set(Gf.Vec3f(*rot))
    elif yaw:
        xf.AddRotateZOp().Set(float(yaw))
    return prim


# Effective density of the bounding box, kg/m3 (assumed, order of magnitude only): tubes and plates are hollow or thin.
BOX_DENSITY = {"components": 1500.0, "containers": 150.0, "equipment": 300.0, "robots": 400.0}
TYPE_DENSITY = {"insulation_piece": 150.0}          # mineral wool shell with a thin cover


def estimated_mass_kg(entry):
    """Mass estimate of a catalogue model from its bounding box. An assumption, not a measured value."""
    sx, sy, sz = entry["size_m"]
    return max(0.05, round(sx * sy * sz * TYPE_DENSITY.get(entry["asset_type"], BOX_DENSITY[entry["category"]]), 3))

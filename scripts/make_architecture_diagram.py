"""Draw the REHEARSE architecture diagram: docs/figures/architecture.png and .svg from one description.

    python scripts/make_architecture_diagram.py

Solid boxes are implemented and measured in this repository. Dashed boxes are planned.
"""
import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H = 1900, 1290
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
INK, MUTED, LINE = "#1d2733", "#5b6875", "#3a4654"
FILL = {"model": "#e3edf7", "plan": "#e9f3e6", "sim": "#fbf0dc", "eval": "#f3e8f4", "view": "#e6f1f1", "planned": "#ffffff"}
EDGE = {"model": "#2f6aa3", "plan": "#3f8a3a", "sim": "#b97a12", "eval": "#8a4a93", "view": "#2c8585", "planned": "#7c8896"}

# (x, y, w, h, kind, planned, title, lines)
BOXES = [
    (40, 90, 1380, 250, "model", False, "OpenUSD facility model (authoritative)", []),
    (60, 140, 320, 180, "model", False, "Asset library", ["347 parametric models", "visual and collision geometry", "kept apart", "scripts/build_assets.py"]),
    (400, 140, 320, 180, "model", False, "Facility description", ["YAML: areas, buildings,", "dismantling stages, cameras", "configs/npp.yaml", "scripts/build_facility.py"]),
    (740, 140, 320, 180, "model", False, "Semantic information", ["identifier, category, area,", "dismantling state, origin,", "handling class on every prim", "removed parts stay as records"]),
    (1080, 140, 320, 180, "model", False, "Facility inventory", ["read back from the USD prims", "JSON and CSV per stage", "scripts/export_inventory.py"]),

    (40, 400, 1380, 210, "plan", False, "Simulator-independent planning and robot control", []),
    (60, 450, 320, 140, "plan", False, "Work package", ["select area and detached parts,", "check limits, build skill scenes", "from the facility parts"]),
    (400, 450, 320, 140, "plan", False, "Robot controller", ["WISEPACK placement sequence", "and differential IK: the same", "code drives both simulators"]),
    (740, 450, 320, 140, "plan", False, "Robot skill: pick and place", ["the selected facility tubes,", "compact arm, one container:", "run in both simulators"]),
    (1080, 450, 320, 140, "plan", True, "Further skills", ["cutting, tool change,", "sheets, bent tubes, brackets,", "mobile and heavy machines"]),

    (40, 700, 440, 230, "sim", False, "Isaac Sim (PhysX, RTX rendering)", ["RTX workstation", "reads the USD directly", "interactive scenes, renders, video", "needs a GPU with ray tracing cores"]),
    (510, 700, 440, 230, "sim", False, "MuJoCo on CPU cores", ["USD to MJCF with Newton", "one area or one cell per process", "measured on workstation cores", ""]),
    (980, 700, 440, 230, "sim", False, "MuJoCo Warp on a GPU", ["same MJCF, many worlds", "measured on one RTX 4090", "", ""]),
    (530, 850, 400, 62, "planned", True, "CPU nodes of a supercomputer", []),
    (1000, 850, 400, 62, "planned", True, "H200-class GPUs (not tested here)", []),

    (40, 1020, 680, 190, "eval", False, "Parallel evaluation on one workstation", ["independent rehearsal scenarios: strong and weak scaling", "on CPU cores, batched environments on one GPU", "scripts/run_hpc_benchmarks.sh, scripts/run_scenarios.py"]),
    (740, 1020, 680, 190, "eval", True, "Scenario studies at scale", ["the same scenarios as job arrays on many nodes of a", "supercomputer (Slurm examples prepared, not yet run);", "learning of robot skills"]),

    (1480, 90, 380, 250, "view", False, "Interactive visualization", ["Isaac Sim viewer and renders", "walkthrough video", "Viser web viewer (MuJoCo)", "bound to the local machine"]),
    (1480, 400, 380, 210, "view", True, "XR integration", ["immersive review of a work", "area before an intervention"]),
    (1480, 700, 380, 230, "plan", False, "Feedback to the facility state", ["skill result written as a USD", "layer over the stage: state,", "container, new position;", "inventory after the package"]),
    (1480, 1020, 380, 190, "planned", True, "Operational planning", ["sequence, logistics and", "resource planning tools fed", "with simulated outcomes"]),
]
# (points, label, planned)
ARROWS = [
    ([(730, 340), (730, 400)], "areas, components, states", False),
    ([(260, 610), (260, 700)], "USD", False),
    ([(730, 610), (730, 700)], "MJCF", False),
    ([(1200, 610), (1200, 700)], "MJCF", False),
    ([(260, 930), (260, 1020)], "", False),
    ([(730, 930), (730, 965), (500, 965), (500, 1020)], "", False),
    ([(1200, 930), (1200, 965), (600, 965), (600, 1020)], "", False),
    ([(1200, 930), (1200, 1020)], "", True),
    ([(1420, 815), (1480, 815)], "results", False),
    ([(1670, 700), (1670, 655), (1450, 655), (1450, 215), (1420, 215)], "state update", False),
    ([(1670, 930), (1670, 1020)], "", True),
    ([(1420, 180), (1480, 180)], "", False),
    ([(1670, 340), (1670, 400)], "", True),
]


def dashed(d, pts, fill, width=2, dash=10, gap=7):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        L = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
        n = int(L // (dash + gap)) + 1
        for i in range(n):
            a, b = i * (dash + gap), min(L, i * (dash + gap) + dash)
            d.line([(x0 + (x1 - x0) * a / L, y0 + (y1 - y0) * a / L), (x0 + (x1 - x0) * b / L, y0 + (y1 - y0) * b / L)], fill=fill, width=width)


def head(p, q, s=11):
    ux, uy = q[0] - p[0], q[1] - p[1]
    L = (ux * ux + uy * uy) ** 0.5
    ux, uy = ux / L, uy / L
    return [q, (q[0] - s * ux + 0.5 * s * uy, q[1] - s * uy - 0.5 * s * ux), (q[0] - s * ux - 0.5 * s * uy, q[1] - s * uy + 0.5 * s * ux)]


def main():
    img = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(img)
    ft, fb, fs, fh = ImageFont.truetype(BOLD, 21), ImageFont.truetype(BOLD, 18), ImageFont.truetype(FONT, 16), ImageFont.truetype(BOLD, 28)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="DejaVu Sans, Arial, sans-serif">',
           f'<rect width="{W}" height="{H}" fill="white"/>']
    title = "REHEARSE: one OpenUSD facility model, several simulation backends"
    d.text((40, 30), title, font=fh, fill=INK)
    svg.append(f'<text x="40" y="56" font-size="28" font-weight="bold" fill="{INK}">{title}</text>')
    for x, y, w, h, kind, planned, name, lines in BOXES:
        fill, edge = (FILL["planned"], EDGE["planned"]) if planned else (FILL[kind], EDGE[kind])
        outer = not lines and not planned
        if planned:
            d.rectangle([x, y, x + w, y + h], fill=fill)
            dashed(d, [(x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y)], edge, 3)
        else:
            d.rectangle([x, y, x + w, y + h], fill=fill if outer else "white", outline=edge, width=3)
        svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill if (outer or planned) else "white"}" stroke="{edge}" stroke-width="3"'
                   + (' stroke-dasharray="10 7"' if planned else "") + "/>")
        f = ft if outer else fb
        ty = y + (12 if outer or lines else (h - 20) // 2)
        d.text((x + 14, ty), name, font=f, fill=MUTED if planned else INK)
        svg.append(f'<text x="{x + 14}" y="{ty + (21 if outer else 18)}" font-size="{21 if outer else 18}" font-weight="bold" fill="{MUTED if planned else INK}">{name}</text>')
        for i, ln in enumerate(lines):
            d.text((x + 14, y + 44 + 24 * i), ln, font=fs, fill=MUTED)
            svg.append(f'<text x="{x + 14}" y="{y + 60 + 24 * i}" font-size="16" fill="{MUTED}">{ln}</text>')
    for pts, label, planned in ARROWS:
        col = EDGE["planned"] if planned else LINE
        (dashed(d, pts, col, 3) if planned else d.line(pts, fill=col, width=3))
        d.polygon(head(pts[-2], pts[-1]), fill=col)
        svg.append(f'<polyline points="{" ".join(f"{x},{y}" for x, y in pts)}" fill="none" stroke="{col}" stroke-width="3"' + (' stroke-dasharray="10 7"' if planned else "") + "/>")
        svg.append(f'<polygon points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in head(pts[-2], pts[-1]))}" fill="{col}"/>')
        if label:
            lx, ly = pts[0][0] + 10, (pts[0][1] + pts[1][1]) // 2 - 10
            if pts[0][1] == pts[1][1]:
                lx, ly = min(pts[0][0], pts[1][0]) + 2, pts[0][1] - 24
            d.text((lx, ly), label, font=fs, fill=INK)
            svg.append(f'<text x="{lx}" y="{ly + 15}" font-size="16" fill="{INK}">{label}</text>')
    # legend
    lx, ly = 40, H - 58
    d.rectangle([lx, ly, lx + 46, ly + 26], fill="#eef2f6", outline=LINE, width=3)
    d.text((lx + 58, ly + 3), "implemented and measured in this repository", font=fs, fill=INK)
    d.rectangle([lx + 480, ly, lx + 526, ly + 26], fill="white")
    dashed(d, [(lx + 480, ly), (lx + 526, ly), (lx + 526, ly + 26), (lx + 480, ly + 26), (lx + 480, ly)], EDGE["planned"], 3, 8, 5)
    d.text((lx + 538, ly + 3), "planned, not implemented", font=fs, fill=INK)
    d.text((lx + 800, ly + 3), "The reactor systems are inactive geometry. No fuel behaviour, radiation transport or plant operation is modelled.", font=fs, fill=MUTED)
    svg += [f'<rect x="{lx}" y="{ly}" width="46" height="26" fill="#eef2f6" stroke="{LINE}" stroke-width="3"/>',
            f'<text x="{lx + 58}" y="{ly + 19}" font-size="16" fill="{INK}">implemented and measured in this repository</text>',
            f'<rect x="{lx + 480}" y="{ly}" width="46" height="26" fill="white" stroke="{EDGE["planned"]}" stroke-width="3" stroke-dasharray="8 5"/>',
            f'<text x="{lx + 538}" y="{ly + 19}" font-size="16" fill="{INK}">planned, not implemented</text>',
            f'<text x="{lx + 800}" y="{ly + 19}" font-size="16" fill="{MUTED}">The reactor systems are inactive geometry. No fuel behaviour, radiation transport or plant operation is modelled.</text>', "</svg>"]
    out = os.path.join(ROOT, "docs", "figures")
    os.makedirs(out, exist_ok=True)
    img.save(os.path.join(out, "architecture.png"))
    open(os.path.join(out, "architecture.svg"), "w").write("\n".join(svg) + "\n")
    print("wrote docs/figures/architecture.png and .svg")


if __name__ == "__main__":
    main()

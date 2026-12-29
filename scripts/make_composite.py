"""Composite picture for documents: site view on top, two interior views below.

    python scripts/make_composite.py [--right docs/screenshots/detailed-work-area.png] [--out docs/screenshots/proposal-composite.png]
    python scripts/make_composite.py --pair A.png B.png --left-caption ... --right-caption ... --out C.png     # two pictures side by side

Uses only pictures that scripts/render_facility.py rendered. Adds captions, nothing else.
"""
import argparse, os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument("--top", default="docs/screenshots/facility-isometric.png"); ap.add_argument("--top-caption", default="Representative facility: 50 areas, generated from one configuration file (roof hidden)")
ap.add_argument("--left", default="docs/screenshots/industrial-hall.png"); ap.add_argument("--left-caption", default="Machinery and pipework hall")
ap.add_argument("--right", default="docs/screenshots/wisepack-integration.png"); ap.add_argument("--right-caption", default="WISEPACK packaging cell placed in the facility")
ap.add_argument("--out", default="docs/screenshots/proposal-composite.png")
ap.add_argument("--pair", nargs=2, help="two pictures side by side instead of the three-picture layout")
a = ap.parse_args()
W, G = 1920, 12
try:
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 26)
except OSError:
    font = ImageFont.load_default()


def tile(path, w, caption):
    im = Image.open(os.path.join(ROOT, path)).convert("RGB")
    im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
    d = ImageDraw.Draw(im, "RGBA")
    d.rectangle([0, im.height - 46, im.width, im.height], fill=(20, 24, 28, 190))
    d.text((16, im.height - 39), caption, fill=(255, 255, 255, 255), font=font)
    return im


hw = (W - G) // 2
if a.pair:
    left, right = tile(a.pair[0], hw, a.left_caption), tile(a.pair[1], hw, a.right_caption)
    out = Image.new("RGB", (W, left.height), (255, 255, 255))
    out.paste(left, (0, 0)); out.paste(right, (hw + G, 0))
    out.save(os.path.join(ROOT, a.out))
    print("saved", a.out, out.size)
    raise SystemExit
top = tile(a.top, W, a.top_caption)
left, right = tile(a.left, hw, a.left_caption), tile(a.right, hw, a.right_caption)
out = Image.new("RGB", (W, top.height + G + left.height), (255, 255, 255))
out.paste(top, (0, 0)); out.paste(left, (0, top.height + G)); out.paste(right, (hw + G, top.height + G))
out.save(os.path.join(ROOT, a.out))
print("saved", a.out, out.size)

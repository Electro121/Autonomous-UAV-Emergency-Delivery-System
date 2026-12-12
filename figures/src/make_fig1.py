#!/usr/bin/env python3
"""Compose Figure 1: (a) side view on the test field, (b) top view with GNSS antenna and Pi labelled, (c) architecture.
Inputs: photos/side.jpg, photos/top1.jpg (authors' photos), diagrams/Fig1_system_architecture.png (from fig1.dot)."""
import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
F = "/usr/share/fonts/opentype/inter/Inter-SemiBold.otf"

side = Image.open(os.path.join(ROOT, "photos/side.jpg")).convert("RGB").crop((230, 0, 1066, 960))
top = Image.open(os.path.join(ROOT, "photos/top1.jpg")).convert("RGB").crop((150, 300, 880, 1030))
d = ImageDraw.Draw(top)
f = ImageFont.truetype(F, 26)


def label(pt, txt_xy, text):
    (x, y), (tx, ty) = pt, txt_xy
    d.line([(tx, ty), (x, y)], fill="white", width=4)
    d.line([(tx, ty), (x, y)], fill="#eb6834", width=2)
    d.ellipse([x - 6, y - 6, x + 6, y + 6], outline="white", width=3)
    bb = d.textbbox((tx, ty), text, font=f, anchor="mm")
    d.rectangle([bb[0] - 8, bb[1] - 6, bb[2] + 8, bb[3] + 6], fill="white")
    d.text((tx, ty), text, font=f, fill="#2b2b2b", anchor="mm")


label((505 - 150, 597 - 300), (560, 95), "GNSS antenna (on mast)")
label((452 - 150, 535 - 300), (150, 95), "Raspberry Pi 5")

H = 900
side = side.resize((int(side.size[0] * H / side.size[1]), H), Image.LANCZOS)
top = top.resize((int(top.size[0] * H / top.size[1]), H), Image.LANCZOS)
gap, lab_h = 40, 90
W = side.size[0] + gap + top.size[0]
arch = Image.open(os.path.join(ROOT, "diagrams/Fig1_system_architecture.png")).convert("RGB")
arch = arch.resize((W, int(arch.size[1] * W / arch.size[0])), Image.LANCZOS)
c = Image.new("RGB", (W, lab_h + H + 60 + lab_h + arch.size[1]), "white")
dd = ImageDraw.Draw(c)
fl = ImageFont.truetype(F, 56)
dd.text((0, 15), "(a)", font=fl, fill="#2b2b2b")
dd.text((side.size[0] + gap, 15), "(b)", font=fl, fill="#2b2b2b")
c.paste(side, (0, lab_h))
c.paste(top, (side.size[0] + gap, lab_h))
y = lab_h + H + 60
dd.text((0, y + 15), "(c)", font=fl, fill="#2b2b2b")
c.paste(arch, (0, y + lab_h))
c = c.resize((3200, int(c.size[1] * 3200 / c.size[0])), Image.LANCZOS)
c.save(os.path.join(ROOT, "diagrams/Fig1_vehicle_and_architecture.png"), dpi=(600, 600))
print("Figure 1 written", c.size)

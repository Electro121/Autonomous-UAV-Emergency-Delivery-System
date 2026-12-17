"""Tiny SVG helper used by make_diagrams.py (standard library only).

Every diagram shares one look: light paper background (so it reads the same on
GitHub, in the docs and on the website in both themes), dark ink lines, one
blue for data flow and a few status colours that mean the same thing everywhere.
"""
from xml.sax.saxutils import escape

FONT = "'IBM Plex Sans', 'Helvetica Neue', Arial, sans-serif"
MONO = "'IBM Plex Mono', 'DejaVu Sans Mono', Consolas, monospace"

C = {
    "paper": "#FDFCF9",
    "ink": "#22262C",
    "muted": "#5E6570",
    "rule": "#C9C5BC",
    "fill": "#F3F1EC",
    "blue": "#1F5AA6",
    "blue_fill": "#EAF0F8",
    "green": "#2E7D4F",
    "green_fill": "#E8F3EC",
    "amber": "#9A6A00",
    "amber_fill": "#FBF1DA",
    "red": "#A8322D",
    "red_fill": "#F8E6E4",
    "grey_fill": "#ECEBE7",
    "power": "#A8322D",
    "teal": "#1E6B5C",
    "teal_fill": "#E3F1EE",
}


class Svg:
    def __init__(self, w, h, title):
        self.w, self.h, self.title = w, h, title
        self.parts = []

    def add(self, s):
        self.parts.append(s)

    # ------------------------------------------------------------------ text
    def text(self, x, y, s, size=13, anchor="start", weight=400, color=None,
             mono=False, italic=False):
        color = color or C["ink"]
        fam = MONO if mono else FONT
        style = ' font-style="italic"' if italic else ""
        lines = s.split("\n")
        lh = size * 1.3
        y0 = y - (len(lines) - 1) * lh / 2
        out = []
        for i, line in enumerate(lines):
            out.append(
                f'<text x="{x:.1f}" y="{y0 + i * lh:.1f}" font-family="{fam}" '
                f'font-size="{size}" font-weight="{weight}" fill="{color}" '
                f'text-anchor="{anchor}" dominant-baseline="middle"{style}>'
                f"{escape(line)}</text>")
        self.add("\n".join(out))

    # ----------------------------------------------------------------- boxes
    def box(self, x, y, w, h, title, sub=None, kind="plain", r=6, dashed=False,
            title_size=14, sub_size=11.5, mono_sub=False):
        fills = {
            "plain": (C["paper"], C["ink"]),
            "grey": (C["fill"], C["ink"]),
            "blue": (C["blue_fill"], C["blue"]),
            "green": (C["green_fill"], C["green"]),
            "amber": (C["amber_fill"], C["amber"]),
            "red": (C["red_fill"], C["red"]),
        }
        fill, stroke = fills[kind]
        dash = ' stroke-dasharray="5 4"' if dashed else ""
        self.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" '
                 f'fill="{fill}" stroke="{stroke}" stroke-width="1.3"{dash}/>')
        cx = x + w / 2
        if sub:
            nsub = sub.count("\n") + 1
            block = title_size * 1.3 + nsub * sub_size * 1.3
            ty = y + h / 2 - block / 2 + title_size * 0.65
            self.text(cx, ty, title, title_size, "middle", 600)
            sy = ty + title_size * 0.65 + 4 + nsub * sub_size * 1.3 / 2
            self.text(cx, sy, sub, sub_size, "middle", 400, C["muted"], mono=mono_sub)
        else:
            self.text(cx, y + h / 2, title, title_size, "middle", 600)

    def group(self, x, y, w, h, label, color=None, dashed=False):
        color = color or C["muted"]
        dash = ' stroke-dasharray="6 4"' if dashed else ""
        self.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" '
                 f'fill="none" stroke="{color}" stroke-width="1.2"{dash}/>')
        self.text(x + 14, y + 16, label, 12.5, "start", 600, color)

    def diamond(self, cx, cy, w, h, label, size=12.5):
        pts = f"{cx},{cy - h / 2} {cx + w / 2},{cy} {cx},{cy + h / 2} {cx - w / 2},{cy}"
        self.add(f'<polygon points="{pts}" fill="{C["paper"]}" stroke="{C["ink"]}" stroke-width="1.3"/>')
        self.text(cx, cy, label, size, "middle", 500)

    # ---------------------------------------------------------------- arrows
    def line(self, pts, color=None, width=1.3, dashed=False, arrow=True,
             both=False, label=None, lx=None, ly=None, lsize=11, lanchor="middle",
             lcolor=None):
        color = color or C["ink"]
        mid = {"#22262C": "k", C["blue"]: "b", C["power"]: "r", C["muted"]: "m",
               C["green"]: "g", C["amber"]: "a"}.get(color, "k")
        d = "M " + " L ".join(f"{x:.1f} {y:.1f}" for x, y in pts)
        dash = ' stroke-dasharray="5 4"' if dashed else ""
        end = f' marker-end="url(#ah-{mid})"' if arrow else ""
        start = f' marker-start="url(#as-{mid})"' if both else ""
        self.add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}"'
                 f'{dash}{end}{start} stroke-linejoin="round"/>')
        if label:
            if lx is None:
                (x1, y1), (x2, y2) = pts[len(pts) // 2 - 1], pts[len(pts) // 2]
                lx, ly = (x1 + x2) / 2, (y1 + y2) / 2 - 9
            self.label(lx, ly, label, lsize, lanchor, lcolor or (C["muted"] if color == C["ink"] else color))

    def label(self, x, y, s, size=11, anchor="middle", color=None):
        """Text with a paper-coloured halo so it stays readable over lines."""
        color = color or C["muted"]
        lines = s.split("\n")
        lh = size * 1.3
        y0 = y - (len(lines) - 1) * lh / 2
        for i, line in enumerate(lines):
            self.add(
                f'<text x="{x:.1f}" y="{y0 + i * lh:.1f}" font-family="{FONT}" font-size="{size}" '
                f'fill="{color}" text-anchor="{anchor}" dominant-baseline="middle" '
                f'paint-order="stroke" stroke="{C["paper"]}" stroke-width="4" '
                f'stroke-linejoin="round">{escape(line)}</text>')

    # ------------------------------------------------------------------ misc
    def tag(self, x, y, s, kind):
        """Small evidence tag, same colours as the website ledger."""
        fills = {"logged": (C["green_fill"], C["green"]),
                 "sim": (C["blue_fill"], C["blue"]),
                 "code": (C["amber_fill"], C["amber"]),
                 "none": (C["grey_fill"], C["muted"]),
                 "video": (C["teal_fill"], C["teal"])}
        fill, stroke = fills[kind]
        w = 7.0 * len(s) + 14
        self.add(f'<rect x="{x}" y="{y}" width="{w:.0f}" height="20" rx="10" fill="{fill}" stroke="{stroke}" stroke-width="1"/>')
        self.text(x + w / 2, y + 10.5, s, 11, "middle", 500, stroke)
        return w

    def render(self):
        defs = []
        for mid, col in (("k", C["ink"]), ("b", C["blue"]), ("r", C["power"]),
                         ("m", C["muted"]), ("g", C["green"]), ("a", C["amber"])):
            defs.append(
                f'<marker id="ah-{mid}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
                f'markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{col}"/></marker>')
            defs.append(
                f'<marker id="as-{mid}" viewBox="0 0 10 10" refX="1" refY="5" markerWidth="7" '
                f'markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{col}"/></marker>')
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.w} {self.h}" '
                f'width="{self.w}" height="{self.h}" role="img" aria-label="{escape(self.title)}">\n'
                f'<title>{escape(self.title)}</title>\n<defs>{"".join(defs)}</defs>\n'
                f'<rect width="100%" height="100%" fill="{C["paper"]}"/>\n')
        return head + "\n".join(self.parts) + "\n</svg>\n"

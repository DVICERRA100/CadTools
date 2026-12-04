"""Draw the Print Prep Tools toolbar icons, tool clips and preview sheet (needs Pillow):

    python3 -m pip install pillow
    python3 tools/make_icons.py

Fusion resource folder layout (help.autodesk.com, "User-Interface Customization" > Command Icons):
16x16 (drop-down) and 32x32 (panel), each with an @2x copy for high-DPI screens, plus "-dark_blue"
variants for the dark theme; anything missing falls back to the plain file. Toggle commands get
"off" and "on" sub-folders that pp_ui.set_checked swaps through CommandDefinition.resourceFolder.

Glyphs are designed on a 16-unit grid with 1 px lines at every size (Fusion keeps line weight
constant and adds detail at 32). Odd-pixel strokes sit on pixel centres so they stay crisp.
"""

import math
import os
import shutil
import tempfile

from PIL import Image, ImageChops, ImageDraw, ImageFilter, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'PrintPrepTools', 'resources')
PREVIEW = os.path.join(ROOT, 'docs', 'icon_preview.png')
SS = 4

THEMES = {
    'normal': {
        'ink': (52, 60, 68), 'accent': (0, 150, 57), 'on_accent': (255, 255, 255), 'surface': (255, 255, 255),
        'part': ((226, 230, 234), (196, 203, 210), (164, 173, 182)),
        'white': ((255, 255, 255), (242, 244, 246), (218, 223, 228)),
        'carbon': ((132, 138, 144), (102, 108, 114), (80, 86, 92)),
    },
    'dark_blue': {
        'ink': (214, 220, 226), 'accent': (52, 211, 110), 'on_accent': (16, 32, 22), 'surface': (34, 39, 45),
        'part': ((128, 138, 148), (98, 107, 116), (76, 84, 92)),
        'white': ((255, 255, 255), (230, 233, 236), (198, 203, 208)),
        'carbon': ((92, 98, 104), (64, 69, 74), (46, 50, 54)),
    },
}
SUFFIX = {'normal': '', 'dark_blue': '-dark_blue'}
SIZES = ((16, 1, '16x16'), (16, 2, '16x16@2x'), (32, 1, '32x32'), (32, 2, '32x32@2x'))
BG = {'normal': (237, 237, 237), 'dark_blue': (38, 43, 49)}


class Canvas:
    """16-unit drawing grid rendered at grid (16/32) x scale (1/2) pixels, supersampled SS times."""

    def __init__(self, grid, scale, theme):
        self.big = grid == 32
        self.u = grid / 16
        self.k = scale * SS
        self.t = THEMES[theme]
        self.n = grid * self.k
        self.back = self.blank()
        self.layers = [(self.blank(), False)]

    def blank(self, mode='RGBA'):
        return Image.new(mode, (self.n, self.n), 0)

    def badge(self):
        """Start a layer that cuts a 1 px gap into everything drawn before it."""
        self.layers.append((self.blank(), True))

    def color(self, c, a=1.0):
        rgb = self.t[c] if isinstance(c, str) else c
        return tuple(rgb[:3]) + (round(255 * a),)

    def fill_pt(self, x, y):
        return x * self.u * self.k, y * self.u * self.k

    def stroke_pt(self, x, y):
        o = .5 if self.big else 0
        return (x * self.u + o) * self.k, (y * self.u + o) * self.k

    def paint(self, mask, c, a=1.0, back=False):
        solid = Image.new('RGBA', mask.size, self.color(c))
        solid.putalpha(mask.point(lambda v: round(v * a)))
        target = self.back if back else self.layers[-1][0]
        target.alpha_composite(solid)

    def mask(self):
        m = self.blank('L')
        return m, ImageDraw.Draw(m)

    def poly(self, pts, c, a=1.0):
        m, d = self.mask()
        d.polygon([(x - .5, y - .5) for x, y in (self.fill_pt(*p) for p in pts)], fill=255)
        self.paint(m, c, a)

    def rect(self, x0, y0, x1, y1, c, a=1.0):
        m, d = self.mask()
        (X0, Y0), (X1, Y1) = self.fill_pt(x0, y0), self.fill_pt(x1, y1)
        d.rectangle([round(X0), round(Y0), round(X1) - 1, round(Y1) - 1], fill=255)
        self.paint(m, c, a)

    def disc(self, cx, cy, r, c, a=1.0, stroke=False):
        m, d = self.mask()
        X, Y = (self.stroke_pt if stroke else self.fill_pt)(cx, cy)
        R = r * self.u * self.k
        d.ellipse([X - R, Y - R, X + R - 1, Y + R - 1], fill=255)
        self.paint(m, c, a)

    def line(self, pts, c, a=1.0, w=1.0, closed=False):
        m, d = self.mask()
        dev = [self.stroke_pt(*p) for p in pts]
        if closed:
            dev.append(dev[0])
        W = w * self.k / 2
        for (x0, y0), (x1, y1) in zip(dev, dev[1:]):
            if abs(x0 - x1) < 1e-6 or abs(y0 - y1) < 1e-6:
                d.rectangle([round(min(x0, x1) - W), round(min(y0, y1) - W),
                             round(max(x0, x1) + W) - 1, round(max(y0, y1) + W) - 1], fill=255)
                continue
            L = math.hypot(x1 - x0, y1 - y0)
            nx, ny = -(y1 - y0) / L * W, (x1 - x0) / L * W
            d.polygon([(x0 + nx - .5, y0 + ny - .5), (x1 + nx - .5, y1 + ny - .5),
                       (x1 - nx - .5, y1 - ny - .5), (x0 - nx - .5, y0 - ny - .5)], fill=255)
            for x, y in ((x0, y0), (x1, y1)):
                d.ellipse([x - W, y - W, x + W - 1, y + W - 1], fill=255)
        self.paint(m, c, a)

    def round_frame(self, x0, y0, x1, y1, r, fill, stroke, fa, sa):
        """Rounded rectangle with an inside 1 px border, painted behind the glyph."""
        def rr(inset):
            m, d = self.mask()
            (X0, Y0), (X1, Y1) = self.fill_pt(x0, y0), self.fill_pt(x1, y1)
            i = inset * self.k
            d.rounded_rectangle([X0 + i, Y0 + i, X1 - i - 1, Y1 - i - 1], radius=max(r * self.u * self.k - i, 0), fill=255)
            return m
        outer, inner = rr(0), rr(1)
        self.paint(inner, fill, fa, back=True)
        self.paint(ImageChops.subtract(outer, inner), stroke, sa, back=True)

    def render(self):
        out = self.layers[0][0].copy()
        for img, knock in self.layers[1:]:
            if knock:
                m = img.getchannel('A')
                for _ in range(self.k):
                    m = m.filter(ImageFilter.MaxFilter(3))
                out.putalpha(ImageChops.subtract(out.getchannel('A'), m))
            out = Image.alpha_composite(out, img)
        out = Image.alpha_composite(self.back, out)
        size = self.n // SS
        return out.resize((size, size), Image.BOX)


# ---------------------------------------------------------------- shared motifs

def dashes(pts, on, off, closed=False):
    pts = list(pts) + ([pts[0]] if closed else [])
    segs, draw = [], True
    budget = on
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        L, t = math.hypot(x1 - x0, y1 - y0), 0.0
        while t < L - 1e-9:
            step = min(budget, L - t)
            if draw:
                a, b = t / L, (t + step) / L
                segs.append([(x0 + (x1 - x0) * a, y0 + (y1 - y0) * a), (x0 + (x1 - x0) * b, y0 + (y1 - y0) * b)])
            t += step
            budget -= step
            if budget <= 1e-9:
                draw = not draw
                budget = on if draw else off
    return segs


def cube_pts(x, y, w):
    a = w / 2
    return {'T': (x + a, y), 'R': (x + w, y + a / 2), 'C': (x + a, y + a), 'L': (x, y + a / 2),
            'RB': (x + w, y + a * 1.5), 'B': (x + a, y + w), 'LB': (x, y + a * 1.5)}


def cube(c, x, y, w, faces='part', layers=0, edge_a=1.0, inner_a=.55):
    """2:1 isometric cube; `layers` adds print-layer lines to the side faces."""
    p = cube_pts(x, y, w)
    top, left, right = c.t[faces]
    c.poly([p['T'], p['R'], p['C'], p['L']], top)
    c.poly([p['L'], p['C'], p['B'], p['LB']], left)
    c.poly([p['C'], p['R'], p['RB'], p['B']], right)
    a = w / 2
    for i in range(1, layers + 1):
        f = a * i / (layers + 1)
        c.line([(x, p['L'][1] + f), (x + a, p['C'][1] + f), (x + w, p['R'][1] + f)], 'ink', .3)
    c.line([p['L'], p['C'], p['R']], 'ink', inner_a * edge_a)
    c.line([p['C'], p['B']], 'ink', inner_a * edge_a)
    c.line([p['T'], p['R'], p['RB'], p['B'], p['LB'], p['L']], 'ink', edge_a, closed=True)


def edge_dashes(p, q, n):
    """n dashes per edge with solid ends, so corners stay readable at 16 px."""
    (x0, y0), (x1, y1) = p, q
    unit = 1 / (n + (n - 1) * .8)
    segs, t = [], 0.0
    for _ in range(n):
        segs.append([(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t),
                     (x0 + (x1 - x0) * (t + unit), y0 + (y1 - y0) * (t + unit))])
        t += unit * 1.8
    return segs


def ghost_cube(c, x, y, w, a=1.0, fill=None, fill_a=.25):
    p = cube_pts(x, y, w)
    hexagon = [p['T'], p['R'], p['RB'], p['B'], p['LB'], p['L']]
    if fill:
        c.poly(hexagon, fill, fill_a)
    n = 3 if c.big and w > 8 else 2
    for p0, p1 in zip(hexagon, hexagon[1:] + hexagon[:1]):
        for seg in edge_dashes(p0, p1, n):
            c.line(seg, 'ink', a)
    for p0, p1 in ((p['L'], p['C']), (p['C'], p['R']), (p['C'], p['B'])):
        for seg in edge_dashes(p0, p1, n):
            c.line(seg, 'ink', a * .5)


def eye(c, cx, cy, w, h, iris):
    a, b, n = w / 2, h / 2, 24
    top = [(cx - a + 2 * a * i / n, cy - b * (1 - ((2 * i / n) - 1) ** 2)) for i in range(n + 1)]
    bottom = [(x, 2 * cy - y) for x, y in reversed(top[1:-1])]
    c.poly(top + bottom, 'surface')
    c.line(top + bottom, 'ink', closed=True)
    c.disc(cx, cy, b * .62, iris, stroke=True)
    if c.big:
        c.disc(cx, cy, b * .24, 'surface', stroke=True)


def drop(c, cx, cy, r, tip):
    d = cy - tip
    beta = math.degrees(math.acos(r / d))
    arc = [(cx + r * math.cos(math.radians(t)), cy + r * math.sin(math.radians(t)))
           for t in [-90 + beta + (360 - 2 * beta) * i / 32 for i in range(33)]]
    pts = [(cx, tip)] + arc
    c.poly(pts, 'surface')
    c.line(pts, 'accent', closed=True)
    if c.big:
        c.line([(cx - r * .45, cy + r * .1), (cx - r * .2, cy + r * .5)], 'accent', .6)


def check_badge(c, cx, cy, r):
    c.disc(cx, cy, r, 'accent', stroke=True)
    s = r / 3.5
    c.line([(cx - 1.7 * s, cy + .1 * s), (cx - .5 * s, cy + 1.3 * s), (cx + 1.8 * s, cy - 1.2 * s)],
           'on_accent', w=1.25 if not c.big else 1.5)


def toggle_plate(c):
    c.round_frame(0, 0, 16, 16, 3, 'accent', 'accent', .18, .9)


# ---------------------------------------------------------------- the five commands

def icon_white(c, on=None):
    cube(c, 1.5, 4, 10, 'white', layers=2 if c.big else 0)
    c.badge()
    drop(c, 12.5, 5.5, 2.5, .5)


def icon_isolate(c, on=False):
    if on:
        toggle_plate(c)
    if c.big and on:
        ghost_cube(c, 9.5, 1, 6, a=.45)
    elif c.big:
        cube(c, 9.5, 1, 6, 'carbon')
    cube(c, 1.5, 1.5 if c.big else 1, 10, layers=2 if c.big else 1)
    c.badge()
    eye(c, 11, 12, 9, 6, 'accent' if on else 'ink')


def icon_export(c, on=None):
    pl = [(.5, 11.75), (8, 8), (15.5, 11.75), (8, 15.5)]
    top = c.t['part'][0]
    c.poly(pl, top)
    c.line(pl, 'ink', closed=True)
    if c.big:
        for i in (1, 2, 3):
            f = i / 4
            c.line([(.5 + 7.5 * f, 11.75 - 3.75 * f), (8 + 7.5 * f, 15.5 - 3.75 * f)], 'ink', .25)
    c.badge()
    c.rect(7, .5 if c.big else 1, 9, 6, 'accent')
    c.poly([(3.5, 5.5), (12.5, 5.5), (8, 10.5)], 'accent')


def icon_placeholders(c, on=False):
    if on:
        toggle_plate(c)
    ghost_cube(c, 2.5, 2.5, 11, a=1 if on else .85, fill='accent' if on else None)


def mirror_halves(c):
    for seg in dashes([(7.5, .5), (7.5, 9.5)], 2, 1.5 if c.big else 1):
        c.line(seg, 'ink', .7)
    left, right = [(5.5, .5), (5.5, 8.5), (.5, 8.5)], [(9.5, .5), (9.5, 8.5), (14.5, 8.5)]
    c.poly(left, c.t['part'][1])
    c.line(left, 'ink', closed=True)
    c.poly(right, c.t['part'][0])
    c.line(right, 'ink', closed=True)


def icon_mirror(c, on=None):
    mirror_halves(c)
    c.badge()
    check_badge(c, 7.5, 12.0, 3.25)


# (command id, label for the preview, draw function, is toggle) in panel order
ICONS = [
    ('printPrep_isolatePrinted', 'Isolate Prints', icon_isolate, True),
    ('printPrep_placeholders', 'Show Placeholders', icon_placeholders, True),
    ('printPrep_printedWhite', 'Paint Prints White', icon_white, False),
    ('printPrep_export3mf', 'Export Prints (3MF)', icon_export, False),
    ('printPrep_mirrorCheck', 'Mirror Check', icon_mirror, False),
]


def draw(fn, grid, scale, theme, on=None):
    c = Canvas(grid, scale, theme)
    fn(c, on)
    return c.render()


# ---------------------------------------------------------------- tool clips

def scene_white(c, after):
    cube(c, 3, 3, 10, 'white' if after else 'carbon', layers=2)


def scene_isolate(c, after):
    if after:
        ghost_cube(c, 1, 1, 6, a=.35)
        ghost_cube(c, 9.5, 8.5, 5.5, a=.35)
    else:
        cube(c, 1, 1, 6, 'carbon')
        cube(c, 9.5, 8.5, 5.5, 'carbon')
    cube(c, 4.5, 4, 8, layers=2)


def scene_placeholders(c, after):
    cube(c, 1.5, 5, 9, layers=2)
    if after:
        ghost_cube(c, 7.5, 1, 7.5, fill='accent')


def scene_export(c, after):
    if after:
        pl = [(.5, 11.75), (8, 8), (15.5, 11.75), (8, 15.5)]
        c.poly(pl, c.t['part'][0])
        c.line(pl, 'ink', closed=True)
        cube(c, 5, 5, 6, layers=1)
    else:
        cube(c, 3, 3, 10, layers=2)


def scene_mirror(c, after):
    if after:
        icon_mirror(c)
    else:
        mirror_halves(c)


SCENES = {'printPrep_printedWhite': scene_white, 'printPrep_isolatePrinted': scene_isolate,
          'printPrep_placeholders': scene_placeholders, 'printPrep_export3mf': scene_export,
          'printPrep_mirrorCheck': scene_mirror}


def toolclip(cid):
    """Before -> after strip on its own dark card (one file serves both UI themes)."""
    w, h, card = 232, 104, (43, 48, 55)
    img = Image.new('RGBA', (w * 2, h * 2), (0, 0, 0, 0))
    ImageDraw.Draw(img).rounded_rectangle([0, 0, w * 2 - 1, h * 2 - 1], radius=16, fill=card + (255,))
    for x, after in ((32, False), (w * 2 - 32 - 128, True)):
        c = Canvas(32, 4, 'dark_blue')
        SCENES[cid](c, after)
        img.alpha_composite(c.render(), (x, h - 64))
    a = Canvas(16, 4, 'dark_blue')
    a.rect(3, 7, 10, 9, 'accent')
    a.poly([(9.5, 3.5), (14, 8), (9.5, 12.5)], 'accent')
    img.alpha_composite(a.render(), (w - 32, h - 32))
    return img.resize((w, h), Image.LANCZOS)


# ---------------------------------------------------------------- write + preview

def write_all():
    parent = os.path.dirname(OUT)
    os.makedirs(parent, exist_ok=True)
    staging = tempfile.mkdtemp(prefix='.resources_tmp_', dir=parent)
    out = {}
    try:
        for cid, _, fn, toggle in ICONS:
            for on in ((False, True) if toggle else (None,)):
                folder = os.path.join(staging, cid, ('on' if on else 'off') if toggle else '')
                os.makedirs(folder, exist_ok=True)
                for theme, sfx in SUFFIX.items():
                    for grid, scale, name in SIZES:
                        img = draw(fn, grid, scale, theme, on)
                        img.save(os.path.join(folder, name + sfx + '.png'))
                        out[cid, on, theme, grid, scale] = img
            toolclip(cid).save(os.path.join(staging, cid, 'toolclip.png'))
        backup = None
        if os.path.isdir(OUT):
            backup = tempfile.mkdtemp(prefix='.resources_old_', dir=parent)
            os.rmdir(backup)
            os.rename(OUT, backup)
        try:
            os.rename(staging, OUT)
        except Exception:
            if backup and os.path.isdir(backup) and not os.path.exists(OUT):
                os.rename(backup, OUT)
            raise
        if backup:
            shutil.rmtree(backup, ignore_errors=True)
        for cid, *_ in ICONS:
            print('wrote', os.path.relpath(os.path.join(OUT, cid), ROOT))
    except Exception:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return out


def font(size, bold=False):
    for path in ('/System/Library/Fonts/HelveticaNeue.ttc', '/System/Library/Fonts/Helvetica.ttc'):
        try:
            return ImageFont.truetype(path, size, index=1 if bold else 0)
        except Exception:
            pass
    return ImageFont.load_default()


def caret(d, x, y, fill):
    d.polygon([(x, y), (x + 7, y), (x + 3.5, y + 4)], fill=fill)


def preview(icons):
    rows = [(cid, label, on) for cid, label, _, toggle in ICONS
            for on in ((False, True) if toggle else (None,))]
    cols = [('16', 16, 1, 1, 32), ('32', 32, 1, 1, 48), ('16@2x', 16, 2, 1, 48), ('32@2x', 32, 2, 1, 80),
            ('16 zoom', 16, 1, 4, 80)]
    pane_w, row_h, top, name_w = 480, 72, 196, 160
    clips_top = top + row_h * len(rows) + 8
    W, H = pane_w * 2, clips_top + 2 * (104 + 34) + 24
    sheet = Image.new('RGBA', (W, H), (250, 250, 250, 255))
    d = ImageDraw.Draw(sheet)
    for p, theme in enumerate(('normal', 'dark_blue')):
        x0, bg = p * pane_w, BG[theme]
        fg = (40, 44, 50) if theme == 'normal' else (220, 224, 230)
        sub = (104, 110, 118) if theme == 'normal' else (146, 154, 164)
        d.rectangle([x0, 0, x0 + pane_w - 1, clips_top - 1], fill=bg + (255,))
        d.text((x0 + 16, 14), 'Light Gray theme  (16x16.png ...)' if theme == 'normal'
               else 'Dark Blue theme  (16x16-dark_blue.png ...)', font=font(15, True), fill=fg)
        bar = (250, 250, 250) if theme == 'normal' else (48, 54, 61)
        d.rounded_rectangle([x0 + 16, 42, x0 + pane_w - 16, 140], radius=6, fill=bar + (255,))
        for b, state in enumerate((False, True)):
            bx = x0 + 32 + b * 224
            for i, (cid, _, _, toggle) in enumerate(ICONS[:4]):
                sheet.alpha_composite(icons[cid, state if toggle else None, theme, 32, 1], (bx + i * 44, 56))
            label = 'PRINT PREP TOOLS'
            d.text((bx + 34, 100), label, font=font(11, True), fill=sub)
            caret(d, bx + 40 + int(d.textlength(label, font=font(11, True))), 104, sub)
            d.text((bx, 118), 'toggles on' if state else 'toggles off', font=font(11), fill=sub)
            if not b:
                d.line([bx + 200, 52, bx + 200, 130], fill=sub)
        x = x0 + 16 + name_w
        for head, *_, wdt in cols:
            d.text((x, top - 24), head, font=font(11, True), fill=sub)
            x += wdt
        d.text((x0 + 16, top - 24), 'toolbar panel order', font=font(11, True), fill=sub)
        for r, (cid, label, on) in enumerate(rows):
            y = top + r * row_h
            if r:
                d.line([x0 + 16, y - 4, x0 + pane_w - 16, y - 4], fill=sub)
            d.text((x0 + 16, y + 18), label, font=font(13), fill=fg)
            if on is not None:
                d.text((x0 + 16, y + 36), 'on' if on else 'off', font=font(11), fill=sub)
            x = x0 + 16 + name_w
            for _, grid, scale, zoom, wdt in cols:
                img = icons[cid, on, theme, grid, scale]
                if zoom > 1:
                    img = img.resize((img.width * zoom, img.height * zoom), Image.NEAREST)
                    d.rectangle([x - 1, y - 1, x + img.width, y + img.height], outline=sub)
                sheet.alpha_composite(img, (x, y + (64 - img.height) // 2))
                x += wdt
    d.text((16, clips_top + 8), 'Tool clips (shown when hovering a button)', font=font(13, True), fill=(40, 44, 50))
    for i, (cid, label, _, _) in enumerate(ICONS):
        x = 16 + (i % 3) * 312
        y = clips_top + 34 + (i // 3) * (104 + 34)
        d.text((x, y), label, font=font(11), fill=(104, 110, 118))
        with Image.open(os.path.join(OUT, cid, 'toolclip.png')) as clip:
            sheet.alpha_composite(clip, (x, y + 16))
    os.makedirs(os.path.dirname(PREVIEW), exist_ok=True)
    sheet.convert('RGB').save(PREVIEW)
    print('wrote', os.path.relpath(PREVIEW, ROOT))


if __name__ == '__main__':
    preview(write_all())

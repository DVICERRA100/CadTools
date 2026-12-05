"""
Declarative 2D Boolean Shape Composer ("SVG-style CSG -> Native Parametric Fusion Sketch").

LLMs compose complex mechanical 2D silhouettes (dogleg links, flanged housings, clevis ears,
contoured PCB covers, lightening cutouts) from simple primitives combined with Python Boolean
operators (`|`, `-`, `&`, `^`):

    shape = (
        TangentHull([(0, 0, "r_hip"), (55, 18, "r_elbow"), (110, 0, "r_knee")])
        | Rect(cx=55, cy=-12, w=20, h=14)
        - Circle(0, 0, "r_hip_bore")
        - Circle(110, 0, "r_knee_bore")
    )

When compiled into a Fusion sketch via `compose_sketch_profiles(sk, shape, design)`:
  1. Every leaf primitive is drawn as 100% NATIVE, fully constrained Fusion sketch geometry
     (real circles, lines, exact bitangent constraints, `fx`-bound dimensions — zero dead SVG splines).
  2. Fusion's 2D kernel automatically computes all exact curve intersections into `sk.profiles`.
  3. Each profile's guaranteed interior point (safe for C-shapes, rings, and concave doglegs)
     is classified against the exact Boolean tree, returning an `ObjectCollection` of ONLY
     the matching profiles for a single clean Extrude/Revolve.
  4. The exact same shape tree can be previewed as an annotated SVG (`render_svg`) in pure Python
     before ever mutating Fusion.
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple, Union as TUnion

try:
    import adsk.core
    import adsk.fusion
except ImportError:
    adsk = None  # type: ignore

MM = 0.1  # 1 mm = 0.1 cm in Fusion
Val = TUnion[int, float, str]


# ---------------------------------------------------------------------------
# Safe numeric / fx expression evaluation (ast imported lazily only outside Fusion)
# ---------------------------------------------------------------------------

def _safe_eval_ast(node, params: Dict[str, float], ast_mod) -> float:
    if isinstance(node, ast_mod.Expression):
        return _safe_eval_ast(node.body, params, ast_mod)
    if isinstance(node, ast_mod.Constant) and isinstance(node.value, (int, float)):
        return float(node.value)
    if isinstance(node, ast_mod.UnaryOp):
        v = _safe_eval_ast(node.operand, params, ast_mod)
        if isinstance(node.op, ast_mod.USub):
            return -v
        if isinstance(node.op, ast_mod.UAdd):
            return +v
    if isinstance(node, ast_mod.BinOp):
        l = _safe_eval_ast(node.left, params, ast_mod)
        r = _safe_eval_ast(node.right, params, ast_mod)
        if isinstance(node.op, ast_mod.Add):
            return l + r
        if isinstance(node.op, ast_mod.Sub):
            return l - r
        if isinstance(node.op, ast_mod.Mult):
            return l * r
        if isinstance(node.op, ast_mod.Div):
            return l / r
        if isinstance(node.op, ast_mod.Pow):
            return l ** r
    if isinstance(node, ast_mod.Name):
        if node.id in params:
            return float(params[node.id])
        if node.id == "pi":
            return math.pi
        raise ValueError(f"Unknown parameter '{node.id}' in expression. Provide it in `params` or design.userParameters.")
    if isinstance(node, ast_mod.Call) and isinstance(node.func, ast_mod.Name):
        fn = {"sqrt": math.sqrt, "abs": abs, "sin": math.sin, "cos": math.cos, "tan": math.tan, "min": min, "max": max}.get(node.func.id)
        if fn is not None:
            return float(fn(*[_safe_eval_ast(a, params, ast_mod) for a in node.args]))
    raise ValueError(f"Unsupported expression syntax: {ast_mod.dump(node)}")


def eval_mm(
    val: Val,
    params: Optional[Dict[str, float]] = None,
    design=None,
    eval_cache: Optional[Dict[str, float]] = None,
) -> float:
    """Evaluate a literal mm float/int or an `fx` expression string to mm (with optional per-call cache)."""
    if isinstance(val, (int, float)):
        return float(val)
    s = str(val).strip()
    if eval_cache is not None and s in eval_cache:
        return eval_cache[s]
    if design is not None:
        res = float(design.unitsManager.evaluateExpression(s, "mm")) * 10.0
    else:
        # Strip trailing 'mm' unit for pure-Python evaluation
        cleaned = s[:-2].strip() if s.lower().endswith(" mm") or (s.lower().endswith("mm") and len(s) > 2 and s[-3].isdigit()) else s
        try:
            res = float(cleaned)
        except ValueError:
            import ast as _ast
            res = _safe_eval_ast(_ast.parse(cleaned, mode="eval"), params or {}, _ast)
    if eval_cache is not None:
        eval_cache[s] = res
    return res


def to_expr(val: Val) -> str:
    """Format a literal mm value or fx expression string for Fusion ValueInput/parameter.expression."""
    if isinstance(val, (int, float)):
        return f"{val:.6g} mm"
    return str(val).strip()


# ---------------------------------------------------------------------------
# Pure-Python 2D computational geometry helpers
# ---------------------------------------------------------------------------

def compute_outer_bitangents(
    c1: Tuple[float, float], r1: float, c2: Tuple[float, float], r2: float
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]]]:
    """
    Closed-form exact outer bitangent lines between circles (c1, r1) and (c2, r2).
    Returns (p1_pos, p2_pos, p1_neg, p2_neg), or None if one circle contains the other.
    """
    dx = c2[0] - c1[0]
    dy = c2[1] - c1[1]
    d = math.hypot(dx, dy)
    if d <= abs(r1 - r2) + 1e-6:
        return None
    ux, uy = dx / d, dy / d
    vx, vy = -uy, ux
    cos_a = (r1 - r2) / d
    sin_a = math.sqrt(max(0.0, 1.0 - cos_a * cos_a))
    np_x, np_y = cos_a * ux + sin_a * vx, cos_a * uy + sin_a * vy
    nn_x, nn_y = cos_a * ux - sin_a * vx, cos_a * uy - sin_a * vy
    p1p = (c1[0] + r1 * np_x, c1[1] + r1 * np_y)
    p2p = (c2[0] + r2 * np_x, c2[1] + r2 * np_y)
    p1n = (c1[0] + r1 * nn_x, c1[1] + r1 * nn_y)
    p2n = (c2[0] + r2 * nn_x, c2[1] + r2 * nn_y)
    return (p1p, p2p, p1n, p2n)


def point_in_polygon(x: float, y: float, ring: Sequence[Tuple[float, float]]) -> bool:
    """Standard ray-casting point-in-polygon test."""
    n = len(ring)
    if n < 3:
        return False
    inside = False
    x1, y1 = ring[-1]
    for x2, y2 in ring:
        if (y1 > y) != (y2 > y):
            x_int = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_int:
                inside = not inside
        x1, y1 = x2, y2
    return inside


def _scanline_intersections(y: float, ring: Sequence[Tuple[float, float]]) -> List[float]:
    xs: List[float] = []
    n = len(ring)
    if n < 3:
        return xs
    x1, y1 = ring[-1]
    for x2, y2 in ring:
        if (y1 > y) != (y2 > y):
            xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
        x1, y1 = x2, y2
    xs.sort()
    return xs


def find_interior_point_in_rings(
    outer_ring: Sequence[Tuple[float, float]],
    inner_rings: Sequence[Sequence[Tuple[float, float]]] = (),
    centroid_hint: Optional[Tuple[float, float]] = None,
) -> Tuple[float, float]:
    """
    Guaranteed strictly interior 2D point for ANY polygon with holes (convex, concave,
    C-shaped, annular ring, or dogleg). Picks the widest horizontal scanline chord midpoint
    when `centroid_hint` falls outside the outer ring or inside a hole.
    """
    def _is_inside(px: float, py: float) -> bool:
        if not point_in_polygon(px, py, outer_ring):
            return False
        return not any(point_in_polygon(px, py, h) for h in inner_rings)

    if centroid_hint is not None and _is_inside(centroid_hint[0], centroid_hint[1]):
        return centroid_hint

    ys = [p[1] for p in outer_ring]
    ymin, ymax = min(ys), max(ys)
    best_pt: Optional[Tuple[float, float]] = None
    best_span = -1.0

    # Sample 15 scanlines across outer Y-extent (plus golden-offset jitter to dodge vertices)
    for k in range(1, 16):
        t = (k - 0.37) / 15.0
        y = ymin + t * (ymax - ymin)
        all_xs = _scanline_intersections(y, outer_ring)
        for h in inner_rings:
            all_xs.extend(_scanline_intersections(y, h))
        all_xs.sort()
        for i in range(0, len(all_xs) - 1):
            span = all_xs[i + 1] - all_xs[i]
            if span <= 1e-5:
                continue
            mx = 0.5 * (all_xs[i] + all_xs[i + 1])
            if _is_inside(mx, y) and span > best_span:
                best_span = span
                best_pt = (mx, y)

    if best_pt is not None:
        return best_pt
    # Ultimate fallback: average of outer vertices
    return (sum(p[0] for p in outer_ring) / len(outer_ring), sum(p[1] for p in outer_ring) / len(outer_ring))


# ---------------------------------------------------------------------------
# Declarative 2D Shape AST (Primitives + Boolean Combinators)
# ---------------------------------------------------------------------------

class Shape2D:
    """Base node for declarative 2D Boolean shape trees."""

    def __add__(self, other: "Shape2D") -> "Union":
        return Union(self, other)

    def __or__(self, other: "Shape2D") -> "Union":
        return Union(self, other)

    def __sub__(self, other: "Shape2D") -> "Subtract":
        return Subtract(self, other)

    def __and__(self, other: "Shape2D") -> "Intersect":
        return Intersect(self, other)

    def __xor__(self, other: "Shape2D") -> "Xor":
        return Xor(self, other)

    def contains(self, x: float, y: float, params: Optional[Dict[str, float]] = None, design=None) -> bool:
        raise NotImplementedError

    def bounds(self, params: Optional[Dict[str, float]] = None, design=None) -> Tuple[float, float, float, float]:
        raise NotImplementedError

    def bake(self, params: Optional[Dict[str, float]] = None, design=None, eval_cache: Optional[Dict[str, float]] = None) -> "Shape2D":
        """Pre-resolve all fx expressions and bitangent quads once for ultra-fast repeated `contains()` queries."""
        return self

    def iter_leaves(self) -> Iterable["Shape2D"]:
        yield self

    def svg_outline(self, params: Optional[Dict[str, float]] = None) -> List[str]:
        return []


class Union(Shape2D):
    def __init__(self, *children: Shape2D):
        self.children = list(children)

    def contains(self, x, y, params=None, design=None) -> bool:
        return any(c.contains(x, y, params, design) for c in self.children)

    def bounds(self, params=None, design=None):
        bs = [c.bounds(params, design) for c in self.children]
        return (min(b[0] for b in bs), min(b[1] for b in bs), max(b[2] for b in bs), max(b[3] for b in bs))

    def bake(self, params=None, design=None, eval_cache=None) -> "Union":
        if eval_cache is None and design is not None:
            eval_cache = {}
        return Union(*(c.bake(params, design, eval_cache=eval_cache) for c in self.children))

    def iter_leaves(self):
        for c in self.children:
            yield from c.iter_leaves()


class Subtract(Shape2D):
    def __init__(self, base: Shape2D, *cutters: Shape2D):
        self.base = base
        self.cutters = list(cutters)

    def contains(self, x, y, params=None, design=None) -> bool:
        if not self.base.contains(x, y, params, design):
            return False
        return not any(c.contains(x, y, params, design) for c in self.cutters)

    def bounds(self, params=None, design=None):
        return self.base.bounds(params, design)

    def bake(self, params=None, design=None, eval_cache=None) -> "Subtract":
        if eval_cache is None and design is not None:
            eval_cache = {}
        return Subtract(
            self.base.bake(params, design, eval_cache=eval_cache),
            *(c.bake(params, design, eval_cache=eval_cache) for c in self.cutters),
        )

    def iter_leaves(self):
        yield from self.base.iter_leaves()
        for c in self.cutters:
            yield from c.iter_leaves()


class Intersect(Shape2D):
    def __init__(self, *children: Shape2D):
        self.children = list(children)

    def contains(self, x, y, params=None, design=None) -> bool:
        return all(c.contains(x, y, params, design) for c in self.children)

    def bounds(self, params=None, design=None):
        bs = [c.bounds(params, design) for c in self.children]
        return (max(b[0] for b in bs), max(b[1] for b in bs), min(b[2] for b in bs), min(b[3] for b in bs))

    def bake(self, params=None, design=None, eval_cache=None) -> "Intersect":
        if eval_cache is None and design is not None:
            eval_cache = {}
        return Intersect(*(c.bake(params, design, eval_cache=eval_cache) for c in self.children))

    def iter_leaves(self):
        for c in self.children:
            yield from c.iter_leaves()


class Xor(Shape2D):
    def __init__(self, a: Shape2D, b: Shape2D):
        self.a = a
        self.b = b

    def contains(self, x, y, params=None, design=None) -> bool:
        return self.a.contains(x, y, params, design) != self.b.contains(x, y, params, design)

    def bounds(self, params=None, design=None):
        ba, bb = self.a.bounds(params, design), self.b.bounds(params, design)
        return (min(ba[0], bb[0]), min(ba[1], bb[1]), max(ba[2], bb[2]), max(ba[3], bb[3]))

    def bake(self, params=None, design=None, eval_cache=None) -> "Xor":
        if eval_cache is None and design is not None:
            eval_cache = {}
        return Xor(
            self.a.bake(params, design, eval_cache=eval_cache),
            self.b.bake(params, design, eval_cache=eval_cache),
        )

    def iter_leaves(self):
        yield from self.a.iter_leaves()
        yield from self.b.iter_leaves()


class _BakedCircle(Shape2D):
    __slots__ = ("cx", "cy", "r", "r2")

    def __init__(self, cx: float, cy: float, r: float):
        self.cx, self.cy, self.r, self.r2 = cx, cy, r, r * r + 1e-6

    def contains(self, x, y, params=None, design=None) -> bool:
        dx, dy = x - self.cx, y - self.cy
        return dx * dx + dy * dy <= self.r2

    def bounds(self, params=None, design=None):
        return (self.cx - self.r, self.cy - self.r, self.cx + self.r, self.cy + self.r)


class _BakedRect(Shape2D):
    __slots__ = ("x0", "y0", "x1", "y1")

    def __init__(self, x0: float, y0: float, x1: float, y1: float):
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1

    def contains(self, x, y, params=None, design=None) -> bool:
        return (self.x0 - 1e-6 <= x <= self.x1 + 1e-6) and (self.y0 - 1e-6 <= y <= self.y1 + 1e-6)

    def bounds(self, params=None, design=None):
        return (self.x0, self.y0, self.x1, self.y1)


class _BakedTangentHull(Shape2D):
    __slots__ = ("hubs", "quads", "center_poly", "_bbox")

    def __init__(self, pts: List[Tuple[float, float, float]], pairs: List[Tuple[int, int]], closed: bool):
        self.hubs = [(cx, cy, r * r + 1e-6) for cx, cy, r in pts]
        quads = []
        for i, j in pairs:
            bt = compute_outer_bitangents((pts[i][0], pts[i][1]), pts[i][2], (pts[j][0], pts[j][1]), pts[j][2])
            if bt is not None:
                p1p, p2p, p1n, p2n = bt
                quads.append((p1p, p2p, p2n, p1n))
        self.quads = quads
        self.center_poly = [(p[0], p[1]) for p in pts] if (closed and len(pts) >= 3) else None
        self._bbox = (
            min(cx - r for cx, _, r in pts),
            min(cy - r for _, cy, r in pts),
            max(cx + r for cx, _, r in pts),
            max(cy + r for _, cy, r in pts),
        )

    def contains(self, x, y, params=None, design=None) -> bool:
        b = self._bbox
        if x < b[0] - 1e-6 or x > b[2] + 1e-6 or y < b[1] - 1e-6 or y > b[3] + 1e-6:
            return False
        for cx, cy, r2 in self.hubs:
            dx, dy = x - cx, y - cy
            if dx * dx + dy * dy <= r2:
                return True
        for q in self.quads:
            if point_in_polygon(x, y, q):
                return True
        if self.center_poly is not None and point_in_polygon(x, y, self.center_poly):
            return True
        return False

    def bounds(self, params=None, design=None):
        return self._bbox


class _BakedPolygon(Shape2D):
    __slots__ = ("pts", "_bbox")

    def __init__(self, pts: List[Tuple[float, float]]):
        self.pts = pts
        self._bbox = (min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts))

    def contains(self, x, y, params=None, design=None) -> bool:
        b = self._bbox
        if x < b[0] - 1e-6 or x > b[2] + 1e-6 or y < b[1] - 1e-6 or y > b[3] + 1e-6:
            return False
        return point_in_polygon(x, y, self.pts)

    def bounds(self, params=None, design=None):
        return self._bbox


class Circle(Shape2D):
    """Circle centered at `(cx, cy)` with radius `r` (mm or fx expression string)."""

    def __init__(self, cx: Val, cy: Val, r: Val):
        self.cx = cx
        self.cy = cy
        self.r = r

    def bake(self, params=None, design=None, eval_cache=None) -> _BakedCircle:
        return _BakedCircle(
            eval_mm(self.cx, params, design, eval_cache=eval_cache),
            eval_mm(self.cy, params, design, eval_cache=eval_cache),
            eval_mm(self.r, params, design, eval_cache=eval_cache),
        )

    def contains(self, x, y, params=None, design=None) -> bool:
        cx = eval_mm(self.cx, params, design)
        cy = eval_mm(self.cy, params, design)
        r = eval_mm(self.r, params, design)
        return (x - cx) ** 2 + (y - cy) ** 2 <= r * r + 1e-6

    def bounds(self, params=None, design=None):
        cx = eval_mm(self.cx, params, design)
        cy = eval_mm(self.cy, params, design)
        r = eval_mm(self.r, params, design)
        return (cx - r, cy - r, cx + r, cy + r)

    def svg_outline(self, params=None) -> List[str]:
        cx = eval_mm(self.cx, params)
        cy = eval_mm(self.cy, params)
        r = eval_mm(self.r, params)
        return [f'<circle cx="{cx:.3f}" cy="{-cy:.3f}" r="{r:.3f}" fill="none" stroke="#1e293b" stroke-width="0.4" stroke-dasharray="1.5,1"/>']


class Rect(Shape2D):
    """Axis-aligned rectangle centered at `(cx, cy)` with width `w` and height `h` (mm or fx expr)."""

    def __init__(self, cx: Val, cy: Val, w: Val, h: Val):
        self.cx = cx
        self.cy = cy
        self.w = w
        self.h = h

    def bake(self, params=None, design=None, eval_cache=None) -> _BakedRect:
        cx = eval_mm(self.cx, params, design, eval_cache=eval_cache)
        cy = eval_mm(self.cy, params, design, eval_cache=eval_cache)
        hw = 0.5 * eval_mm(self.w, params, design, eval_cache=eval_cache)
        hh = 0.5 * eval_mm(self.h, params, design, eval_cache=eval_cache)
        return _BakedRect(cx - hw, cy - hh, cx + hw, cy + hh)

    def contains(self, x, y, params=None, design=None) -> bool:
        cx = eval_mm(self.cx, params, design)
        cy = eval_mm(self.cy, params, design)
        hw = 0.5 * eval_mm(self.w, params, design)
        hh = 0.5 * eval_mm(self.h, params, design)
        return (cx - hw - 1e-6 <= x <= cx + hw + 1e-6) and (cy - hh - 1e-6 <= y <= cy + hh + 1e-6)

    def bounds(self, params=None, design=None):
        cx = eval_mm(self.cx, params, design)
        cy = eval_mm(self.cy, params, design)
        hw = 0.5 * eval_mm(self.w, params, design)
        hh = 0.5 * eval_mm(self.h, params, design)
        return (cx - hw, cy - hh, cx + hw, cy + hh)

    def svg_outline(self, params=None) -> List[str]:
        x0, y0, x1, y1 = self.bounds(params)
        return [f'<rect x="{x0:.3f}" y="{-y1:.3f}" width="{x1-x0:.3f}" height="{y1-y0:.3f}" fill="none" stroke="#1e293b" stroke-width="0.4" stroke-dasharray="1.5,1"/>']


class TangentHull(Shape2D):
    """
    Chain (or closed loop) of circular hubs `[(cx, cy, r), ...]` joined by exact analytical
    outer bitangent lines. Ideal for straight links, dogleg arms, rocker links, and flanged mounts.
    """

    def __init__(self, nodes: Sequence[Tuple[Val, Val, Val]], closed: bool = False):
        if len(nodes) < 2:
            raise ValueError("TangentHull requires at least 2 (cx, cy, r) nodes.")
        self.nodes = list(nodes)
        self.closed = bool(closed)

    def _pairs(self) -> List[Tuple[int, int]]:
        n = len(self.nodes)
        pairs = [(i, i + 1) for i in range(n - 1)]
        if self.closed and n >= 3:
            pairs.append((n - 1, 0))
        return pairs

    def _resolved_nodes(self, params=None, design=None, eval_cache=None) -> List[Tuple[float, float, float]]:
        return [
            (
                eval_mm(cx, params, design, eval_cache=eval_cache),
                eval_mm(cy, params, design, eval_cache=eval_cache),
                eval_mm(r, params, design, eval_cache=eval_cache),
            )
            for cx, cy, r in self.nodes
        ]

    def bake(self, params=None, design=None, eval_cache=None) -> _BakedTangentHull:
        return _BakedTangentHull(self._resolved_nodes(params, design, eval_cache=eval_cache), self._pairs(), self.closed)

    def contains(self, x, y, params=None, design=None) -> bool:
        pts = self._resolved_nodes(params, design)
        # Inside any hub circle
        for cx, cy, r in pts:
            if (x - cx) ** 2 + (y - cy) ** 2 <= r * r + 1e-6:
                return True
        # Inside any consecutive outer-bitangent quad
        for i, j in self._pairs():
            c1 = (pts[i][0], pts[i][1])
            c2 = (pts[j][0], pts[j][1])
            bt = compute_outer_bitangents(c1, pts[i][2], c2, pts[j][2])
            if bt is not None:
                p1p, p2p, p1n, p2n = bt
                if point_in_polygon(x, y, (p1p, p2p, p2n, p1n)):
                    return True
        # If closed polygon of 3+ hubs, also include the interior polygon spanned by hub centers
        if self.closed and len(pts) >= 3:
            if point_in_polygon(x, y, [(p[0], p[1]) for p in pts]):
                return True
        return False

    def bounds(self, params=None, design=None):
        pts = self._resolved_nodes(params, design)
        return (
            min(cx - r for cx, _, r in pts),
            min(cy - r for _, cy, r in pts),
            max(cx + r for cx, _, r in pts),
            max(cy + r for _, cy, r in pts),
        )

    def svg_outline(self, params=None) -> List[str]:
        pts = self._resolved_nodes(params)
        out = []
        for cx, cy, r in pts:
            out.append(f'<circle cx="{cx:.3f}" cy="{-cy:.3f}" r="{r:.3f}" fill="none" stroke="#1e293b" stroke-width="0.4" stroke-dasharray="1.5,1"/>')
        for i, j in self._pairs():
            bt = compute_outer_bitangents((pts[i][0], pts[i][1]), pts[i][2], (pts[j][0], pts[j][1]), pts[j][2])
            if bt is not None:
                p1p, p2p, p1n, p2n = bt
                out.append(f'<line x1="{p1p[0]:.3f}" y1="{-p1p[1]:.3f}" x2="{p2p[0]:.3f}" y2="{-p2p[1]:.3f}" stroke="#1e293b" stroke-width="0.45"/>')
                out.append(f'<line x1="{p1n[0]:.3f}" y1="{-p1n[1]:.3f}" x2="{p2n[0]:.3f}" y2="{-p2n[1]:.3f}" stroke="#1e293b" stroke-width="0.45"/>')
        return out


class Slot(TangentHull):
    """Straight stadium/slot connecting `(x1, y1)` and `(x2, y2)` with radius `r`."""

    def __init__(self, x1: Val, y1: Val, x2: Val, y2: Val, r: Val):
        super().__init__([(x1, y1, r), (x2, y2, r)], closed=False)


class Polygon(Shape2D):
    """Closed polygon from ordered 2D vertices `[(x, y), ...]` (mm or fx expr)."""

    def __init__(self, points: Sequence[Tuple[Val, Val]]):
        if len(points) < 3:
            raise ValueError("Polygon requires at least 3 vertices.")
        self.points = list(points)

    def _resolved(self, params=None, design=None, eval_cache=None) -> List[Tuple[float, float]]:
        return [
            (eval_mm(x, params, design, eval_cache=eval_cache), eval_mm(y, params, design, eval_cache=eval_cache))
            for x, y in self.points
        ]

    def bake(self, params=None, design=None, eval_cache=None) -> _BakedPolygon:
        return _BakedPolygon(self._resolved(params, design, eval_cache=eval_cache))

    def contains(self, x, y, params=None, design=None) -> bool:
        return point_in_polygon(x, y, self._resolved(params, design))

    def bounds(self, params=None, design=None):
        pts = self._resolved(params, design)
        return (min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts))

    def svg_outline(self, params=None) -> List[str]:
        pts = self._resolved(params)
        s = " ".join(f"{x:.3f},{-y:.3f}" for x, y in pts)
        return [f'<polygon points="{s}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>']


def _stroke_arc_2d(
    sx: float, sy: float, mx: float, my: float, ex: float, ey: float,
    cx: float, cy: float, r: float, steps: int = 16,
) -> List[Tuple[float, float]]:
    """Sample a 2D circular arc from `(sx, sy)` through `(mx, my)` to `(ex, ey)` centered at `(cx, cy)`."""
    a0 = math.atan2(sy - cy, sx - cx)
    am = math.atan2(my - cy, mx - cx)
    a1 = math.atan2(ey - cy, ex - cx)
    # Normalize sweep direction so am lies between a0 and a1
    ccw_m = (am - a0) % (2.0 * math.pi)
    ccw_1 = (a1 - a0) % (2.0 * math.pi)
    if ccw_1 < 1e-9:
        sweep = 2.0 * math.pi
    elif ccw_m <= ccw_1 + 1e-6:
        sweep = ccw_1
    else:
        sweep = ccw_1 - 2.0 * math.pi
    pts: List[Tuple[float, float]] = []
    for k in range(steps + 1):
        ang = a0 + sweep * (k / steps)
        pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


def _rounded_poly_segments(verts: Sequence[Tuple[float, float, float]]) -> List[list]:
    """Convert `[(x, y, r), ...]` vertices into compact `['L', ...]` / `['A', ...]` segments."""
    n = len(verts)
    if n < 3:
        raise ValueError("RoundedPoly requires at least 3 vertices.")
    # Compute trim points and corner arc metadata for each vertex
    trims: List[Tuple[Tuple[float, float], Tuple[float, float], Optional[Tuple[float, float, float, float, float]]]] = []
    for i in range(n):
        px, py, _ = verts[(i - 1) % n]
        vx, vy, r = verts[i]
        nx, ny, _ = verts[(i + 1) % n]
        if r <= 1e-6:
            trims.append(((vx, vy), (vx, vy), None))
            continue
        d1x, d1y = px - vx, py - vy
        d2x, d2y = nx - vx, ny - vy
        l1 = math.hypot(d1x, d1y)
        l2 = math.hypot(d2x, d2y)
        if l1 < 1e-9 or l2 < 1e-9:
            trims.append(((vx, vy), (vx, vy), None))
            continue
        u1x, u1y = d1x / l1, d1y / l1
        u2x, u2y = d2x / l2, d2y / l2
        dot = max(-0.999999, min(0.999999, u1x * u2x + u1y * u2y))
        ang = math.acos(dot)
        half = 0.5 * ang
        tan_half = math.tan(half)
        if abs(tan_half) < 1e-9:
            trims.append(((vx, vy), (vx, vy), None))
            continue
        t_dist = min(r / tan_half, 0.5 * l1 - 1e-5, 0.5 * l2 - 1e-5)
        eff_r = max(0.0, t_dist * tan_half)
        p_in = (vx + u1x * t_dist, vy + u1y * t_dist)
        p_out = (vx + u2x * t_dist, vy + u2y * t_dist)
        bx, by = u1x + u2x, u1y + u2y
        bl = math.hypot(bx, by)
        if bl < 1e-9:
            trims.append(((vx, vy), (vx, vy), None))
            continue
        bx, by = bx / bl, by / bl
        c_dist = eff_r / max(1e-9, math.sin(half))
        cx, cy = vx + bx * c_dist, vy + by * c_dist
        mx, my = cx - bx * eff_r, cy - by * eff_r
        trims.append((p_in, p_out, (mx, my, cx, cy, eff_r)))

    segs: List[list] = []
    for i in range(n):
        p_in, p_out, arc_info = trims[i]
        next_in = trims[(i + 1) % n][0]
        if arc_info is not None:
            mx, my, cx, cy, eff_r = arc_info
            segs.append(["A", p_in[0], p_in[1], mx, my, p_out[0], p_out[1], cx, cy, eff_r])
        if math.hypot(next_in[0] - p_out[0], next_in[1] - p_out[1]) > 1e-5:
            segs.append(["L", p_out[0], p_out[1], next_in[0], next_in[1]])
    return segs


class RoundedRect(Shape2D):
    """Axis-aligned rounded rectangle centered at `(cx, cy)` with width `w`, height `h`, corner radius `r`."""

    def __init__(self, cx: Val, cy: Val, w: Val, h: Val, r: Val):
        self.cx, self.cy, self.w, self.h, self.r = cx, cy, w, h, r

    def _eval(self, params=None, design=None, eval_cache=None) -> Tuple[float, float, float, float, float]:
        cx = eval_mm(self.cx, params, design, eval_cache=eval_cache)
        cy = eval_mm(self.cy, params, design, eval_cache=eval_cache)
        w = eval_mm(self.w, params, design, eval_cache=eval_cache)
        h = eval_mm(self.h, params, design, eval_cache=eval_cache)
        r = min(eval_mm(self.r, params, design, eval_cache=eval_cache), 0.5 * min(w, h) - 1e-6)
        return cx, cy, w, h, max(0.0, r)

    def bake(self, params=None, design=None, eval_cache=None) -> "RoundedRect":
        cx, cy, w, h, r = self._eval(params, design, eval_cache=eval_cache)
        return RoundedRect(cx, cy, w, h, r)

    def contains(self, x: float, y: float, params=None, design=None) -> bool:
        cx, cy, w, h, r = self._eval(params, design)
        dx = abs(x - cx) - (0.5 * w - r)
        dy = abs(y - cy) - (0.5 * h - r)
        if dx <= 0.0 and dy <= 0.0:
            return True
        qx = max(dx, 0.0)
        qy = max(dy, 0.0)
        return (qx * qx + qy * qy) <= (r + 1e-6) ** 2

    def bounds(self, params=None, design=None) -> Tuple[float, float, float, float]:
        cx, cy, w, h, _ = self._eval(params, design)
        return (cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h)

    def to_segments(self, params=None, design=None) -> List[list]:
        cx, cy, w, h, r = self._eval(params, design)
        x0, y0 = cx - 0.5 * w, cy - 0.5 * h
        x1, y1 = cx + 0.5 * w, cy + 0.5 * h
        return _rounded_poly_segments([(x0, y0, r), (x1, y0, r), (x1, y1, r), (x0, y1, r)])

    def svg_outline(self, params=None, design=None) -> List[str]:
        cx, cy, w, h, r = self._eval(params, design)
        return [
            f'<rect x="{cx - 0.5*w:.3f}" y="{-(cy + 0.5*h):.3f}" width="{w:.3f}" height="{h:.3f}" '
            f'rx="{r:.3f}" ry="{r:.3f}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>'
        ]


class RoundedPoly(Shape2D):
    """Closed polygon with per-vertex corner radii: `[(x, y, r), ...]` (2-tuples default `r=0`)."""

    def __init__(self, vertices: Sequence[Sequence[Val]]):
        if len(vertices) < 3:
            raise ValueError("RoundedPoly requires at least 3 vertices.")
        self.vertices = [
            (v[0], v[1], v[2] if len(v) >= 3 else 0.0)
            for v in vertices
        ]

    def _eval_verts(self, params=None, design=None, eval_cache=None) -> List[Tuple[float, float, float]]:
        return [
            (
                eval_mm(x, params, design, eval_cache=eval_cache),
                eval_mm(y, params, design, eval_cache=eval_cache),
                max(0.0, eval_mm(r, params, design, eval_cache=eval_cache)),
            )
            for x, y, r in self.vertices
        ]

    def to_loop2d(self, params=None, design=None, eval_cache=None) -> "Loop2D":
        segs = _rounded_poly_segments(self._eval_verts(params, design, eval_cache=eval_cache))
        return Loop2D(segs)

    def bake(self, params=None, design=None, eval_cache=None) -> "Loop2D":
        return self.to_loop2d(params, design, eval_cache=eval_cache)

    def contains(self, x: float, y: float, params=None, design=None) -> bool:
        return self.to_loop2d(params, design).contains(x, y)

    def bounds(self, params=None, design=None) -> Tuple[float, float, float, float]:
        return self.to_loop2d(params, design).bounds()

    def svg_outline(self, params=None, design=None) -> List[str]:
        return self.to_loop2d(params, design).svg_outline()


class Loop2D(Shape2D):
    """
    Declarative 2D closed profile built directly from compact chained blueprint segments:
      - `["L", u0, v0, u1, v1]`
      - `["A", su, sv, mu, mv, eu, ev, cu, cv, r]`
      - `["C", cu, cv, r]` (single-segment full circle loop)
    Compiles directly into native Fusion lines/arcs/circles with coincident endpoints and origin anchoring.
    """

    def __init__(self, segments: Sequence[Sequence], anchor_params: Optional[Dict[str, Val]] = None):
        if not segments:
            raise ValueError("Loop2D requires at least one segment.")
        self.segments = [list(s) for s in segments]
        self.anchor_params = dict(anchor_params or {})
        self._cached_ring: Optional[List[Tuple[float, float]]] = None

    def _eval_segments(self, params=None, design=None, eval_cache=None) -> List[list]:
        out = []
        for s in self.segments:
            kind = str(s[0]).upper()
            vals = [eval_mm(v, params, design, eval_cache=eval_cache) for v in s[1:]]
            out.append([kind] + vals)
        return out

    def _circle_spec(self, params=None, design=None) -> Optional[Tuple[float, float, float]]:
        if len(self.segments) == 1 and str(self.segments[0][0]).upper() == "C":
            s = self._eval_segments(params, design)[0]
            return (s[1], s[2], abs(s[3]))
        return None

    def _ring(self, params=None, design=None) -> List[Tuple[float, float]]:
        if params is None and design is None and self._cached_ring is not None:
            return self._cached_ring
        segs = self._eval_segments(params, design)
        ring: List[Tuple[float, float]] = []
        for s in segs:
            if s[0] == "C":
                cx, cy, r = s[1], s[2], abs(s[3])
                n_steps = 36
                ring = [(cx + r * math.cos(2.0 * math.pi * k / n_steps), cy + r * math.sin(2.0 * math.pi * k / n_steps)) for k in range(n_steps)]
                break
            elif s[0] == "L":
                p0, p1 = (s[1], s[2]), (s[3], s[4])
                if not ring or math.hypot(p0[0] - ring[-1][0], p0[1] - ring[-1][1]) > 1e-4:
                    ring.append(p0)
                ring.append(p1)
            elif s[0] == "A":
                pts = _stroke_arc_2d(s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8], s[9], steps=16)
                for p in pts:
                    if not ring or math.hypot(p[0] - ring[-1][0], p[1] - ring[-1][1]) > 1e-4:
                        ring.append(p)
        if len(ring) > 1 and math.hypot(ring[0][0] - ring[-1][0], ring[0][1] - ring[-1][1]) < 1e-4:
            ring.pop()
        if params is None and design is None:
            self._cached_ring = ring
        return ring

    def bake(self, params=None, design=None, eval_cache=None) -> "Loop2D":
        return Loop2D(self._eval_segments(params, design, eval_cache=eval_cache), self.anchor_params)

    def contains(self, x: float, y: float, params=None, design=None) -> bool:
        cspec = self._circle_spec(params, design)
        if cspec is not None:
            cx, cy, r = cspec
            return math.hypot(x - cx, y - cy) <= r + 1e-6
        ring = self._ring(params, design)
        return len(ring) >= 3 and point_in_polygon(x, y, ring)

    def bounds(self, params=None, design=None) -> Tuple[float, float, float, float]:
        cspec = self._circle_spec(params, design)
        if cspec is not None:
            cx, cy, r = cspec
            return (cx - r, cy - r, cx + r, cy + r)
        ring = self._ring(params, design)
        if not ring:
            raise ValueError("Loop2D contains no drawable geometry segments.")
        xs = [p[0] for p in ring]
        ys = [p[1] for p in ring]
        return (min(xs), min(ys), max(xs), max(ys))

    def svg_outline(self, params=None, design=None) -> List[str]:
        cspec = self._circle_spec(params, design)
        if cspec is not None:
            cx, cy, r = cspec
            return [f'<circle cx="{cx:.3f}" cy="{-cy:.3f}" r="{r:.3f}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>']
        ring = self._ring(params, design)
        s = " ".join(f"{x:.3f},{-y:.3f}" for x, y in ring)
        return [f'<polygon points="{s}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>']


# ---------------------------------------------------------------------------
# Instant Pure-Python SVG Preview (inspect shapes before mutating Fusion!)
# ---------------------------------------------------------------------------

def render_svg(
    shape: Shape2D,
    params: Optional[Dict[str, float]] = None,
    path: Optional[str] = None,
    width_px: int = 640,
    grid_res: int = 96,
) -> str:
    """
    Render a declarative `Shape2D` Boolean tree into a crisp, annotated SVG string
    (and optionally write it to `path`) using pure Python stdlib.
    """
    baked = shape.bake(params)
    x0, y0, x1, y1 = baked.bounds()
    w = max(x1 - x0, 1.0)
    h = max(y1 - y0, 1.0)
    pad = 0.12 * max(w, h)
    vx0, vy0 = x0 - pad, -(y1 + pad)
    vw, vh = w + 2 * pad, h + 2 * pad
    height_px = max(200, int(round(width_px * (vh / vw))))

    # Evaluate exact boolean occupancy on a fine scanline grid using the pre-baked tree
    nx = grid_res
    ny = max(24, int(round(grid_res * (h / w))))
    dx = w / nx
    dy = h / ny
    fill_rects: List[str] = []
    for iy in range(ny):
        yc = y0 + (iy + 0.5) * dy
        run_start: Optional[int] = None
        for ix in range(nx + 1):
            inside = (ix < nx) and baked.contains(x0 + (ix + 0.5) * dx, yc)
            if inside and run_start is None:
                run_start = ix
            elif not inside and run_start is not None:
                rx = x0 + run_start * dx
                rw = (ix - run_start) * dx
                ry = -(y0 + (iy + 1) * dy)
                fill_rects.append(f'<rect x="{rx:.3f}" y="{ry:.3f}" width="{rw:.3f}" height="{dy + 0.02:.3f}" fill="#3b82f6" fill-opacity="0.38"/>')
                run_start = None

    outlines: List[str] = []
    for leaf in shape.iter_leaves():
        outlines.extend(leaf.svg_outline(params))

    font_sz = max(vw, vh) * 0.025
    svg = (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width_px}" height="{height_px}" '
        f'viewBox="{vx0:.3f} {vy0:.3f} {vw:.3f} {vh:.3f}">\n'
        f'  <rect x="{vx0:.3f}" y="{vy0:.3f}" width="{vw:.3f}" height="{vh:.3f}" fill="#f8fafc"/>\n'
        f'  <line x1="{vx0:.3f}" y1="0" x2="{vx0+vw:.3f}" y2="0" stroke="#94a3b8" stroke-width="{vw*0.002:.3f}"/>\n'
        f'  <line x1="0" y1="{vy0:.3f}" x2="0" y2="{vy0+vh:.3f}" stroke="#94a3b8" stroke-width="{vw*0.002:.3f}"/>\n'
        f'  <g id="boolean_fill">\n    ' + "\n    ".join(fill_rects) + "\n  </g>\n"
        f'  <g id="primitive_outlines">\n    ' + "\n    ".join(outlines) + "\n  </g>\n"
        f'  <text x="{vx0 + pad*0.2:.3f}" y="{vy0 + font_sz*1.3:.3f}" font-family="monospace" font-size="{font_sz:.3f}" fill="#0f172a">'
        f'BBox: X=[{x0:.1f}, {x1:.1f}] Y=[{y0:.1f}, {y1:.1f}] ({w:.1f} x {h:.1f} mm)</text>\n'
        f'</svg>\n'
    )
    if path:
        with open(path, "w", encoding="utf-8") as f:
            f.write(svg)
    return svg


# ---------------------------------------------------------------------------
# Native Parametric Fusion Sketch Compiler + Exact Profile Selector
# ---------------------------------------------------------------------------

def _dim_point_to_origin(sk, pt, x_val: Val, y_val: Val, x_mm: float, y_mm: float):
    """Constrain a SketchPoint to `sk.originPoint` using coincident or fx-bound H/V dimensions."""
    gc = sk.geometricConstraints
    dims = sk.sketchDimensions
    orig = sk.originPoint
    if abs(x_mm) < 1e-4 and abs(y_mm) < 1e-4 and not isinstance(x_val, str) and not isinstance(y_val, str):
        gc.addCoincident(pt, orig)
        return
    if abs(x_mm) < 1e-4 and not isinstance(x_val, str):
        try:
            gc.addVerticalPoints(pt, orig)
        except RuntimeError:
            pass
    elif abs(x_mm) >= 1e-4:
        try:
            d = dims.addDistanceDimension(
                orig, pt,
                adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
                adsk.core.Point3D.create(0.5 * x_mm * MM, (y_mm - 5.0) * MM, 0),
            )
            d.parameter.expression = f"abs({to_expr(x_val)})" if isinstance(x_val, str) else f"{abs(x_mm):.6g} mm"
        except RuntimeError as exc:
            if "OVER_CONSTRAINTS" not in str(exc):
                raise
    if abs(y_mm) < 1e-4 and not isinstance(y_val, str):
        try:
            gc.addHorizontalPoints(pt, orig)
        except RuntimeError:
            pass
    elif abs(y_mm) >= 1e-4:
        try:
            d = dims.addDistanceDimension(
                orig, pt,
                adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
                adsk.core.Point3D.create((x_mm + 5.0) * MM, 0.5 * y_mm * MM, 0),
            )
            d.parameter.expression = f"abs({to_expr(y_val)})" if isinstance(y_val, str) else f"{abs(y_mm):.6g} mm"
        except RuntimeError as exc:
            if "OVER_CONSTRAINTS" not in str(exc):
                raise


def _draw_circle_constrained(
    sk,
    cx_val: Val,
    cy_val: Val,
    r_val: Val,
    design,
    cache: dict,
    eval_cache: Optional[Dict[str, float]] = None,
):
    cx = eval_mm(cx_val, design=design, eval_cache=eval_cache)
    cy = eval_mm(cy_val, design=design, eval_cache=eval_cache)
    r = eval_mm(r_val, design=design, eval_cache=eval_cache)
    key = (round(cx, 3), round(cy, 3), round(r, 3))
    if key in cache:
        return cache[key], cx, cy, r
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(cx * MM, cy * MM, 0), r * MM
    )
    _dim_point_to_origin(sk, c.centerSketchPoint, cx_val, cy_val, cx, cy)
    dd = sk.sketchDimensions.addDiameterDimension(
        c, adsk.core.Point3D.create((cx + r * 0.8) * MM, (cy + r * 0.8) * MM, 0)
    )
    dd.parameter.expression = f"2 * ({to_expr(r_val)})" if isinstance(r_val, str) else f"{2.0 * r:.6g} mm"
    cache[key] = c
    return c, cx, cy, r


def _draw_leaf_into_sketch(
    sk,
    leaf: Shape2D,
    design,
    circle_cache: dict,
    eval_cache: Optional[Dict[str, float]] = None,
    poly_vertex_refs: Optional[list] = None,
):
    gc = sk.geometricConstraints
    dims = sk.sketchDimensions
    lines = sk.sketchCurves.sketchLines

    if isinstance(leaf, Circle):
        _draw_circle_constrained(sk, leaf.cx, leaf.cy, leaf.r, design, circle_cache, eval_cache=eval_cache)

    elif isinstance(leaf, Rect):
        cx = eval_mm(leaf.cx, design=design, eval_cache=eval_cache)
        cy = eval_mm(leaf.cy, design=design, eval_cache=eval_cache)
        w = eval_mm(leaf.w, design=design, eval_cache=eval_cache)
        h = eval_mm(leaf.h, design=design, eval_cache=eval_cache)
        x0, y0 = cx - 0.5 * w, cy - 0.5 * h
        x1, y1 = cx + 0.5 * w, cy + 0.5 * h
        p0 = adsk.core.Point3D.create(x0 * MM, y0 * MM, 0)
        p1 = adsk.core.Point3D.create(x1 * MM, y0 * MM, 0)
        p2 = adsk.core.Point3D.create(x1 * MM, y1 * MM, 0)
        p3 = adsk.core.Point3D.create(x0 * MM, y1 * MM, 0)
        l_bot = lines.addByTwoPoints(p0, p1)
        l_rgt = lines.addByTwoPoints(l_bot.endSketchPoint, p2)
        l_top = lines.addByTwoPoints(l_rgt.endSketchPoint, p3)
        l_lft = lines.addByTwoPoints(l_top.endSketchPoint, l_bot.startSketchPoint)
        gc.addHorizontal(l_bot)
        gc.addHorizontal(l_top)
        gc.addVertical(l_lft)
        gc.addVertical(l_rgt)
        dw = dims.addDistanceDimension(
            l_bot.startSketchPoint, l_bot.endSketchPoint,
            adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
            adsk.core.Point3D.create(cx * MM, (y0 - 4.0) * MM, 0),
        )
        dw.parameter.expression = to_expr(leaf.w)
        dh = dims.addDistanceDimension(
            l_lft.startSketchPoint, l_lft.endSketchPoint,
            adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
            adsk.core.Point3D.create((x0 - 4.0) * MM, cy * MM, 0),
        )
        dh.parameter.expression = to_expr(leaf.h)
        # Anchor lower-left corner cleanly to origin (expr-bound if cx/cy/w/h are expressions)
        x0_expr = f"({to_expr(leaf.cx)}) - ({to_expr(leaf.w)}) / 2" if (isinstance(leaf.cx, str) or isinstance(leaf.w, str)) else x0
        y0_expr = f"({to_expr(leaf.cy)}) - ({to_expr(leaf.h)}) / 2" if (isinstance(leaf.cy, str) or isinstance(leaf.h, str)) else y0
        _dim_point_to_origin(sk, l_bot.startSketchPoint, x0_expr, y0_expr, x0, y0)

    elif isinstance(leaf, TangentHull):
        sk_circles = []
        resolved = []
        for cx_v, cy_v, r_v in leaf.nodes:
            c, cx, cy, r = _draw_circle_constrained(sk, cx_v, cy_v, r_v, design, circle_cache, eval_cache=eval_cache)
            sk_circles.append(c)
            resolved.append((cx, cy, r))
        for i, j in leaf._pairs():
            c1_xy = (resolved[i][0], resolved[i][1])
            c2_xy = (resolved[j][0], resolved[j][1])
            bt = compute_outer_bitangents(c1_xy, resolved[i][2], c2_xy, resolved[j][2])
            if bt is None:
                continue
            p1p, p2p, p1n, p2n = bt
            for pa, pb in ((p1p, p2p), (p1n, p2n)):
                ln = lines.addByTwoPoints(
                    adsk.core.Point3D.create(pa[0] * MM, pa[1] * MM, 0),
                    adsk.core.Point3D.create(pb[0] * MM, pb[1] * MM, 0),
                )
                gc.addCoincident(ln.startSketchPoint, sk_circles[i])
                gc.addCoincident(ln.endSketchPoint, sk_circles[j])
                gc.addTangent(ln, sk_circles[i])
                gc.addTangent(ln, sk_circles[j])

    elif isinstance(leaf, Polygon):
        pts_mm = [
            (eval_mm(xv, design=design, eval_cache=eval_cache), eval_mm(yv, design=design, eval_cache=eval_cache))
            for xv, yv in leaf.points
        ]
        prev_pt = adsk.core.Point3D.create(pts_mm[0][0] * MM, pts_mm[0][1] * MM, 0)
        first_sk_pt = None
        sk_pts = []
        for idx in range(len(pts_mm)):
            nx, ny = pts_mm[(idx + 1) % len(pts_mm)]
            end_arg = first_sk_pt if idx == len(pts_mm) - 1 else adsk.core.Point3D.create(nx * MM, ny * MM, 0)
            ln = lines.addByTwoPoints(prev_pt, end_arg)
            if first_sk_pt is None:
                first_sk_pt = ln.startSketchPoint
            sk_pts.append(ln.startSketchPoint)
            prev_pt = ln.endSketchPoint
        for (xv, yv), (xm, ym), sp in zip(leaf.points, pts_mm, sk_pts):
            _dim_point_to_origin(sk, sp, xv, yv, xm, ym)
            if poly_vertex_refs is not None:
                poly_vertex_refs.append((sp, xv, yv, xm, ym))

    elif isinstance(leaf, RoundedRect):
        # Compile natively with 4 H/V lines + 4 tangent quarter arcs preserving fx expressions!
        cx_mm, cy_mm, w_mm, h_mm, r_mm = leaf._eval(design=design, eval_cache=eval_cache)
        if r_mm <= 1e-4:
            _draw_leaf_into_sketch(sk, Rect(leaf.cx, leaf.cy, leaf.w, leaf.h), design, circle_cache, eval_cache=eval_cache)
            return
        arcs = sk.sketchCurves.sketchArcs
        x0, x1 = cx_mm - 0.5 * w_mm, cx_mm + 0.5 * w_mm
        y0, y1 = cy_mm - 0.5 * h_mm, cy_mm + 0.5 * h_mm
        p_bl_x = adsk.core.Point3D.create((x0 + r_mm) * MM, y0 * MM, 0)
        p_br_x = adsk.core.Point3D.create((x1 - r_mm) * MM, y0 * MM, 0)
        p_br_y = adsk.core.Point3D.create(x1 * MM, (y0 + r_mm) * MM, 0)
        p_tr_y = adsk.core.Point3D.create(x1 * MM, (y1 - r_mm) * MM, 0)
        p_tr_x = adsk.core.Point3D.create((x1 - r_mm) * MM, y1 * MM, 0)
        p_tl_x = adsk.core.Point3D.create((x0 + r_mm) * MM, y1 * MM, 0)
        p_tl_y = adsk.core.Point3D.create(x0 * MM, (y1 - r_mm) * MM, 0)
        p_bl_y = adsk.core.Point3D.create(x0 * MM, (y0 + r_mm) * MM, 0)
        l_bot = lines.addByTwoPoints(p_bl_x, p_br_x)
        a_br = arcs.addByCenterStartSweep(adsk.core.Point3D.create((x1 - r_mm) * MM, (y0 + r_mm) * MM, 0), l_bot.endSketchPoint, 0.5 * math.pi)
        l_rgt = lines.addByTwoPoints(a_br.endSketchPoint, p_tr_y)
        a_tr = arcs.addByCenterStartSweep(adsk.core.Point3D.create((x1 - r_mm) * MM, (y1 - r_mm) * MM, 0), l_rgt.endSketchPoint, 0.5 * math.pi)
        l_top = lines.addByTwoPoints(a_tr.endSketchPoint, p_tl_x)
        a_tl = arcs.addByCenterStartSweep(adsk.core.Point3D.create((x0 + r_mm) * MM, (y1 - r_mm) * MM, 0), l_top.endSketchPoint, 0.5 * math.pi)
        l_lft = lines.addByTwoPoints(a_tl.endSketchPoint, p_bl_y)
        a_bl = arcs.addByThreePoints(l_lft.endSketchPoint, adsk.core.Point3D.create((x0 + r_mm * (1 - 0.7071)) * MM, (y0 + r_mm * (1 - 0.7071)) * MM, 0), l_bot.startSketchPoint)
        gc.addHorizontal(l_bot); gc.addHorizontal(l_top)
        gc.addVertical(l_rgt); gc.addVertical(l_lft)
        for ln_a, ar, ln_b in ((l_bot, a_br, l_rgt), (l_rgt, a_tr, l_top), (l_top, a_tl, l_lft), (l_lft, a_bl, l_bot)):
            gc.addTangent(ln_a, ar)
            gc.addTangent(ar, ln_b)
        for ar in (a_tr, a_tl, a_bl):
            gc.addEqual(a_br, ar)
        dr = dims.addRadialDimension(a_br, adsk.core.Point3D.create((x1 + 2.0) * MM, (y0 - 2.0) * MM, 0))
        dr.parameter.expression = to_expr(leaf.r)
        dw = dims.addDistanceDimension(l_lft, l_rgt, adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation, adsk.core.Point3D.create(cx_mm * MM, (y1 + 5.0) * MM, 0))
        dw.parameter.expression = to_expr(leaf.w)
        dh = dims.addDistanceDimension(l_bot, l_top, adsk.fusion.DimensionOrientations.VerticalDimensionOrientation, adsk.core.Point3D.create((x1 + 5.0) * MM, cy_mm * MM, 0))
        dh.parameter.expression = to_expr(leaf.h)
        # Anchor center via midpoint construction line
        c_diag = lines.addByTwoPoints(a_bl.centerSketchPoint, a_tr.centerSketchPoint)
        c_diag.isConstruction = True
        mid_pt = sk.sketchPoints.add(adsk.core.Point3D.create(cx_mm * MM, cy_mm * MM, 0))
        gc.addMidPoint(mid_pt, c_diag)
        _dim_point_to_origin(sk, mid_pt, leaf.cx, leaf.cy, cx_mm, cy_mm)

    elif isinstance(leaf, (RoundedPoly, Loop2D)):
        arcs = sk.sketchCurves.sketchArcs
        segs = (
            leaf.to_loop2d(design=design, eval_cache=eval_cache)._eval_segments()
            if isinstance(leaf, RoundedPoly)
            else leaf._eval_segments(design=design, eval_cache=eval_cache)
        )
        if not segs:
            return
        if len(segs) == 1 and segs[0][0] == "C":
            _draw_circle_constrained(sk, segs[0][1], segs[0][2], segs[0][3], design, circle_cache, eval_cache=eval_cache)
            return

        def _pick_endpoint(sk_arc, target_x_mm: float, target_y_mm: float):
            sp = sk_arc.startSketchPoint
            ep = sk_arc.endSketchPoint
            ds = math.hypot(sp.geometry.x / MM - target_x_mm, sp.geometry.y / MM - target_y_mm)
            de = math.hypot(ep.geometry.x / MM - target_x_mm, ep.geometry.y / MM - target_y_mm)
            return sp if ds <= de else ep

        first_sk_pt = None
        prev_sk_pt = None
        for idx, seg in enumerate(segs):
            is_last = (idx == len(segs) - 1)
            kind = seg[0]
            if kind == "L":
                sx, sy, ex, ey = seg[1], seg[2], seg[3], seg[4]
                p_start = prev_sk_pt if prev_sk_pt is not None else adsk.core.Point3D.create(sx * MM, sy * MM, 0)
                p_end = first_sk_pt if is_last else adsk.core.Point3D.create(ex * MM, ey * MM, 0)
                ln = lines.addByTwoPoints(p_start, p_end)
                if first_sk_pt is None:
                    first_sk_pt = ln.startSketchPoint
                    _dim_point_to_origin(sk, ln.startSketchPoint, sx, sy, sx, sy)
                if not is_last:
                    _dim_point_to_origin(sk, ln.endSketchPoint, ex, ey, ex, ey)
                prev_sk_pt = ln.endSketchPoint
            elif kind == "A":
                sx, sy, mx, my, ex, ey, cx, cy, r = seg[1:10]
                p_start = prev_sk_pt if prev_sk_pt is not None else adsk.core.Point3D.create(sx * MM, sy * MM, 0)
                p_mid = adsk.core.Point3D.create(mx * MM, my * MM, 0)
                p_end = first_sk_pt if is_last else adsk.core.Point3D.create(ex * MM, ey * MM, 0)
                arc = arcs.addByThreePoints(p_start, p_mid, p_end)
                # Fusion normalizes SketchArc to CCW, swapping startSketchPoint/endSketchPoint on CW arcs!
                arc_start_pt = _pick_endpoint(arc, sx, sy)
                arc_end_pt = _pick_endpoint(arc, ex, ey)
                if first_sk_pt is None:
                    first_sk_pt = arc_start_pt
                    _dim_point_to_origin(sk, arc_start_pt, sx, sy, sx, sy)
                if not is_last:
                    _dim_point_to_origin(sk, arc_end_pt, ex, ey, ex, ey)
                # Pin arc center explicitly so arc has zero reflection ambiguity
                _dim_point_to_origin(sk, arc.centerSketchPoint, cx, cy, cx, cy)
                prev_sk_pt = arc_end_pt


def _profile_rings_mm(prof) -> Tuple[List[Tuple[float, float]], List[List[Tuple[float, float]]]]:
    """Tessellate a Fusion Profile's outer and inner loops into consistently oriented 2D sketch-space mm rings."""
    outer: List[Tuple[float, float]] = []
    inners: List[List[Tuple[float, float]]] = []
    line_type = adsk.core.Curve3DTypes.Line3DCurveType
    loops = prof.profileLoops
    for li in range(loops.count):
        lp = loops.item(li)
        curve_polylines: List[List[Tuple[float, float]]] = []
        curves = lp.profileCurves
        for ci in range(curves.count):
            pc = curves.item(ci)
            geom = pc.geometry
            pts_c: List[Tuple[float, float]] = []
            if geom.curveType == line_type:
                ln = adsk.core.Line3D.cast(geom)
                pts_c = [(ln.startPoint.x * 10.0, ln.startPoint.y * 10.0), (ln.endPoint.x * 10.0, ln.endPoint.y * 10.0)]
            else:
                ev = geom.evaluator
                ok, p0, p1 = ev.getParameterExtents()
                if not ok:
                    continue
                ok2, strokes = ev.getStrokes(p0, p1, 0.01)  # 0.1 mm chord tolerance
                if not ok2 or not strokes:
                    continue
                pts_c = [(pt.x * 10.0, pt.y * 10.0) for pt in strokes]
            if len(pts_c) >= 2:
                curve_polylines.append(pts_c)

        # Orient first curve to meet second curve, then chain every subsequent curve continuously
        ring: List[Tuple[float, float]] = []
        if len(curve_polylines) >= 2:
            c0, c1 = curve_polylines[0], curve_polylines[1]
            d_end = min(math.hypot(c0[-1][0] - c1[0][0], c0[-1][1] - c1[0][1]), math.hypot(c0[-1][0] - c1[-1][0], c0[-1][1] - c1[-1][1]))
            d_start = min(math.hypot(c0[0][0] - c1[0][0], c0[0][1] - c1[0][1]), math.hypot(c0[0][0] - c1[-1][0], c0[0][1] - c1[-1][1]))
            if d_start < d_end:
                curve_polylines[0] = list(reversed(c0))
        for pts_c in curve_polylines:
            if ring:
                ds = math.hypot(pts_c[0][0] - ring[-1][0], pts_c[0][1] - ring[-1][1])
                de = math.hypot(pts_c[-1][0] - ring[-1][0], pts_c[-1][1] - ring[-1][1])
                if de < ds:
                    pts_c = list(reversed(pts_c))
            for xy in pts_c:
                if not ring or math.hypot(xy[0] - ring[-1][0], xy[1] - ring[-1][1]) > 1e-3:
                    ring.append(xy)
        if lp.isOuter:
            outer = ring
        elif len(ring) >= 3:
            inners.append(ring)
    return outer, inners


def _profile_area_props(prof):
    """Evaluate `prof.areaProperties(...)` using `LowCalculationAccuracy` when available for speed."""
    if adsk is not None:
        calc_acc = getattr(getattr(adsk, "fusion", None), "CalculationAccuracy", None)
        low = getattr(calc_acc, "LowCalculationAccuracy", None) if calc_acc is not None else None
        if low is not None:
            try:
                return prof.areaProperties(low)
            except TypeError:
                pass
    return prof.areaProperties()


def compose_sketch_profiles(
    sk,
    shape: Shape2D,
    design=None,
    constrain_check: bool = True,
):
    """
    Compile a declarative `Shape2D` Boolean tree into native, constrained Fusion sketch
    geometry and deterministically return an `ObjectCollection` of ONLY the Fusion
    `Profile`s matching the Boolean expression (ready to pass straight to `extrude_*`).
    """
    if adsk is None:
        raise RuntimeError("compose_sketch_profiles must run inside Autodesk Fusion.")
    if design is None:
        design = sk.parentComponent.parentDesign

    eval_cache: Dict[str, float] = {}
    poly_vertex_refs: list = []
    was_deferred = sk.isComputeDeferred
    sk.isComputeDeferred = True
    try:
        circle_cache: dict = {}
        for leaf in shape.iter_leaves():
            _draw_leaf_into_sketch(
                sk, leaf, design, circle_cache,
                eval_cache=eval_cache, poly_vertex_refs=poly_vertex_refs,
            )
    finally:
        # Force compute ON before inspecting isFullyConstrained / sk.profiles even if caller
        # nested compose_sketch_profiles inside edit_sketch(sk); restore was_deferred below.
        sk.isComputeDeferred = False

    try:
        # Post-un-defer constraint repair: if Fusion deferred-mode H/V auto-inference dropped a
        # constraint on concave/collinear Polygon vertices, lock any still-free vertex explicitly.
        if poly_vertex_refs and not sk.isFullyConstrained:
            for sp, xv, yv, xm, ym in poly_vertex_refs:
                if not getattr(sp, "isFullyConstrained", True):
                    _dim_point_to_origin(sk, sp, xv, yv, xm, ym)
        if constrain_check and not sk.isFullyConstrained:
            unconstrained = []
            try:
                import cad_sdk as _sdk
                unconstrained = _sdk._describe_unconstrained_entities(sk)
            except Exception:
                pass
            detail_str = f" Unconstrained entities (mm): {unconstrained}." if unconstrained else ""
            raise RuntimeError(
                f"Composed sketch '{sk.name}' is not fully constrained after compiling Shape2D.{detail_str} "
                "Check for degenerate/coincident polygon vertices or overlapping tangent hubs."
            )

        # Pre-resolve all expressions & bitangent quads ONCE (sharing eval_cache!) before classifying profiles
        baked = shape.bake(design=design, eval_cache=eval_cache)
        shape_bounds = None
        try:
            shape_bounds = baked.bounds()
        except Exception:
            shape_bounds = None
        # prof.boundingBox is in 3D component space; only safe for direct 2D XY fast-reject when sketch plane == XY
        sk_xf = getattr(sk, "transform", None)
        is_xy_aligned = (
            sk_xf is None
            or (
                abs(sk_xf.getCell(0, 0) - 1.0) < 1e-4
                and abs(sk_xf.getCell(1, 1) - 1.0) < 1e-4
                and abs(sk_xf.getCell(2, 2) - 1.0) < 1e-4
                and abs(sk_xf.getCell(0, 3)) < 1e-6
                and abs(sk_xf.getCell(1, 3)) < 1e-6
            )
        )
        matched = adsk.core.ObjectCollection.create()
        debug_pts = []
        circle_type = adsk.core.Curve3DTypes.Circle3DCurveType
        profiles = sk.profiles
        for pi in range(profiles.count):
            prof = profiles.item(pi)
            if shape_bounds is not None and is_xy_aligned:
                bb = getattr(prof, "boundingBox", None)
                if bb is not None and hasattr(bb, "minPoint") and hasattr(bb, "maxPoint"):
                    sx0, sy0, sx1, sy1 = shape_bounds
                    if (
                        bb.maxPoint.x * 10.0 < sx0 - 1e-2
                        or bb.minPoint.x * 10.0 > sx1 + 1e-2
                        or bb.maxPoint.y * 10.0 < sy0 - 1e-2
                        or bb.minPoint.y * 10.0 > sy1 + 1e-2
                    ):
                        continue
            loops = prof.profileLoops
            # Fast-path: single-loop pure circle -> center is strictly interior (0 stroking!)
            if loops.count == 1:
                lp0 = loops.item(0)
                if lp0.profileCurves.count == 1:
                    g0 = lp0.profileCurves.item(0).geometry
                    if g0.curveType == circle_type:
                        cc = adsk.core.Circle3D.cast(g0).center
                        px, py = cc.x * 10.0, cc.y * 10.0
                        debug_pts.append((round(px, 2), round(py, 2)))
                        if baked.contains(px, py):
                            matched.add(prof)
                        continue
            outer, inners = _profile_rings_mm(prof)
            if len(outer) < 3:
                continue
            hint = None
            try:
                c = _profile_area_props(prof).centroid
                hint = (c.x * 10.0, c.y * 10.0)
            except Exception:
                pass
            px, py = find_interior_point_in_rings(outer, inners, centroid_hint=hint)
            debug_pts.append((round(px, 2), round(py, 2)))
            if baked.contains(px, py):
                matched.add(prof)

        if matched.count == 0:
            raise RuntimeError(
                f"Shape2D matched 0 profiles out of {profiles.count} in sketch '{sk.name}'. "
                f"Sampled profile interior points (mm): {debug_pts}; shape bounds: {baked.bounds()}."
            )
        return matched
    finally:
        if was_deferred:
            sk.isComputeDeferred = was_deferred


def find_profile_containing(sk, x_mm: float, y_mm: float):
    """Deterministically pick the single Fusion `Profile` containing sketch point `(x_mm, y_mm)`."""
    sk_xf = getattr(sk, "transform", None)
    is_xy_aligned = (
        sk_xf is None
        or (
            abs(sk_xf.getCell(0, 0) - 1.0) < 1e-4
            and abs(sk_xf.getCell(1, 1) - 1.0) < 1e-4
            and abs(sk_xf.getCell(2, 2) - 1.0) < 1e-4
            and abs(sk_xf.getCell(0, 3)) < 1e-6
            and abs(sk_xf.getCell(1, 3)) < 1e-6
        )
    )
    for pi in range(sk.profiles.count):
        prof = sk.profiles.item(pi)
        if is_xy_aligned:
            bb = getattr(prof, "boundingBox", None)
            if bb is not None and hasattr(bb, "minPoint") and hasattr(bb, "maxPoint"):
                if (
                    x_mm < bb.minPoint.x * 10.0 - 1e-2
                    or x_mm > bb.maxPoint.x * 10.0 + 1e-2
                    or y_mm < bb.minPoint.y * 10.0 - 1e-2
                    or y_mm > bb.maxPoint.y * 10.0 + 1e-2
                ):
                    continue
        outer, inners = _profile_rings_mm(prof)
        if len(outer) >= 3 and point_in_polygon(x_mm, y_mm, outer) and not any(point_in_polygon(x_mm, y_mm, h) for h in inners):
            return prof
    raise RuntimeError(f"No profile in sketch '{sk.name}' contains point ({x_mm}, {y_mm}) mm.")


def find_largest_profile(sk):
    """Return the single Fusion `Profile` with maximum area (useful after `project_and_offset`)."""
    best = None
    best_a = -1.0
    for pi in range(sk.profiles.count):
        p = sk.profiles.item(pi)
        try:
            a = _profile_area_props(p).area
        except Exception:
            a = 0.0
        if a > best_a:
            best_a = a
            best = p
    if best is None:
        raise RuntimeError(f"Sketch '{sk.name}' has no closed profiles.")
    return best

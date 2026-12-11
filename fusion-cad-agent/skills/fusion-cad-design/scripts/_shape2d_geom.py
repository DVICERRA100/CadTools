"""Pure-Python 2D Boolean shape primitives, expression evaluator, and SVG previewer (internal module for shape2d)."""

from __future__ import annotations

import math
import re
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple, Union as TUnion

MM = 0.1  # 1 mm = 0.1 cm in Fusion
Val = TUnion[int, float, str]
MIN_SKETCH_FILLET_RADIUS_MM = 0.05


def sanitize_coord_mm(val: float, tol: float = 1e-4) -> float:
    """Snap near-exact float noise (e.g. `12.00000001 -> 12.0`) without distorting real analytical values."""
    v = float(val)
    if not math.isfinite(v):
        return v
    if abs(v) <= tol:
        return 0.0
    for decimals, scale in ((0, 1.0), (1, 0.1), (2, 0.01), (3, 0.001)):
        cand = round(v, decimals)
        if abs(v - cand) <= tol * scale:
            return 0.0 if cand == 0.0 else float(cand)
    return v


def _check_micro_fillet_radius(
    r_mm: float,
    *,
    allow_micro_fillet: bool = False,
    context: str = "sketch corner/fillet",
) -> None:
    if allow_micro_fillet:
        return
    rf = float(r_mm)
    if 0.0 < rf < MIN_SKETCH_FILLET_RADIUS_MM - 1e-12:
        raise ValueError(
            f"Micro-fillet/arc radius {rf:.6g} mm (< {MIN_SKETCH_FILLET_RADIUS_MM} mm) rejected in {context}. "
            "Tiny sketch arcs (e.g. 0.005 mm cone-seed hacks) destabilize DCM/ASM kernels; use r=0 (sharp), "
            f"a radius >= {MIN_SKETCH_FILLET_RADIUS_MM} mm, or pass allow_micro_fillet=True to opt in."
        )


# Safe numeric / fx expression evaluation (ast imported lazily only outside Fusion)

_SAFE_FUNCS = {"sqrt": math.sqrt, "abs": abs, "sin": math.sin, "cos": math.cos, "tan": math.tan, "min": min, "max": max}
_NUM_LITERAL_RE = re.compile(r"^\s*[+-]?\d+(?:\.\d+)?\s*(?:mm|cm|deg)?\s*$")


def _is_symbolic_val(val: Val) -> bool:
    """Return True only when `val` is a symbolic `fx` expression (not a pure numeric literal)."""
    return isinstance(val, str) and not _NUM_LITERAL_RE.match(val)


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
        fn = _SAFE_FUNCS.get(node.func.id)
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


# Pure-Python 2D computational geometry helpers

def compute_outer_bitangents(
    c1: Tuple[float, float], r1: float, c2: Tuple[float, float], r2: float
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]]]:
    """Return exact outer bitangents `(p1_pos, p2_pos, p1_neg, p2_neg)` between two circles, or None if nested."""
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
    """Return a guaranteed interior 2D point for any polygon with holes using widest scanline chord midpoint."""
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


# Declarative 2D Shape AST (Primitives + Boolean Combinators)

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


class _BakedRoundedRect(Shape2D):
    __slots__ = ("cx", "cy", "hw_r", "hh_r", "r2", "x0", "y0", "x1", "y1")

    def __init__(self, cx: float, cy: float, w: float, h: float, r: float):
        hw, hh = 0.5 * w, 0.5 * h
        self.cx, self.cy = cx, cy
        self.hw_r, self.hh_r = hw - r, hh - r
        self.r2 = (r + 1e-6) ** 2
        self.x0, self.y0, self.x1, self.y1 = cx - hw, cy - hh, cx + hw, cy + hh

    def contains(self, x, y, params=None, design=None) -> bool:
        if x < self.x0 - 1e-6 or x > self.x1 + 1e-6 or y < self.y0 - 1e-6 or y > self.y1 + 1e-6:
            return False
        dx = abs(x - self.cx) - self.hw_r
        dy = abs(y - self.cy) - self.hh_r
        if dx <= 0.0 or dy <= 0.0:
            return True
        return dx * dx + dy * dy <= self.r2

    def bounds(self, params=None, design=None):
        return (self.x0, self.y0, self.x1, self.y1)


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
    """Chain or closed loop of circular hubs `[(cx, cy, r), ...]` joined by outer bitangent lines."""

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
        pts = self._resolved(params, design)
        min_x = max_x = pts[0][0]
        min_y = max_y = pts[0][1]
        for px, py in pts[1:]:
            if px < min_x: min_x = px
            elif px > max_x: max_x = px
            if py < min_y: min_y = py
            elif py > max_y: max_y = py
        if x < min_x - 1e-6 or x > max_x + 1e-6 or y < min_y - 1e-6 or y > max_y + 1e-6:
            return False
        return point_in_polygon(x, y, pts)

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


def _rounded_poly_segments(
    verts: Sequence[Tuple[float, float, float]],
    *,
    allow_micro_fillet: bool = False,
) -> List[list]:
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
        vx = sanitize_coord_mm(vx)
        vy = sanitize_coord_mm(vy)
        _check_micro_fillet_radius(r, allow_micro_fillet=allow_micro_fillet, context=f"RoundedPoly vertex[{i}]")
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
        _check_micro_fillet_radius(eff_r, allow_micro_fillet=allow_micro_fillet, context=f"RoundedPoly vertex[{i}] trimmed corner")
        p_in = (sanitize_coord_mm(vx + u1x * t_dist), sanitize_coord_mm(vy + u1y * t_dist))
        p_out = (sanitize_coord_mm(vx + u2x * t_dist), sanitize_coord_mm(vy + u2y * t_dist))
        bx, by = u1x + u2x, u1y + u2y
        bl = math.hypot(bx, by)
        if bl < 1e-9:
            trims.append(((vx, vy), (vx, vy), None))
            continue
        bx, by = bx / bl, by / bl
        c_dist = eff_r / max(1e-9, math.sin(half))
        cx, cy = sanitize_coord_mm(vx + bx * c_dist), sanitize_coord_mm(vy + by * c_dist)
        mx, my = sanitize_coord_mm(cx - bx * eff_r), sanitize_coord_mm(cy - by * eff_r)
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

    def __init__(self, cx: Val, cy: Val, w: Val, h: Val, r: Val, *, allow_micro_fillet: bool = False):
        self.cx, self.cy, self.w, self.h, self.r = cx, cy, w, h, r
        self.allow_micro_fillet = bool(allow_micro_fillet)
        if not _is_symbolic_val(r):
            _check_micro_fillet_radius(eval_mm(r), allow_micro_fillet=self.allow_micro_fillet, context="RoundedRect")

    def _eval(self, params=None, design=None, eval_cache=None) -> Tuple[float, float, float, float, float]:
        cx = sanitize_coord_mm(eval_mm(self.cx, params, design, eval_cache=eval_cache))
        cy = sanitize_coord_mm(eval_mm(self.cy, params, design, eval_cache=eval_cache))
        w = sanitize_coord_mm(eval_mm(self.w, params, design, eval_cache=eval_cache))
        h = sanitize_coord_mm(eval_mm(self.h, params, design, eval_cache=eval_cache))
        r_raw = eval_mm(self.r, params, design, eval_cache=eval_cache)
        _check_micro_fillet_radius(r_raw, allow_micro_fillet=self.allow_micro_fillet, context="RoundedRect")
        r = max(0.0, min(r_raw, 0.5 * min(w, h) - 1e-6))
        if r_raw > 0.0:
            _check_micro_fillet_radius(r, allow_micro_fillet=self.allow_micro_fillet, context="RoundedRect clamped corner")
        return cx, cy, w, h, r

    def bake(self, params=None, design=None, eval_cache=None) -> _BakedRoundedRect:
        cx, cy, w, h, r = self._eval(params, design, eval_cache=eval_cache)
        return _BakedRoundedRect(cx, cy, w, h, r)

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
        return (sanitize_coord_mm(cx - 0.5 * w), sanitize_coord_mm(cy - 0.5 * h), sanitize_coord_mm(cx + 0.5 * w), sanitize_coord_mm(cy + 0.5 * h))

    def to_segments(self, params=None, design=None) -> List[list]:
        cx, cy, w, h, r = self._eval(params, design)
        x0, y0 = sanitize_coord_mm(cx - 0.5 * w), sanitize_coord_mm(cy - 0.5 * h)
        x1, y1 = sanitize_coord_mm(cx + 0.5 * w), sanitize_coord_mm(cy + 0.5 * h)
        return _rounded_poly_segments(
            [(x0, y0, r), (x1, y0, r), (x1, y1, r), (x0, y1, r)],
            allow_micro_fillet=self.allow_micro_fillet,
        )

    def svg_outline(self, params=None, design=None) -> List[str]:
        cx, cy, w, h, r = self._eval(params, design)
        return [
            f'<rect x="{cx - 0.5*w:.3f}" y="{-(cy + 0.5*h):.3f}" width="{w:.3f}" height="{h:.3f}" '
            f'rx="{r:.3f}" ry="{r:.3f}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>'
        ]


class RoundedPoly(Shape2D):
    """Closed polygon with per-vertex corner radii: `[(x, y, r), ...]` (2-tuples default `r=0`)."""

    def __init__(self, vertices: Sequence[Sequence[Val]], *, allow_micro_fillet: bool = False):
        if len(vertices) < 3:
            raise ValueError("RoundedPoly requires at least 3 vertices.")
        self.allow_micro_fillet = bool(allow_micro_fillet)
        self.vertices = [
            (v[0], v[1], v[2] if len(v) >= 3 else 0.0)
            for v in vertices
        ]
        for idx, (_x, _y, r) in enumerate(self.vertices):
            if not _is_symbolic_val(r):
                _check_micro_fillet_radius(eval_mm(r), allow_micro_fillet=self.allow_micro_fillet, context=f"RoundedPoly vertex[{idx}]")

    def _eval_verts(self, params=None, design=None, eval_cache=None) -> List[Tuple[float, float, float]]:
        out = []
        for idx, (x, y, r) in enumerate(self.vertices):
            rv = max(0.0, eval_mm(r, params, design, eval_cache=eval_cache))
            _check_micro_fillet_radius(rv, allow_micro_fillet=self.allow_micro_fillet, context=f"RoundedPoly vertex[{idx}]")
            out.append((
                sanitize_coord_mm(eval_mm(x, params, design, eval_cache=eval_cache)),
                sanitize_coord_mm(eval_mm(y, params, design, eval_cache=eval_cache)),
                rv,
            ))
        return out

    def to_loop2d(self, params=None, design=None, eval_cache=None) -> "Loop2D":
        segs = _rounded_poly_segments(
            self._eval_verts(params, design, eval_cache=eval_cache),
            allow_micro_fillet=self.allow_micro_fillet,
        )
        return Loop2D(segs, allow_micro_fillet=self.allow_micro_fillet)

    def bake(self, params=None, design=None, eval_cache=None) -> "Loop2D":
        return self.to_loop2d(params, design, eval_cache=eval_cache)

    def contains(self, x: float, y: float, params=None, design=None) -> bool:
        return self.to_loop2d(params, design).contains(x, y)

    def bounds(self, params=None, design=None) -> Tuple[float, float, float, float]:
        return self.to_loop2d(params, design).bounds()

    def svg_outline(self, params=None, design=None) -> List[str]:
        return self.to_loop2d(params, design).svg_outline()


class Loop2D(Shape2D):
    """Closed 2D profile from compact chained `['L', ...]`, `['A', ...]`, or `['C', ...]` segments."""

    _SEG_ARITY = {"C": 4, "L": 5, "A": 10}

    def __init__(
        self,
        segments: Sequence[Sequence],
        anchor_params: Optional[Dict[str, Val]] = None,
        *,
        allow_micro_fillet: bool = False,
    ):
        if not segments:
            raise ValueError("Loop2D requires at least one segment.")
        self.allow_micro_fillet = bool(allow_micro_fillet)
        validated = []
        for idx, seg in enumerate(segments):
            if isinstance(seg, (str, bytes)) or not hasattr(seg, "__len__") or len(seg) < 1:
                raise ValueError(
                    f"Loop2D segment[{idx}] must be a tagged sequence like ['L', sx, sy, ex, ey], "
                    f"['A', sx, sy, mx, my, ex, ey, cx, cy, r], or ['C', cx, cy, r]; got {seg!r}. "
                    "Use Polygon([(x, y), ...]) for bare vertex lists."
                )
            tag = str(seg[0]).upper()
            expected_len = self._SEG_ARITY.get(tag)
            if expected_len is None:
                raise ValueError(
                    f"Loop2D segment[{idx}] has unsupported tag {seg[0]!r} (expected 'L', 'A', or 'C'). "
                    "Use Polygon([(x, y), ...]) for bare vertex lists."
                )
            if len(seg) != expected_len:
                raise ValueError(
                    f"Loop2D segment[{idx}] tag '{tag}' expects {expected_len} items, got {len(seg)}: {seg!r}."
                )
            if tag == "A" and not _is_symbolic_val(seg[9]):
                _check_micro_fillet_radius(
                    abs(eval_mm(seg[9])),
                    allow_micro_fillet=self.allow_micro_fillet,
                    context=f"Loop2D segment[{idx}]",
                )
            validated.append([tag] + list(seg[1:]))
        self.segments = validated
        self.anchor_params = dict(anchor_params or {})
        self._is_single_circle = len(self.segments) == 1 and self.segments[0][0] == "C"
        self._cached_ring: Optional[List[Tuple[float, float]]] = None
        self._cached_bbox: Optional[Tuple[float, float, float, float]] = None

    def _eval_segments(self, params=None, design=None, eval_cache=None) -> List[list]:
        out = []
        for idx, s in enumerate(self.segments):
            kind = str(s[0]).upper()
            vals = [eval_mm(v, params, design, eval_cache=eval_cache) for v in s[1:]]
            if kind == "L":
                vals = [sanitize_coord_mm(v) for v in vals]
            elif kind == "C":
                vals = [sanitize_coord_mm(vals[0]), sanitize_coord_mm(vals[1]), vals[2]]
            elif kind == "A":
                _check_micro_fillet_radius(
                    abs(vals[8]),
                    allow_micro_fillet=self.allow_micro_fillet,
                    context=f"Loop2D segment[{idx}]",
                )
                vals = [sanitize_coord_mm(v) for v in vals[:8]] + [vals[8]]
            out.append([kind] + vals)
        return out

    def _circle_spec(self, params=None, design=None) -> Optional[Tuple[float, float, float]]:
        if self._is_single_circle:
            s = self._eval_segments(params, design)[0]
            return (s[1], s[2], abs(s[3]))
        return None

    def _ring_and_bbox(self, params=None, design=None) -> Tuple[List[Tuple[float, float]], Optional[Tuple[float, float, float, float]]]:
        if params is None and design is None and self._cached_ring is not None:
            return self._cached_ring, self._cached_bbox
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
        bbox = (min(p[0] for p in ring), min(p[1] for p in ring), max(p[0] for p in ring), max(p[1] for p in ring)) if ring else None
        if params is None and design is None:
            self._cached_ring = ring
            self._cached_bbox = bbox
        return ring, bbox

    def _ring(self, params=None, design=None) -> List[Tuple[float, float]]:
        return self._ring_and_bbox(params, design)[0]

    def bake(self, params=None, design=None, eval_cache=None) -> Shape2D:
        segs = self._eval_segments(params, design, eval_cache=eval_cache)
        if len(segs) == 1 and segs[0][0] == "C":
            return _BakedCircle(segs[0][1], segs[0][2], abs(segs[0][3]))
        return Loop2D(segs, self.anchor_params, allow_micro_fillet=self.allow_micro_fillet)

    def contains(self, x: float, y: float, params=None, design=None) -> bool:
        cspec = self._circle_spec(params, design)
        if cspec is not None:
            cx, cy, r = cspec
            dx, dy = x - cx, y - cy
            return dx * dx + dy * dy <= (r + 1e-6) ** 2
        ring, bbox = self._ring_and_bbox(params, design)
        if len(ring) < 3 or bbox is None:
            return False
        if x < bbox[0] - 1e-6 or x > bbox[2] + 1e-6 or y < bbox[1] - 1e-6 or y > bbox[3] + 1e-6:
            return False
        return point_in_polygon(x, y, ring)

    def bounds(self, params=None, design=None) -> Tuple[float, float, float, float]:
        cspec = self._circle_spec(params, design)
        if cspec is not None:
            cx, cy, r = cspec
            return (cx - r, cy - r, cx + r, cy + r)
        _, bbox = self._ring_and_bbox(params, design)
        if bbox is None:
            raise ValueError("Loop2D contains no drawable geometry segments.")
        return bbox

    def svg_outline(self, params=None, design=None) -> List[str]:
        cspec = self._circle_spec(params, design)
        if cspec is not None:
            cx, cy, r = cspec
            return [f'<circle cx="{cx:.3f}" cy="{-cy:.3f}" r="{r:.3f}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>']
        ring = self._ring(params, design)
        s = " ".join(f"{x:.3f},{-y:.3f}" for x, y in ring)
        return [f'<polygon points="{s}" fill="none" stroke="#1e293b" stroke-width="0.45" stroke-dasharray="1.5,1"/>']


# Pure-Python SVG Preview

def render_svg(
    shape: Shape2D,
    params: Optional[Dict[str, float]] = None,
    path: Optional[str] = None,
    width_px: int = 640,
    grid_res: int = 96,
) -> str:
    """Render a `Shape2D` Boolean tree to an annotated SVG string (optionally writing to `path`)."""
    baked = shape.bake(params)
    x0, y0, x1, y1 = baked.bounds()
    w = max(x1 - x0, 1.0)
    h = max(y1 - y0, 1.0)
    pad = 0.12 * max(w, h)
    vx0, vy0 = x0 - pad, -(y1 + pad)
    vw, vh = w + 2 * pad, h + 2 * pad
    height_px = max(200, int(round(width_px * (vh / vw))))

    nx = grid_res
    ny = max(24, int(round(grid_res * (h / w))))
    dx = w / nx
    dy = h / ny
    contains = baked.contains
    fill_rects: List[str] = []
    for iy in range(ny):
        yc = y0 + (iy + 0.5) * dy
        run_start: Optional[int] = None
        for ix in range(nx + 1):
            inside = (ix < nx) and contains(x0 + (ix + 0.5) * dx, yc)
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



"""Declarative 2D Boolean shape composer compiling CSG trees into constrained Fusion sketches and SVG previews."""

from __future__ import annotations

import math
import re
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple, Union as TUnion

try:
    import adsk.core
    import adsk.fusion
except ImportError:
    adsk = None  # type: ignore


from _shape2d_geom import (
    MM,
    Val,
    MIN_SKETCH_FILLET_RADIUS_MM,
    sanitize_coord_mm,
    _check_micro_fillet_radius,
    _SAFE_FUNCS,
    _NUM_LITERAL_RE,
    _is_symbolic_val,
    _safe_eval_ast,
    eval_mm,
    to_expr,
    compute_outer_bitangents,
    point_in_polygon,
    _scanline_intersections,
    find_interior_point_in_rings,
    Shape2D,
    Union,
    Subtract,
    Intersect,
    Xor,
    _BakedCircle,
    _BakedRect,
    _BakedTangentHull,
    _BakedRoundedRect,
    _BakedPolygon,
    Circle,
    Rect,
    TangentHull,
    Slot,
    Polygon,
    _stroke_arc_2d,
    _rounded_poly_segments,
    RoundedRect,
    RoundedPoly,
    Loop2D,
    render_svg,
)

# Native Parametric Fusion Sketch Compiler + Exact Profile Selector


def _is_over_constraint_error(exc: Exception) -> bool:
    msg = str(exc).upper()
    return (
        "OVER_CONSTRAINTS" in msg
        or "OVERCONSTRAIN" in msg
        or "OVER-CONSTRAIN" in msg
        or "FAILED TO SOLVE" in msg
        or "CANNOT ADD CONSTRAINT" in msg
        or "REDUNDANT" in msg
    )


def _sketch_entity_token(ent) -> Optional[str]:
    if ent is None:
        return None
    try:
        tok = getattr(ent, "entityToken", None)
    except Exception:
        return None
    return tok if (isinstance(tok, str) and tok) else None


def _sketch_point_key(pt) -> Tuple[str, Any]:
    tok = _sketch_entity_token(pt)
    if tok is not None:
        return ("tok", tok)
    return ("id", id(pt))


def _same_sketch_entity(a, b) -> bool:
    if a is b:
        return True
    if a is None or b is None:
        return False
    tok_a = _sketch_entity_token(a)
    tok_b = _sketch_entity_token(b)
    if tok_a is not None or tok_b is not None:
        return tok_a is not None and tok_a == tok_b
    try:
        return bool(a == b)
    except Exception:
        return False


def _in_point_set(pt, keys: set, fallback_pts: Sequence[Any]) -> bool:
    key = _sketch_point_key(pt)
    if key in keys:
        return True
    if key[0] != "tok" and fallback_pts:
        return any(_same_sketch_entity(pt, fp) for fp in fallback_pts)
    return False


def _axis_val_key(val: Val, mm: float) -> Tuple[str, Any]:
    if _is_symbolic_val(val):
        return ("fx", to_expr(val).strip())
    return ("num", round(mm, 4))


def _get_sketch_state(sk) -> Dict[str, Any]:
    """Create a fresh per-call sketch anchor state dict (no cross-call SWIG proxy caching)."""
    orig = getattr(sk, "originPoint", None)
    return {
        "sk": sk,
        "orig": orig,
        "x_anchors": {},
        "y_anchors": {},
        "xy_anchors": {},
        "point_refs": [],
        "point_ref_idx": {},
        "constraint_errors": [],
    }


def _record_point_ref(
    st: Dict[str, Any],
    pt,
    x_val: Val,
    y_val: Val,
    x_mm: float,
    y_mm: float,
    pin_x: bool,
    pin_y: bool,
) -> None:
    pkey = _sketch_point_key(pt)
    idx = st["point_ref_idx"].get(pkey)
    if idx is None and pkey[0] != "tok":
        for i, rec in enumerate(st["point_refs"]):
            if _same_sketch_entity(rec[0], pt):
                idx = i
                break
    if idx is None:
        st["point_ref_idx"][pkey] = len(st["point_refs"])
        st["point_refs"].append([pt, x_val, y_val, x_mm, y_mm, pin_x, pin_y])
    else:
        rec = st["point_refs"][idx]
        rec[5] = rec[5] or pin_x
        rec[6] = rec[6] or pin_y


def _find_collinear_sketch_point(sk, pt, orig, axis: str, mm: float, other_mm: float):
    pts = getattr(sk, "sketchPoints", None)
    if pts is None or not hasattr(pts, "count"):
        return None
    for i in range(pts.count):
        cand = pts.item(i)
        if _same_sketch_entity(cand, pt) or _same_sketch_entity(cand, orig):
            continue
        if not getattr(cand, "isValid", True) or not getattr(cand, "isFullyConstrained", False):
            continue
        geom = getattr(cand, "geometry", None)
        if geom is None:
            continue
        cx, cy = geom.x / MM, geom.y / MM
        if axis == "x":
            if abs(cx - mm) < 1e-4 and abs(cy - other_mm) >= 1e-4:
                return cand
        else:
            if abs(cy - mm) < 1e-4 and abs(cx - other_mm) >= 1e-4:
                return cand
    return None


def _dim_point_to_origin(
    sk,
    pt,
    x_val: Val,
    y_val: Val,
    x_mm: float,
    y_mm: float,
    *,
    pin_x: bool = True,
    pin_y: bool = True,
    sketch_state: Optional[Dict[str, Any]] = None,
    record_point: bool = True,
    repair_mode: bool = False,
):
    """Constrain a SketchPoint to `sk.originPoint` with collinear X/Y dedup and over-constraint repair."""
    gc = sk.geometricConstraints
    dims = sk.sketchDimensions
    orig = sk.originPoint
    st = sketch_state if sketch_state is not None else _get_sketch_state(sk)

    if record_point:
        _record_point_ref(st, pt, x_val, y_val, x_mm, y_mm, pin_x, pin_y)

    x_key = _axis_val_key(x_val, x_mm)
    y_key = _axis_val_key(y_val, y_mm)

    if (
        pin_x
        and pin_y
        and abs(x_mm) < 1e-4
        and abs(y_mm) < 1e-4
        and not _is_symbolic_val(x_val)
        and not _is_symbolic_val(y_val)
    ):
        try:
            gc.addCoincident(pt, orig)
            st["xy_anchors"].setdefault((x_key, y_key), pt)
            return
        except RuntimeError as exc:
            if not _is_over_constraint_error(exc):
                raise
            if not getattr(sk, "isComputeDeferred", False) and getattr(pt, "isFullyConstrained", False):
                st["xy_anchors"].setdefault((x_key, y_key), pt)
                return
            st["constraint_errors"].append((pt, "xy", str(exc)))

    if pin_x and pin_y and not repair_mode:
        xy_anchor = st["xy_anchors"].get((x_key, y_key))
        if xy_anchor is not None and not _same_sketch_entity(xy_anchor, pt) and getattr(xy_anchor, "isValid", True):
            try:
                gc.addCoincident(pt, xy_anchor)
                return
            except RuntimeError:
                pass

    failed_axes: List[str] = []
    last_exc: Optional[Exception] = None

    def _constrain_axis(axis: str) -> bool:
        nonlocal last_exc
        if axis == "x":
            val, mm, key, other_mm = x_val, x_mm, x_key, y_mm
            anchors = st["x_anchors"]
            align_name = "addVerticalPoints"
            orient = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
            text_pt = adsk.core.Point3D.create(0.5 * x_mm * MM, (y_mm - 5.0) * MM, 0)
        else:
            val, mm, key, other_mm = y_val, y_mm, y_key, x_mm
            anchors = st["y_anchors"]
            align_name = "addHorizontalPoints"
            orient = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation
            text_pt = adsk.core.Point3D.create((x_mm + 5.0) * MM, 0.5 * y_mm * MM, 0)

        align_fn = getattr(gc, align_name, None)

        def _valid_anchor():
            entry = anchors.get(key)
            if entry is None:
                return None
            apt, ax, ay = entry
            if _same_sketch_entity(apt, pt) or _same_sketch_entity(apt, orig) or not getattr(apt, "isValid", True):
                return None
            sep = abs((ay if axis == "x" else ax) - other_mm)
            return apt if sep >= 1e-4 else None

        if abs(mm) < 1e-4:
            try:
                if align_fn is not None:
                    align_fn(pt, orig)
                    anchors.setdefault(key, (pt, x_mm, y_mm))
                    return True
            except RuntimeError as exc:
                if not _is_over_constraint_error(exc):
                    raise
                if align_fn is not None:
                    cand = _valid_anchor()
                    if cand is None and not _is_symbolic_val(val):
                        cand = _find_collinear_sketch_point(sk, pt, orig, axis, mm, other_mm)
                    if cand is not None:
                        try:
                            align_fn(cand, pt)
                            return True
                        except RuntimeError:
                            pass
                if not getattr(sk, "isComputeDeferred", False) and getattr(pt, "isFullyConstrained", False):
                    return True
                last_exc = exc
                st["constraint_errors"].append((pt, axis, str(exc)))
                failed_axes.append(axis)
                return False

        apt = _valid_anchor()
        if apt is not None and align_fn is not None:
            if not repair_mode or getattr(apt, "isFullyConstrained", False):
                try:
                    align_fn(apt, pt)
                    return True
                except RuntimeError:
                    pass

        try:
            d = dims.addDistanceDimension(orig, pt, orient, text_pt)
            if _is_symbolic_val(val):
                d.parameter.expression = f"abs({to_expr(val)})"
            anchors.setdefault(key, (pt, x_mm, y_mm))
            return True
        except RuntimeError as exc:
            if not _is_over_constraint_error(exc):
                raise
            # Attempt repair via collinear geometric constraint before deferring/failing
            if align_fn is not None:
                cand = apt if (repair_mode and apt is not None) else (
                    None if _is_symbolic_val(val) else _find_collinear_sketch_point(sk, pt, orig, axis, mm, other_mm)
                )
                if cand is not None:
                    try:
                        align_fn(cand, pt)
                        return True
                    except RuntimeError:
                        pass
            if not getattr(sk, "isComputeDeferred", False) and getattr(pt, "isFullyConstrained", False):
                return True
            last_exc = exc
            st["constraint_errors"].append((pt, axis, str(exc)))
            failed_axes.append(axis)
            return False

    ok_x = _constrain_axis("x") if pin_x else True
    ok_y = _constrain_axis("y") if pin_y else True

    if pin_x and pin_y and ok_x and ok_y:
        st["xy_anchors"].setdefault((x_key, y_key), pt)

    if (
        failed_axes
        and not repair_mode
        and not getattr(sk, "isComputeDeferred", False)
        and not getattr(pt, "isFullyConstrained", True)
    ):
        raise RuntimeError(
            f"Point ({x_mm:.3f}, {y_mm:.3f}) mm remained unconstrained after OVER_CONSTRAINTS on axis "
            f"{failed_axes}: {last_exc}"
        )


def _draw_circle_constrained(
    sk,
    cx_val: Val,
    cy_val: Val,
    r_val: Val,
    design,
    cache: dict,
    eval_cache: Optional[Dict[str, float]] = None,
    sketch_state: Optional[Dict[str, Any]] = None,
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
    _dim_point_to_origin(sk, c.centerSketchPoint, cx_val, cy_val, cx, cy, sketch_state=sketch_state)
    dd = sk.sketchDimensions.addDiameterDimension(
        c, adsk.core.Point3D.create((cx + r * 0.8) * MM, (cy + r * 0.8) * MM, 0)
    )
    if _is_symbolic_val(r_val):
        dd.parameter.expression = f"2 * ({to_expr(r_val)})"
    cache[key] = c
    return c, cx, cy, r


def _draw_leaf_into_sketch(
    sk,
    leaf: Shape2D,
    design,
    circle_cache: dict,
    eval_cache: Optional[Dict[str, float]] = None,
    poly_vertex_refs: Optional[list] = None,
    sketch_state: Optional[Dict[str, Any]] = None,
    arc_refs: Optional[list] = None,
):
    gc = sk.geometricConstraints
    dims = sk.sketchDimensions
    lines = sk.sketchCurves.sketchLines
    st = sketch_state if sketch_state is not None else _get_sketch_state(sk)

    if isinstance(leaf, Circle):
        _draw_circle_constrained(
            sk, leaf.cx, leaf.cy, leaf.r, design, circle_cache,
            eval_cache=eval_cache, sketch_state=st,
        )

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
        if _is_symbolic_val(leaf.w):
            dw.parameter.expression = to_expr(leaf.w)
        dh = dims.addDistanceDimension(
            l_lft.startSketchPoint, l_lft.endSketchPoint,
            adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
            adsk.core.Point3D.create((x0 - 4.0) * MM, cy * MM, 0),
        )
        if _is_symbolic_val(leaf.h):
            dh.parameter.expression = to_expr(leaf.h)
        # Anchor lower-left corner cleanly to origin (expr-bound only if cx/cy/w/h are symbolic)
        is_sym_x = _is_symbolic_val(leaf.cx) or _is_symbolic_val(leaf.w)
        is_sym_y = _is_symbolic_val(leaf.cy) or _is_symbolic_val(leaf.h)
        x0_expr = f"({to_expr(leaf.cx)}) - ({to_expr(leaf.w)}) / 2" if is_sym_x else x0
        x1_expr = f"({to_expr(leaf.cx)}) + ({to_expr(leaf.w)}) / 2" if is_sym_x else x1
        y0_expr = f"({to_expr(leaf.cy)}) - ({to_expr(leaf.h)}) / 2" if is_sym_y else y0
        y1_expr = f"({to_expr(leaf.cy)}) + ({to_expr(leaf.h)}) / 2" if is_sym_y else y1
        _dim_point_to_origin(sk, l_bot.startSketchPoint, x0_expr, y0_expr, x0, y0, sketch_state=st)
        _record_point_ref(st, l_bot.endSketchPoint, x1_expr, y0_expr, x1, y0, False, False)
        _record_point_ref(st, l_rgt.endSketchPoint, x1_expr, y1_expr, x1, y1, False, False)
        _record_point_ref(st, l_top.endSketchPoint, x0_expr, y1_expr, x0, y1, False, False)

    elif isinstance(leaf, TangentHull):
        sk_circles = []
        resolved = []
        for cx_v, cy_v, r_v in leaf.nodes:
            c, cx, cy, r = _draw_circle_constrained(
                sk, cx_v, cy_v, r_v, design, circle_cache,
                eval_cache=eval_cache, sketch_state=st,
            )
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
                # Use radial construction lines + Perpendicular (condition number 1.0) instead of
                # Tangent + Coincident which produces a singular Jacobian at diagonal bitangents.
                rad_i = lines.addByTwoPoints(sk_circles[i].centerSketchPoint, ln.startSketchPoint)
                rad_i.isConstruction = True
                rad_j = lines.addByTwoPoints(sk_circles[j].centerSketchPoint, ln.endSketchPoint)
                rad_j.isConstruction = True
                gc.addCoincident(ln.startSketchPoint, sk_circles[i])
                gc.addCoincident(ln.endSketchPoint, sk_circles[j])
                gc.addPerpendicular(rad_i, ln)
                gc.addPerpendicular(rad_j, ln)

    elif isinstance(leaf, Polygon):
        pts_mm = [
            (eval_mm(xv, design=design, eval_cache=eval_cache), eval_mm(yv, design=design, eval_cache=eval_cache))
            for xv, yv in leaf.points
        ]
        n_v = len(pts_mm)
        prev_pt = adsk.core.Point3D.create(pts_mm[0][0] * MM, pts_mm[0][1] * MM, 0)
        first_sk_pt = None
        sk_pts = []
        edge_lines = []
        for idx in range(n_v):
            nx, ny = pts_mm[(idx + 1) % n_v]
            end_arg = first_sk_pt if idx == n_v - 1 else adsk.core.Point3D.create(nx * MM, ny * MM, 0)
            ln = lines.addByTwoPoints(prev_pt, end_arg)
            if first_sk_pt is None:
                first_sk_pt = ln.startSketchPoint
            sk_pts.append(ln.startSketchPoint)
            edge_lines.append(ln)
            prev_pt = ln.endSketchPoint

        # Minimal-constraint Union-Find: apply H/V on axis-aligned edges so collinear vertices share ONE X or Y dim.
        px_parent = list(range(n_v))
        py_parent = list(range(n_v))

        def _uf_find(par, a):
            while par[a] != a:
                par[a] = par[par[a]]
                a = par[a]
            return a

        def _same_val_key(va, ma, vb, mb):
            sa, sb = _is_symbolic_val(va), _is_symbolic_val(vb)
            if sa or sb:
                return sa and sb and to_expr(va).strip() == to_expr(vb).strip()
            return abs(ma - mb) < 1e-4

        for idx, ln in enumerate(edge_lines):
            j = (idx + 1) % n_v
            xa, ya = pts_mm[idx]
            xb, yb = pts_mm[j]
            xva, yva = leaf.points[idx]
            xvb, yvb = leaf.points[j]
            if abs(xa - xb) < 1e-4 and abs(ya - yb) >= 1e-4 and _same_val_key(xva, xa, xvb, xb):
                ra, rb = _uf_find(px_parent, idx), _uf_find(px_parent, j)
                if ra != rb:
                    try:
                        gc.addVertical(ln)
                        px_parent[rb] = ra
                    except Exception:
                        pass
            elif abs(ya - yb) < 1e-4 and abs(xa - xb) >= 1e-4 and _same_val_key(yva, ya, yvb, yb):
                ra, rb = _uf_find(py_parent, idx), _uf_find(py_parent, j)
                if ra != rb:
                    try:
                        gc.addHorizontal(ln)
                        py_parent[rb] = ra
                    except Exception:
                        pass

        pinned_x_roots = set()
        pinned_y_roots = set()
        for idx, ((xv, yv), (xm, ym), sp) in enumerate(zip(leaf.points, pts_mm, sk_pts)):
            rx = _uf_find(px_parent, idx)
            ry = _uf_find(py_parent, idx)
            need_x = rx not in pinned_x_roots
            need_y = ry not in pinned_y_roots
            if need_x or need_y:
                _dim_point_to_origin(
                    sk, sp, xv, yv, xm, ym,
                    pin_x=need_x, pin_y=need_y, sketch_state=st,
                )
                if need_x:
                    pinned_x_roots.add(rx)
                if need_y:
                    pinned_y_roots.add(ry)
            else:
                _record_point_ref(st, sp, xv, yv, xm, ym, False, False)
            if poly_vertex_refs is not None:
                poly_vertex_refs.append((sp, xv, yv, xm, ym))

    elif isinstance(leaf, RoundedRect):
        # Compile natively with 4 H/V lines + 4 tangent quarter arcs preserving fx expressions!
        cx_mm, cy_mm, w_mm, h_mm, r_mm = leaf._eval(design=design, eval_cache=eval_cache)
        if r_mm <= 1e-4:
            _draw_leaf_into_sketch(
                sk, Rect(leaf.cx, leaf.cy, leaf.w, leaf.h), design, circle_cache,
                eval_cache=eval_cache, poly_vertex_refs=poly_vertex_refs,
                sketch_state=st, arc_refs=arc_refs,
            )
            return
        arcs = sk.sketchCurves.sketchArcs
        x0, x1 = cx_mm - 0.5 * w_mm, cx_mm + 0.5 * w_mm
        y0, y1 = cy_mm - 0.5 * h_mm, cy_mm + 0.5 * h_mm
        w_straight = w_mm - 2.0 * r_mm
        h_straight = h_mm - 2.0 * r_mm
        is_sym_x = _is_symbolic_val(leaf.cx) or _is_symbolic_val(leaf.w)
        is_sym_y = _is_symbolic_val(leaf.cy) or _is_symbolic_val(leaf.h)
        is_sym_r = _is_symbolic_val(leaf.r)
        x0_v: Val = f"({to_expr(leaf.cx)}) - ({to_expr(leaf.w)}) / 2" if is_sym_x else x0
        x1_v: Val = f"({to_expr(leaf.cx)}) + ({to_expr(leaf.w)}) / 2" if is_sym_x else x1
        y0_v: Val = f"({to_expr(leaf.cy)}) - ({to_expr(leaf.h)}) / 2" if is_sym_y else y0
        y1_v: Val = f"({to_expr(leaf.cy)}) + ({to_expr(leaf.h)}) / 2" if is_sym_y else y1

        if w_straight <= 1e-3 and h_straight <= 1e-3:
            r_eff = 0.5 * min(w_mm, h_mm)
            r_cir_v: Val = f"min(({to_expr(leaf.w)}), ({to_expr(leaf.h)})) / 2" if (_is_symbolic_val(leaf.w) or _is_symbolic_val(leaf.h)) else r_eff
            _draw_circle_constrained(
                sk, leaf.cx, leaf.cy, r_cir_v, design, circle_cache,
                eval_cache=eval_cache, sketch_state=st,
            )
            return

        if h_straight <= 1e-3:
            r_st = 0.5 * h_mm
            r_st_v: Val = f"({to_expr(leaf.h)}) / 2" if _is_symbolic_val(leaf.h) else r_st
            cx_l, cx_r = x0 + r_st, x1 - r_st
            cx_l_v: Val = f"({x0_v}) + ({to_expr(r_st_v)})" if (is_sym_x or _is_symbolic_val(leaf.h)) else cx_l
            cx_r_v: Val = f"({x1_v}) - ({to_expr(r_st_v)})" if (is_sym_x or _is_symbolic_val(leaf.h)) else cx_r
            l_bot = lines.addByTwoPoints(
                adsk.core.Point3D.create(cx_l * MM, y0 * MM, 0),
                adsk.core.Point3D.create(cx_r * MM, y0 * MM, 0),
            )
            a_rgt = arcs.addByCenterStartSweep(
                adsk.core.Point3D.create(cx_r * MM, cy_mm * MM, 0), l_bot.endSketchPoint, math.pi
            )
            l_top = lines.addByTwoPoints(a_rgt.endSketchPoint, adsk.core.Point3D.create(cx_l * MM, y1 * MM, 0))
            a_lft = arcs.addByThreePoints(
                l_top.endSketchPoint, adsk.core.Point3D.create(x0 * MM, cy_mm * MM, 0), l_bot.startSketchPoint
            )
            gc.addHorizontal(l_bot); gc.addHorizontal(l_top)
            gc.addTangent(l_bot, a_rgt); gc.addTangent(a_rgt, l_top)
            gc.addTangent(l_top, a_lft); gc.addTangent(a_lft, l_bot)
            gc.addEqual(a_rgt, a_lft)
            dr = dims.addRadialDimension(a_rgt, adsk.core.Point3D.create((x1 + 2.0) * MM, cy_mm * MM, 0))
            if _is_symbolic_val(r_st_v):
                dr.parameter.expression = to_expr(r_st_v)
            dw = dims.addDistanceDimension(
                l_bot.startSketchPoint, l_bot.endSketchPoint,
                adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
                adsk.core.Point3D.create(cx_mm * MM, (y0 - 4.0) * MM, 0),
            )
            if _is_symbolic_val(leaf.w) or _is_symbolic_val(leaf.h):
                dw.parameter.expression = f"({to_expr(leaf.w)}) - ({to_expr(leaf.h)})"
            c_diag = lines.addByTwoPoints(a_lft.centerSketchPoint, a_rgt.centerSketchPoint)
            c_diag.isConstruction = True
            mid_pt = sk.sketchPoints.add(adsk.core.Point3D.create(cx_mm * MM, cy_mm * MM, 0))
            gc.addMidPoint(mid_pt, c_diag)
            _dim_point_to_origin(sk, mid_pt, leaf.cx, leaf.cy, cx_mm, cy_mm, sketch_state=st)
            for pt, xv, yv, xm, ym in (
                (l_bot.startSketchPoint, cx_l_v, y0_v, cx_l, y0),
                (l_bot.endSketchPoint, cx_r_v, y0_v, cx_r, y0),
                (l_top.startSketchPoint, cx_r_v, y1_v, cx_r, y1),
                (l_top.endSketchPoint, cx_l_v, y1_v, cx_l, y1),
            ):
                _record_point_ref(st, pt, xv, yv, xm, ym, False, False)
            if arc_refs is not None:
                arc_refs.append({"arc": a_rgt, "center": a_rgt.centerSketchPoint, "cx": cx_r, "cy": cy_mm, "cx_val": cx_r_v, "cy_val": leaf.cy, "r": r_st, "r_val": r_st_v, "has_radial_dim": True})
                arc_refs.append({"arc": a_lft, "center": a_lft.centerSketchPoint, "cx": cx_l, "cy": cy_mm, "cx_val": cx_l_v, "cy_val": leaf.cy, "r": r_st, "r_val": r_st_v, "has_radial_dim": False})
            return

        if w_straight <= 1e-3:
            r_st = 0.5 * w_mm
            r_st_v = f"({to_expr(leaf.w)}) / 2" if _is_symbolic_val(leaf.w) else r_st
            cy_b, cy_t = y0 + r_st, y1 - r_st
            cy_b_v: Val = f"({y0_v}) + ({to_expr(r_st_v)})" if (is_sym_y or _is_symbolic_val(leaf.w)) else cy_b
            cy_t_v: Val = f"({y1_v}) - ({to_expr(r_st_v)})" if (is_sym_y or _is_symbolic_val(leaf.w)) else cy_t
            l_rgt = lines.addByTwoPoints(
                adsk.core.Point3D.create(x1 * MM, cy_b * MM, 0),
                adsk.core.Point3D.create(x1 * MM, cy_t * MM, 0),
            )
            a_top = arcs.addByCenterStartSweep(
                adsk.core.Point3D.create(cx_mm * MM, cy_t * MM, 0), l_rgt.endSketchPoint, math.pi
            )
            l_lft = lines.addByTwoPoints(a_top.endSketchPoint, adsk.core.Point3D.create(x0 * MM, cy_b * MM, 0))
            a_bot = arcs.addByThreePoints(
                l_lft.endSketchPoint, adsk.core.Point3D.create(cx_mm * MM, y0 * MM, 0), l_rgt.startSketchPoint
            )
            gc.addVertical(l_rgt); gc.addVertical(l_lft)
            gc.addTangent(l_rgt, a_top); gc.addTangent(a_top, l_lft)
            gc.addTangent(l_lft, a_bot); gc.addTangent(a_bot, l_rgt)
            gc.addEqual(a_top, a_bot)
            dr = dims.addRadialDimension(a_top, adsk.core.Point3D.create(cx_mm * MM, (y1 + 2.0) * MM, 0))
            if _is_symbolic_val(r_st_v):
                dr.parameter.expression = to_expr(r_st_v)
            dh = dims.addDistanceDimension(
                l_rgt.startSketchPoint, l_rgt.endSketchPoint,
                adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
                adsk.core.Point3D.create((x1 + 4.0) * MM, cy_mm * MM, 0),
            )
            if _is_symbolic_val(leaf.h) or _is_symbolic_val(leaf.w):
                dh.parameter.expression = f"({to_expr(leaf.h)}) - ({to_expr(leaf.w)})"
            c_diag = lines.addByTwoPoints(a_bot.centerSketchPoint, a_top.centerSketchPoint)
            c_diag.isConstruction = True
            mid_pt = sk.sketchPoints.add(adsk.core.Point3D.create(cx_mm * MM, cy_mm * MM, 0))
            gc.addMidPoint(mid_pt, c_diag)
            _dim_point_to_origin(sk, mid_pt, leaf.cx, leaf.cy, cx_mm, cy_mm, sketch_state=st)
            for pt, xv, yv, xm, ym in (
                (l_rgt.startSketchPoint, x1_v, cy_b_v, x1, cy_b),
                (l_rgt.endSketchPoint, x1_v, cy_t_v, x1, cy_t),
                (l_lft.startSketchPoint, x0_v, cy_t_v, x0, cy_t),
                (l_lft.endSketchPoint, x0_v, cy_b_v, x0, cy_b),
            ):
                _record_point_ref(st, pt, xv, yv, xm, ym, False, False)
            if arc_refs is not None:
                arc_refs.append({"arc": a_top, "center": a_top.centerSketchPoint, "cx": cx_mm, "cy": cy_t, "cx_val": leaf.cx, "cy_val": cy_t_v, "r": r_st, "r_val": r_st_v, "has_radial_dim": True})
                arc_refs.append({"arc": a_bot, "center": a_bot.centerSketchPoint, "cx": cx_mm, "cy": cy_b, "cx_val": leaf.cx, "cy_val": cy_b_v, "r": r_st, "r_val": r_st_v, "has_radial_dim": False})
            return

        x0_r_v: Val = f"({x0_v}) + ({to_expr(leaf.r)})" if (is_sym_x or is_sym_r) else (x0 + r_mm)
        x1_r_v: Val = f"({x1_v}) - ({to_expr(leaf.r)})" if (is_sym_x or is_sym_r) else (x1 - r_mm)
        y0_r_v: Val = f"({y0_v}) + ({to_expr(leaf.r)})" if (is_sym_y or is_sym_r) else (y0 + r_mm)
        y1_r_v: Val = f"({y1_v}) - ({to_expr(leaf.r)})" if (is_sym_y or is_sym_r) else (y1 - r_mm)
        p_bl_x = adsk.core.Point3D.create((x0 + r_mm) * MM, y0 * MM, 0)
        p_br_x = adsk.core.Point3D.create((x1 - r_mm) * MM, y0 * MM, 0)
        p_tr_y = adsk.core.Point3D.create(x1 * MM, (y1 - r_mm) * MM, 0)
        p_tl_x = adsk.core.Point3D.create((x0 + r_mm) * MM, y1 * MM, 0)
        p_bl_y = adsk.core.Point3D.create(x0 * MM, (y0 + r_mm) * MM, 0)
        l_bot = lines.addByTwoPoints(p_bl_x, p_br_x)
        a_br = arcs.addByCenterStartSweep(adsk.core.Point3D.create((x1 - r_mm) * MM, (y0 + r_mm) * MM, 0), l_bot.endSketchPoint, 0.5 * math.pi)
        l_rgt = lines.addByTwoPoints(a_br.endSketchPoint, p_tr_y)
        a_tr = arcs.addByCenterStartSweep(adsk.core.Point3D.create((x1 - r_mm) * MM, (y1 - r_mm) * MM, 0), l_rgt.endSketchPoint, 0.5 * math.pi)
        l_top = lines.addByTwoPoints(a_tr.endSketchPoint, p_tl_x)
        a_tl = arcs.addByCenterStartSweep(adsk.core.Point3D.create((x0 + r_mm) * MM, (y1 - r_mm) * MM, 0), l_top.endSketchPoint, 0.5 * math.pi)
        l_lft = lines.addByTwoPoints(a_tl.endSketchPoint, p_bl_y)
        bl_mid_off = r_mm * (1.0 - math.sqrt(0.5))
        a_bl = arcs.addByThreePoints(
            l_lft.endSketchPoint,
            adsk.core.Point3D.create((x0 + bl_mid_off) * MM, (y0 + bl_mid_off) * MM, 0),
            l_bot.startSketchPoint,
        )
        gc.addHorizontal(l_bot); gc.addHorizontal(l_top)
        gc.addVertical(l_rgt); gc.addVertical(l_lft)
        for ln_a, ar, ln_b in ((l_bot, a_br, l_rgt), (l_rgt, a_tr, l_top), (l_top, a_tl, l_lft), (l_lft, a_bl, l_bot)):
            gc.addTangent(ln_a, ar)
            gc.addTangent(ar, ln_b)
        for ar in (a_tr, a_tl, a_bl):
            gc.addEqual(a_br, ar)
        dr = dims.addRadialDimension(a_br, adsk.core.Point3D.create((x1 + 2.0) * MM, (y0 - 2.0) * MM, 0))
        if _is_symbolic_val(leaf.r):
            dr.parameter.expression = to_expr(leaf.r)
        dw = dims.addOffsetDimension(l_lft, l_rgt, adsk.core.Point3D.create(cx_mm * MM, (y1 + 5.0) * MM, 0))
        if _is_symbolic_val(leaf.w):
            dw.parameter.expression = to_expr(leaf.w)
        dh = dims.addOffsetDimension(l_bot, l_top, adsk.core.Point3D.create((x1 + 5.0) * MM, cy_mm * MM, 0))
        if _is_symbolic_val(leaf.h):
            dh.parameter.expression = to_expr(leaf.h)
        # Anchor center via midpoint construction line
        c_diag = lines.addByTwoPoints(a_bl.centerSketchPoint, a_tr.centerSketchPoint)
        c_diag.isConstruction = True
        mid_pt = sk.sketchPoints.add(adsk.core.Point3D.create(cx_mm * MM, cy_mm * MM, 0))
        gc.addMidPoint(mid_pt, c_diag)
        _dim_point_to_origin(sk, mid_pt, leaf.cx, leaf.cy, cx_mm, cy_mm, sketch_state=st)
        # Track all 8 corner tangent endpoints and all 4 corner arcs so deferred solver repair
        # covers RoundedRect identically to Loop2D/RoundedPoly (including inside Boolean Subtract trees).
        for pt, xv, yv, xm, ym in (
            (l_bot.startSketchPoint, x0_r_v, y0_v, x0 + r_mm, y0),
            (l_bot.endSketchPoint, x1_r_v, y0_v, x1 - r_mm, y0),
            (l_rgt.startSketchPoint, x1_v, y0_r_v, x1, y0 + r_mm),
            (l_rgt.endSketchPoint, x1_v, y1_r_v, x1, y1 - r_mm),
            (l_top.startSketchPoint, x1_r_v, y1_v, x1 - r_mm, y1),
            (l_top.endSketchPoint, x0_r_v, y1_v, x0 + r_mm, y1),
            (l_lft.startSketchPoint, x0_v, y1_r_v, x0, y1 - r_mm),
            (l_lft.endSketchPoint, x0_v, y0_r_v, x0, y0 + r_mm),
        ):
            _record_point_ref(st, pt, xv, yv, xm, ym, False, False)
        if arc_refs is not None:
            for ar, cxv, cyv, acx, acy, has_rd in (
                (a_br, x1_r_v, y0_r_v, x1 - r_mm, y0 + r_mm, True),
                (a_tr, x1_r_v, y1_r_v, x1 - r_mm, y1 - r_mm, False),
                (a_tl, x0_r_v, y1_r_v, x0 + r_mm, y1 - r_mm, False),
                (a_bl, x0_r_v, y0_r_v, x0 + r_mm, y0 + r_mm, False),
            ):
                arc_refs.append({
                    "arc": ar,
                    "center": ar.centerSketchPoint,
                    "cx": acx,
                    "cy": acy,
                    "cx_val": cxv,
                    "cy_val": cyv,
                    "r": r_mm,
                    "r_val": leaf.r,
                    "has_radial_dim": has_rd,
                })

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
            _draw_circle_constrained(
                sk, segs[0][1], segs[0][2], segs[0][3], design, circle_cache,
                eval_cache=eval_cache, sketch_state=st,
            )
            return

        def _pick_endpoint(sk_arc, target_x_mm: float, target_y_mm: float):
            sp = sk_arc.startSketchPoint
            ep = sk_arc.endSketchPoint
            ds = math.hypot(sp.geometry.x / MM - target_x_mm, sp.geometry.y / MM - target_y_mm)
            de = math.hypot(ep.geometry.x / MM - target_x_mm, ep.geometry.y / MM - target_y_mm)
            return sp if ds <= de else ep

        first_sk_pt = None
        prev_sk_pt = None
        loop_verts: List[Tuple[Any, float, float]] = []
        loop_hv_edges: List[Tuple[int, int, Any, str]] = []
        seg_records: List[Dict[str, Any]] = []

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
                    loop_verts.append((ln.startSketchPoint, sx, sy))
                i_start = len(loop_verts) - 1
                if not is_last:
                    loop_verts.append((ln.endSketchPoint, ex, ey))
                    i_end = len(loop_verts) - 1
                else:
                    i_end = 0
                hv: Optional[str] = None
                if abs(sx - ex) < 1e-4 and abs(sy - ey) >= 1e-4:
                    hv = "V"
                    loop_hv_edges.append((i_start, i_end, ln, "V"))
                elif abs(sy - ey) < 1e-4 and abs(sx - ex) >= 1e-4:
                    hv = "H"
                    loop_hv_edges.append((i_start, i_end, ln, "H"))
                seg_records.append({
                    "kind": "L", "entity": ln, "hv": hv,
                    "i_start": i_start, "i_end": i_end,
                    "sx": sx, "sy": sy, "ex": ex, "ey": ey,
                })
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
                    loop_verts.append((arc_start_pt, sx, sy))
                i_start = len(loop_verts) - 1
                if not is_last:
                    loop_verts.append((arc_end_pt, ex, ey))
                    i_end = len(loop_verts) - 1
                else:
                    i_end = 0
                seg_records.append({
                    "kind": "A", "entity": arc,
                    "start_pt": arc_start_pt, "end_pt": arc_end_pt,
                    "center_pt": arc.centerSketchPoint,
                    "i_start": i_start, "i_end": i_end,
                    "sx": sx, "sy": sy, "mx": mx, "my": my,
                    "ex": ex, "ey": ey, "cx": cx, "cy": cy, "r": r,
                })
                prev_sk_pt = arc_end_pt

        # Minimal-constraint Union-Find over axis-aligned Loop2D 'L' segments.
        n_lv = len(loop_verts)
        lx_parent = list(range(n_lv))
        ly_parent = list(range(n_lv))

        def _luf_find(par, a):
            while par[a] != a:
                par[a] = par[par[a]]
                a = par[a]
            return a

        for ia, ib, ln, hv in loop_hv_edges:
            if hv == "V":
                ra, rb = _luf_find(lx_parent, ia), _luf_find(lx_parent, ib)
                if ra != rb:
                    try:
                        gc.addVertical(ln)
                        lx_parent[rb] = ra
                    except Exception:
                        pass
            elif hv == "H":
                ra, rb = _luf_find(ly_parent, ia), _luf_find(ly_parent, ib)
                if ra != rb:
                    try:
                        gc.addHorizontal(ln)
                        ly_parent[rb] = ra
                    except Exception:
                        pass

        # Classify arcs into minimal non-redundant constraints (0 redundant center dims!):
        # 1) Tangent H/V corner arc -> 2 Tangent + Radial/Equal; tangent endpoints stay free along their H/V edges.
        # 2) Semicircular (~180 deg) arc -> 1 normal center alignment (condition number 1.0).
        # 3) General arc -> 1 Radial/Equal constraint (start + end + radius = exact 5 DOFs).
        n_sr = len(seg_records)
        free_x_verts: set = set()
        free_y_verts: set = set()
        radius_arc_cache: Dict[float, Any] = {}
        semicircle_arcs: List[Dict[str, Any]] = []

        def _is_tangent_to_line(px: float, py: float, cx: float, cy: float, lrec: Dict[str, Any]) -> bool:
            rx, ry = px - cx, py - cy
            dx, dy = lrec["ex"] - lrec["sx"], lrec["ey"] - lrec["sy"]
            denom = math.hypot(rx, ry) * math.hypot(dx, dy)
            if denom < 1e-9:
                return False
            return abs(rx * dx + ry * dy) <= 1e-3 * denom

        for s_idx, rec in enumerate(seg_records):
            if rec["kind"] != "A":
                continue
            arc = rec["entity"]
            sx, sy, mx, my, ex, ey = rec["sx"], rec["sy"], rec["mx"], rec["my"], rec["ex"], rec["ey"]
            cx, cy, r = rec["cx"], rec["cy"], rec["r"]
            chord = math.hypot(ex - sx, ey - sy)
            is_semicircle = (r > 1e-6) and (chord >= 1.98 * r)
            if arc_refs is not None:
                arc_refs.append({"arc": arc, "center": rec["center_pt"], "cx": cx, "cy": cy, "r": r})

            prev_rec = seg_records[(s_idx - 1) % n_sr] if n_sr >= 3 else None
            next_rec = seg_records[(s_idx + 1) % n_sr] if n_sr >= 3 else None
            is_hv_tangent_corner = (
                not is_semicircle
                and prev_rec is not None
                and next_rec is not None
                and prev_rec is not next_rec
                and prev_rec["kind"] == "L"
                and next_rec["kind"] == "L"
                and prev_rec["hv"] in ("H", "V")
                and next_rec["hv"] in ("H", "V")
                and prev_rec["hv"] != next_rec["hv"]
                and _is_tangent_to_line(sx, sy, cx, cy, prev_rec)
                and _is_tangent_to_line(ex, ey, cx, cy, next_rec)
            )

            r_key = round(r, 4)
            if is_hv_tangent_corner:
                gc.addTangent(prev_rec["entity"], arc)
                gc.addTangent(arc, next_rec["entity"])
                if r_key in radius_arc_cache:
                    gc.addEqual(radius_arc_cache[r_key], arc)
                else:
                    dims.addRadialDimension(arc, adsk.core.Point3D.create(mx * MM, my * MM, 0))
                    radius_arc_cache[r_key] = arc
                if prev_rec["hv"] == "H":
                    free_x_verts.add(rec["i_start"])
                else:
                    free_y_verts.add(rec["i_start"])
                if next_rec["hv"] == "H":
                    free_x_verts.add(rec["i_end"])
                else:
                    free_y_verts.add(rec["i_end"])
            elif is_semicircle:
                semicircle_arcs.append(rec)
            else:
                if r_key in radius_arc_cache:
                    gc.addEqual(radius_arc_cache[r_key], arc)
                else:
                    dims.addRadialDimension(arc, adsk.core.Point3D.create(mx * MM, my * MM, 0))
                    radius_arc_cache[r_key] = arc

        pinned_lx = set()
        pinned_ly = set()
        for idx_v, (sp, xm, ym) in enumerate(loop_verts):
            rx = _luf_find(lx_parent, idx_v)
            ry = _luf_find(ly_parent, idx_v)
            need_x = (idx_v not in free_x_verts) and (rx not in pinned_lx)
            need_y = (idx_v not in free_y_verts) and (ry not in pinned_ly)
            if need_x or need_y:
                _dim_point_to_origin(
                    sk, sp, xm, ym, xm, ym,
                    pin_x=need_x, pin_y=need_y, sketch_state=st,
                )
                if need_x:
                    pinned_lx.add(rx)
                if need_y:
                    pinned_ly.add(ry)
            else:
                _record_point_ref(st, sp, xm, ym, xm, ym, False, False)
            if poly_vertex_refs is not None:
                poly_vertex_refs.append((sp, xm, ym, xm, ym))

        # Apply 1-DOF chord-normal center constraint for semicircular (~180 deg) arcs after endpoints are pinned.
        for rec in semicircle_arcs:
            cpt = rec["center_pt"]
            sx, sy, ex, ey, cx, cy = rec["sx"], rec["sy"], rec["ex"], rec["ey"], rec["cx"], rec["cy"]
            if abs(ey - sy) >= abs(ex - sx):
                if abs(cx - sx) < 1e-4 and hasattr(gc, "addVerticalPoints"):
                    gc.addVerticalPoints(cpt, rec["start_pt"])
                else:
                    _dim_point_to_origin(
                        sk, cpt, cx, cy, cx, cy,
                        pin_x=True, pin_y=False, sketch_state=st, record_point=False,
                    )
            else:
                if abs(cy - sy) < 1e-4 and hasattr(gc, "addHorizontalPoints"):
                    gc.addHorizontalPoints(cpt, rec["start_pt"])
                else:
                    _dim_point_to_origin(
                        sk, cpt, cx, cy, cx, cy,
                        pin_x=False, pin_y=True, sketch_state=st, record_point=False,
                    )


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


def _is_xy_aligned_sketch(sk) -> bool:
    sk_xf = getattr(sk, "transform", None)
    return (
        sk_xf is None
        or (
            abs(sk_xf.getCell(0, 0) - 1.0) < 1e-4
            and abs(sk_xf.getCell(1, 1) - 1.0) < 1e-4
            and abs(sk_xf.getCell(2, 2) - 1.0) < 1e-4
            and abs(sk_xf.getCell(0, 3)) < 1e-6
            and abs(sk_xf.getCell(1, 3)) < 1e-6
        )
    )


def _is_additive_only(node: Shape2D) -> bool:
    """Return True when the Shape2D tree contains only additive Union and leaf primitives."""
    if isinstance(node, (Subtract, Intersect, Xor)):
        return False
    if isinstance(node, Union):
        return all(_is_additive_only(c) for c in node.children)
    return True


def _leaves_pairwise_disjoint(baked_leaves: Sequence[Shape2D]) -> bool:
    """Return True iff every pair of baked leaf bounding boxes is strictly separated."""
    bboxes = [leaf.bounds() for leaf in baked_leaves]
    n = len(bboxes)
    for i in range(n):
        x0a, y0a, x1a, y1a = bboxes[i]
        for j in range(i + 1, n):
            x0b, y0b, x1b, y1b = bboxes[j]
            if not (x1a < x0b - 1e-4 or x1b < x0a - 1e-4 or y1a < y0b - 1e-4 or y1b < y0a - 1e-4):
                return False
    return True


def _collect_curve_point_keys(sk) -> Tuple[set, list]:
    keys: set = set()
    fallback_pts: list = []
    curves = getattr(sk, "sketchCurves", None)
    if curves is None:
        return keys, fallback_pts

    def _add_pt(p) -> None:
        if p is None:
            return
        k = _sketch_point_key(p)
        keys.add(k)
        if k[0] != "tok":
            fallback_pts.append(p)

    for attr in (
        "sketchLines",
        "sketchArcs",
        "sketchCircles",
        "sketchEllipses",
        "sketchEllipticalArcs",
        "sketchFittedSplines",
        "sketchConicCurves",
    ):
        col = getattr(curves, attr, None)
        if col is None or not hasattr(col, "count"):
            continue
        for i in range(col.count):
            cv = col.item(i)
            for p_attr in ("startSketchPoint", "endSketchPoint", "centerSketchPoint"):
                _add_pt(getattr(cv, p_attr, None))
            fit_pts = getattr(cv, "fitPoints", None)
            if fit_pts is not None and hasattr(fit_pts, "count"):
                for fi in range(fit_pts.count):
                    _add_pt(fit_pts.item(fi))
    return keys, fallback_pts


def _point_constrained_axes(sk, pt, orig) -> set:
    """Return subset of {'x', 'y'} already constrained on `pt` by existing sketch dimensions or constraints."""
    axes: set = set()
    dims = getattr(sk, "sketchDimensions", None)
    if dims is not None and hasattr(dims, "count") and hasattr(dims, "item"):
        orient_enum = getattr(getattr(adsk, "fusion", None), "DimensionOrientations", None) if adsk is not None else None
        h_orient = getattr(orient_enum, "HorizontalDimensionOrientation", 1) if orient_enum is not None else 1
        v_orient = getattr(orient_enum, "VerticalDimensionOrientation", 2) if orient_enum is not None else 2
        for i in range(dims.count):
            d = dims.item(i)
            e1 = getattr(d, "entityOne", None)
            e2 = getattr(d, "entityTwo", None)
            if e1 is None or e2 is None:
                continue
            if _same_sketch_entity(e1, pt):
                other = e2
            elif _same_sketch_entity(e2, pt):
                other = e1
            else:
                continue
            if not (_same_sketch_entity(other, orig) or getattr(other, "isFullyConstrained", False)):
                continue
            orient = getattr(d, "orientation", None)
            if orient == h_orient:
                axes.add("x")
            elif orient == v_orient:
                axes.add("y")

    gcs = getattr(sk, "geometricConstraints", None)
    if gcs is not None and hasattr(gcs, "count") and hasattr(gcs, "item"):
        for i in range(gcs.count):
            c = gcs.item(i)
            otype = getattr(c, "objectType", "")
            if "VerticalPoints" in otype or "HorizontalPoints" in otype:
                p1 = getattr(c, "pointOne", None)
                p2 = getattr(c, "pointTwo", None)
                if p1 is None or p2 is None:
                    continue
                if _same_sketch_entity(p1, pt):
                    other = p2
                elif _same_sketch_entity(p2, pt):
                    other = p1
                else:
                    continue
                if _same_sketch_entity(other, orig) or getattr(other, "isFullyConstrained", False):
                    axes.add("x" if "VerticalPoints" in otype else "y")
            elif "Coincident" in otype:
                p1 = getattr(c, "point", None)
                ent = getattr(c, "entity", None)
                if p1 is not None and ent is not None:
                    if _same_sketch_entity(p1, pt) and (_same_sketch_entity(ent, orig) or getattr(ent, "isFullyConstrained", False)):
                        axes.update(("x", "y"))
    return axes


def _can_safely_defer_sketch_compute(sk, *, is_new_sketch: bool = False) -> bool:
    """Return True only when `sk.isComputeDeferred = True` cannot corrupt downstream features.

    Per Autodesk Fusion API (`adsk.fusion.Sketch.isComputeDeferred`), deferring compute while
    editing an existing sketch with active downstream features without rolling the timeline back
    to just after the sketch can corrupt dependent features.
    """
    if is_new_sketch:
        return True
    try:
        tl_obj = getattr(sk, "timelineObject", None)
    except Exception:
        tl_obj = None
    if tl_obj is None:
        return True
    try:
        idx = getattr(tl_obj, "index", None)
    except Exception:
        idx = None
    if idx is not None and int(idx) < 0:
        return False
    tl = None
    try:
        tl = getattr(tl_obj, "parentTimeline", None)
    except Exception:
        tl = None
    if tl is None:
        try:
            parent_comp = getattr(sk, "parentComponent", None)
            parent_des = getattr(parent_comp, "parentDesign", None) if parent_comp is not None else None
            tl = getattr(parent_des, "timeline", None) if parent_des is not None else None
        except Exception:
            tl = None
    if tl is not None and idx is not None:
        idx_i = int(idx)
        try:
            marker = getattr(tl, "markerPosition", None)
        except Exception:
            marker = None
        if marker is not None:
            return int(marker) <= idx_i + 1
        try:
            tl_count = getattr(tl, "count", None)
        except Exception:
            tl_count = None
        if tl_count is not None:
            return int(tl_count) <= idx_i + 1
    try:
        if getattr(tl_obj, "isDeletable", None) is False:
            return False
    except Exception:
        pass
    return True


def _arc_has_radial_dim(sk, arc) -> bool:
    dims = getattr(sk, "sketchDimensions", None)
    if dims is not None and hasattr(dims, "count") and hasattr(dims, "item"):
        for i in range(dims.count):
            d = dims.item(i)
            ent = getattr(d, "entity", None)
            if ent is not None and _same_sketch_entity(ent, arc):
                return True
    return False


def _repair_unconstrained_sketch_points(
    sk,
    st: Dict[str, Any],
    arc_refs: list,
    *,
    is_new_sketch: bool = False,
) -> None:
    """Repair any unconstrained Circle, TangentHull, Polygon, RoundedRect, Loop2D, arc-center/radius, or hole points (deferred when safe)."""
    tracked_pts = [
        rec for rec in st["point_refs"]
        if getattr(rec[0], "isValid", True) and not getattr(rec[0], "isFullyConstrained", True)
    ]
    tracked_keys = {_sketch_point_key(rec[0]) for rec in st["point_refs"]}
    tracked_fallback = [rec[0] for rec in st["point_refs"] if _sketch_entity_token(rec[0]) is None]

    unconstrained_arcs = [
        a_ref for a_ref in arc_refs
        if not getattr(a_ref["center"], "isFullyConstrained", True)
        and not _in_point_set(a_ref["center"], tracked_keys, tracked_fallback)
    ]
    unconstrained_arc_curves = [
        a_ref for a_ref in arc_refs
        if getattr(a_ref["arc"], "isValid", True)
        and not getattr(a_ref["arc"], "isFullyConstrained", True)
    ]

    # Pick up any unconstrained standalone hole points present in sk.sketchPoints
    standalone_holes = []
    sk_pts = getattr(sk, "sketchPoints", None)
    orig = getattr(sk, "originPoint", None)
    if sk_pts is not None and hasattr(sk_pts, "count"):
        curve_keys, curve_fallback = _collect_curve_point_keys(sk)
        for i in range(sk_pts.count):
            sp = sk_pts.item(i)
            if (
                _same_sketch_entity(sp, orig)
                or _in_point_set(sp, tracked_keys, tracked_fallback)
                or _in_point_set(sp, curve_keys, curve_fallback)
            ):
                continue
            if getattr(sp, "isReference", False) or getattr(sp, "isLinked", False):
                continue
            if getattr(sp, "isFullyConstrained", True):
                continue
            geom = getattr(sp, "geometry", None)
            if geom is not None:
                standalone_holes.append((sp, geom.x / MM, geom.y / MM))

    if not tracked_pts and not unconstrained_arcs and not unconstrained_arc_curves and not standalone_holes:
        return

    def _failed_axes_for(pt) -> set:
        axes: set = set()
        for err_pt, axis, _msg in st.get("constraint_errors", ()):
            if _same_sketch_entity(err_pt, pt):
                if axis == "xy":
                    axes.update(("x", "y"))
                elif axis in ("x", "y"):
                    axes.add(axis)
        return axes

    def _repair_axes(pt, base_x: bool, base_y: bool) -> Tuple[bool, bool]:
        err_axes = _failed_axes_for(pt)
        existing_axes = _point_constrained_axes(sk, pt, orig)
        if err_axes:
            want_x = ("x" in err_axes) and ("x" not in existing_axes)
            want_y = ("y" in err_axes) and ("y" not in existing_axes)
            if want_x or want_y:
                return want_x, want_y
            return ("x" in err_axes), ("y" in err_axes)
        bx = base_x if (base_x or base_y) else True
        by = base_y if (base_x or base_y) else True
        want_x = bx and ("x" not in existing_axes)
        want_y = by and ("y" not in existing_axes)
        if want_x or want_y:
            return want_x, want_y
        alt_x = "x" not in existing_axes
        alt_y = "y" not in existing_axes
        if alt_x or alt_y:
            return alt_x, alt_y
        return bx, by

    prev_deferred = bool(getattr(sk, "isComputeDeferred", False))
    should_defer = (not prev_deferred) and _can_safely_defer_sketch_compute(sk, is_new_sketch=is_new_sketch)
    if should_defer:
        sk.isComputeDeferred = True
    try:
        for sp, xv, yv, xm, ym, px, py in tracked_pts:
            rx, ry = _repair_axes(sp, px, py)
            _dim_point_to_origin(
                sk, sp, xv, yv, xm, ym,
                pin_x=rx, pin_y=ry,
                sketch_state=st, record_point=False, repair_mode=True,
            )
        for sp, xm, ym in standalone_holes:
            rx, ry = _repair_axes(sp, True, True)
            _dim_point_to_origin(
                sk, sp, xm, ym, xm, ym,
                pin_x=rx, pin_y=ry,
                sketch_state=st, record_point=False, repair_mode=True,
            )
        for a_ref in unconstrained_arcs:
            cpt = a_ref["center"]
            cx, cy = a_ref["cx"], a_ref["cy"]
            cx_v = a_ref.get("cx_val", cx)
            cy_v = a_ref.get("cy_val", cy)
            rx, ry = _repair_axes(cpt, True, True)
            _dim_point_to_origin(
                sk, cpt, cx_v, cy_v, cx, cy,
                pin_x=rx, pin_y=ry,
                sketch_state=st, record_point=False, repair_mode=True,
            )
        dims = getattr(sk, "sketchDimensions", None)
        for a_ref in unconstrained_arc_curves:
            arc = a_ref["arc"]
            if getattr(arc, "isFullyConstrained", True):
                continue
            if dims is None or not hasattr(dims, "addRadialDimension") or a_ref.get("has_radial_dim") or _arc_has_radial_dim(sk, arc):
                continue
            r_mm = float(a_ref.get("r", 1.0))
            cx, cy = float(a_ref["cx"]), float(a_ref["cy"])
            try:
                dr = dims.addRadialDimension(
                    arc,
                    adsk.core.Point3D.create((cx + r_mm * 0.7071) * MM, (cy + r_mm * 0.7071) * MM, 0),
                )
                r_val = a_ref.get("r_val", r_mm)
                if _is_symbolic_val(r_val):
                    dr.parameter.expression = to_expr(r_val)
            except RuntimeError as exc:
                if not _is_over_constraint_error(exc):
                    raise
    finally:
        if should_defer and bool(getattr(sk, "isComputeDeferred", False)) != prev_deferred:
            sk.isComputeDeferred = prev_deferred


def compose_sketch_profiles(
    sk,
    shape: Shape2D,
    design=None,
    constrain_check: bool = True,
    is_new_sketch: bool = False,
):
    """Compile a `Shape2D` Boolean tree into constrained Fusion sketch curves and return matching `Profile`s."""
    if adsk is None:
        raise RuntimeError("compose_sketch_profiles must run inside Autodesk Fusion.")
    if design is None:
        design = sk.parentComponent.parentDesign

    eval_cache: Dict[str, float] = {}
    st = _get_sketch_state(sk)
    arc_refs: list = []
    was_deferred = bool(getattr(sk, "isComputeDeferred", False))
    can_defer = _can_safely_defer_sketch_compute(sk, is_new_sketch=is_new_sketch)
    did_defer = False
    if can_defer and not was_deferred:
        sk.isComputeDeferred = True
        did_defer = True
    try:
        circle_cache: dict = {}
        for leaf in shape.iter_leaves():
            _draw_leaf_into_sketch(
                sk, leaf, design, circle_cache,
                eval_cache=eval_cache,
                sketch_state=st,
                arc_refs=arc_refs,
            )
    finally:
        # Force compute ON before inspecting isFullyConstrained / sk.profiles whenever deferred;
        # restore was_deferred below.
        if did_defer or was_deferred:
            sk.isComputeDeferred = False

    try:
        # Post-un-defer batched constraint repair (deferred only when safe).
        if not sk.isFullyConstrained:
            _repair_unconstrained_sketch_points(sk, st, arc_refs, is_new_sketch=is_new_sketch)
        if constrain_check and not sk.isFullyConstrained:
            unconstrained = []
            try:
                import cad_sdk as _sdk
                unconstrained = _sdk._describe_unconstrained_entities(sk)
            except Exception:
                pass
            detail_str = f" Unconstrained entities (mm): {unconstrained}." if unconstrained else ""
            err_str = ""
            if st["constraint_errors"]:
                err_str = f" Constraint errors: {[e[2] for e in st['constraint_errors'][:4]]}."
            raise RuntimeError(
                f"Composed sketch '{sk.name}' is not fully constrained after compiling Shape2D.{detail_str}{err_str} "
                "Check for degenerate/coincident polygon vertices or overlapping tangent hubs."
            )

        matched = adsk.core.ObjectCollection.create()
        profiles = sk.profiles
        additive_only = _is_additive_only(shape)

        # Fast-path 1: single closed profile for an additive-only shape -> 0 strokes, 0 areaProperties!
        if additive_only and profiles.count == 1:
            matched.add(profiles.item(0))
            return matched

        # Pre-resolve all expressions & bitangent quads ONCE (sharing eval_cache!) before classifying profiles
        baked = shape.bake(design=design, eval_cache=eval_cache)

        # Fast-path 2: disjoint Union-only leaves matching profile count 1-to-1 -> 0 strokes, 0 areaProperties!
        if additive_only and profiles.count > 1:
            baked_leaves = list(baked.iter_leaves())
            if (
                profiles.count == len(baked_leaves)
                and not any(isinstance(bl, _BakedTangentHull) for bl in baked_leaves)
                and _leaves_pairwise_disjoint(baked_leaves)
            ):
                for pi in range(profiles.count):
                    matched.add(profiles.item(pi))
                return matched

        shape_bounds = None
        try:
            shape_bounds = baked.bounds()
        except Exception:
            shape_bounds = None
        # prof.boundingBox is in 3D component space; only safe for direct 2D XY fast-reject when sketch plane == XY
        is_xy_aligned = _is_xy_aligned_sketch(sk)
        debug_pts = []
        circle_type = adsk.core.Curve3DTypes.Circle3DCurveType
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
    is_xy_aligned = _is_xy_aligned_sketch(sk)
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

"""Unit & boundary tests for `shape2d.py` declarative 2D geometry & boolean composition."""

from __future__ import annotations

import math
import unittest

import _helpers

import cad_sdk
import shape2d


class TestShape2DPrimitivesAndBooleans(unittest.TestCase):
    def test_outer_bitangents_are_perpendicular_to_radii(self):
        c1, r1 = (0.0, 0.0), 15.0
        c2, r2 = (60.0, 20.0), 8.0
        bt = cad_sdk.compute_outer_bitangents(c1, r1, c2, r2)
        self.assertIsNotNone(bt)
        p1p, p2p, p1n, p2n = bt
        for pa, pb in ((p1p, p2p), (p1n, p2n)):
            self.assertAlmostEqual(math.hypot(pa[0] - c1[0], pa[1] - c1[1]), r1, places=5)
            self.assertAlmostEqual(math.hypot(pb[0] - c2[0], pb[1] - c2[1]), r2, places=5)
            lx, ly = pb[0] - pa[0], pb[1] - pa[1]
            self.assertAlmostEqual(lx * (pa[0] - c1[0]) + ly * (pa[1] - c1[1]), 0.0, places=4)
            self.assertAlmostEqual(lx * (pb[0] - c2[0]) + ly * (pb[1] - c2[1]), 0.0, places=4)

    def test_dogleg_boolean_composition_with_fx_params(self):
        params = {"r_hip": 14.0, "r_elbow": 11.0, "r_knee": 10.0, "r_bore": 5.0}
        dogleg = (
            cad_sdk.TangentHull([(0, 0, "r_hip"), (55, 22, "r_elbow"), (110, 0, "r_knee")])
            + cad_sdk.Rect(55, 22, 16, 16)
            - cad_sdk.Circle(0, 0, "r_bore")
            - cad_sdk.Circle(110, 0, "r_bore")
        )
        for pt, expected in (
            ((0.0, 0.0), False),
            ((110.0, 0.0), False),
            ((10.0, 0.0), True),
            ((117.0, 0.0), True),
            ((55.0, 22.0), True),
            ((27.5, 11.0), True),
            ((55.0, -5.0), False),
        ):
            with self.subTest(pt=pt):
                self.assertEqual(dogleg.contains(pt[0], pt[1], params), expected)

    def test_closed_flange_and_triangular_hull(self):
        flange = (
            cad_sdk.Rect(0, 0, 60, 60)
            - cad_sdk.Circle(30, 30, 12)
            - cad_sdk.Circle(-30, 30, 12)
            - cad_sdk.Circle(30, -30, 12)
            - cad_sdk.Circle(-30, -30, 12)
            - cad_sdk.Circle(0, 0, 10)
        )
        self.assertFalse(flange.contains(0, 0))
        self.assertFalse(flange.contains(28, 28))
        self.assertTrue(flange.contains(20, 0))
        self.assertTrue(flange.contains(0, 20))

        tri = cad_sdk.TangentHull([(0, 0, 6), (40, 0, 6), (20, 34, 6)], closed=True)
        self.assertTrue(tri.contains(20, 12))

    def test_rounded_rect_corner_trimming_and_radius_clamping(self):
        rr = shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 3.0)
        self.assertEqual(rr.bounds(), (-10.0, -5.0, 10.0, 5.0))
        self.assertTrue(rr.contains(0.0, 0.0))
        self.assertTrue(rr.contains(8.0, 3.0))
        self.assertFalse(rr.contains(9.8, 4.8))  # outside R3 corner arc

        # Oversized radius (2r > min(w, h)) clamps gracefully without throwing
        clamped = shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 9.0)
        self.assertTrue(clamped.contains(0.0, 0.0))
        self.assertFalse(clamped.contains(9.9, 4.9))
        self.assertEqual(clamped.bake({}).contains(9.9, 4.9), clamped.contains(9.9, 4.9))

    def test_rounded_poly_trims_sharp_vertices(self):
        rp = shape2d.RoundedPoly([(0.0, 0.0, 2.0), (20.0, 0.0, 2.0), (10.0, 15.0, 2.0)])
        self.assertTrue(rp.contains(10.0, 5.0))
        self.assertFalse(rp.contains(0.1, 0.1))  # trimmed by corner fillet
        self.assertFalse(rp.contains(25.0, 0.0))

    def test_loop2d_supports_straight_lines_and_curved_arcs(self):
        # 1. Square loop from lines
        sq = shape2d.Loop2D([
            ["L", 0.0, 0.0, 10.0, 0.0],
            ["L", 10.0, 0.0, 10.0, 10.0],
            ["L", 10.0, 10.0, 0.0, 10.0],
            ["L", 0.0, 10.0, 0.0, 0.0],
        ])
        self.assertEqual(sq.bounds(), (0.0, 0.0, 10.0, 10.0))
        self.assertTrue(sq.contains(5.0, 5.0))
        self.assertFalse(sq.contains(15.0, 5.0))

        # 2. D-shape loop with a semicircular right arc (R=5 centered at (10, 5))
        d_loop = shape2d.Loop2D([
            ["L", 0.0, 0.0, 10.0, 0.0],
            ["A", 10.0, 0.0, 15.0, 5.0, 10.0, 10.0, 10.0, 5.0, 5.0],
            ["L", 10.0, 10.0, 0.0, 10.0],
            ["L", 0.0, 10.0, 0.0, 0.0],
        ])
        self.assertTrue(d_loop.contains(5.0, 5.0))
        self.assertTrue(d_loop.contains(13.5, 5.0))   # inside curved semicircular lobe
        self.assertFalse(d_loop.contains(14.8, 9.5))  # outside arc corner
        self.assertGreater(d_loop.bounds()[2], 14.5)

    def test_bake_matches_unbaked_contains_across_grid(self):
        params = {"r_hip": 14.0, "r_elbow": 11.0, "r_knee": 10.0, "r_bore": 5.0}
        shape = (
            cad_sdk.TangentHull([(0, 0, "r_hip"), (55, 22, "r_elbow"), (110, 0, "r_knee")])
            + cad_sdk.Rect(55, 22, 16, 16)
            - cad_sdk.Circle(0, 0, "r_bore")
            - cad_sdk.Circle(110, 0, "r_bore")
        )
        baked = shape.bake(params)
        self.assertEqual(baked.bounds(), shape.bounds(params))
        for x in (-10, 0, 10, 27.5, 55, 80, 110, 117):
            for y in (-15, 0, 11, 22, 35):
                self.assertEqual(baked.contains(x, y), shape.contains(x, y, params), f"Mismatch at ({x}, {y})")

    def test_interior_point_sampler_handles_annular_ring_and_concave_c_shape(self):
        outer = [(-20, -20), (20, -20), (20, 20), (-20, 20)]
        hole = [(-12, -12), (12, -12), (12, 12), (-12, 12)]
        px, py = cad_sdk.find_interior_point_in_rings(outer, [hole], centroid_hint=(0.0, 0.0))
        self.assertTrue(shape2d.point_in_polygon(px, py, outer))
        self.assertFalse(shape2d.point_in_polygon(px, py, hole))

        c_ring = [(0, 0), (30, 0), (30, 6), (6, 6), (6, 24), (30, 24), (30, 30), (0, 30)]
        cx, cy = shape2d.find_interior_point_in_rings(c_ring, (), centroid_hint=(20.0, 15.0))
        self.assertTrue(shape2d.point_in_polygon(cx, cy, c_ring))

    def test_svg_preview_renders_valid_svg(self):
        shape = shape2d.RoundedRect(0, 0, 50, 20, 4) - shape2d.Circle(0, 0, 4)
        svg = cad_sdk.render_svg(shape, grid_res=40)
        self.assertTrue(svg.startswith("<svg "))
        self.assertIn("</svg>", svg)
        self.assertIn("BBox:", svg)

    def test_loop2d_accepts_full_circle_segment(self):
        l2d = shape2d.Loop2D([["C", 10.0, 5.0, 3.0]])
        self.assertTrue(l2d.contains(10.0, 5.0))
        self.assertTrue(l2d.contains(12.5, 5.0))
        self.assertFalse(l2d.contains(13.5, 5.0))
        self.assertEqual(l2d.bounds(), (7.0, 2.0, 13.0, 8.0))
        self.assertIn("<circle", "".join(l2d.svg_outline()))

    def test_is_symbolic_val_skips_numeric_literal_expressions(self):
        self.assertFalse(shape2d._is_symbolic_val(12.5))
        self.assertFalse(shape2d._is_symbolic_val("12.5 mm"))
        self.assertFalse(shape2d._is_symbolic_val("-4.0"))
        self.assertTrue(shape2d._is_symbolic_val("wall_t"))
        self.assertTrue(shape2d._is_symbolic_val("wall_t + 2 mm"))

    def test_loop2d_strict_validation(self):
        # Bare vertex tuples fail immediately with actionable message
        with self.assertRaises(ValueError):
            shape2d.Loop2D([(0, 0), (10, 0), (10, 10)])
        with self.assertRaises(ValueError):
            shape2d.Loop2D([["L", 0, 0, 10]])  # wrong arity


# Strict offline Fusion Sketch fakes enforcing real SWIG & DCM contracts

class _FakeParam:
    def __init__(self, expr: str = ""):
        self.expression = expr


class _FakeSketchPoint:
    def __init__(self, x_cm: float, y_cm: float, z_cm: float = 0.0, *, is_origin: bool = False):
        self.geometry = _FakePoint3D(x_cm, y_cm, z_cm)
        self.isFullyConstrained = True
        self.isFixed = False
        self.isReference = False
        self.isLinked = False
        self.isValid = True
        self.is_origin = is_origin


class _FakePoint3D:
    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    @classmethod
    def create(cls, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> "_FakePoint3D":
        return cls(x, y, z)


class _FakeSketchLine:
    objectType = "adsk::fusion::SketchLine"

    def __init__(self, start_pt: _FakeSketchPoint, end_pt: _FakeSketchPoint):
        self.startSketchPoint = start_pt
        self.endSketchPoint = end_pt
        self.isConstruction = False
        self.isFullyConstrained = True
        self.isFixed = False
        self.isReference = False
        self.isLinked = False
        self.geometry = type(
            "_LineGeom",
            (),
            {"startPoint": start_pt.geometry, "endPoint": end_pt.geometry, "curveType": 2},
        )()


class _FakeSketchArc:
    objectType = "adsk::fusion::SketchArc"

    def __init__(
        self,
        start_pt: _FakeSketchPoint,
        end_pt: _FakeSketchPoint,
        center_pt: _FakeSketchPoint,
        radius_cm: float,
    ):
        self.startSketchPoint = start_pt
        self.endSketchPoint = end_pt
        self.centerSketchPoint = center_pt
        self.radius = float(radius_cm)
        self.isConstruction = False
        self.isFullyConstrained = True
        self.isFixed = False
        self.isReference = False
        self.isLinked = False
        self.geometry = type(
            "_ArcGeom",
            (),
            {"center": center_pt.geometry, "radius": float(radius_cm), "curveType": 3},
        )()


class _FakeSketchCircle:
    objectType = "adsk::fusion::SketchCircle"

    def __init__(self, center_pt: _FakeSketchPoint, radius_cm: float):
        self.centerSketchPoint = center_pt
        self.radius = float(radius_cm)
        self.isConstruction = False
        self.isFullyConstrained = True
        self.isFixed = False
        self.isReference = False
        self.isLinked = False
        self.geometry = type(
            "_CircleGeom",
            (),
            {"center": center_pt.geometry, "radius": float(radius_cm), "curveType": 1},
        )()


class _FakeCollection:
    def __init__(self, items=()):
        self._items = list(items)

    @property
    def count(self) -> int:
        return len(self._items)

    def item(self, i: int):
        return self._items[i]

    def add(self, obj):
        self._items.append(obj)
        return obj

    def __iter__(self):
        return iter(self._items)


class _FakeSketchPoints(_FakeCollection):
    def add(self, pt3d: _FakePoint3D) -> _FakeSketchPoint:
        sp = _FakeSketchPoint(pt3d.x, pt3d.y, pt3d.z)
        self._items.append(sp)
        return sp


class _FakeSketchLines(_FakeCollection):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk

    def _to_sp(self, arg) -> _FakeSketchPoint:
        if isinstance(arg, _FakeSketchPoint):
            return arg
        sp = _FakeSketchPoint(arg.x, arg.y, arg.z)
        self._sk.sketchPoints._items.append(sp)
        return sp

    def addByTwoPoints(self, p1, p2) -> _FakeSketchLine:
        ln = _FakeSketchLine(self._to_sp(p1), self._to_sp(p2))
        self._items.append(ln)
        return ln


class _FakeSketchArcs(_FakeCollection):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk

    def _to_sp(self, arg) -> _FakeSketchPoint:
        if isinstance(arg, _FakeSketchPoint):
            return arg
        sp = _FakeSketchPoint(arg.x, arg.y, arg.z)
        self._sk.sketchPoints._items.append(sp)
        return sp

    def addByCenterStartSweep(self, center_pt3d, start_arg, sweep_rad: float) -> _FakeSketchArc:
        c_sp = self._to_sp(center_pt3d)
        s_sp = self._to_sp(start_arg)
        dx = s_sp.geometry.x - c_sp.geometry.x
        dy = s_sp.geometry.y - c_sp.geometry.y
        r = math.hypot(dx, dy)
        ang0 = math.atan2(dy, dx)
        ang1 = ang0 + sweep_rad
        e_sp = self._to_sp(_FakePoint3D(c_sp.geometry.x + r * math.cos(ang1), c_sp.geometry.y + r * math.sin(ang1)))
        arc = _FakeSketchArc(s_sp, e_sp, c_sp, r)
        self._items.append(arc)
        return arc

    def addByThreePoints(self, start_arg, mid_pt3d, end_arg) -> _FakeSketchArc:
        s_sp = self._to_sp(start_arg)
        e_sp = self._to_sp(end_arg)
        x1, y1 = s_sp.geometry.x, s_sp.geometry.y
        x2, y2 = mid_pt3d.x, mid_pt3d.y
        x3, y3 = e_sp.geometry.x, e_sp.geometry.y
        d = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
        if abs(d) < 1e-12:
            cx, cy = 0.5 * (x1 + x3), 0.5 * (y1 + y3)
        else:
            ux = ((x1 * x1 + y1 * y1) * (y2 - y3) + (x2 * x2 + y2 * y2) * (y3 - y1) + (x3 * x3 + y3 * y3) * (y1 - y2)) / d
            uy = ((x1 * x1 + y1 * y1) * (x3 - x2) + (x2 * x2 + y2 * y2) * (x1 - x3) + (x3 * x3 + y3 * y3) * (x2 - x1)) / d
            cx, cy = ux, uy
        r = math.hypot(x1 - cx, y1 - cy)
        c_sp = self._to_sp(_FakePoint3D(cx, cy))
        arc = _FakeSketchArc(s_sp, e_sp, c_sp, r)
        self._items.append(arc)
        return arc


class _FakeSketchCircles(_FakeCollection):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk

    def addByCenterRadius(self, center_pt3d: _FakePoint3D, radius_cm: float) -> _FakeSketchCircle:
        c_sp = _FakeSketchPoint(center_pt3d.x, center_pt3d.y, center_pt3d.z)
        self._sk.sketchPoints._items.append(c_sp)
        c = _FakeSketchCircle(c_sp, radius_cm)
        self._items.append(c)
        return c


class _FakeSketchDimensions:
    def __init__(self, sk, *, reject_duplicate_collinear: bool = False, fail_first_distance: bool = False):
        self._sk = sk
        self.reject_duplicate_collinear = reject_duplicate_collinear
        self.fail_first_distance = fail_first_distance
        self._failed_once = False
        self.calls: list = []
        self._dimmed_x: dict = {}
        self._dimmed_y: dict = {}

    def addDistanceDimension(self, pt1, pt2, orientation, text_pt):
        # Enforce real Fusion SWIG contract: only SketchPoint allowed (SketchLine raises TypeError!)
        if not isinstance(pt1, _FakeSketchPoint) or not isinstance(pt2, _FakeSketchPoint):
            raise TypeError(
                "in method 'SketchDimensions_addDistanceDimension', argument must be 'SketchPoint', "
                f"got ({type(pt1).__name__}, {type(pt2).__name__})"
            )
        if self.fail_first_distance and not self._failed_once:
            self._failed_once = True
            raise RuntimeError("3 : OVER_CONSTRAINTS")
        if self.reject_duplicate_collinear:
            target = pt2 if pt1.is_origin else pt1
            if orientation == 1:  # Horizontal -> X coordinate
                xk = round(target.geometry.x, 4)
                prev = self._dimmed_x.get(xk)
                if prev is not None and prev is not target:
                    raise RuntimeError("3 : OVER_CONSTRAINTS (duplicate collinear X distance dimension)")
                self._dimmed_x[xk] = target
            elif orientation == 2:  # Vertical -> Y coordinate
                yk = round(target.geometry.y, 4)
                prev = self._dimmed_y.get(yk)
                if prev is not None and prev is not target:
                    raise RuntimeError("3 : OVER_CONSTRAINTS (duplicate collinear Y distance dimension)")
                self._dimmed_y[yk] = target
        dim = type("_FakeDim", (), {"parameter": _FakeParam()})()
        self.calls.append(("distance", pt1, pt2, orientation, dim, self._sk.isComputeDeferred))
        if self._sk._repair_active:
            for p in (pt1, pt2):
                if not p.is_origin:
                    p.isFullyConstrained = True
        return dim

    def addOffsetDimension(self, line1, line2, text_pt):
        if not isinstance(line1, _FakeSketchLine) or not isinstance(line2, _FakeSketchLine):
            raise TypeError(
                "in method 'SketchDimensions_addOffsetDimension', arguments must be 'SketchLine', "
                f"got ({type(line1).__name__}, {type(line2).__name__})"
            )
        dim = type("_FakeDim", (), {"parameter": _FakeParam()})()
        self.calls.append(("offset", line1, line2, dim, self._sk.isComputeDeferred))
        return dim

    def addRadialDimension(self, arc, text_pt):
        dim = type("_FakeDim", (), {"parameter": _FakeParam()})()
        self.calls.append(("radial", arc, dim, self._sk.isComputeDeferred))
        return dim

    def addDiameterDimension(self, circle, text_pt):
        dim = type("_FakeDim", (), {"parameter": _FakeParam()})()
        self.calls.append(("diameter", circle, dim, self._sk.isComputeDeferred))
        return dim


class _FakeGeometricConstraints:
    def __init__(self, sk):
        self._sk = sk
        self.calls: list = []

    def _rec(self, kind: str, *args):
        self.calls.append((kind, args, self._sk.isComputeDeferred))
        if self._sk._repair_active:
            for a in args:
                if isinstance(a, _FakeSketchPoint) and not a.is_origin:
                    a.isFullyConstrained = True

    def addCoincident(self, a, b):
        self._rec("coincident", a, b)

    def addHorizontal(self, line):
        if not isinstance(line, _FakeSketchLine):
            raise TypeError("addHorizontal requires SketchLine")
        self._rec("horizontal", line)

    def addVertical(self, line):
        if not isinstance(line, _FakeSketchLine):
            raise TypeError("addVertical requires SketchLine")
        self._rec("vertical", line)

    def addHorizontalPoints(self, p1, p2):
        if not isinstance(p1, _FakeSketchPoint) or not isinstance(p2, _FakeSketchPoint):
            raise TypeError("addHorizontalPoints requires SketchPoint")
        self._rec("horizontal_points", p1, p2)

    def addVerticalPoints(self, p1, p2):
        if not isinstance(p1, _FakeSketchPoint) or not isinstance(p2, _FakeSketchPoint):
            raise TypeError("addVerticalPoints requires SketchPoint")
        self._rec("vertical_points", p1, p2)

    def addTangent(self, a, b):
        self._rec("tangent", a, b)

    def addEqual(self, a, b):
        self._rec("equal", a, b)

    def addMidPoint(self, pt, line):
        self._rec("midpoint", pt, line)

    def addPerpendicular(self, l1, l2):
        if not isinstance(l1, _FakeSketchLine) or not isinstance(l2, _FakeSketchLine):
            raise TypeError("addPerpendicular requires two SketchLines")
        self._rec("perpendicular", l1, l2)


class _FakeProfile:
    def __init__(self, ring_mm, *, counters: dict, inner_rings_mm=(), is_circle: bool = False):
        self._counters = counters
        xs = [p[0] for p in ring_mm]
        ys = [p[1] for p in ring_mm]
        self.boundingBox = type(
            "_BBox",
            (),
            {
                "minPoint": _FakePoint3D(min(xs) * 0.1, min(ys) * 0.1, 0.0),
                "maxPoint": _FakePoint3D(max(xs) * 0.1, max(ys) * 0.1, 0.0),
            },
        )()
        self._centroid_cm = _FakePoint3D(
            (sum(xs) / len(xs)) * 0.1, (sum(ys) / len(ys)) * 0.1, 0.0
        )

        def _make_loop(pts_mm, is_outer: bool):
            curves = []
            for k in range(len(pts_mm)):
                p0 = pts_mm[k]
                p1 = pts_mm[(k + 1) % len(pts_mm)]
                # Use non-line curve type (3) so _profile_rings_mm exercises evaluator.getStrokes
                ev = type(
                    "_Eval",
                    (),
                    {
                        "getParameterExtents": lambda _s: (True, 0.0, 1.0),
                        "getStrokes": lambda _s, a, b, tol, _p0=p0, _p1=p1: (
                            counters.__setitem__("get_strokes", counters["get_strokes"] + 1) or True,
                            [_FakePoint3D(_p0[0] * 0.1, _p0[1] * 0.1), _FakePoint3D(_p1[0] * 0.1, _p1[1] * 0.1)],
                        ),
                    },
                )()
                geom = type("_CurveGeom", (), {"curveType": 3, "evaluator": ev})()
                curves.append(type("_PC", (), {"geometry": geom})())
            return type("_Loop", (), {"isOuter": is_outer, "profileCurves": _FakeCollection(curves)})()

        loops = [_make_loop(ring_mm, True)] + [_make_loop(h, False) for h in inner_rings_mm]
        self.profileLoops = _FakeCollection(loops)

    def areaProperties(self, *args):
        self._counters["area_props"] += 1
        return type("_AreaProps", (), {"centroid": self._centroid_cm, "area": 1.0})()


class _FakeSketch:
    def __init__(
        self,
        name: str = "SK_Test",
        *,
        design=None,
        profiles=(),
        reject_duplicate_collinear: bool = False,
        fail_first_distance: bool = False,
        on_first_undefer=None,
    ):
        self.name = name
        self.parentComponent = type("_Comp", (), {"parentDesign": design})()
        self.originPoint = _FakeSketchPoint(0.0, 0.0, 0.0, is_origin=True)
        self.sketchPoints = _FakeSketchPoints([self.originPoint])
        self._lines = _FakeSketchLines(self)
        self._arcs = _FakeSketchArcs(self)
        self._circles = _FakeSketchCircles(self)
        self.sketchCurves = type(
            "_Curves",
            (),
            {
                "sketchLines": self._lines,
                "sketchArcs": self._arcs,
                "sketchCircles": self._circles,
                "sketchFittedSplines": _FakeCollection(),
            },
        )()
        self.sketchTexts = _FakeCollection()
        self.geometricConstraints = _FakeGeometricConstraints(self)
        self.sketchDimensions = _FakeSketchDimensions(
            self,
            reject_duplicate_collinear=reject_duplicate_collinear,
            fail_first_distance=fail_first_distance,
        )
        self.profiles = _FakeCollection(profiles)
        self._is_deferred = False
        self.deferred_transitions: list = []
        self._undefer_count = 0
        self._on_first_undefer = on_first_undefer
        self._repair_active = False
        self.healthState = 0
        self.errorOrWarningMessage = ""

    @property
    def isComputeDeferred(self) -> bool:
        return self._is_deferred

    @isComputeDeferred.setter
    def isComputeDeferred(self, val: bool) -> None:
        val = bool(val)
        self._is_deferred = val
        self.deferred_transitions.append(val)
        if not val:
            self._undefer_count += 1
            if self._undefer_count == 1 and self._on_first_undefer is not None:
                self._on_first_undefer(self)
                self._repair_active = True

    @property
    def isFullyConstrained(self) -> bool:
        for sp in self.sketchPoints:
            if not sp.is_origin and not sp.isFullyConstrained:
                return False
        for ar in self._arcs:
            if not ar.isFullyConstrained:
                return False
        return True


def _build_strict_fake_adsk(param_values: dict | None = None):
    vals = dict(param_values or {})

    class _UnitsMgr:
        def evaluateExpression(self, expr: str, unit: str) -> float:
            mm = shape2d.eval_mm(expr, params=vals)
            return mm * 0.1 if unit == "cm" else mm * 0.1

    fake_adsk = type(
        "_Adsk",
        (),
        {
            "core": type(
                "_Core",
                (),
                {
                    "Point3D": _FakePoint3D,
                    "Curve3DTypes": type("_C3D", (), {"Circle3DCurveType": 1, "Line3DCurveType": 2})(),
                    "Line3D": type("_L3D", (), {"cast": staticmethod(lambda g: g)})(),
                    "Circle3D": type("_Cir3D", (), {"cast": staticmethod(lambda g: g)})(),
                    "ObjectCollection": type(
                        "_ObjCol",
                        (_FakeCollection,),
                        {"create": staticmethod(lambda: _FakeCollection())},
                    ),
                },
            )(),
            "fusion": type(
                "_Fusion",
                (),
                {
                    "DimensionOrientations": type(
                        "_DimOrient",
                        (),
                        {"HorizontalDimensionOrientation": 1, "VerticalDimensionOrientation": 2},
                    )(),
                    "CalculationAccuracy": type("_CalcAcc", (), {"LowCalculationAccuracy": 0})(),
                    "FeatureHealthStates": type("_FHS", (), {"HealthyFeatureHealthState": 0})(),
                },
            )(),
        },
    )()
    design = type("_Design", (), {"unitsManager": _UnitsMgr()})()
    return fake_adsk, design


class TestShape2DFusionCompilerRegressions(unittest.TestCase):
    def _patch(self, fake_adsk):
        orig_s2d = shape2d.adsk
        orig_sdk = cad_sdk.adsk
        shape2d.adsk = fake_adsk
        cad_sdk.adsk = fake_adsk

        def _restore():
            shape2d.adsk = orig_s2d
            cad_sdk.adsk = orig_sdk

        self.addCleanup(_restore)

    def test_shape2d_imports_any_for_type_annotations(self):
        self.assertTrue(hasattr(shape2d, "Any"))

    def test_rounded_rect_uses_offset_dimension_not_line_distance_dimension(self):
        fake_adsk, design = _build_strict_fake_adsk({"w_plate": 40.0, "h_plate": 20.0, "r_fillet": 4.0})
        self._patch(fake_adsk)
        counters = {"get_strokes": 0, "area_props": 0}
        prof = _FakeProfile([(-10, -5), (30, -5), (30, 15), (-10, 15)], counters=counters)
        sk = _FakeSketch("SK_RR", design=design, profiles=[prof])

        rr = shape2d.RoundedRect(10.0, 5.0, "w_plate", "h_plate", "r_fillet")
        matched = shape2d.compose_sketch_profiles(sk, rr, design=design)

        self.assertEqual(matched.count, 1)
        offset_dims = [c for c in sk.sketchDimensions.calls if c[0] == "offset"]
        self.assertEqual(len(offset_dims), 2)
        exprs = {c[3].parameter.expression for c in offset_dims}
        self.assertEqual(exprs, {"w_plate", "h_plate"})
        radial_dims = [c for c in sk.sketchDimensions.calls if c[0] == "radial"]
        self.assertEqual(len(radial_dims), 1)
        self.assertEqual(radial_dims[0][2].parameter.expression, "r_fillet")

    def test_circle_union_and_add_hole_points_dedup_collinear_xy(self):
        fake_adsk, design = _build_strict_fake_adsk()
        self._patch(fake_adsk)
        counters = {"get_strokes": 0, "area_props": 0}
        profs = [
            _FakeProfile([(7, 17), (13, 17), (13, 23), (7, 23)], counters=counters),
            _FakeProfile([(7, -23), (13, -23), (13, -17), (7, -17)], counters=counters),
            _FakeProfile([(-13, 17), (-7, 17), (-7, 23), (-13, 23)], counters=counters),
            _FakeProfile([(-13, -23), (-7, -23), (-7, -17), (-13, -17)], counters=counters),
        ]
        # Strict fake rejects duplicate collinear X/Y addDistanceDimension with OVER_CONSTRAINTS
        sk = _FakeSketch("SK_Circles", design=design, profiles=profs, reject_duplicate_collinear=True)
        shape = (
            shape2d.Circle(10, 20, 3)
            | shape2d.Circle(10, -20, 3)
            | shape2d.Circle(-10, 20, 3)
            | shape2d.Circle(-10, -20, 3)
        )
        matched = shape2d.compose_sketch_profiles(sk, shape, design=design)
        self.assertEqual(matched.count, 4)

        dist_dims = [c for c in sk.sketchDimensions.calls if c[0] == "distance"]
        self.assertEqual(len(dist_dims), 4)  # 2 unique X + 2 unique Y, zero duplicates
        vp_calls = [c for c in sk.geometricConstraints.calls if c[0] == "vertical_points"]
        hp_calls = [c for c in sk.geometricConstraints.calls if c[0] == "horizontal_points"]
        self.assertEqual(len(vp_calls), 2)
        self.assertEqual(len(hp_calls), 2)

        # Same collinear dedup applies to cad_sdk.add_hole_points
        sk_holes = _FakeSketch("SK_Holes", design=design, reject_duplicate_collinear=True)
        pts = cad_sdk.add_hole_points(
            sk_holes, [(10, 20), (10, -20), (-10, 20), (-10, -20)], design=design
        )
        self.assertEqual(len(pts), 4)
        hole_dist_dims = [c for c in sk_holes.sketchDimensions.calls if c[0] == "distance"]
        self.assertEqual(len(hole_dist_dims), 4)
        self.assertEqual(
            len([c for c in sk_holes.geometricConstraints.calls if c[0] == "vertical_points"]), 2
        )
        self.assertEqual(
            len([c for c in sk_holes.geometricConstraints.calls if c[0] == "horizontal_points"]), 2
        )

        # Concentric circles use Coincident on centers, not duplicate dims or H/V points
        annulus_outer = [(2, 12), (18, 12), (18, 28), (2, 28)]
        annulus_inner = [(6, 16), (14, 16), (14, 24), (6, 24)]
        conc_profs = [
            _FakeProfile(annulus_outer, inner_rings_mm=[annulus_inner], counters=counters),
            _FakeProfile(annulus_inner, counters=counters),
        ]
        sk_conc = _FakeSketch("SK_Conc", design=design, profiles=conc_profs, reject_duplicate_collinear=True)
        matched_conc = shape2d.compose_sketch_profiles(
            sk_conc, shape2d.Circle(10, 20, 8) - shape2d.Circle(10, 20, 4), design=design
        )
        self.assertEqual(matched_conc.count, 1)
        self.assertIs(matched_conc.item(0), conc_profs[0])
        coinc_center = [
            c for c in sk_conc.geometricConstraints.calls
            if c[0] == "coincident"
            and isinstance(c[1][0], _FakeSketchPoint)
            and isinstance(c[1][1], _FakeSketchPoint)
            and not c[1][0].is_origin
            and not c[1][1].is_origin
        ]
        self.assertEqual(len(coinc_center), 1)
        self.assertEqual(len([c for c in sk_conc.sketchDimensions.calls if c[0] == "distance"]), 2)

    def test_over_constraints_not_silently_swallowed_and_batched_deferred_repair(self):
        fake_adsk, design = _build_strict_fake_adsk()
        self._patch(fake_adsk)

        # 1. Live non-deferred OVER_CONSTRAINTS leaving point unconstrained must NOT be silently swallowed
        sk_live = _FakeSketch("SK_LiveFail", design=design, fail_first_distance=True)
        sp_live = sk_live.sketchPoints.add(_FakePoint3D(1.0, 2.0, 0.0))
        sp_live.isFullyConstrained = False
        with self.assertRaises(RuntimeError):
            shape2d._dim_point_to_origin(sk_live, sp_live, 10.0, 20.0, 10.0, 20.0)

        # 2. Post-un-defer repair covers Circle, TangentHull, Loop2D arc centers, and hole points
        #    AND batches all repair calls inside isComputeDeferred = True
        def _drop_all_constraints_on_first_undefer(sk_ref):
            for c in sk_ref._circles:
                c.centerSketchPoint.isFullyConstrained = False
            for a in sk_ref._arcs:
                a.centerSketchPoint.isFullyConstrained = False
            for sp in sk_ref.sketchPoints:
                if not sp.is_origin and getattr(sp, "_is_hole_marker", False):
                    sp.isFullyConstrained = False

        counters = {"get_strokes": 0, "area_props": 0}
        profs = [
            _FakeProfile([(0, 0), (15, 0), (15, 10), (0, 10)], counters=counters),
        ]
        sk = _FakeSketch(
            "SK_Repair",
            design=design,
            profiles=profs,
            on_first_undefer=_drop_all_constraints_on_first_undefer,
        )
        # Pre-add both a dimmed hole point and a raw standalone hole point on the sketch
        hole_sp = sk.sketchPoints.add(_FakePoint3D(4.0, 5.0, 0.0))
        hole_sp._is_hole_marker = True
        shape2d._dim_point_to_origin(sk, hole_sp, 40.0, 50.0, 40.0, 50.0)
        raw_hole_sp = sk.sketchPoints.add(_FakePoint3D(4.5, 5.5, 0.0))
        raw_hole_sp._is_hole_marker = True
        pre_dim_count = len(sk.sketchDimensions.calls)
        pre_gc_count = len(sk.geometricConstraints.calls)

        d_loop = shape2d.Loop2D([
            ["L", 0.0, 0.0, 10.0, 0.0],
            ["A", 10.0, 0.0, 15.0, 5.0, 10.0, 10.0, 10.0, 5.0, 5.0],
            ["L", 10.0, 10.0, 0.0, 10.0],
            ["L", 0.0, 10.0, 0.0, 0.0],
        ])
        combo = (
            d_loop
            | shape2d.Circle(30.0, 15.0, 4.0)
            | shape2d.TangentHull([(60.0, 0.0, 6.0), (80.0, 10.0, 5.0)])
        )
        matched = shape2d.compose_sketch_profiles(sk, combo, design=design)
        self.assertEqual(matched.count, 1)
        self.assertTrue(sk.isFullyConstrained)

        # Verify repair happened inside a second deferred batch: [True, False, True, False]
        self.assertEqual(sk.deferred_transitions, [True, False, True, False])
        # Every single dimension/constraint call during compose + repair happened while isComputeDeferred=True!
        for call in sk.sketchDimensions.calls[pre_dim_count:]:
            self.assertTrue(call[-1], f"Dimension call ran with isComputeDeferred=False: {call[0]}")
        for call in sk.geometricConstraints.calls[pre_gc_count:]:
            self.assertTrue(call[-1], f"Constraint call ran with isComputeDeferred=False: {call[0]}")

    def test_tangent_hull_uses_radial_construction_lines_and_perpendicular(self):
        fake_adsk, design = _build_strict_fake_adsk()
        self._patch(fake_adsk)
        counters = {"get_strokes": 0, "area_props": 0}
        prof = _FakeProfile([(-8, -8), (8, -8), (8, 8), (-8, 8)], counters=counters)
        sk = _FakeSketch("SK_Hull", design=design, profiles=[prof])

        hull = shape2d.TangentHull([(0, 0, 12), (50, 20, 8), (95, -5, 6)])
        shape2d.compose_sketch_profiles(sk, hull, design=design)

        # Zero Tangent constraints (eliminating singular Jacobian!)
        tangent_calls = [c for c in sk.geometricConstraints.calls if c[0] == "tangent"]
        self.assertEqual(len(tangent_calls), 0)

        # 2 pairs * 2 outer bitangents = 4 bitangents, 8 radial construction lines, 8 Perpendicular constraints
        bitangents = [ln for ln in sk._lines if not ln.isConstruction]
        radials = [ln for ln in sk._lines if ln.isConstruction]
        self.assertEqual(len(bitangents), 4)
        self.assertEqual(len(radials), 8)

        perp_calls = [c for c in sk.geometricConstraints.calls if c[0] == "perpendicular"]
        self.assertEqual(len(perp_calls), 8)
        for _, (rad_ln, bt_ln), _ in perp_calls:
            self.assertTrue(rad_ln.isConstruction)
            self.assertFalse(bt_ln.isConstruction)
            # Verify exact geometric orthogonality between radial line and bitangent
            rx = rad_ln.endSketchPoint.geometry.x - rad_ln.startSketchPoint.geometry.x
            ry = rad_ln.endSketchPoint.geometry.y - rad_ln.startSketchPoint.geometry.y
            bx = bt_ln.endSketchPoint.geometry.x - bt_ln.startSketchPoint.geometry.x
            by = bt_ln.endSketchPoint.geometry.y - bt_ln.startSketchPoint.geometry.y
            self.assertAlmostEqual(rx * bx + ry * by, 0.0, places=5)

        # Every bitangent endpoint is Coincident with its parent circle
        coinc_circle = [
            c for c in sk.geometricConstraints.calls
            if c[0] == "coincident" and isinstance(c[1][1], _FakeSketchCircle)
        ]
        self.assertEqual(len(coinc_circle), 8)

        # Determinism: compiling the same TangentHull twice emits identical geometry & constraints
        sk2 = _FakeSketch("SK_Hull_2", design=design, profiles=[prof])
        shape2d.compose_sketch_profiles(sk2, hull, design=design)
        coords1 = [
            (
                round(ln.startSketchPoint.geometry.x, 6),
                round(ln.startSketchPoint.geometry.y, 6),
                round(ln.endSketchPoint.geometry.x, 6),
                round(ln.endSketchPoint.geometry.y, 6),
                ln.isConstruction,
            )
            for ln in sk._lines
        ]
        coords2 = [
            (
                round(ln.startSketchPoint.geometry.x, 6),
                round(ln.startSketchPoint.geometry.y, 6),
                round(ln.endSketchPoint.geometry.x, 6),
                round(ln.endSketchPoint.geometry.y, 6),
                ln.isConstruction,
            )
            for ln in sk2._lines
        ]
        self.assertEqual(coords1, coords2)
        self.assertEqual(
            [c[0] for c in sk.geometricConstraints.calls],
            [c[0] for c in sk2.geometricConstraints.calls],
        )

    def test_loop2d_and_rounded_poly_eliminate_six_dims_per_arc_explosion(self):
        fake_adsk, design = _build_strict_fake_adsk()
        self._patch(fake_adsk)
        counters = {"get_strokes": 0, "area_props": 0}

        # (a) Axis-aligned RoundedPoly (4 H/V sides + 4 equal R3 corner arcs)
        prof_rr = _FakeProfile([(-10, -5), (10, -5), (10, 5), (-10, 5)], counters=counters)
        sk_rr = _FakeSketch("SK_RP_Rect", design=design, profiles=[prof_rr], reject_duplicate_collinear=True)
        rp_rect = shape2d.RoundedPoly([(-10, -5, 3), (10, -5, 3), (10, 5, 3), (-10, 5, 3)])
        shape2d.compose_sketch_profiles(sk_rr, rp_rect, design=design)

        arc_center_pts = {a.centerSketchPoint for a in sk_rr._arcs}
        center_dims = [
            c for c in sk_rr.sketchDimensions.calls
            if c[0] == "distance" and (c[1] in arc_center_pts or c[2] in arc_center_pts)
        ]
        self.assertEqual(len(center_dims), 0)
        self.assertEqual(len([c for c in sk_rr.geometricConstraints.calls if c[0] == "tangent"]), 8)
        self.assertEqual(len([c for c in sk_rr.sketchDimensions.calls if c[0] == "radial"]), 1)
        self.assertEqual(len([c for c in sk_rr.geometricConstraints.calls if c[0] == "equal"]), 3)
        # Only 4 line positions + 1 radial dim = 5 total dims (down from 20+!)
        self.assertLessEqual(len(sk_rr.sketchDimensions.calls), 5)

        # (b) Diagonal RoundedPoly triangle (3 equal R2 corner arcs)
        prof_tri = _FakeProfile([(0, 0), (20, 0), (10, 15)], counters=counters)
        sk_tri = _FakeSketch("SK_RP_Tri", design=design, profiles=[prof_tri], reject_duplicate_collinear=True)
        rp_tri = shape2d.RoundedPoly([(0, 0, 2), (20, 0, 2), (10, 15, 2)])
        shape2d.compose_sketch_profiles(sk_tri, rp_tri, design=design)

        tri_centers = {a.centerSketchPoint for a in sk_tri._arcs}
        tri_center_dims = [
            c for c in sk_tri.sketchDimensions.calls
            if c[0] == "distance" and (c[1] in tri_centers or c[2] in tri_centers)
        ]
        self.assertEqual(len(tri_center_dims), 0)
        self.assertEqual(len([c for c in sk_tri.sketchDimensions.calls if c[0] == "radial"]), 1)
        self.assertEqual(len([c for c in sk_tri.geometricConstraints.calls if c[0] == "equal"]), 2)

        # (c) D-shape Loop2D with 180-deg semicircular arc: no redundant center dims
        prof_d = _FakeProfile([(0, 0), (15, 0), (15, 10), (0, 10)], counters=counters)
        sk_d = _FakeSketch("SK_D", design=design, profiles=[prof_d], reject_duplicate_collinear=True)
        d_loop = shape2d.Loop2D([
            ["L", 0.0, 0.0, 10.0, 0.0],
            ["A", 10.0, 0.0, 15.0, 5.0, 10.0, 10.0, 10.0, 5.0, 5.0],
            ["L", 10.0, 10.0, 0.0, 10.0],
            ["L", 0.0, 10.0, 0.0, 0.0],
        ])
        shape2d.compose_sketch_profiles(sk_d, d_loop, design=design)
        d_centers = {a.centerSketchPoint for a in sk_d._arcs}
        d_center_dims = [
            c for c in sk_d.sketchDimensions.calls
            if c[0] == "distance" and (c[1] in d_centers or c[2] in d_centers)
        ]
        self.assertEqual(len(d_center_dims), 0)
        self.assertLessEqual(len(sk_d.sketchDimensions.calls), 2)

    def test_fast_path_profile_selection_skips_strokes_and_keeps_boolean_classification(self):
        fake_adsk, design = _build_strict_fake_adsk()
        self._patch(fake_adsk)

        # 1. Single profile additive shape -> 0 getStrokes, 0 areaProperties
        c1 = {"get_strokes": 0, "area_props": 0}
        p1 = _FakeProfile([(-10, -5), (10, -5), (10, 5), (-10, 5)], counters=c1)
        sk1 = _FakeSketch("SK_Single", design=design, profiles=[p1])
        m1 = shape2d.compose_sketch_profiles(sk1, shape2d.Rect(0, 0, 20, 10), design=design)
        self.assertEqual(m1.count, 1)
        self.assertEqual(c1["get_strokes"], 0)
        self.assertEqual(c1["area_props"], 0)

        # 2. Disjoint Union of 2 shapes -> 0 getStrokes, 0 areaProperties
        c2 = {"get_strokes": 0, "area_props": 0}
        p2a = _FakeProfile([(-35, -5), (-25, -5), (-25, 5), (-35, 5)], counters=c2)
        p2b = _FakeProfile([(25, -5), (35, -5), (35, 5), (25, 5)], counters=c2)
        sk2 = _FakeSketch("SK_DisjointUnion", design=design, profiles=[p2a, p2b])
        m2 = shape2d.compose_sketch_profiles(
            sk2, shape2d.Rect(-30, 0, 10, 10) | shape2d.Rect(30, 0, 10, 10), design=design
        )
        self.assertEqual(m2.count, 2)
        self.assertEqual(c2["get_strokes"], 0)
        self.assertEqual(c2["area_props"], 0)

        # 3. Subtract (Difference) MUST run full classification and exclude the cutout profile
        c3 = {"get_strokes": 0, "area_props": 0}
        outer_ring = [(-20, -20), (20, -20), (20, 20), (-20, 20)]
        hole_ring = [(-5, -5), (5, -5), (5, 5), (-5, 5)]
        p_outer = _FakeProfile(outer_ring, inner_rings_mm=[hole_ring], counters=c3)
        p_hole = _FakeProfile(hole_ring, counters=c3)
        sk3 = _FakeSketch("SK_Sub", design=design, profiles=[p_outer, p_hole])
        m3 = shape2d.compose_sketch_profiles(
            sk3, shape2d.Rect(0, 0, 40, 40) - shape2d.Rect(0, 0, 10, 10), design=design
        )
        self.assertEqual(m3.count, 1)
        self.assertIs(m3.item(0), p_outer)
        self.assertGreater(c3["get_strokes"], 0)

        # 4. Intersect MUST run full classification and pick only the overlap
        c4 = {"get_strokes": 0, "area_props": 0}
        p_left = _FakeProfile([(-10, -10), (0, -10), (0, 10), (-10, 10)], counters=c4)
        p_mid = _FakeProfile([(0, -10), (10, -10), (10, 10), (0, 10)], counters=c4)
        p_right = _FakeProfile([(10, -10), (20, -10), (20, 10), (10, 10)], counters=c4)
        sk4 = _FakeSketch("SK_Inter", design=design, profiles=[p_left, p_mid, p_right])
        m4 = shape2d.compose_sketch_profiles(
            sk4, shape2d.Rect(0, 0, 20, 20) & shape2d.Rect(10, 0, 20, 20), design=design
        )
        self.assertEqual(m4.count, 1)
        self.assertIs(m4.item(0), p_mid)
        self.assertGreater(c4["get_strokes"], 0)

        # 5. Overlapping Union forming a picture frame MUST run full classification and exclude the center void
        c5 = {"get_strokes": 0, "area_props": 0}
        p_bar = _FakeProfile([(-12, -12), (-8, -12), (-8, 12), (-12, 12)], counters=c5)
        p_void = _FakeProfile([(-8, -8), (8, -8), (8, 8), (-8, 8)], counters=c5)
        sk5 = _FakeSketch("SK_Frame", design=design, profiles=[p_bar, p_void])
        frame = (
            shape2d.Rect(-10, 0, 4, 24)
            | shape2d.Rect(10, 0, 4, 24)
            | shape2d.Rect(0, -10, 24, 4)
            | shape2d.Rect(0, 10, 24, 4)
        )
        m5 = shape2d.compose_sketch_profiles(sk5, frame, design=design)
        self.assertEqual(m5.count, 1)
        self.assertIs(m5.item(0), p_bar)
        self.assertGreater(c5["get_strokes"], 0)


# Realistic SWIG-proxy Fusion Sketch fakes (brand-new Python wrapper on every access)

class _SwigNativePoint:
    def __init__(
        self,
        x_cm: float,
        y_cm: float,
        z_cm: float = 0.0,
        *,
        token: str,
        is_origin: bool = False,
        is_fully_constrained: bool = True,
    ):
        self.x_cm = float(x_cm)
        self.y_cm = float(y_cm)
        self.z_cm = float(z_cm)
        self.token = token
        self.is_origin = is_origin
        self.is_fully_constrained = is_fully_constrained
        self.is_reference = False
        self.is_linked = False
        self.is_valid = True
        self.x_constrained = is_origin or is_fully_constrained
        self.y_constrained = is_origin or is_fully_constrained


class _SwigPointProxy:
    """Mimics Fusion SWIG SketchPoint: fresh Python object per property/item access."""

    __slots__ = ("_native", "_expose_token")

    def __init__(self, native: _SwigNativePoint, *, expose_token: bool = True):
        self._native = native
        self._expose_token = expose_token

    @property
    def entityToken(self) -> str:
        return self._native.token if self._expose_token else ""

    @property
    def geometry(self) -> _FakePoint3D:
        return _FakePoint3D(self._native.x_cm, self._native.y_cm, self._native.z_cm)

    @property
    def isFullyConstrained(self) -> bool:
        return self._native.is_fully_constrained

    @isFullyConstrained.setter
    def isFullyConstrained(self, val: bool) -> None:
        self._native.is_fully_constrained = bool(val)

    @property
    def isReference(self) -> bool:
        return self._native.is_reference

    @property
    def isLinked(self) -> bool:
        return self._native.is_linked

    @property
    def isValid(self) -> bool:
        return self._native.is_valid

    def __eq__(self, other: object) -> bool:
        return isinstance(other, _SwigPointProxy) and self._native is other._native

    __hash__ = object.__hash__


class _SwigLine:
    def __init__(self, a: _SwigNativePoint, b: _SwigNativePoint, *, expose_token: bool = True):
        self._a = a
        self._b = b
        self._expose_token = expose_token

    @property
    def startSketchPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._a, expose_token=self._expose_token)

    @property
    def endSketchPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._b, expose_token=self._expose_token)


class _SwigArc:
    def __init__(
        self,
        a: _SwigNativePoint,
        b: _SwigNativePoint,
        c: _SwigNativePoint,
        *,
        expose_token: bool = True,
    ):
        self._a = a
        self._b = b
        self._c = c
        self._expose_token = expose_token
        self.isFullyConstrained = True

    @property
    def startSketchPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._a, expose_token=self._expose_token)

    @property
    def endSketchPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._b, expose_token=self._expose_token)

    @property
    def centerSketchPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._c, expose_token=self._expose_token)


class _SwigCircle:
    def __init__(self, c: _SwigNativePoint, radius_cm: float, *, expose_token: bool = True):
        self._c = c
        self.radius = float(radius_cm)
        self._expose_token = expose_token
        self.isFullyConstrained = True

    @property
    def centerSketchPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._c, expose_token=self._expose_token)


class _SwigDistanceDim:
    def __init__(self, n1: _SwigNativePoint, n2: _SwigNativePoint, orientation: int, *, expose_token: bool = True):
        self._n1 = n1
        self._n2 = n2
        self.orientation = orientation
        self._expose_token = expose_token
        self.parameter = _FakeParam()

    @property
    def entityOne(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._n1, expose_token=self._expose_token)

    @property
    def entityTwo(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._n2, expose_token=self._expose_token)


class _SwigPointsCollection:
    def __init__(self, sk: "_SwigSketch"):
        self._sk = sk

    @property
    def count(self) -> int:
        return len(self._sk._point_natives)

    def item(self, i: int) -> _SwigPointProxy:
        return _SwigPointProxy(self._sk._point_natives[i], expose_token=self._sk._expose_token)

    def add(self, pt3d: _FakePoint3D, *, constrained: bool = False) -> _SwigPointProxy:
        native = self._sk._new_point(pt3d.x, pt3d.y, pt3d.z, constrained=constrained)
        return _SwigPointProxy(native, expose_token=self._sk._expose_token)


class _SwigDimensions:
    def __init__(self, sk: "_SwigSketch", *, on_add_distance=None):
        self._sk = sk
        self._on_add_distance = on_add_distance
        self._dims: list = []
        self.calls: list = []

    @property
    def count(self) -> int:
        return len(self._dims)

    def item(self, i: int):
        return self._dims[i]

    def addDistanceDimension(self, pt1: _SwigPointProxy, pt2: _SwigPointProxy, orientation: int, text_pt):
        if self._on_add_distance is not None:
            self._on_add_distance(pt1, pt2, orientation)
        dim = _SwigDistanceDim(pt1._native, pt2._native, orientation, expose_token=self._sk._expose_token)
        self._dims.append(dim)
        self.calls.append(("distance", pt1._native, pt2._native, orientation, dim, self._sk.isComputeDeferred))
        target = pt2._native if pt1._native.is_origin else pt1._native
        if orientation == 1:
            target.x_constrained = True
        elif orientation == 2:
            target.y_constrained = True
        if target.x_constrained and target.y_constrained:
            target.is_fully_constrained = True
        return dim


class _SwigGeometricConstraints:
    def __init__(self, sk: "_SwigSketch", *, on_constraint=None):
        self._sk = sk
        self._on_constraint = on_constraint
        self.calls: list = []

    def _rec(self, kind: str, a, b):
        if self._on_constraint is not None:
            self._on_constraint(kind, a, b)
        na = a._native if isinstance(a, _SwigPointProxy) else a
        nb = b._native if isinstance(b, _SwigPointProxy) else b
        self.calls.append((kind, na, nb, self._sk.isComputeDeferred))
        if isinstance(a, _SwigPointProxy) and isinstance(b, _SwigPointProxy):
            for n in (na, nb):
                if n.is_origin:
                    continue
                if kind == "coincident":
                    n.x_constrained = True
                    n.y_constrained = True
                elif kind == "vertical_points":
                    n.x_constrained = True
                elif kind == "horizontal_points":
                    n.y_constrained = True
                if n.x_constrained and n.y_constrained:
                    n.is_fully_constrained = True

    def addCoincident(self, a, b):
        self._rec("coincident", a, b)

    def addVerticalPoints(self, a, b):
        self._rec("vertical_points", a, b)

    def addHorizontalPoints(self, a, b):
        self._rec("horizontal_points", a, b)


class _SwigSketch:
    def __init__(
        self,
        name: str = "SK_Swig",
        *,
        expose_token: bool = True,
        on_add_distance=None,
        on_constraint=None,
    ):
        self.name = name
        self._expose_token = expose_token
        self.entityToken = f"tok_{name}_{id(self)}" if expose_token else ""
        self._seq = 0
        self._point_natives: list = []
        self._origin_native = self._new_point(0.0, 0.0, 0.0, is_origin=True, constrained=True)
        self.sketchPoints = _SwigPointsCollection(self)
        self._lines: list = []
        self._arcs: list = []
        self._circles: list = []
        self.sketchCurves = type(
            "_Curves",
            (),
            {
                "sketchLines": _FakeCollection(self._lines),
                "sketchArcs": _FakeCollection(self._arcs),
                "sketchCircles": _FakeCollection(self._circles),
            },
        )()
        self.sketchDimensions = _SwigDimensions(self, on_add_distance=on_add_distance)
        self.geometricConstraints = _SwigGeometricConstraints(self, on_constraint=on_constraint)
        self._is_deferred = False
        self.deferred_transitions: list = []

    def _new_point(
        self,
        x_cm: float,
        y_cm: float,
        z_cm: float = 0.0,
        *,
        is_origin: bool = False,
        constrained: bool = True,
    ) -> _SwigNativePoint:
        self._seq += 1
        n = _SwigNativePoint(
            x_cm, y_cm, z_cm,
            token=f"{self.name}_pt_{self._seq}",
            is_origin=is_origin,
            is_fully_constrained=constrained,
        )
        self._point_natives.append(n)
        return n

    @property
    def originPoint(self) -> _SwigPointProxy:
        return _SwigPointProxy(self._origin_native, expose_token=self._expose_token)

    def add_line(self, a: _SwigNativePoint, b: _SwigNativePoint) -> _SwigLine:
        ln = _SwigLine(a, b, expose_token=self._expose_token)
        self._lines.append(ln)
        self.sketchCurves.sketchLines._items = self._lines
        return ln

    def add_arc(self, a: _SwigNativePoint, b: _SwigNativePoint, c: _SwigNativePoint) -> _SwigArc:
        ar = _SwigArc(a, b, c, expose_token=self._expose_token)
        self._arcs.append(ar)
        self.sketchCurves.sketchArcs._items = self._arcs
        return ar

    def add_circle(self, c: _SwigNativePoint, radius_cm: float) -> _SwigCircle:
        cir = _SwigCircle(c, radius_cm, expose_token=self._expose_token)
        self._circles.append(cir)
        self.sketchCurves.sketchCircles._items = self._circles
        return cir

    @property
    def isComputeDeferred(self) -> bool:
        return self._is_deferred

    @isComputeDeferred.setter
    def isComputeDeferred(self, val: bool) -> None:
        val = bool(val)
        self._is_deferred = val
        self.deferred_transitions.append(val)


class TestShape2DSwigIdentityAndRepairHardening(unittest.TestCase):
    def _patch(self, fake_adsk):
        orig_s2d = shape2d.adsk
        orig_sdk = cad_sdk.adsk
        shape2d.adsk = fake_adsk
        cad_sdk.adsk = fake_adsk

        def _restore():
            shape2d.adsk = orig_s2d
            cad_sdk.adsk = orig_sdk

        self.addCleanup(_restore)

    def test_swig_fresh_proxies_do_not_misclassify_curve_points_as_standalone_holes(self):
        fake_adsk, _design = _build_strict_fake_adsk({"cx_hub": 25.0, "cy_hub": 15.0})
        self._patch(fake_adsk)

        for expose_token in (True, False):
            with self.subTest(expose_token=expose_token):
                sk = _SwigSketch(f"SK_SwigRepair_{expose_token}", expose_token=expose_token)
                # Confirm fresh SWIG proxy semantics on every access
                self.assertIsNot(sk.originPoint, sk.originPoint)
                self.assertIsNot(sk.sketchPoints.item(0), sk.sketchPoints.item(0))

                # 1. Free curve endpoint on a line: NOT a standalone hole, MUST NOT be pinned!
                free_line_end = sk._new_point(1.0, 0.5, constrained=False)
                fixed_line_end = sk._new_point(2.0, 0.5, constrained=True)
                sk.add_line(free_line_end, fixed_line_end)

                # 2. Tracked circle center with symbolic fx expressions (unconstrained on first undefer)
                circle_center = sk._new_point(2.5, 1.5, constrained=False)
                cir = sk.add_circle(circle_center, 0.6)
                st = shape2d._get_sketch_state(sk)
                shape2d._record_point_ref(st, cir.centerSketchPoint, "cx_hub", "cy_hub", 25.0, 15.0, True, True)

                # 3. Unconstrained arc center tracked via arc_refs
                arc_s = sk._new_point(4.0, 0.0, constrained=True)
                arc_e = sk._new_point(4.0, 1.0, constrained=True)
                arc_c = sk._new_point(4.0, 0.5, constrained=False)
                arc = sk.add_arc(arc_s, arc_e, arc_c)
                arc_refs = [{"arc": arc, "center": arc.centerSketchPoint, "cx": 40.0, "cy": 5.0, "r": 5.0}]

                # 4. Genuine standalone hole point (not on any curve, not origin)
                hole_pt = sk._new_point(3.0, 3.0, constrained=False)

                shape2d._repair_unconstrained_sketch_points(sk, st, arc_refs)

                # Free line endpoint MUST NOT be pinned as a standalone hole!
                dims_on_free = [
                    c for c in sk.sketchDimensions.calls
                    if c[1] is free_line_end or c[2] is free_line_end
                ]
                gc_on_free = [
                    c for c in sk.geometricConstraints.calls
                    if c[1] is free_line_end or c[2] is free_line_end
                ]
                self.assertEqual(dims_on_free, [], "Free line endpoint was misclassified as standalone hole and pinned")
                self.assertEqual(gc_on_free, [], "Free line endpoint received stray geometric constraint")
                self.assertFalse(free_line_end.is_fully_constrained)

                # Tracked circle center repaired ONCE with symbolic fx expressions preserved (no duplicate literal dim!)
                dims_on_circle = [
                    c for c in sk.sketchDimensions.calls
                    if c[1] is circle_center or c[2] is circle_center
                ]
                self.assertEqual(len(dims_on_circle), 2)
                self.assertEqual(
                    {c[4].parameter.expression for c in dims_on_circle},
                    {"abs(cx_hub)", "abs(cy_hub)"},
                )
                self.assertTrue(circle_center.is_fully_constrained)

                # Arc center repaired ONCE (not double-pinned as both arc_ref and standalone hole)
                dims_on_arc_c = [
                    c for c in sk.sketchDimensions.calls
                    if c[1] is arc_c or c[2] is arc_c
                ]
                self.assertEqual(len(dims_on_arc_c), 2)
                self.assertTrue(arc_c.is_fully_constrained)

                # Genuine standalone hole WAS repaired
                dims_on_hole = [
                    c for c in sk.sketchDimensions.calls
                    if c[1] is hole_pt or c[2] is hole_pt
                ]
                self.assertEqual(len(dims_on_hole), 2)
                self.assertTrue(hole_pt.is_fully_constrained)

    def test_swig_fresh_proxies_collinear_search_and_dedup_never_self_reference(self):
        fake_adsk, _design = _build_strict_fake_adsk()
        self._patch(fake_adsk)

        sk = _SwigSketch("SK_SwigCollinear", expose_token=True)
        target = sk._new_point(0.0, 2.0, constrained=True)
        other = sk._new_point(0.0, -2.0, constrained=True)

        # _find_collinear_sketch_point must skip origin and target even across fresh SWIG proxies
        found = shape2d._find_collinear_sketch_point(
            sk,
            _SwigPointProxy(target),
            sk.originPoint,
            "x",
            0.0,
            20.0,
        )
        self.assertIsNotNone(found)
        self.assertIs(found._native, other)

        # Repeated _dim_point_to_origin on same native point via distinct SWIG proxies must not self-constrain
        p_native = sk._new_point(1.5, 2.5, constrained=False)
        st = shape2d._get_sketch_state(sk)
        shape2d._dim_point_to_origin(sk, _SwigPointProxy(p_native), 15.0, 25.0, 15.0, 25.0, sketch_state=st)
        shape2d._dim_point_to_origin(sk, _SwigPointProxy(p_native), 15.0, 25.0, 15.0, 25.0, sketch_state=st)

        self.assertEqual(len(st["point_refs"]), 1, "Same SWIG point recorded twice in point_refs")
        self_constraints = [c for c in sk.geometricConstraints.calls if c[1] is c[2]]
        self.assertEqual(self_constraints, [], "Self-constraint emitted on fresh SWIG proxy")

    def test_zero_axis_solver_rejection_fallback_and_no_silent_swallow(self):
        fake_adsk, _design = _build_strict_fake_adsk()
        self._patch(fake_adsk)

        # (a) addVerticalPoints(pt, orig) raises "3 : Failed to solve" -> falls back to valid collinear anchor
        def _fail_origin_vertical(kind, a, b):
            if kind == "vertical_points" and (a._native.is_origin or b._native.is_origin):
                raise RuntimeError("3 : Failed to solve")

        sk_fb = _SwigSketch("SK_ZeroFallback", on_constraint=_fail_origin_vertical)
        anchor = sk_fb._new_point(0.0, -1.5, constrained=True)
        pt_fb = sk_fb._new_point(0.0, 2.0, constrained=False)
        st_fb = shape2d._get_sketch_state(sk_fb)
        shape2d._dim_point_to_origin(sk_fb, _SwigPointProxy(pt_fb), 0.0, 20.0, 0.0, 20.0, sketch_state=st_fb)
        self.assertTrue(pt_fb.is_fully_constrained)
        vp_fallback = [
            c for c in sk_fb.geometricConstraints.calls
            if c[0] == "vertical_points" and {c[1], c[2]} == {anchor, pt_fb}
        ]
        self.assertEqual(len(vp_fallback), 1)

        # (b) addHorizontalPoints(pt, orig) raises "Cannot add constraint" when Y is already constrained -> succeeds
        def _fail_already_constrained_y(kind, a, b):
            if kind == "horizontal_points":
                raise RuntimeError("3 : Cannot add constraint")

        sk_ok = _SwigSketch("SK_AlreadyY", on_constraint=_fail_already_constrained_y)
        pt_ok = sk_ok._new_point(2.0, 0.0, constrained=False)
        pt_ok.y_constrained = True  # Y already constrained; once X dim succeeds, point is fully constrained
        shape2d._dim_point_to_origin(sk_ok, _SwigPointProxy(pt_ok), 20.0, 0.0, 20.0, 0.0)
        self.assertTrue(pt_ok.is_fully_constrained)

        # (c) Live non-deferred "3 : Failed to solve" leaving point unconstrained MUST raise (never swallowed!)
        for err_msg in ("3 : Failed to solve", "3 : Cannot add constraint"):
            with self.subTest(err_msg=err_msg):
                def _always_fail_v(kind, a, b, _msg=err_msg):
                    if kind == "vertical_points":
                        raise RuntimeError(_msg)

                sk_err = _SwigSketch(f"SK_ZeroFail_{err_msg}", on_constraint=_always_fail_v)
                pt_err = sk_err._new_point(0.0, 2.0, constrained=False)
                with self.assertRaises(RuntimeError):
                    shape2d._dim_point_to_origin(sk_err, _SwigPointProxy(pt_err), 0.0, 20.0, 0.0, 20.0)

        # (d) Non-solver error re-raises immediately even while deferred
        def _invalid_handle(kind, a, b):
            if kind == "vertical_points":
                raise RuntimeError("5 : Internal invalid handle")

        sk_bad = _SwigSketch("SK_NonSolverErr", on_constraint=_invalid_handle)
        sk_bad.isComputeDeferred = True
        pt_bad = sk_bad._new_point(0.0, 2.0, constrained=False)
        with self.assertRaises(RuntimeError):
            shape2d._dim_point_to_origin(sk_bad, _SwigPointProxy(pt_bad), 0.0, 20.0, 0.0, 20.0)

    def test_repair_restores_deferred_state_and_skips_already_constrained_axis(self):
        fake_adsk, _design = _build_strict_fake_adsk()
        self._patch(fake_adsk)

        # (a) Prior isComputeDeferred=True is ALWAYS preserved (normal return AND on exception)
        sk_def = _SwigSketch("SK_PreserveDeferred")
        sk_def.isComputeDeferred = True
        sk_def._new_point(1.5, 2.5, constrained=False)
        shape2d._repair_unconstrained_sketch_points(sk_def, shape2d._get_sketch_state(sk_def), [])
        self.assertTrue(sk_def.isComputeDeferred, "Repair clobbered caller's isComputeDeferred=True")

        def _boom(*_args):
            raise RuntimeError("5 : Unexpected fatal error")

        sk_exc = _SwigSketch("SK_RestoreOnExc", on_add_distance=_boom)
        sk_exc.isComputeDeferred = True
        sk_exc._new_point(1.5, 2.5, constrained=False)
        with self.assertRaises(RuntimeError):
            shape2d._repair_unconstrained_sketch_points(sk_exc, shape2d._get_sketch_state(sk_exc), [])
        self.assertTrue(sk_exc.isComputeDeferred, "Repair failed to restore isComputeDeferred=True on exception")

        # (b) Standalone hole with existing X distance dim only gets Y dim during deferred repair (no redundant X dim!)
        sk_half = _SwigSketch("SK_HalfConstrained")
        hole_half = sk_half._new_point(1.5, 2.5, constrained=False)
        sk_half.sketchDimensions.addDistanceDimension(
            sk_half.originPoint, _SwigPointProxy(hole_half), 1, _FakePoint3D(0.75, 2.0, 0.0)
        )
        pre_calls = len(sk_half.sketchDimensions.calls)
        shape2d._repair_unconstrained_sketch_points(sk_half, shape2d._get_sketch_state(sk_half), [])
        new_calls = sk_half.sketchDimensions.calls[pre_calls:]
        self.assertEqual(len(new_calls), 1, f"Expected only missing Y dim, got {len(new_calls)} dims")
        self.assertEqual(new_calls[0][3], 2)  # VerticalDimensionOrientation (Y)
        self.assertTrue(hole_half.is_fully_constrained)
        self.assertFalse(sk_half.isComputeDeferred)

        # (c) Tracked point whose pass-1 error was only on Y repairs only Y (preserving symbolic fx)
        sk_tr = _SwigSketch("SK_TrackedPartialErr")
        tr_pt = sk_tr._new_point(1.2, 2.4, constrained=False)
        tr_pt.x_constrained = True
        st_tr = shape2d._get_sketch_state(sk_tr)
        shape2d._record_point_ref(st_tr, _SwigPointProxy(tr_pt), "x_expr", "y_expr", 12.0, 24.0, True, True)
        st_tr["constraint_errors"].append((_SwigPointProxy(tr_pt), "y", "3 : Failed to solve"))
        shape2d._repair_unconstrained_sketch_points(sk_tr, st_tr, [])
        self.assertEqual(len(sk_tr.sketchDimensions.calls), 1)
        self.assertEqual(sk_tr.sketchDimensions.calls[0][3], 2)
        self.assertEqual(sk_tr.sketchDimensions.calls[0][4].parameter.expression, "abs(y_expr)")
        self.assertTrue(tr_pt.is_fully_constrained)

        # (d) When X throws "3 : Failed to solve" during repair, Y axis is STILL tried and constrains the point
        def _fail_x_dim(pt1, pt2, orientation):
            if orientation == 1:
                raise RuntimeError("3 : Failed to solve")

        sk_x_fail = _SwigSketch("SK_RepairXFail", on_add_distance=_fail_x_dim)
        hole_x_ok = sk_x_fail._new_point(1.5, 2.5, constrained=False)
        hole_x_ok.x_constrained = True  # X already constrained via an external geometric chain
        shape2d._repair_unconstrained_sketch_points(sk_x_fail, shape2d._get_sketch_state(sk_x_fail), [])
        y_dims = [c for c in sk_x_fail.sketchDimensions.calls if c[3] == 2]
        self.assertEqual(len(y_dims), 1)
        self.assertTrue(hole_x_ok.is_fully_constrained)
        self.assertFalse(sk_x_fail.isComputeDeferred)

    def test_is_compute_deferred_guard_protects_existing_sketch_with_downstream_features(self):
        """Refuse sk.isComputeDeferred=True when editing an existing sketch with active downstream features; allow on brand-new or rolled-back sketches."""
        fake_adsk, design = _build_strict_fake_adsk()
        self._patch(fake_adsk)

        def _attach_timeline(sk, *, sk_index: int, marker_pos: int, tl_count: int, is_deletable: bool = True):
            tl = type("_Timeline", (), {"markerPosition": marker_pos, "count": tl_count})()
            tl_obj = type(
                "_TimelineObj",
                (),
                {"index": sk_index, "parentTimeline": tl, "isDeletable": is_deletable},
            )()
            sk.timelineObject = tl_obj
            return tl, tl_obj

        counters = {"get_strokes": 0, "area_props": 0}
        prof = _FakeProfile([(-10, -5), (10, -5), (10, 5), (-10, 5)], counters=counters)

        # (a) Existing sketch with downstream features (index=1, marker=5, count=5): NEVER set isComputeDeferred=True!
        sk_existing = _FakeSketch("SK_ExistingWithExtrude", design=design, profiles=[prof])
        _attach_timeline(sk_existing, sk_index=1, marker_pos=5, tl_count=5, is_deletable=False)
        self.assertFalse(shape2d._can_safely_defer_sketch_compute(sk_existing))
        matched = shape2d.compose_sketch_profiles(sk_existing, shape2d.Rect(0, 0, 20, 10), design=design)
        self.assertEqual(matched.count, 1)
        self.assertEqual(sk_existing.deferred_transitions, [])
        self.assertFalse(sk_existing.isComputeDeferred)
        for call in sk_existing.sketchDimensions.calls:
            self.assertFalse(call[-1], "Dimension ran deferred on existing sketch with downstream features!")

        # _repair_unconstrained_sketch_points ALSO refuses to defer on existing sketch with downstream features
        sk_rep_existing = _SwigSketch("SK_RepairExisting")
        _attach_timeline(sk_rep_existing, sk_index=2, marker_pos=6, tl_count=6, is_deletable=False)
        unconstrained_hole = sk_rep_existing._new_point(1.5, 2.5, constrained=False)
        shape2d._repair_unconstrained_sketch_points(sk_rep_existing, shape2d._get_sketch_state(sk_rep_existing), [])
        self.assertEqual(sk_rep_existing.deferred_transitions, [])
        self.assertTrue(unconstrained_hole.is_fully_constrained)

        # (b) Existing sketch inside a collapsed TimelineGroup (timelineObject.index == -1): NEVER defer!
        sk_collapsed = _FakeSketch("SK_InCollapsedGroup", design=design, profiles=[prof])
        _attach_timeline(sk_collapsed, sk_index=-1, marker_pos=5, tl_count=5, is_deletable=False)
        self.assertFalse(shape2d._can_safely_defer_sketch_compute(sk_collapsed))
        shape2d.compose_sketch_profiles(sk_collapsed, shape2d.Rect(0, 0, 20, 10), design=design)
        self.assertEqual(sk_collapsed.deferred_transitions, [])

        # (c) Existing sketch with timeline ROLLED BACK to just after the sketch (index=1, marker=2, count=5): SAFE to defer!
        sk_rolled = _FakeSketch("SK_RolledBack", design=design, profiles=[prof])
        _attach_timeline(sk_rolled, sk_index=1, marker_pos=2, tl_count=5, is_deletable=False)
        self.assertTrue(shape2d._can_safely_defer_sketch_compute(sk_rolled))
        shape2d.compose_sketch_profiles(sk_rolled, shape2d.Rect(0, 0, 20, 10), design=design)
        self.assertEqual(sk_rolled.deferred_transitions, [True, False])
        self.assertFalse(sk_rolled.isComputeDeferred)

        # (d) Brand-new sketch at tip of timeline (index=4, marker=5, count=5): SAFE to defer!
        sk_tip = _FakeSketch("SK_AtTimelineEnd", design=design, profiles=[prof])
        _attach_timeline(sk_tip, sk_index=4, marker_pos=5, tl_count=5, is_deletable=True)
        self.assertTrue(shape2d._can_safely_defer_sketch_compute(sk_tip))
        shape2d.compose_sketch_profiles(sk_tip, shape2d.Rect(0, 0, 20, 10), design=design)
        self.assertEqual(sk_tip.deferred_transitions, [True, False])

        # (e) Explicit is_new_sketch=True allows deferring AND restores isComputeDeferred=False in finally on error!
        sk_new_err = _FakeSketch("SK_NewThrows", design=design, profiles=[])
        _attach_timeline(sk_new_err, sk_index=1, marker_pos=5, tl_count=5, is_deletable=False)
        self.assertTrue(shape2d._can_safely_defer_sketch_compute(sk_new_err, is_new_sketch=True))
        with self.assertRaises(RuntimeError):
            shape2d.compose_sketch_profiles(sk_new_err, shape2d.Rect(0, 0, 20, 10), design=design, is_new_sketch=True)
        self.assertEqual(sk_new_err.deferred_transitions, [True, False])
        self.assertFalse(sk_new_err.isComputeDeferred)


class TestShape2DSanitizerAndMicroArcGuard(unittest.TestCase):
    def test_r15_sanitize_coord_mm_snaps_float_noise_without_distorting_analytics(self):
        # Near-exact float noise snaps cleanly
        self.assertEqual(shape2d.sanitize_coord_mm(12.00000001), 12.0)
        self.assertEqual(shape2d.sanitize_coord_mm(11.99999999), 12.0)
        self.assertEqual(shape2d.sanitize_coord_mm(12.50000001), 12.5)
        self.assertEqual(shape2d.sanitize_coord_mm(3.25000001), 3.25)
        self.assertEqual(shape2d.sanitize_coord_mm(0.1250000001), 0.125)
        # Signed negative zero normalizes to +0.0
        z = shape2d.sanitize_coord_mm(-1e-9)
        self.assertEqual(z, 0.0)
        self.assertFalse(math.copysign(1.0, z) < 0.0)
        # Real analytical values are NOT distorted
        self.assertEqual(shape2d.sanitize_coord_mm(math.sqrt(2.0)), math.sqrt(2.0))
        self.assertEqual(shape2d.sanitize_coord_mm(math.cos(math.pi / 6.0)), math.cos(math.pi / 6.0))
        self.assertEqual(shape2d.sanitize_coord_mm(1.0 / 3.0), 1.0 / 3.0)
        self.assertEqual(shape2d.sanitize_coord_mm(12.001), 12.001)
        # Re-exported on cad_sdk
        self.assertIs(cad_sdk.sanitize_coord_mm, shape2d.sanitize_coord_mm)

        # Loop2D emits sanitized coordinates
        l2d = shape2d.Loop2D([
            ["L", 0.00000001, 0.0, 12.00000001, 0.0],
            ["L", 12.00000001, 0.0, 12.00000001, 10.0],
            ["L", 12.00000001, 10.0, 0.00000001, 10.0],
            ["L", 0.00000001, 10.0, 0.00000001, 0.0],
        ])
        self.assertEqual(l2d.bounds(), (0.0, 0.0, 12.0, 10.0))

    def test_r15_micro_fillet_guard_rejects_tiny_radii_unless_opted_in(self):
        # 0.005 mm cone-seed hack rejected by default on RoundedRect, RoundedPoly, and Loop2D
        with self.assertRaises(ValueError):
            shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 0.005)
        with self.assertRaises(ValueError):
            shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, "r_tiny").bounds(params={"r_tiny": 0.005})
        with self.assertRaises(ValueError):
            shape2d.RoundedPoly([(0.0, 0.0, 0.005), (20.0, 0.0, 2.0), (10.0, 15.0, 2.0)])
        with self.assertRaises(ValueError):
            shape2d.Loop2D([
                ["L", 0.0, 0.0, 10.0, 0.0],
                ["A", 10.0, 0.0, 10.005, 0.005, 10.0, 0.01, 10.0, 0.005, 0.005],
                ["L", 10.0, 0.01, 0.0, 0.01],
                ["L", 0.0, 0.01, 0.0, 0.0],
            ])

        # Sharp r=0.0 and valid r=0.05 mm PASS
        rr_sharp = shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 0.0)
        self.assertEqual(rr_sharp.bounds(), (-10.0, -5.0, 10.0, 5.0))
        rr_min = shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 0.05)
        self.assertEqual(rr_min.bounds(), (-10.0, -5.0, 10.0, 5.0))

        # Explicit opt-in allow_micro_fillet=True PASSES
        rr_opt = shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 0.005, allow_micro_fillet=True)
        self.assertTrue(rr_opt.contains(0.0, 0.0))
        rp_opt = shape2d.RoundedPoly([(0.0, 0.0, 0.005), (20.0, 0.0, 2.0), (10.0, 15.0, 2.0)], allow_micro_fillet=True)
        self.assertTrue(rp_opt.contains(10.0, 5.0))
        l2d_opt = shape2d.Loop2D([
            ["L", 0.0, 0.0, 10.0, 0.0],
            ["A", 10.0, 0.0, 10.005, 0.005, 10.0, 0.01, 10.0, 0.005, 0.005],
            ["L", 10.0, 0.01, 0.0, 0.01],
            ["L", 0.0, 0.01, 0.0, 0.0],
        ], allow_micro_fillet=True)
        self.assertTrue(l2d_opt.contains(5.0, 0.005))

    def test_rounded_rect_draws_clean_4_lines_4_arcs_without_dead_locals(self):
        fake_adsk, design = _build_strict_fake_adsk()
        orig_adsk = shape2d.adsk
        shape2d.adsk = fake_adsk
        try:
            sk = _FakeSketch("SK_RR_Clean", design=design, profiles=[])
            rr = shape2d.RoundedRect(0.0, 0.0, 30.0, 20.0, 3.0)
            shape2d._draw_leaf_into_sketch(sk, rr, design=design, circle_cache=[])
        finally:
            shape2d.adsk = orig_adsk
        # 4 perimeter lines + 1 diagonal construction line + 4 corner arcs
        self.assertEqual(sk.sketchCurves.sketchLines.count, 5)
        self.assertEqual(sk.sketchCurves.sketchArcs.count, 4)
        self.assertTrue(sk.sketchCurves.sketchLines.item(4).isConstruction)


if __name__ == "__main__":
    unittest.main()

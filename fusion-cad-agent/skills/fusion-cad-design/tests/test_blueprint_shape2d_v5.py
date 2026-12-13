"""Behavioral unit tests for v5 offline blueprint schema validation and RoundedRect boolean-subtraction constraints."""

from __future__ import annotations

import math
import types
import unittest
from unittest import mock

import _helpers  # noqa: F401
import cad_blueprint as cb
import shape2d


class TestValidatePartSpecSchemas(unittest.TestCase):
    """Offline schema checks in `cad_blueprint.validate_part_spec()`."""

    def test_escape_fn_arity_rejects_bad_signatures_and_accepts_two_positional(self):
        def _kw_only_ctx(comp, *, ctx):
            return None

        bad_cases = [
            ("zero_args", lambda: None, "OP_INVALID_FN_ARITY"),
            ("one_arg", lambda comp: None, "OP_INVALID_FN_ARITY"),
            ("three_required", lambda comp, body, design: None, "OP_INVALID_FN_ARITY"),
            ("kw_only_ctx", _kw_only_ctx, "OP_INVALID_FN_ARITY"),
            ("non_callable_str", "not_a_fn", "OP_INVALID_FN"),
            ("none_fn", None, "OP_INVALID_FN"),
        ]
        for label, fn, expected_code in bad_cases:
            with self.subTest(case=label):
                op_name = f"Custom_{label}"
                res = cb.validate_part_spec({
                    "name": "Bracket",
                    "ops": [{"name": op_name, "op": "escape", "fn": fn}],
                })
                self.assertFalse(res["ok"])
                matching = [e for e in res["errors"] if e["code"] == expected_code]
                self.assertEqual(len(matching), 1)
                self.assertEqual(matching[0]["op"], op_name)
                self.assertIn(op_name, matching[0]["message"])
                self.assertIn("fn(comp, ctx)", matching[0]["message"])

        good_cases = [
            ("two_args", lambda comp, ctx: None),
            ("two_plus_default", lambda comp, ctx, extra=1: None),
            ("varargs", lambda *args: None),
            ("one_plus_varargs", lambda comp, *rest: None),
        ]
        for label, fn in good_cases:
            with self.subTest(good=label):
                res = cb.validate_part_spec({
                    "name": "Bracket",
                    "ops": [{"name": f"Good_{label}", "fn": fn}],
                })
                self.assertTrue(res["ok"], f"Unexpected errors for {label}: {res}")

    def test_operation_enum_rejects_invalid_with_hint_and_accepts_valid_values(self):
        # "new" -> actionable 'new_body' hint
        res_new = cb.validate_part_spec({
            "name": "Housing",
            "ops": [{
                "name": "EX_Base",
                "op": "extrude",
                "plane": "xy",
                "distance": "10 mm",
                "operation": "new",
                "direction": "pos",
            }],
        })
        self.assertFalse(res_new["ok"])
        op_errs = [e for e in res_new["errors"] if e["code"] == "OP_INVALID_OPERATION"]
        self.assertEqual(len(op_errs), 1)
        self.assertIn("new_body", op_errs[0]["message"])
        self.assertIn("EX_Base", op_errs[0]["message"])

        # Typo hints on other operation-bearing ops
        for kind, bad_val, hint in (
            ("extrude", "add", "join"),
            ("extrude", "subtract", "cut"),
            ("revolve", "new", "new_body"),
            ("loft", "intersection", "intersect"),
            ("extrude_to_face", "merge", "join"),
        ):
            with self.subTest(kind=kind, bad_val=bad_val):
                res = cb.validate_part_spec({
                    "name": "Housing",
                    "ops": [{
                        "name": f"OP_{kind}",
                        "op": kind,
                        "plane": "xy",
                        "operation": bad_val,
                        "direction": "pos",
                    }],
                })
                self.assertFalse(res["ok"])
                errs = [e for e in res["errors"] if e["code"] == "OP_INVALID_OPERATION"]
                self.assertEqual(len(errs), 1)
                self.assertIn(hint, errs[0]["message"])

        # Valid operations accepted
        for valid_op in ("new_body", "join", "cut", "intersect", "new_component", "NEW_BODY"):
            with self.subTest(valid_op=valid_op):
                res = cb.validate_part_spec({
                    "name": "Housing",
                    "ops": [{
                        "name": "EX_Valid",
                        "op": "extrude",
                        "plane": "xy",
                        "distance": "10 mm",
                        "operation": valid_op,
                        "direction": "pos",
                    }],
                })
                self.assertTrue(res["ok"], f"Unexpected errors for {valid_op}: {res}")

    def test_holes_schema_validation_catches_bad_face_mode_unknown_missing_and_axis_mismatch(self):
        # 1. Invalid face_mode="near"
        res_fm = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "H_Near",
                "op": "holes",
                "face_normal": (0, 0, 1),
                "face_mode": "near",
                "points": [(10, 10)],
                "dia": "3.4 mm",
            }],
        })
        self.assertFalse(res_fm["ok"])
        self.assertIn("OP_INVALID_FACE_MODE", {e["code"] for e in res_fm["errors"]})

        # 2. face_mode="target" without target_coord_mm
        res_tgt = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "H_Target",
                "op": "holes",
                "face_normal": (0, 0, 1),
                "face_mode": "target",
                "points": [(10, 10)],
                "dia": "3.4 mm",
            }],
        })
        self.assertFalse(res_tgt["ok"])
        self.assertIn("OP_INVALID_FACE_MODE", {e["code"] for e in res_tgt["errors"]})

        # 3. Wrong keys: centers + diameter instead of points + dia
        res_keys = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "H_BadKeys",
                "op": "holes",
                "face_normal": (0, 0, 1),
                "centers": [(0, 0)],
                "diameter": "3.4 mm",
            }],
        })
        self.assertFalse(res_keys["ok"])
        msgs = " ".join(e["message"] for e in res_keys["errors"])
        self.assertIn("points", msgs)
        self.assertIn("dia", msgs)

        # 4. Missing required counterbore / tapped keys
        res_cb = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "CB_Incomplete",
                "op": "counterbored_holes",
                "face_normal": (0, 0, 1),
                "points": [(5, 5)],
                "dia": "3.4 mm",
            }],
        })
        self.assertFalse(res_cb["ok"])
        cb_msgs = " ".join(e["message"] for e in res_cb["errors"])
        self.assertIn("cb_dia", cb_msgs)
        self.assertIn("cb_depth", cb_msgs)

        res_tap = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "TAP_Incomplete",
                "op": "tapped_holes",
                "face_normal": (0, 0, 1),
                "points": [(5, 5)],
            }],
        })
        self.assertFalse(res_tap["ok"])
        self.assertIn("designation", " ".join(e["message"] for e in res_tap["errors"]))

        # 5. Orthogonal face_normal vs drill_dir_xyz
        res_ortho = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "H_Ortho",
                "op": "holes",
                "face_normal": (0, 0, 1),
                "drill_dir_xyz": (1, 0, 0),
                "points": [(5, 5)],
                "dia": "3.4 mm",
            }],
        })
        self.assertFalse(res_ortho["ok"])
        self.assertIn("OP_INVALID_HOLES_SCHEMA", {e["code"] for e in res_ortho["errors"]})

        # 6. Conflicting plane vs face_normal
        res_conflict = cb.validate_part_spec({
            "name": "Plate",
            "ops": [{
                "name": "H_Conflict",
                "op": "holes",
                "plane": "xy",
                "face_normal": (1, 0, 0),
                "points": [(5, 5)],
                "dia": "3.4 mm",
            }],
        })
        self.assertFalse(res_conflict["ok"])
        self.assertIn("OP_INVALID_HOLES_SCHEMA", {e["code"] for e in res_conflict["errors"]})

        # 7. Valid holes, counterbored_holes, and tapped_holes pass
        res_ok = cb.validate_part_spec({
            "name": "Plate",
            "ops": [
                {
                    "name": "H_Clear",
                    "op": "holes",
                    "face_normal": (0, 0, 1),
                    "face_mode": "max",
                    "points": [(10, 10), (-10, 10)],
                    "dia": "3.4 mm",
                },
                {
                    "name": "H_CB",
                    "op": "counterbored_holes",
                    "face_normal": (0, 0, 1),
                    "face_mode": "target",
                    "target_coord_mm": 12.0,
                    "points_3d_mm": [(0, 0, 12.0)],
                    "dia": "3.4 mm",
                    "cb_dia": "6.0 mm",
                    "cb_depth": "3.2 mm",
                },
                {
                    "name": "H_Tap",
                    "op": "tapped_holes",
                    "face_normal": (0, 0, -1),
                    "points": [(0, 0)],
                    "designation": "M3x0.5",
                    "depth": "8 mm",
                },
            ],
        })
        self.assertTrue(res_ok["ok"], f"Unexpected errors on valid holes spec: {res_ok}")

    def test_midplane_and_origin_plane_direction_ambiguity_checks(self):
        # 1. Cut on origin plane without direction -> rejected
        for plane in ("xy", "xz", "yz"):
            with self.subTest(cut_plane=plane):
                res = cb.validate_part_spec({
                    "name": "Block",
                    "ops": [
                        {"name": "EX_Base", "op": "extrude", "plane": plane, "distance": "20 mm", "operation": "new_body", "symmetric": True},
                        {"name": "EX_Cut", "op": "extrude", "plane": plane, "distance": "5 mm", "operation": "cut"},
                    ],
                })
                self.assertFalse(res["ok"])
                codes = {e["code"] for e in res["errors"]}
                self.assertIn("OP_AMBIGUOUS_MIDPLANE_DIRECTION", codes)

        # 2. extrude_through_all on origin plane without direction -> rejected
        res_thru = cb.validate_part_spec({
            "name": "Block",
            "ops": [{
                "name": "EX_Thru",
                "op": "extrude_through_all",
                "plane": "xy",
                "operation": "cut",
            }],
        })
        self.assertFalse(res_thru["ok"])
        self.assertIn("OP_AMBIGUOUS_MIDPLANE_DIRECTION", {e["code"] for e in res_thru["errors"]})

        # 3. Extrude on explicit midplane construction plane without direction -> rejected
        mid_plane_obj = types.SimpleNamespace(name="XZ_Midplane")
        for pl in ("midplane_z", mid_plane_obj):
            with self.subTest(midplane=pl):
                res_mid = cb.validate_part_spec({
                    "name": "Block",
                    "ops": [{
                        "name": "EX_Mid",
                        "op": "extrude",
                        "plane": pl,
                        "distance": "6 mm",
                        "operation": "new_body",
                    }],
                })
                self.assertFalse(res_mid["ok"])
                self.assertIn("OP_AMBIGUOUS_MIDPLANE_DIRECTION", {e["code"] for e in res_mid["errors"]})

        # 4. Join on origin plane after symmetric base on same plane -> rejected without direction
        res_sym_join = cb.validate_part_spec({
            "name": "Block",
            "ops": [
                {"name": "EX_Base", "op": "extrude", "plane": "xz", "distance": "20 mm", "operation": "new_body", "symmetric": True},
                {"name": "EX_Boss", "op": "extrude", "plane": "xz", "distance": "8 mm", "operation": "join"},
            ],
        })
        self.assertFalse(res_sym_join["ok"])
        self.assertIn("OP_AMBIGUOUS_MIDPLANE_DIRECTION", {e["code"] for e in res_sym_join["errors"]})

        # 5. Invalid direction="sym" caught offline with 'symmetric' hint
        res_sym_typo = cb.validate_part_spec({
            "name": "Block",
            "ops": [{
                "name": "EX_SymTypo",
                "op": "extrude",
                "plane": "xy",
                "distance": "10 mm",
                "operation": "new_body",
                "direction": "sym",
            }],
        })
        self.assertFalse(res_sym_typo["ok"])
        dir_errs = [e for e in res_sym_typo["errors"] if e["code"] == "OP_INVALID_DIRECTION"]
        self.assertEqual(len(dir_errs), 1)
        self.assertIn("symmetric", dir_errs[0]["message"])

        # 6. Explicit direction='pos'/'neg'/'symmetric' or symmetric=True or non-zero start_offset_expr passes
        res_explicit = cb.validate_part_spec({
            "name": "Block",
            "ops": [
                {"name": "EX_Base", "op": "extrude", "plane": "xy", "distance": "20 mm", "operation": "new_body", "symmetric": True},
                {"name": "EX_CutNeg", "op": "extrude", "plane": "xy", "distance": "6 mm", "operation": "cut", "direction": "neg"},
                {"name": "EX_CutSym", "op": "extrude", "plane": "xy", "distance": "4 mm", "operation": "cut", "direction": "symmetric"},
                {"name": "EX_CutOff", "op": "extrude", "plane": "xy", "start_offset_expr": "10 mm", "distance": "3 mm", "operation": "cut"},
                {"name": "EX_ThruPos", "op": "extrude_through_all", "plane": "xz", "operation": "cut", "direction": "pos"},
                {"name": "EX_MidSym", "op": "extrude", "plane": "midplane_z", "distance": "5 mm", "operation": "join", "symmetric": True},
            ],
        })
        self.assertTrue(res_explicit["ok"], f"Unexpected errors on explicit directions: {res_explicit}")

    def test_spec_from_digest_emits_schema_valid_spec(self):
        digest = {
            "part_name": "CoverPlate",
            "bbox_mm": [0.0, 0.0, 0.0, 40.0, 30.0, 5.0],
            "frame": {
                "origin_mm": [0.0, 0.0, 0.0],
                "u1": [1.0, 0.0, 0.0],
                "u2": [0.0, 1.0, 0.0],
                "u3": [0.0, 0.0, 1.0],
                "primary_axis": [0.0, 0.0, 1.0],
            },
            "slabs": [{
                "z0": 0.0,
                "z1": 5.0,
                "thickness_mm": 5.0,
                "faces": [{
                    "area_mm2": 1200.0,
                    "loops": [{
                        "outer": True,
                        "loops_2d": [[
                            ["L", 0.0, 0.0, 40.0, 0.0],
                            ["L", 40.0, 0.0, 40.0, 30.0],
                            ["L", 40.0, 30.0, 0.0, 30.0],
                            ["L", 0.0, 30.0, 0.0, 0.0],
                        ]],
                    }],
                }],
            }],
            "hole_ops": [],
        }
        spec = cb.spec_from_digest(digest)
        res = cb.validate_part_spec(spec)
        self.assertTrue(res["ok"], f"spec_from_digest failed validate_part_spec: {res}")


# ---------------------------------------------------------------------------
# Strict behavioral Fake Fusion Sketch for RoundedRect boolean-subtraction tests
# ---------------------------------------------------------------------------

class _Pt3:
    def __init__(self, x: float, y: float, z: float = 0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    @classmethod
    def create(cls, x: float, y: float, z: float = 0.0) -> "_Pt3":
        return cls(x, y, z)


class _Param:
    def __init__(self, value: float = 0.0, expression: str = ""):
        self.value = float(value)
        self.expression = expression


class _Coll:
    def __init__(self, items=()):
        self._items = list(items)

    @property
    def count(self) -> int:
        return len(self._items)

    def item(self, i: int):
        return self._items[i]

    def add(self, x):
        self._items.append(x)

    def __iter__(self):
        return iter(self._items)


class _ObjColl(_Coll):
    @classmethod
    def create(cls):
        return cls()


class _SkPoints(_Coll):
    def add(self, pt3) -> _SkPoint:
        sp = pt3 if isinstance(pt3, _SkPoint) else _SkPoint(pt3.x, pt3.y, pt3.z)
        self._items.append(sp)
        return sp


class _SkPoint:
    _seq = 0

    def __init__(self, x: float, y: float, z: float = 0.0, *, is_origin: bool = False):
        _SkPoint._seq += 1
        self.entityToken = f"v5pt_{_SkPoint._seq}"
        self.geometry = _Pt3(x, y, z)
        self.is_origin = is_origin
        self.isValid = True
        self.isReference = False
        self.isLinked = False
        self.isFullyConstrained = True


class _SkLine:
    _seq = 0

    def __init__(self, sp: _SkPoint, ep: _SkPoint):
        _SkLine._seq += 1
        self.entityToken = f"v5ln_{_SkLine._seq}"
        self.startSketchPoint = sp
        self.endSketchPoint = ep
        self.isConstruction = False
        self.isValid = True
        self.isFullyConstrained = True


class _SkArc:
    _seq = 0

    def __init__(self, center_sp: _SkPoint, sp: _SkPoint, ep: _SkPoint, radius_cm: float):
        _SkArc._seq += 1
        self.entityToken = f"v5arc_{_SkArc._seq}"
        self.centerSketchPoint = center_sp
        self.startSketchPoint = sp
        self.endSketchPoint = ep
        self.radius = float(radius_cm)
        self.isValid = True
        self.isFullyConstrained = True


class _SkCircle:
    _seq = 0

    def __init__(self, center_sp: _SkPoint, radius_cm: float):
        _SkCircle._seq += 1
        self.entityToken = f"v5cir_{_SkCircle._seq}"
        self.centerSketchPoint = center_sp
        self.radius = float(radius_cm)
        self.isValid = True
        self.isFullyConstrained = True


class _SkLines(_Coll):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk

    def addByTwoPoints(self, p1, p2) -> _SkLine:
        sp = p1 if isinstance(p1, _SkPoint) else self._sk._add_pt(p1)
        ep = p2 if isinstance(p2, _SkPoint) else self._sk._add_pt(p2)
        ln = _SkLine(sp, ep)
        self._items.append(ln)
        return ln


class _SkArcs(_Coll):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk

    def addByCenterStartSweep(self, center_pt3, start_pt, sweep_rad: float) -> _SkArc:
        c_sp = center_pt3 if isinstance(center_pt3, _SkPoint) else self._sk._add_pt(center_pt3)
        s_sp = start_pt if isinstance(start_pt, _SkPoint) else self._sk._add_pt(start_pt)
        dx = s_sp.geometry.x - c_sp.geometry.x
        dy = s_sp.geometry.y - c_sp.geometry.y
        r = math.hypot(dx, dy)
        ang = math.atan2(dy, dx) + float(sweep_rad)
        e_sp = self._sk._add_pt(_Pt3(c_sp.geometry.x + r * math.cos(ang), c_sp.geometry.y + r * math.sin(ang), 0.0))
        arc = _SkArc(c_sp, s_sp, e_sp, r)
        self._items.append(arc)
        return arc

    def addByThreePoints(self, p1, p2, p3) -> _SkArc:
        s_sp = p1 if isinstance(p1, _SkPoint) else self._sk._add_pt(p1)
        e_sp = p3 if isinstance(p3, _SkPoint) else self._sk._add_pt(p3)
        ax, ay = s_sp.geometry.x, s_sp.geometry.y
        bx, by = (p2.geometry.x, p2.geometry.y) if isinstance(p2, _SkPoint) else (p2.x, p2.y)
        cx, cy = e_sp.geometry.x, e_sp.geometry.y
        d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
        if abs(d) < 1e-12:
            ux, uy = 0.5 * (ax + cx), 0.5 * (ay + cy)
        else:
            ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
            uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
        c_sp = self._sk._add_pt(_Pt3(ux, uy, 0.0))
        arc = _SkArc(c_sp, s_sp, e_sp, math.hypot(ax - ux, ay - uy))
        self._items.append(arc)
        return arc


class _SkCircles(_Coll):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk

    def addByCenterRadius(self, center_pt3, radius_cm: float) -> _SkCircle:
        c_sp = self._sk._add_pt(center_pt3)
        cir = _SkCircle(c_sp, radius_cm)
        self._items.append(cir)
        return cir


class _SkDims(_Coll):
    def __init__(self, sk, *, reject_duplicate_collinear: bool = False):
        super().__init__()
        self._sk = sk
        self.reject_duplicate_collinear = reject_duplicate_collinear
        self.calls: list = []
        self._dimmed_x: dict = {}
        self._dimmed_y: dict = {}

    def addDistanceDimension(self, pt1, pt2, orientation, text_pt):
        if not isinstance(pt1, _SkPoint) or not isinstance(pt2, _SkPoint):
            raise TypeError("addDistanceDimension expects SketchPoint arguments")
        if self.reject_duplicate_collinear and (pt1.is_origin or pt2.is_origin):
            target = pt2 if pt1.is_origin else pt1
            if orientation == 1:
                xk = round(target.geometry.x, 4)
                prev = self._dimmed_x.get(xk)
                if prev is not None and prev is not target:
                    raise RuntimeError("3 : OVER_CONSTRAINTS (duplicate collinear X)")
                self._dimmed_x[xk] = target
            elif orientation == 2:
                yk = round(target.geometry.y, 4)
                prev = self._dimmed_y.get(yk)
                if prev is not None and prev is not target:
                    raise RuntimeError("3 : OVER_CONSTRAINTS (duplicate collinear Y)")
                self._dimmed_y[yk] = target
        dim = types.SimpleNamespace(
            kind="distance",
            entityOne=pt1,
            entityTwo=pt2,
            orientation=orientation,
            parameter=_Param(),
        )
        self._items.append(dim)
        self.calls.append(("distance", pt1, pt2, orientation, dim, self._sk.isComputeDeferred))
        if self._sk._repair_active:
            for p in (pt1, pt2):
                if not p.is_origin:
                    p.isFullyConstrained = True
        return dim

    def addOffsetDimension(self, l1, l2, text_pt):
        if not isinstance(l1, _SkLine) or not isinstance(l2, _SkLine):
            raise TypeError("addOffsetDimension expects SketchLine arguments")
        dim = types.SimpleNamespace(kind="offset", line1=l1, line2=l2, parameter=_Param())
        self._items.append(dim)
        self.calls.append(("offset", l1, l2, dim, self._sk.isComputeDeferred))
        return dim

    def addRadialDimension(self, arc, text_pt):
        dim = types.SimpleNamespace(kind="radial", entity=arc, parameter=_Param())
        self._items.append(dim)
        self.calls.append(("radial", arc, dim, self._sk.isComputeDeferred))
        if self._sk._repair_active and isinstance(arc, _SkArc):
            arc.isFullyConstrained = True
        return dim

    def addDiameterDimension(self, cir, text_pt):
        dim = types.SimpleNamespace(kind="diameter", entity=cir, parameter=_Param())
        self._items.append(dim)
        self.calls.append(("diameter", cir, dim, self._sk.isComputeDeferred))
        return dim


class _SkGC(_Coll):
    def __init__(self, sk):
        super().__init__()
        self._sk = sk
        self.calls: list = []

    def _rec(self, kind: str, *args, **attrs):
        obj = types.SimpleNamespace(kind=kind, args=args, **attrs)
        self._items.append(obj)
        self.calls.append((kind, args, self._sk.isComputeDeferred))
        if self._sk._repair_active:
            for a in args:
                if isinstance(a, _SkPoint) and not a.is_origin:
                    a.isFullyConstrained = True
        return obj

    def addCoincident(self, a, b):
        return self._rec("coincident", a, b, point=a, entity=b)

    def addHorizontal(self, line):
        return self._rec("horizontal", line, line=line)

    def addVertical(self, line):
        return self._rec("vertical", line, line=line)

    def addHorizontalPoints(self, p1, p2):
        return self._rec("horizontal_points", p1, p2, pointOne=p1, pointTwo=p2)

    def addVerticalPoints(self, p1, p2):
        return self._rec("vertical_points", p1, p2, pointOne=p1, pointTwo=p2)

    def addTangent(self, a, b):
        return self._rec("tangent", a, b, curveOne=a, curveTwo=b)

    def addEqual(self, a, b):
        return self._rec("equal", a, b, curveOne=a, curveTwo=b)

    def addMidPoint(self, pt, line):
        return self._rec("midpoint", pt, line, point=pt, midPointCurve=line)

    def addPerpendicular(self, l1, l2):
        return self._rec("perpendicular", l1, l2, lineOne=l1, lineTwo=l2)


class _FakeProfile:
    def __init__(self, outer_mm, inners_mm=()):
        def _mk_loop(pts, is_outer):
            curves = []
            n = len(pts)
            for i in range(n):
                x0, y0 = pts[i]
                x1, y1 = pts[(i + 1) % n]
                ev = types.SimpleNamespace(
                    getParameterExtents=lambda: (True, 0.0, 1.0),
                    getStrokes=lambda _s, _e, _t, a=(x0, y0), b=(x1, y1): (
                        True, [_Pt3(a[0] * 0.1, a[1] * 0.1), _Pt3(b[0] * 0.1, b[1] * 0.1)],
                    ),
                )
                geom = types.SimpleNamespace(
                    curveType=1,
                    startPoint=_Pt3(x0 * 0.1, y0 * 0.1),
                    endPoint=_Pt3(x1 * 0.1, y1 * 0.1),
                    evaluator=ev,
                )
                curves.append(types.SimpleNamespace(geometry=geom))
            return types.SimpleNamespace(isOuter=is_outer, profileCurves=_Coll(curves))

        loops = [_mk_loop(outer_mm, True)] + [_mk_loop(h, False) for h in inners_mm]
        self.profileLoops = _Coll(loops)
        xs = [p[0] for p in outer_mm]
        ys = [p[1] for p in outer_mm]
        self.boundingBox = types.SimpleNamespace(
            minPoint=_Pt3(min(xs) * 0.1, min(ys) * 0.1, 0.0),
            maxPoint=_Pt3(max(xs) * 0.1, max(ys) * 0.1, 0.0),
        )
        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)
        self._centroid = _Pt3(cx * 0.1, cy * 0.1, 0.0)

    def areaProperties(self):
        return types.SimpleNamespace(centroid=self._centroid, area=1.0)


class _StrictFakeSketch:
    def __init__(
        self,
        name: str,
        design,
        profiles=(),
        *,
        reject_duplicate_collinear: bool = False,
        on_first_undefer=None,
    ):
        self.name = name
        self.parentComponent = types.SimpleNamespace(parentDesign=design)
        self.originPoint = _SkPoint(0.0, 0.0, 0.0, is_origin=True)
        self._points = _SkPoints([self.originPoint])
        self._lines = _SkLines(self)
        self._arcs = _SkArcs(self)
        self._circles = _SkCircles(self)
        self.sketchCurves = types.SimpleNamespace(
            sketchLines=self._lines,
            sketchArcs=self._arcs,
            sketchCircles=self._circles,
        )
        self.sketchPoints = self._points
        self.sketchDimensions = _SkDims(self, reject_duplicate_collinear=reject_duplicate_collinear)
        self.geometricConstraints = _SkGC(self)
        self.profiles = _Coll(profiles)
        self.referencePlane = types.SimpleNamespace(
            geometry=types.SimpleNamespace(
                normal=_Pt3(0.0, 0.0, 1.0),
                uDirection=_Pt3(1.0, 0.0, 0.0),
                vDirection=_Pt3(0.0, 1.0, 0.0),
            )
        )
        self._is_deferred = False
        self._repair_active = False
        self._on_first_undefer = on_first_undefer
        self._undefer_count = 0
        self.deferred_transitions: list = []

    def _add_pt(self, pt3: _Pt3) -> _SkPoint:
        sp = _SkPoint(pt3.x, pt3.y, pt3.z)
        self._points.add(sp)
        return sp

    @property
    def isComputeDeferred(self) -> bool:
        return self._is_deferred

    @isComputeDeferred.setter
    def isComputeDeferred(self, val: bool) -> None:
        b = bool(val)
        if b != self._is_deferred:
            self.deferred_transitions.append(b)
            self._is_deferred = b
            if not b:
                self._undefer_count += 1
                if self._undefer_count == 1 and self._on_first_undefer is not None:
                    self._on_first_undefer(self)
                    self._repair_active = True

    @property
    def isFullyConstrained(self) -> bool:
        for sp in self._points:
            if not sp.is_origin and not sp.isFullyConstrained:
                return False
        for ar in self._arcs:
            if not ar.isFullyConstrained or not ar.centerSketchPoint.isFullyConstrained:
                return False
        for ln in self._lines:
            if not ln.isFullyConstrained:
                return False
        for ci in self._circles:
            if not ci.isFullyConstrained or not ci.centerSketchPoint.isFullyConstrained:
                return False
        return True


def _build_fake_adsk(user_params=None):
    up_map = {k: _Param(value=v * 0.1, expression=f"{v} mm") for k, v in (user_params or {}).items()}
    env_mm = {k: float(v) for k, v in (user_params or {}).items()}

    def _eval_expr(expr_str: str, _units: str = "mm") -> float:
        s = str(expr_str).strip()
        if s in env_mm:
            return env_mm[s] * 0.1
        return float(eval(s, {"__builtins__": {}}, env_mm)) * 0.1

    design = types.SimpleNamespace(
        userParameters=types.SimpleNamespace(itemByName=lambda n: up_map.get(n)),
        unitsManager=types.SimpleNamespace(evaluateExpression=_eval_expr),
    )
    fake_adsk = types.SimpleNamespace(
        core=types.SimpleNamespace(
            Point3D=_Pt3,
            ObjectCollection=_ObjColl,
            Curve3DTypes=types.SimpleNamespace(Line3DCurveType=1, Circle3DCurveType=2),
            Line3D=types.SimpleNamespace(cast=lambda g: g),
            Circle3D=types.SimpleNamespace(cast=lambda g: g),
        ),
        fusion=types.SimpleNamespace(
            DimensionOrientations=types.SimpleNamespace(
                HorizontalDimensionOrientation=1,
                VerticalDimensionOrientation=2,
            ),
            SketchLinearDimension=type("SketchLinearDimension", (), {}),
        ),
    )
    return fake_adsk, design


class TestRoundedRectBooleanConstraints(unittest.TestCase):
    """Verify RoundedRect inside boolean subtractions emits fully constrained arcs & lines."""

    def _run_with_adsk(self, fake_adsk):
        return mock.patch.object(shape2d, "adsk", fake_adsk)

    def test_rect_minus_rounded_rect_inner_pocket_repairs_all_arc_centers_radii_and_endpoints(self):
        fake_adsk, design = _build_fake_adsk({"w_cut": 30.0, "h_cut": 16.0, "r_cut": 4.0})

        # Simulate Fusion un-defer dropping constraints on RoundedRect arc centers,
        # equal-radius arcs, and corner tangent endpoints.
        def _drop_rounded_rect_constraints(sk_ref):
            for arc in sk_ref._arcs:
                arc.centerSketchPoint.isFullyConstrained = False
                arc.startSketchPoint.isFullyConstrained = False
                arc.endSketchPoint.isFullyConstrained = False
            # Leave the 3 Equal-constrained arcs (indices 1..3) needing explicit radius repair
            for arc in sk_ref._arcs._items[1:]:
                arc.isFullyConstrained = False

        # Two candidate profiles: outer pocket ring (Rect - RoundedRect) and inner island (RoundedRect)
        outer_ring = _FakeProfile(
            [(-25, -15), (25, -15), (25, 15), (-25, 15)],
            inners_mm=[[(-15, -8), (15, -8), (15, 8), (-15, 8)]],
        )
        inner_island = _FakeProfile([(-15, -8), (15, -8), (15, 8), (-15, 8)])
        sk = _StrictFakeSketch(
            "SK_Pocket",
            design=design,
            profiles=[outer_ring, inner_island],
            reject_duplicate_collinear=True,
            on_first_undefer=_drop_rounded_rect_constraints,
        )

        shape = shape2d.Rect(0.0, 0.0, 50.0, 30.0) - shape2d.RoundedRect(0.0, 0.0, "w_cut", "h_cut", "r_cut")
        with self._run_with_adsk(fake_adsk):
            matched = shape2d.compose_sketch_profiles(sk, shape, design=design)

        # 1. Exact profile selection: ONLY outer ring, NOT inner island
        self.assertEqual(matched.count, 1)
        self.assertIs(matched.item(0), outer_ring)

        # 2. Zero unconstrained arc centers, arc curves, endpoints, or lines
        self.assertTrue(sk.isFullyConstrained)
        self.assertEqual(sk._arcs.count, 4)
        self.assertEqual(len([l for l in sk._lines if not l.isConstruction]), 8)  # 4 Rect + 4 RoundedRect
        self.assertEqual(len([l for l in sk._lines if l.isConstruction]), 1)

        # 3. Bottom-left 3-point arc a_bl center is exact to <1e-6 mm (no 1-0.7071 drift)
        a_bl = sk._arcs.item(3)
        self.assertAlmostEqual(a_bl.centerSketchPoint.geometry.x * 10.0, -11.0, places=6)
        self.assertAlmostEqual(a_bl.centerSketchPoint.geometry.y * 10.0, -4.0, places=6)
        self.assertAlmostEqual(a_bl.radius * 10.0, 4.0, places=6)

        # 4. Every arc has a radial dimension (1 initial on a_br + 3 repaired on a_tr/a_tl/a_bl),
        #    a_br is NOT double-dimensioned, and symbolic r_cut expression is preserved on all!
        radial_calls = [c for c in sk.sketchDimensions.calls if c[0] == "radial"]
        self.assertEqual(len(radial_calls), 4)
        self.assertEqual(len({c[1].entityToken for c in radial_calls}), 4)
        for _kind, _arc, dim, _def in radial_calls:
            self.assertEqual(dim.parameter.expression, "r_cut")

        # 5. All geometric constraints present on RoundedRect (4 H/V + 8 Tangent + 3 Equal + 1 MidPoint)
        gc_kinds = [c[0] for c in sk.geometricConstraints.calls]
        self.assertEqual(gc_kinds.count("tangent"), 8)
        self.assertEqual(gc_kinds.count("equal"), 3)
        self.assertEqual(gc_kinds.count("midpoint"), 1)
        self.assertGreaterEqual(gc_kinds.count("horizontal"), 4)
        self.assertGreaterEqual(gc_kinds.count("vertical"), 4)

    def test_rounded_rect_minus_rect_edge_and_corner_notches_fully_constrained(self):
        fake_adsk, design = _build_fake_adsk()

        cases = [
            (
                "edge_notch",
                shape2d.RoundedRect(0.0, 0.0, 50.0, 30.0, 5.0) - shape2d.Rect(22.0, 0.0, 12.0, 10.0),
                # Kept C-shaped profile vs discarded notch inside Rect
                _FakeProfile([(-25, -15), (25, -15), (25, -5), (16, -5), (16, 5), (25, 5), (25, 15), (-25, 15)]),
                _FakeProfile([(16, -5), (25, -5), (25, 5), (16, 5)]),
            ),
            (
                "corner_notch",
                shape2d.RoundedRect(0.0, 0.0, 50.0, 30.0, 5.0) - shape2d.Rect(22.0, 12.0, 12.0, 10.0),
                _FakeProfile([(-25, -15), (25, -15), (25, 7), (16, 7), (16, 15), (-25, 15)]),
                _FakeProfile([(16, 7), (25, 7), (25, 15), (16, 15)]),
            ),
        ]

        for label, shape, kept_prof, cut_prof in cases:
            with self.subTest(case=label):
                def _drop_arcs_and_corners(sk_ref):
                    for arc in sk_ref._arcs:
                        arc.centerSketchPoint.isFullyConstrained = False
                        arc.startSketchPoint.isFullyConstrained = False
                        arc.endSketchPoint.isFullyConstrained = False
                    for arc in sk_ref._arcs._items[1:]:
                        arc.isFullyConstrained = False
                    # Also drop a Rect corner point to verify Rect corner tracking
                    sk_ref._lines._items[-1].startSketchPoint.isFullyConstrained = False

                sk = _StrictFakeSketch(
                    f"SK_{label}",
                    design=design,
                    profiles=[kept_prof, cut_prof],
                    reject_duplicate_collinear=True,
                    on_first_undefer=_drop_arcs_and_corners,
                )
                with self._run_with_adsk(fake_adsk):
                    matched = shape2d.compose_sketch_profiles(sk, shape, design=design)

                self.assertEqual(matched.count, 1)
                self.assertIs(matched.item(0), kept_prof)
                self.assertTrue(sk.isFullyConstrained)
                self.assertEqual(sk._arcs.count, 4)
                for arc in sk._arcs:
                    self.assertTrue(arc.isFullyConstrained)
                    self.assertTrue(arc.centerSketchPoint.isFullyConstrained)
                    self.assertTrue(arc.startSketchPoint.isFullyConstrained)
                    self.assertTrue(arc.endSketchPoint.isFullyConstrained)

    def test_concentric_rounded_rects_share_non_origin_center_without_over_constraint(self):
        fake_adsk, design = _build_fake_adsk()

        def _drop_all_arc_centers(sk_ref):
            for arc in sk_ref._arcs:
                arc.centerSketchPoint.isFullyConstrained = False

        ring_prof = _FakeProfile(
            [(-15, -10), (35, -10), (35, 20), (-15, 20)],
            inners_mm=[[(-5, -3), (25, -3), (25, 13), (-5, 13)]],
        )
        inner_prof = _FakeProfile([(-5, -3), (25, -3), (25, 13), (-5, 13)])
        sk = _StrictFakeSketch(
            "SK_ConcentricRR",
            design=design,
            profiles=[ring_prof, inner_prof],
            reject_duplicate_collinear=True,
            on_first_undefer=_drop_all_arc_centers,
        )
        shape = shape2d.RoundedRect(10.0, 5.0, 50.0, 30.0, 6.0) - shape2d.RoundedRect(10.0, 5.0, 30.0, 16.0, 3.0)
        with self._run_with_adsk(fake_adsk):
            matched = shape2d.compose_sketch_profiles(sk, shape, design=design)

        self.assertEqual(matched.count, 1)
        self.assertIs(matched.item(0), ring_prof)
        self.assertTrue(sk.isFullyConstrained)
        self.assertEqual(sk._arcs.count, 8)
        coinc_calls = [c for c in sk.geometricConstraints.calls if c[0] == "coincident"]
        self.assertGreaterEqual(len(coinc_calls), 1)

    def test_clamped_stadium_and_circle_rounded_rect_subtract_emits_no_zero_length_lines(self):
        fake_adsk, design = _build_fake_adsk()

        # Horizontal stadium (h = 10, r = 5 -> 2 horizontal lines + 2 semicircular arcs, zero vertical slivers)
        outer = _FakeProfile(
            [(-30, -20), (30, -20), (30, 20), (-30, 20)],
            inners_mm=[[(-12, -5), (12, -5), (12, 5), (-12, 5)]],
        )
        inner = _FakeProfile([(-12, -5), (12, -5), (12, 5), (-12, 5)])

        def _drop_stadium_arcs(sk_ref):
            for arc in sk_ref._arcs:
                arc.centerSketchPoint.isFullyConstrained = False
            for arc in sk_ref._arcs._items[1:]:
                arc.isFullyConstrained = False

        sk_h = _StrictFakeSketch(
            "SK_HStadium",
            design=design,
            profiles=[outer, inner],
            reject_duplicate_collinear=True,
            on_first_undefer=_drop_stadium_arcs,
        )
        shape_h = shape2d.Rect(0.0, 0.0, 60.0, 40.0) - shape2d.RoundedRect(0.0, 0.0, 24.0, 10.0, 6.0)
        with self._run_with_adsk(fake_adsk):
            matched_h = shape2d.compose_sketch_profiles(sk_h, shape_h, design=design)

        self.assertEqual(matched_h.count, 1)
        self.assertTrue(sk_h.isFullyConstrained)
        self.assertEqual(sk_h._arcs.count, 2)
        non_const_lines = [l for l in sk_h._lines if not l.isConstruction]
        # 4 Rect lines + 2 stadium horizontal lines (NO nanometer-long degenerate vertical lines!)
        self.assertEqual(len(non_const_lines), 6)
        for ln in non_const_lines:
            seg_len_mm = math.hypot(
                ln.endSketchPoint.geometry.x - ln.startSketchPoint.geometry.x,
                ln.endSketchPoint.geometry.y - ln.startSketchPoint.geometry.y,
            ) * 10.0
            self.assertGreater(seg_len_mm, 1.0)

        # Vertical stadium (w = 10, r = 5 -> 2 vertical lines + 2 semicircular arcs)
        sk_v = _StrictFakeSketch(
            "SK_VStadium",
            design=design,
            profiles=[outer, inner],
            reject_duplicate_collinear=True,
            on_first_undefer=_drop_stadium_arcs,
        )
        shape_v = shape2d.Rect(0.0, 0.0, 60.0, 40.0) - shape2d.RoundedRect(0.0, 0.0, 10.0, 24.0, 6.0)
        with self._run_with_adsk(fake_adsk):
            matched_v = shape2d.compose_sketch_profiles(sk_v, shape_v, design=design)

        self.assertEqual(matched_v.count, 1)
        self.assertTrue(sk_v.isFullyConstrained)
        self.assertEqual(sk_v._arcs.count, 2)
        self.assertEqual(len([l for l in sk_v._lines if not l.isConstruction]), 6)

        # Full circle clamp (w = h = 10, r = 6 -> 1 circle, 0 arcs)
        sk_c = _StrictFakeSketch("SK_CircleClamp", design=design, profiles=[outer, inner])
        shape_c = shape2d.Rect(0.0, 0.0, 60.0, 40.0) - shape2d.RoundedRect(0.0, 0.0, 10.0, 10.0, 6.0)
        with self._run_with_adsk(fake_adsk):
            matched_c = shape2d.compose_sketch_profiles(sk_c, shape_c, design=design)

        self.assertEqual(matched_c.count, 1)
        self.assertTrue(sk_c.isFullyConstrained)
        self.assertEqual(sk_c._circles.count, 1)
        self.assertEqual(sk_c._arcs.count, 0)


if __name__ == "__main__":
    unittest.main()

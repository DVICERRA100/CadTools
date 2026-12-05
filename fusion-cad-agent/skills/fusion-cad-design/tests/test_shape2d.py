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

    def test_loop2d_accepts_full_circle_segment_from_cad_blueprint(self):
        import cad_blueprint as cb
        frame = {"origin": [0.0, 0.0, 0.0], "u1": [1.0, 0.0, 0.0], "u2": [0.0, 1.0, 0.0], "u3": [0.0, 0.0, 1.0]}
        raw = [{"t": "C", "c": [10.0, 5.0, 0.0], "r": 3.0}]
        loops = cb.chain_edges_to_2d_loops(raw, frame)
        self.assertEqual(loops, [[["C", 10.0, 5.0, 3.0]]])
        l2d = shape2d.Loop2D(loops[0])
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

    def test_loop2d_strict_validation_and_spec_from_digest(self):
        # Bare vertex tuples fail immediately with actionable message
        with self.assertRaises(ValueError):
            shape2d.Loop2D([(0, 0), (10, 0), (10, 10)])
        with self.assertRaises(ValueError):
            shape2d.Loop2D([["L", 0, 0, 10]])  # wrong arity

        # sdk.spec_from_digest converts a digest dict directly into a compile_part spec
        digest = {
            "component": "Bracket",
            "material": "PA6-CF",
            "bbox_mm": [0.0, 0.0, 5.0, 40.0, 20.0, 11.0],
            "frame": {"u_axis": [1.0, 0.0, 0.0], "v_axis": [0.0, 1.0, 0.0], "w_axis": [0.0, 0.0, 1.0]},
            "slices": [{
                "coord_mm": 5.0,
                "faces": [{
                    "area_mm2": 800.0,
                    "loops": [
                        {"outer": True, "loops_2d": [[["L", 0, 0, 40, 0], ["L", 40, 0, 40, 20], ["L", 40, 20, 0, 20], ["L", 0, 20, 0, 0]]]},
                        {"outer": False, "loops_2d": [[["C", 10, 10, 1.7]]]},  # fastener hole skipped from base extrude
                    ],
                }],
            }],
            "hole_ops": [{"op": "holes", "axis": [0, 0, 1], "dia_mm": 3.4, "origins_mm": [[10.0, 10.0, 11.0]]}],
        }
        spec = cad_sdk.spec_from_digest(digest)
        self.assertEqual(spec["name"], "Bracket")
        self.assertEqual(spec["ops"][0]["op"], "extrude")
        self.assertEqual(spec["ops"][0]["plane"], "xy")
        self.assertEqual(spec["ops"][0]["start_offset_expr"], "5.0 mm")
        self.assertEqual(spec["ops"][0]["distance"], "6.0 mm")
        self.assertEqual(spec["ops"][1]["op"], "holes")
        self.assertEqual(spec["ops"][1]["points"], [(10.0, 10.0)])


if __name__ == "__main__":
    unittest.main()

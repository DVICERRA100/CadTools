"""Unit tests for `_cg_render.py` and `cad_parity.py` (sliver filter, Hausdorff, joints, slicing, CoreGraphics)."""

from __future__ import annotations

import inspect
import math
import os
import struct
import sys
import tempfile
import types
import unittest

import _helpers

import _cg_render as cgr
import cad_parity as cp
import cad_sdk


def _write_solid_bmp(path: str, w: int, h: int, bgr: tuple) -> None:
    row = bytes(bgr) * w
    pad = b"\x00" * ((4 - (w * 3) % 4) % 4)
    px = (row + pad) * h
    hdr = struct.pack("<2sIHHI", b"BM", 54 + len(px), 0, 0, 54)
    dib = struct.pack("<IiiHHIIiiII", 40, w, h, 1, 24, 0, len(px), 2835, 2835, 0, 0)
    with open(path, "wb") as f:
        f.write(hdr + dib + px)


class TestCgRenderAndHeatmap(unittest.TestCase):
    def test_stitch_bmp_grid_2x2_and_1x2(self):
        with tempfile.TemporaryDirectory() as td:
            tiles = [os.path.join(td, f"t{i}.bmp") for i in range(4)]
            for p, c in zip(tiles, ((10, 20, 30), (40, 50, 60), (70, 80, 90), (100, 110, 120))):
                _write_solid_bmp(p, 16, 12, c)
            out2x2 = os.path.join(td, "sheet2x2.bmp")
            self.assertEqual(cad_sdk._stitch_bmp_grid(tiles, out2x2, cols=2), (32, 24))
            with open(out2x2, "rb") as f:
                raw = f.read()
            self.assertEqual(raw[:2], b"BM")
            self.assertEqual(struct.unpack_from("<ii", raw, 18), (32, 24))
            self.assertEqual(cad_sdk._stitch_bmp_grid(tiles[:2], os.path.join(td, "sheet1x2.bmp"), cols=2), (32, 12))

    def test_capture_defaults_are_fast_square_jpeg(self):
        sig = inspect.signature(cad_sdk.capture_views)
        self.assertEqual(sig.parameters["fmt"].default, "jpg")
        self.assertEqual((sig.parameters["width"].default, sig.parameters["height"].default), (640, 640))
        sig_cs = inspect.signature(cad_sdk.capture_contact_sheet)
        self.assertEqual(sig_cs.parameters["tile_size"].default, 384)
        self.assertEqual(len(sig_cs.parameters["views"].default), 4)
        sig_lo = inspect.signature(cp.capture_locked_ortho_views)
        self.assertEqual(sig_lo.parameters["tile_size"].default, 320)

    def test_scan_rgba_diff_heatmap_clean_isolated_and_cluster_thresholds(self):
        w, h = 48, 48
        identical = (b"\x00\x00\x00\xff") * (w * h)
        out_rgba, raw_px, cluster_px, max_ch = cgr.scan_rgba_diff_heatmap(identical, w, h)
        self.assertEqual((len(out_rgba), raw_px, cluster_px, max_ch), (w * h * 4, 0, 0, 0))

        # Single isolated noisy pixel (>= threshold) counts as raw_diff_px=1 but cluster_diff_px=0
        iso_buf = bytearray(identical)
        iso_buf[(10 * w + 10) * 4] = 80
        _, raw_iso, clus_iso, max_iso = cgr.scan_rgba_diff_heatmap(bytes(iso_buf), w, h, diff_threshold=24)
        self.assertEqual((raw_iso, clus_iso, max_iso), (1, 0, 80))

        # 3x3 patch above threshold -> all 9 pixels clustered
        patch = bytearray(identical)
        for y in range(20, 23):
            for x in range(20, 23):
                patch[(y * w + x) * 4] = 120
        _, raw_p, clus_p, max_p = cgr.scan_rgba_diff_heatmap(bytes(patch), w, h, diff_threshold=24)
        self.assertEqual((raw_p, clus_p, max_p), (9, 9, 120))

    @unittest.skipUnless(sys.platform == "darwin", "CoreGraphics stitcher & triptych require macOS")
    def test_coregraphics_jpeg_stitch_and_triptych_diff_and_null_dest_safety(self):
        cg_pack = cad_sdk._load_macos_cg()
        self.assertTrue(cg_pack)
        ctypes, cf, cg, iio, CGPoint, CGSize, CGRect, uti_jpg, uti_png, *_ = cg_pack

        def _write_png(path: str, draw_patch: bool = False):
            w, h = 96, 96
            cs = cg.CGColorSpaceCreateDeviceRGB()
            ctx = cg.CGBitmapContextCreate(None, w, h, 8, w * 4, cs, 1)
            cg.CGContextSetRGBFillColor(ctx, 0.85, 0.85, 0.85, 1.0)
            cg.CGContextFillRect(ctx, CGRect(CGPoint(0, 0), CGSize(w, h)))
            cg.CGContextSetRGBFillColor(ctx, 0.2, 0.4, 0.7, 1.0)
            cg.CGContextFillRect(ctx, CGRect(CGPoint(16, 16), CGSize(64, 64)))
            if draw_patch:
                cg.CGContextSetRGBFillColor(ctx, 0.9, 0.1, 0.1, 1.0)
                cg.CGContextFillRect(ctx, CGRect(CGPoint(36, 36), CGSize(20, 20)))
            img = cg.CGBitmapContextCreateImage(ctx)
            pb = os.fsencode(path)
            url = cf.CFURLCreateFromFileSystemRepresentation(None, pb, len(pb), False)
            dest = iio.CGImageDestinationCreateWithURL(url, uti_png, 1, None)
            iio.CGImageDestinationAddImage(dest, img, None)
            iio.CGImageDestinationFinalize(dest)
            cf.CFRelease(dest); cf.CFRelease(url); cg.CGImageRelease(img); cg.CGContextRelease(ctx); cg.CGColorSpaceRelease(cs)

        with tempfile.TemporaryDirectory() as td:
            bmps = [os.path.join(td, f"t{i}.bmp") for i in range(4)]
            for i, p in enumerate(bmps):
                _write_solid_bmp(p, 32, 24, (20 * i, 40 * i, 60 * i))
            out_jpg = os.path.join(td, "sheet.jpg")
            self.assertTrue(cad_sdk._stitch_images_cg(bmps, out_jpg, cols=2, jpeg_quality=85))
            self.assertTrue(os.path.exists(out_jpg))

            p_a, p_b, p_c = os.path.join(td, "a.png"), os.path.join(td, "b.png"), os.path.join(td, "c.png")
            _write_png(p_a, False); _write_png(p_b, False); _write_png(p_c, True)

            r_same = cp.compose_parity_triptych([p_a], [p_b], os.path.join(td, "same.jpg"), views=["iso"])
            self.assertEqual(r_same["total_cluster_diff_px"], 0)

            r_diff = cp.compose_parity_triptych(
                [p_a], [p_c], os.path.join(td, "diff.jpg"),
                xor_defects_mm=[{"severity": "FAIL", "waived": False, "center_mm": [0.0, 0.0, 0.0]}],
                shared_bbox_cm=[-5, -5, -5, 5, 5, 5],
                views=["iso"],
            )
            self.assertGreater(r_diff["total_cluster_diff_px"], 200)

            # Directory out_path triggers CGImageDestinationCreateWithURL -> NULL without crashing
            r_null = cp.compose_parity_triptych([p_a], [p_a], td, views=["iso"])
            self.assertIsNone(r_null["triptych_path"])
            self.assertIn("CGImageDestination", r_null.get("error", ""))


class TestCadParityGeometryEngines(unittest.TestCase):
    def test_dual_metric_sliver_filter_distinguishes_dust_chamfer_fillet_hole(self):
        sliver = cp.classify_xor_lump(0.05, 200.0, [0, 0, 0, 10, 10, 0.0005], kind="EXTRA", face_types={"Nurbs": 2})
        self.assertNotEqual(sliver["severity"], "FAIL")
        self.assertLess(sliver["t_eff_mm"], 0.001)

        chamfer = cp.classify_xor_lump(2.5, 34.14, [0, 0, 0, 20, 0.5, 0.5], kind="EXTRA", face_types={"Plane": 5})
        self.assertEqual((chamfer["severity"], chamfer["category"]), ("FAIL", "missing_or_wrong_chamfer"))

        fillet = cp.classify_xor_lump(1.073, 35.7, [0, 0, 0, 20, 0.5, 0.5], kind="MISSING", face_types={"Cylinder": 1, "Plane": 4})
        self.assertEqual((fillet["severity"], fillet["category"]), ("FAIL", "missing_or_wrong_fillet"))

        hole = cp.classify_xor_lump(70.69, 108.38, [0, 0, 0, 3.0, 3.0, 10.0], kind="EXTRA", face_types={"Cylinder": 1, "Plane": 2})
        self.assertEqual((hole["severity"], hole["category"]), ("FAIL", "missing_hole_or_cutout"))

    def test_shifted_pair_waiver_and_spatial_hash_hausdorff(self):
        defects = [
            {"kind": "MISSING", "severity": "FAIL", "volume_mm3": 12.0, "center_mm": [10.0, 20.0, 0.0]},
            {"kind": "EXTRA", "severity": "FAIL", "volume_mm3": 12.1, "center_mm": [10.5, 20.0, 0.0]},
        ]
        pairs = cp.pair_shifted_defects(defects)
        self.assertEqual(len(pairs), 1)
        self.assertEqual(pairs[0]["delta_mm"], [0.5, 0.0, 0.0])

        waivers = [{"center_mm": [10.0, 20.0, 0.0], "radius_mm": 1.0, "reason": "Bucket1 fix"}]
        self.assertEqual(cp.is_defect_waived([10.5, 20.0, 0.0], waivers), "Bucket1 fix")
        self.assertIsNone(cp.is_defect_waived([25.0, 20.0, 0.0], waivers))

        self.assertAlmostEqual(
            cp.bidirectional_point_hausdorff_mm(
                [(0.99, 0.5, 0.5), (2.99, 2.99, 2.99)],
                [(3.01, 0.5, 0.5), (2.99, 2.99, 2.99)],
            ),
            2.02,
            places=4,
        )

    def test_one_to_n_body_matching_and_kinematic_joint_flip_logic(self):
        old_r = [{"key": "Root/Big", "body_name": "Big", "is_ref": False, "volume_mm3": 4000000.0, "bbox_mm": [0, 0, 0, 200, 200, 100]}]
        new_r = [
            {"key": "Main:1/Main", "body_name": "Main", "is_ref": False, "volume_mm3": 3998000.0, "bbox_mm": [0, 0, 0, 200, 200, 100]},
            {"key": "Tab:1/Tab", "body_name": "Tab", "is_ref": False, "volume_mm3": 2000.0, "bbox_mm": [10, 10, 0, 30, 30, 5]},
        ]
        grps, uo, un = cp._match_old_to_new_bodies(old_r, new_r)
        self.assertEqual((len(uo), len(un), len(grps), grps[0]["new_indices"]), (0, 0, 1, [0, 1]))

        j_old = {"name": "J1", "motion": "RevoluteJointMotion", "origin_mm": [0, 0, 0], "axis": [0, 0, 1], "limits_deg": {"min": 0.0, "max": 45.0}}
        j_shift = dict(j_old, origin_mm=[0, 0, 15.0])
        j_flip_bad = dict(j_old, axis=[0, 0, -1])
        j_flip_ok = dict(j_old, origin_mm=[0, 0, 10.0], axis=[0, 0, -1], limits_deg={"min": -45.0, "max": 0.0})
        self.assertEqual(cp._compare_kinematic_joint_pair(j_old, j_shift), [])
        self.assertGreaterEqual(len(cp._compare_kinematic_joint_pair(j_old, j_flip_bad)), 1)
        self.assertEqual(cp._compare_kinematic_joint_pair(j_old, j_flip_ok), [])

    def test_sloped_classification_principal_frame_adaptive_slicing_and_svg(self):
        self.assertIsNone(cp.classify_sloped_plane_angle((0.0, 1.0, 0.0), (0.0, 1.0, 0.0)))
        self.assertEqual(cp.classify_sloped_plane_angle((math.cos(math.radians(2.0)), math.sin(math.radians(2.0)), 0.0), (0.0, 1.0, 0.0))["kind"], "draft_wall")
        self.assertEqual(cp.classify_sloped_plane_angle((0.7071, 0.7071, 0.0), (0.0, 1.0, 0.0))["kind"], "chamfer_or_ramp_45")
        self.assertEqual(cp.classify_sloped_plane_angle((math.cos(math.radians(22.5)), math.sin(math.radians(22.5)), 0.0), (0.0, 1.0, 0.0))["kind"], "angled_plane")

        f_snap = cp.detect_principal_frame([((0.0005, 0.9999998, 0.0), 500.0), ((1.0, 0.0, 0.0), 120.0)])
        self.assertEqual((f_snap["primary_axis"], f_snap["secondary_axis"]), ("Y", "X"))

        ang = math.radians(30.0)
        f_obl = cp.detect_principal_frame([((math.sin(ang), math.cos(ang), 0.0), 800.0), ((0.0, 0.0, 1.0), 250.0)])
        u1, u2, u3 = f_obl["u1"], f_obl["u2"], f_obl["u3"]
        self.assertAlmostEqual(cp._v_dot(u1, cp._v_cross(u2, u3)), 1.0, places=5)

        plan = cp._select_adaptive_slice_coords([0.0, 0.1, 0.6, 10.0, 22.0], min_gap_mm=0.4)
        self.assertEqual(len(plan), 3)

        svg = cp.render_slices_svg(
            [{"coord_mm": 5.0, "faces": [{"area_mm2": 100.0, "loops": [{"outer": True, "edges": [
                {"t": "L", "s": [0, 5, 0], "e": [20, 5, 0]},
                {"t": "A", "c": [10, 5, 0], "r": 10, "s": [20, 5, 0], "m": [10, 5, 10], "e": [0, 5, 0]},
                {"t": "N", "s": [0, 5, 0], "e": [5, 5, 5], "pts": [[0, 5, 0], [2, 5, 3], [5, 5, 5]]},
            ]}]}]}],
            bbox_mm=[0, 0, 0, 20, 10, 10],
            frame_or_axis_idx=f_snap,
            title="UnitTestPart",
        )
        self.assertIn("<svg", svg)
        self.assertIn("Y=5.00mm", svg)

    def test_spline_exempt_sketch_rule_and_index_normalization(self):
        def _sk(fc, sp=0, tx=0):
            return types.SimpleNamespace(
                isFullyConstrained=fc,
                sketchCurves=types.SimpleNamespace(sketchFittedSplines=types.SimpleNamespace(count=sp)),
                sketchTexts=types.SimpleNamespace(count=tx),
            )

        self.assertEqual(cp._sketch_is_constrained_or_exempt(_sk(True)), (True, False))
        self.assertEqual(cp._sketch_is_constrained_or_exempt(_sk(False, sp=1)), (True, True))
        self.assertEqual(cp._sketch_is_constrained_or_exempt(_sk(False, tx=1)), (True, True))
        self.assertEqual(cp._sketch_is_constrained_or_exempt(_sk(False, sp=0, tx=0)), (False, False))
        self.assertEqual(cp._normalize_smt_indices([3, 7, 3]), [3, 7])
        self.assertEqual(cp._normalize_str_or_seq("Upper Link"), ["Upper Link"])

    def test_parallel_hausdorff_matches_exact_brute_force(self):
        import math
        import random

        rng = random.Random(123)
        pts_a = [[rng.uniform(0.0, 50.0), rng.uniform(0.0, 50.0), rng.uniform(0.0, 50.0)] for _ in range(250)]
        pts_b = [[p[0] + rng.uniform(-0.8, 0.8), p[1] + rng.uniform(-0.8, 0.8), p[2] + rng.uniform(-0.8, 0.8)] for p in pts_a]
        pts_b[17] = [pts_a[17][0] + 4.25, pts_a[17][1], pts_a[17][2]]

        def _bf(s, d):
            return max(min((p[0]-q[0])**2 + (p[1]-q[1])**2 + (p[2]-q[2])**2 for q in d) for p in s)

        expected = math.sqrt(max(_bf(pts_a, pts_b), _bf(pts_b, pts_a)))
        got = cp.bidirectional_point_hausdorff_mm(pts_a, pts_b)
        self.assertAlmostEqual(got, expected, places=12)


if __name__ == "__main__":
    unittest.main()

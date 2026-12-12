"""Unit tests for `_cg_render.py` and `cad_parity.py` (sliver filter, Hausdorff, joints, slicing, CoreGraphics)."""

from __future__ import annotations

import inspect
import json
import math
import os
import struct
import sys
import tempfile
import types
import unittest
from unittest import mock

import _helpers
import fakes_fusion as ff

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

    def test_hausdorff_surface_refinement_eliminates_seam_false_positives_and_catches_real_defects(self):
        import types
        from unittest import mock

        # Simulated split-edge seam: point (5, 0, 0) lies on the exact same straight edge as (0,0,0)-(10,0,0)
        pts_o = [(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (10.0, 0.0, 0.0)]
        pts_n = [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)]
        raw_h = cp.bidirectional_point_hausdorff_mm(pts_o, pts_n)
        self.assertAlmostEqual(raw_h, 5.0, places=6)

        # Case 1: exact surface check confirms (5,0,0) lies ON the target B-Rep surface (0.0 mm) -> PASS!
        with mock.patch.object(cp, "_min_dist_point_to_bodies_mm", return_value=0.0):
            refined, did_ref, confirmed = cp._refine_hausdorff_against_bodies_mm(raw_h, pts_o, pts_n, ["old"], ["new"], 0.05)
        self.assertTrue(did_ref)
        self.assertEqual(refined, 0.0)
        self.assertEqual(confirmed, [])

        # Case 2: real missing geometry (1.2 mm away from target B-Rep surface) -> still caught with MISSING face_hint!
        class _Pt:
            def __init__(self, x, y, z):
                self.x, self.y, self.z = x, y, z

        class _Coll(list):
            @property
            def count(self):
                return len(self)
            def item(self, i):
                return self[i]

        fake_face = types.SimpleNamespace(
            area=0.45,  # 45 mm^2
            boundingBox=types.SimpleNamespace(minPoint=_Pt(0.4, -0.1, -0.1), maxPoint=_Pt(0.6, 0.1, 0.1)),
            centroid=_Pt(0.5, 0.0, 0.0),
            geometry=types.SimpleNamespace(surfaceType=1, radius=0.15, axis=_Pt(0.0, 0.0, 1.0)),  # Cylinder R=1.5mm
        )
        fake_old_body = types.SimpleNamespace(faces=_Coll([fake_face]))

        with mock.patch.object(cp, "_min_dist_point_to_bodies_mm", return_value=1.2):
            refined_bad, did_ref_bad, confirmed_bad = cp._refine_hausdorff_against_bodies_mm(
                raw_h, pts_o, pts_n, [fake_old_body], ["new"], 0.05
            )
        self.assertTrue(did_ref_bad)
        self.assertAlmostEqual(refined_bad, 1.2, places=6)
        self.assertEqual(len(confirmed_bad), 1)
        self.assertEqual(confirmed_bad[0][2], "MISSING")

        defects = cp._build_hausdorff_face_defects(confirmed_bad, [fake_old_body], [], waived_regions=None)
        self.assertEqual(len(defects), 1)
        self.assertEqual(defects[0]["kind"], "MISSING")
        self.assertAlmostEqual(defects[0]["max_err_mm"], 1.2, places=4)
        self.assertEqual(defects[0]["center_mm"], [5.0, 0.0, 0.0])
        self.assertEqual(defects[0]["face_hint"]["surface_type"], "Cylinder")
        self.assertEqual(defects[0]["face_hint"]["radius_mm"], 1.5)
        self.assertEqual(defects[0]["face_hint"]["axis"], [0.0, 0.0, 1.0])

    def test_convergence_hint_flags_cosmetic_residual_and_ignores_real_errors(self):
        # Bottom (1) scenario: 0.00082% vol, 0.0001 mm CoM, 0.0591 mm fillet-corner Hausdorff -> cosmetic stop!
        hint = cp.classify_convergence_hint(
            verdict="FAIL",
            vol_err_pct=0.00082,
            com_err_mm=0.0001,
            hausdorff_mm=0.0591,
        )
        self.assertIsNotNone(hint)
        self.assertEqual(hint["status"], "COSMETIC_RESIDUAL_ONLY")

        # Real missing feature (0.8% vol or 1.2 mm Hausdorff or unconstrained sketch) -> NOT cosmetic!
        self.assertIsNone(cp.classify_convergence_hint(verdict="FAIL", vol_err_pct=0.8, com_err_mm=0.01, hausdorff_mm=0.06))
        self.assertIsNone(cp.classify_convergence_hint(verdict="FAIL", vol_err_pct=0.001, com_err_mm=0.01, hausdorff_mm=0.45))
        self.assertIsNone(cp.classify_convergence_hint(verdict="FAIL", vol_err_pct=0.001, com_err_mm=0.01, hausdorff_mm=0.06, unconstrained_sketches=["P::SK1"]))

    def test_w2_stitch_tiles_raises_on_missing_and_glyphs_restore_on_camera_error(self):
        from unittest import mock
        import _cg_render as cgr

        with tempfile.TemporaryDirectory() as td:
            missing_tile = os.path.join(td, "missing.png")
            out_path = os.path.join(td, "sheet.jpg")
            with self.assertRaises(RuntimeError) as ctx:
                cgr._stitch_tiles([missing_tile], out_path)
            self.assertIn("MISSING_OR_EMPTY_TILE", str(ctx.exception))

        # capture_locked_ortho_views restores glyphs even if vp.camera = orig_cam throws
        restored = []
        class _BadVP:
            def __init__(self):
                self._cam = types.SimpleNamespace(
                    isSmoothTransition=True, cameraType=0, isFitView=True,
                    target=None, eye=None, upVector=None, viewExtents=1.0,
                )
            @property
            def camera(self):
                return self._cam
            @camera.setter
            def camera(self, val):
                raise RuntimeError("camera setter crashed")
            def saveAsImageFileWithOptions(self, opts):
                pass

        fake_adsk = types.SimpleNamespace(
            core=types.SimpleNamespace(
                Application=types.SimpleNamespace(get=lambda: types.SimpleNamespace(activeViewport=_BadVP())),
                CameraTypes=types.SimpleNamespace(OrthographicCameraType=1),
                Point3D=types.SimpleNamespace(create=lambda x, y, z: (x, y, z)),
                Vector3D=types.SimpleNamespace(create=lambda x, y, z: (x, y, z)),
                SaveImageFileOptions=types.SimpleNamespace(create=lambda p: types.SimpleNamespace(width=0, height=0, isAntiAliased=True)),
            )
        )
        with (
            mock.patch.object(cp, "adsk", fake_adsk),
            mock.patch.object(cp, "_try_temporarily_hide_ui_glyphs", return_value=["glyph_token"]),
            mock.patch.object(cp, "_restore_ui_glyphs", side_effect=lambda x: restored.append(x)),
        ):
            with self.assertRaises(RuntimeError):
                cp.capture_locked_ortho_views(object(), "/tmp/t", [0, 0, 0, 1, 1, 1], views=("iso",), hide_ui_glyphs=True)
        self.assertEqual(restored, [["glyph_token"]])

    def test_w2_verify_cad_parity_xor_cache_hits_and_invalidates_on_live_change(self):
        from unittest import mock
        with tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"fake-smt-payload")

            packet = {
                "meta": {"creation_id": "dirty-cid-1", "up_axis": [0, 0, 1]},
                "smt_path": smt_path,
                "custom_bodies": [{
                    "key": "Plate:1::Body1", "component": "Plate", "body_name": "Body1",
                    "volume_mm3": 1000.0, "area_mm2": 600.0,
                    "bbox_mm": [0, 0, 0, 10, 10, 10], "com_mm": [5, 5, 5],
                    "material": "Aluminum 6061",
                }],
                "cots_manifest": [],
                "hidden_orphans": [],
                "threads": [],
                "neighbor_clearances": [],
                "coaxial_stacks": [],
                "kinematic_joints": [],
            }
            live_vol = [1000.0]
            def _make_precollected():
                rec = {
                    "key": "Plate:1::Body1", "component": "Plate", "body_name": "Body1",
                    "volume_mm3": live_vol[0], "area_mm2": 600.0,
                    "bbox_mm": [0, 0, 0, 10, 10, 10], "com_mm": [5, 5, 5],
                    "material": "Aluminum 6061",
                }
                return {"live_parity_tuple": ([(object(), rec)], [], [], [])}

            clean_design = types.SimpleNamespace(
                parentDocument=types.SimpleNamespace(creationId="clean-cid-1", name="CleanDoc"),
                rootComponent=types.SimpleNamespace(occurrences=types.SimpleNamespace(count=0)),
            )
            fake_tb = types.SimpleNamespace(volume=1.0)
            fake_cmp = {
                "status": "PASS", "parity_method": "asm_xor", "missing_vol_mm3": 0.0,
                "extra_vol_mm3": 0.0, "sliver_noise_mm3": 0.0, "hausdorff_mm": 0.001,
                "unwaived_defects": 0, "waived_defects": 0, "shifted_pairs": 0,
                "defects": [], "reasons": [],
            }
            fake_adsk = types.SimpleNamespace(
                fusion=types.SimpleNamespace(TemporaryBRepManager=types.SimpleNamespace(get=lambda: object())),
                core=types.SimpleNamespace(Application=types.SimpleNamespace(get=lambda: object())),
            )
            with (
                mock.patch.object(cp, "adsk", fake_adsk),
                mock.patch.object(cp, "_load_smt_bodies_cached", return_value=[fake_tb]),
                mock.patch.object(cp, "_compare_body_group_xor", return_value=dict(fake_cmp)) as m_xor,
                mock.patch.object(cp, "_extract_thread_metadata", return_value=[]),
                mock.patch.object(cp, "_extract_coaxial_stacks", return_value=[]),
                mock.patch.object(cp, "_extract_kinematic_joints", return_value=[]),
                mock.patch.object(cp, "compute_clean_fingerprint", return_value="fp-1"),
            ):
                r1 = cp.verify_cad_parity(clean_design, packet, precollected=_make_precollected())
                self.assertEqual(m_xor.call_count, 1)
                self.assertEqual(r1["layers"]["1_brep_xor_hausdorff"]["xor_cache_hits"], 0)
                self.assertEqual(r1["layers"]["1_brep_xor_hausdorff"]["xor_cache_misses"], 1)

                r2 = cp.verify_cad_parity(clean_design, packet, precollected=_make_precollected())
                self.assertEqual(m_xor.call_count, 1)
                self.assertEqual(r2["layers"]["1_brep_xor_hausdorff"]["xor_cache_hits"], 1)
                self.assertTrue(r2["layers"]["1_brep_xor_hausdorff"]["groups"][0]["xor_cache_hit"])

                live_vol[0] = 1005.0
                r3 = cp.verify_cad_parity(clean_design, packet, precollected=_make_precollected())
                self.assertEqual(m_xor.call_count, 2)
                self.assertEqual(r3["layers"]["1_brep_xor_hausdorff"]["xor_cache_misses"], 1)

    def test_patch_c_xor_problem_faces_vol_corrupt_cache_heal_rog_bust_glyph_restore_and_zero_threshold(self):
        import json
        from unittest import mock
        import _cg_render as cgr

        # 1. _compare_body_group_xor populates problem_faces[].vol_mm3 from classify_xor_lump()'s volume_mm3
        big_lump = types.SimpleNamespace(
            volume=0.25,  # 250 mm^3
            area=2.0,
            boundingBox=types.SimpleNamespace(
                minPoint=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                maxPoint=types.SimpleNamespace(x=1.0, y=1.0, z=0.5),
            ),
            faces=types.SimpleNamespace(count=0, item=lambda i: None),
        )
        def _mk_tb(vol):
            return types.SimpleNamespace(
                volume=vol,
                lumps=types.SimpleNamespace(count=0, item=lambda i: None),
                faces=types.SimpleNamespace(count=0, item=lambda i: None),
                edges=types.SimpleNamespace(count=0, item=lambda i: None),
                boundingBox=types.SimpleNamespace(
                    minPoint=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    maxPoint=types.SimpleNamespace(x=1.0, y=1.0, z=1.0),
                ),
            )
        def _bool_op(target, tool, op):
            if op == 2 and getattr(target, "_is_old", False):
                target.lumps = types.SimpleNamespace(count=1, item=lambda i: big_lump)
                target.volume = 0.25
            return True
        def _copy_tb(b):
            c = _mk_tb(b.volume)
            c._is_old = getattr(b, "_is_old", False)
            return c
        tbm = types.SimpleNamespace(copy=_copy_tb, booleanOperation=_bool_op)
        fake_adsk = types.SimpleNamespace(
            fusion=types.SimpleNamespace(
                BooleanTypes=types.SimpleNamespace(UnionBooleanType=0, DifferenceBooleanType=2),
                TemporaryBRepManager=types.SimpleNamespace(get=lambda: tbm),
            ),
            core=types.SimpleNamespace(Application=types.SimpleNamespace(get=lambda: object())),
        )
        old_tb = _mk_tb(1.0)
        old_tb._is_old = True
        new_tb = _mk_tb(0.75)
        with mock.patch.object(cp, "adsk", fake_adsk):
            cmp_res = cp._compare_body_group_xor(tbm, [old_tb], [new_tb], 1000.0)
        self.assertEqual(cmp_res["status"], "FAIL")
        self.assertEqual(len(cmp_res["problem_faces"]), 1)
        self.assertAlmostEqual(cmp_res["problem_faces"][0]["vol_mm3"], 250.0, places=3)

        # 2. Corrupt .parity_xor_cache.json self-heals on PASS + grp_sig busts on radius_of_gyration_mm change
        with tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"fake-smt-payload")
            cache_path = os.path.join(td, ".parity_xor_cache.json")
            with open(cache_path, "w", encoding="utf-8") as fh:
                fh.write("{corrupt json")

            packet = {
                "meta": {"creation_id": "dirty-cid-2", "up_axis": [0, 0, 1]},
                "smt_path": smt_path,
                "custom_bodies": [{
                    "key": "Plate:1::Body1", "component": "Plate", "body_name": "Body1",
                    "volume_mm3": 1000.0, "area_mm2": 600.0,
                    "bbox_mm": [0, 0, 0, 10, 10, 10], "com_mm": [5, 5, 5],
                    "radius_of_gyration_mm": [3.0, 4.0, 5.0],
                    "material": "Aluminum 6061",
                }],
                "cots_manifest": [], "hidden_orphans": [], "threads": [],
                "neighbor_clearances": [], "coaxial_stacks": [], "kinematic_joints": [],
            }
            live_rog = [[3.0, 4.0, 5.0]]
            live_faces = [6]
            def _make_pre():
                rec = {
                    "key": "Plate:1::Body1", "component": "Plate", "body_name": "Body1",
                    "volume_mm3": 1000.0, "area_mm2": 600.0,
                    "bbox_mm": [0, 0, 0, 10, 10, 10], "com_mm": [5, 5, 5],
                    "radius_of_gyration_mm": list(live_rog[0]),
                    "tier1": {"face_count": live_faces[0], "edge_count": 12},
                    "material": "Aluminum 6061",
                }
                return {"live_parity_tuple": ([(object(), rec)], [], [], [])}

            clean_design = types.SimpleNamespace(
                parentDocument=types.SimpleNamespace(creationId="clean-cid-2", name="CleanDoc"),
                rootComponent=types.SimpleNamespace(occurrences=types.SimpleNamespace(count=0)),
            )
            fake_cmp_pass = {
                "status": "PASS", "parity_method": "asm_xor", "missing_vol_mm3": 0.0,
                "extra_vol_mm3": 0.0, "sliver_noise_mm3": 0.0, "hausdorff_mm": 0.001,
                "unwaived_defects": 0, "waived_defects": 0, "shifted_pairs": 0,
                "defects": [], "reasons": [],
            }
            with (
                mock.patch.object(cp, "adsk", fake_adsk),
                mock.patch.object(cp, "_load_smt_bodies_cached", return_value=[types.SimpleNamespace(volume=1.0)]),
                mock.patch.object(cp, "_compare_body_group_xor", return_value=dict(fake_cmp_pass)) as m_xor,
                mock.patch.object(cp, "_extract_thread_metadata", return_value=[]),
                mock.patch.object(cp, "_extract_coaxial_stacks", return_value=[]),
                mock.patch.object(cp, "_extract_kinematic_joints", return_value=[]),
                mock.patch.object(cp, "compute_clean_fingerprint", return_value="fp-2"),
            ):
                r1 = cp.verify_cad_parity(clean_design, packet, precollected=_make_pre())
                self.assertEqual(r1["verdict"], "PASS")
                self.assertEqual(m_xor.call_count, 1)
                # Corrupt cache file must have been overwritten with valid schema=1 JSON!
                with open(cache_path, "r", encoding="utf-8") as fh:
                    healed = json.load(fh)
                self.assertEqual(healed.get("schema"), 1)
                self.assertEqual(len(healed.get("entries") or {}), 1)

                # Same rog & topology -> cache hit
                r2 = cp.verify_cad_parity(clean_design, packet, precollected=_make_pre())
                self.assertEqual(m_xor.call_count, 1)
                self.assertEqual(r2["layers"]["1_brep_xor_hausdorff"]["xor_cache_hits"], 1)

                # Rotated feature changing radius_of_gyration_mm (identical vol/area/bbox/com) -> cache miss!
                live_rog[0] = [4.0, 3.0, 5.0]
                r3 = cp.verify_cad_parity(clean_design, packet, precollected=_make_pre())
                self.assertEqual(m_xor.call_count, 2)
                self.assertEqual(r3["layers"]["1_brep_xor_hausdorff"]["xor_cache_misses"], 1)

        # 3. capture_locked_ortho_views restores glyphs if _inspect_ui_glyph_state raises
        restored = []
        cam_obj = types.SimpleNamespace(isSmoothTransition=True)
        fake_vp = types.SimpleNamespace(camera=cam_obj)
        fake_adsk_cam = types.SimpleNamespace(
            core=types.SimpleNamespace(
                Application=types.SimpleNamespace(get=lambda: types.SimpleNamespace(activeViewport=fake_vp)),
            )
        )
        with (
            mock.patch.object(cp, "adsk", fake_adsk_cam),
            mock.patch.object(cp, "_try_temporarily_hide_ui_glyphs", return_value=["glyph_tok"]),
            mock.patch.object(cp, "_inspect_ui_glyph_state", side_effect=RuntimeError("glyph inspect boom")),
            mock.patch.object(cp, "_restore_ui_glyphs", side_effect=lambda x: restored.append(x)),
        ):
            with self.assertRaises(RuntimeError):
                cp.capture_locked_ortho_views(
                    object(), "/tmp/t", [0, 0, 0, 1, 1, 1],
                    views=("iso",), hide_ui_glyphs=True, glyph_report={},
                )
        self.assertEqual(restored, [["glyph_tok"]])

        # 4. scan_rgba_diff_heatmap(..., diff_threshold=0) does NOT skip zero rows
        w, h = 8, 4
        zero_opaque = b"\x00\x00\x00\xff" * (w * h)
        _, raw0, cluster0, max0 = cgr.scan_rgba_diff_heatmap(zero_opaque, w, h, diff_threshold=0)
        self.assertEqual(raw0, w * h)
        self.assertEqual(cluster0, (w - 2) * (h - 2))
        self.assertEqual(max0, 0)
        _, raw1, cluster1, _ = cgr.scan_rgba_diff_heatmap(zero_opaque, w, h, diff_threshold=1)
        self.assertEqual(raw1, 0)
        self.assertEqual(cluster1, 0)

    def test_extract_forensic_packet_flags_suspected_local_fasteners(self):
        fake_adsk = ff.build_fake_adsk()

        def _export_smt(bodies, p):
            with open(p, "wb") as _ef:
                _ef.write(b"smt")
            return True

        tbm = types.SimpleNamespace(
            copy=lambda b: types.SimpleNamespace(volume=b.volume),
            exportToFile=_export_smt,
        )
        fake_adsk.fusion.TemporaryBRepManager = types.SimpleNamespace(get=lambda: tbm)

        b_plate = types.SimpleNamespace(name="Body1", volume=10.0, entityToken="bt_plate")
        b_screw = types.SimpleNamespace(name="Body1", volume=0.08, entityToken="bt_screw")
        b_root_nut = types.SimpleNamespace(name="M3_Hex_Nut", volume=0.04, entityToken="bt_nut")
        rec_plate = {
            "key": "Motor_Mount:1/Body1", "component": "Motor_Mount", "body_name": "Body1",
            "volume_mm3": 10000.0, "bbox_mm": [0, 0, 0, 50, 50, 4], "com_mm": [25, 25, 2],
            "is_visible": True, "is_ref": False, "is_root_body": False, "material": "Aluminum 6061",
        }
        rec_screw = {
            "key": "M3_SHCS_12mm:1/Body1", "component": "M3_SHCS_12mm", "body_name": "Body1",
            "volume_mm3": 80.0, "bbox_mm": [10, 10, 0, 15.5, 15.5, 15], "com_mm": [12.75, 12.75, 7.5],
            "is_visible": True, "is_ref": False, "is_root_body": False, "material": "Steel",
        }
        rec_nut = {
            "key": "Root/M3_Hex_Nut", "component": "Root", "body_name": "M3_Hex_Nut",
            "volume_mm3": 40.0, "bbox_mm": [10, 10, -3, 15.5, 15.5, 0], "com_mm": [12.75, 12.75, -1.5],
            "is_visible": True, "is_ref": False, "is_root_body": True, "material": "Steel",
        }

        doc = types.SimpleNamespace(name="DirtyAssy", creationId="dirty-cid-f", dataFile=None)
        dirty_design = types.SimpleNamespace(
            parentDocument=doc,
            rootComponent=types.SimpleNamespace(occurrences=ff.FakeCollection([])),
        )
        import audit_design as _ad_mod
        with tempfile.TemporaryDirectory() as td:
            with (
                ff.patch_adsk([cp], fake_adsk),
                mock.patch.object(_ad_mod, "audit", return_value={
                    "verdict": "PASS", "interferences": [], "fastener_crash_interferences": [],
                    "unhealthy_features": [], "sliver_or_surface_bodies": [],
                }),
                mock.patch.object(_ad_mod, "classify_cleanup_triage", return_value={"recommended_mode": "mode2_remaster"}),
                mock.patch.object(cp, "_collect_live_custom_and_cots", return_value=(
                    [(b_plate, rec_plate), (b_screw, rec_screw), (b_root_nut, rec_nut)], [], [], [],
                )),
                mock.patch.object(cp, "_extract_thread_metadata", return_value=[]),
                mock.patch.object(cp, "_extract_kinematic_joints", return_value=[]),
                mock.patch.object(cp, "_extract_neighbor_clearances", return_value=[]),
                mock.patch.object(cp, "_extract_coaxial_stacks", return_value=[]),
                mock.patch.object(cp, "_detect_special_features", return_value=[]),
                mock.patch.object(cp, "_extract_parts_intent_and_counts", side_effect=lambda d, parts, *a: ({p["part_id"]: {} for p in parts}, {})),
            ):
                summary = cp.extract_forensic_packet(dirty_design, out_dir=td, include_locked_pngs=False, up_axis=(0, 0, 1))

            with open(summary["spec_packet_path"], "r", encoding="utf-8") as fh:
                pkt = json.load(fh)

        flagged = {e["component"] + "/" + e["body_name"] for e in summary["suspected_local_fasteners"]}
        self.assertEqual(flagged, {"M3_SHCS_12mm/Body1", "Root/M3_Hex_Nut"})
        self.assertEqual(pkt["triage"]["suspected_local_fasteners"], summary["suspected_local_fasteners"])
        by_comp = {p["component"] + "/" + p["body_name"]: p for p in pkt["parts"]}
        self.assertTrue(by_comp["M3_SHCS_12mm/Body1"].get("suspected_local_fastener"))
        self.assertTrue(by_comp["Root/M3_Hex_Nut"].get("suspected_local_fastener"))
        self.assertNotIn("suspected_local_fastener", by_comp["Motor_Mount/Body1"])

    def test_verify_cad_parity_local_fastener_upgrade_requires_spatial_linked_cots_backing(self):
        fake_adsk = ff.build_fake_adsk()
        tbm = types.SimpleNamespace(copy=lambda b: b)
        fake_adsk.fusion.TemporaryBRepManager = types.SimpleNamespace(get=lambda: tbm)
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

        with tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "base.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"smt")

            old_plate = {
                "key": "Plate:1::Body1", "component": "Plate", "body_name": "Body1",
                "volume_mm3": 1000.0, "area_mm2": 600.0, "smt_copy_volume_mm3": 1000.0,
                "bbox_mm": [0, 0, 0, 10, 10, 10], "com_mm": [5, 5, 5],
                "radius_of_gyration_mm": [3.0, 4.0, 5.0],
                "tier1": {"face_count": 6, "edge_count": 12},
                "material": "Aluminum 6061", "is_visible": True,
            }
            old_screw = {
                "key": "M3_SHCS_10:1::Body1", "component": "M3_SHCS_10", "body_name": "Body1",
                "volume_mm3": 80.0, "area_mm2": 140.0, "smt_copy_volume_mm3": 80.0,
                "bbox_mm": [20, 20, 0, 25.5, 25.5, 13], "com_mm": [22.75, 22.75, 6.5],
                "radius_of_gyration_mm": [1.5, 1.5, 3.8],
                "tier1": {"face_count": 8, "edge_count": 16},
                "material": "Steel", "is_visible": True,
            }
            packet = {
                "meta": {"creation_id": "dirty-cid-u", "up_axis": [0, 0, 1]},
                "smt_path": smt_path,
                "custom_bodies": [old_plate, old_screw],
                "hidden_orphans": [], "cots_manifest": [], "threads": [],
                "kinematic_joints": [], "neighbor_clearances": [], "coaxial_stacks": [],
            }
            clean_design = types.SimpleNamespace(
                parentDocument=types.SimpleNamespace(creationId="clean-cid-u", name="CleanDoc"),
                rootComponent=types.SimpleNamespace(occurrences=types.SimpleNamespace(count=0)),
            )
            fake_cmp_pass = {
                "status": "PASS", "parity_method": "asm_xor", "missing_vol_mm3": 0.0,
                "extra_vol_mm3": 0.0, "sliver_noise_mm3": 0.0, "hausdorff_mm": 0.001,
                "unwaived_defects": 0, "waived_defects": 0, "shifted_pairs": 0,
                "defects": [], "reasons": [],
            }

            def _run_with_cots(new_cots, replacements):
                pre = {"live_parity_tuple": ([(object(), dict(old_plate))], [], [], new_cots)}
                with (
                    mock.patch.object(cp, "adsk", fake_adsk),
                    mock.patch.object(cp, "_load_smt_bodies_cached", return_value=[
                        types.SimpleNamespace(volume=1.0),
                        types.SimpleNamespace(volume=0.08),
                    ]),
                    mock.patch.object(cp, "_compare_body_group_xor", return_value=dict(fake_cmp_pass)),
                    mock.patch.object(cp, "_extract_thread_metadata", return_value=[]),
                    mock.patch.object(cp, "_extract_coaxial_stacks", return_value=[]),
                    mock.patch.object(cp, "_extract_kinematic_joints", return_value=[]),
                    mock.patch.object(cp, "compute_clean_fingerprint", return_value="fp-u"),
                ):
                    return cp.verify_cad_parity(
                        clean_design, packet, precollected=pre, approved_cots_replacements=replacements,
                    )

            # 1. Spatially backed linked COTS at the same pose -> PASS + upgraded_local_fasteners recorded
            linked_at_pose = {
                "occurrence": "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 10:1",
                "component": "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 10",
                "is_linked": True, "is_visible": True,
                "data_file": {"data_file_id": "urn:std:m3x10", "name": "DIN 912 M3x10"},
                "bbox_mm": [20.2, 20.1, 0.0, 25.7, 25.6, 13.0],
                "transform2_cm": ident,
            }
            rep_ok = _run_with_cots([linked_at_pose], [{"old": "M3_SHCS_10", "new": "urn:std:m3x10"}])
            self.assertEqual(rep_ok["verdict"], "PASS", rep_ok.get("reasons"))
            self.assertEqual(len(rep_ok["upgraded_local_fasteners"]), 1)
            self.assertEqual(rep_ok["upgraded_local_fasteners"][0]["old_component"], "M3_SHCS_10")
            self.assertEqual(rep_ok["upgraded_local_fasteners"][0]["data_file_id"], "urn:std:m3x10")

            # 2. Linked COTS far away (> 5 mm) -> Layer 1 missing_body STILL FAILS
            linked_far = dict(linked_at_pose, bbox_mm=[120, 120, 0, 125.5, 125.5, 13])
            rep_far = _run_with_cots([linked_far], [{"old": "M3_SHCS_10", "new": "urn:std:m3x10"}])
            self.assertEqual(rep_far["verdict"], "FAIL")
            self.assertEqual(rep_far["upgraded_local_fasteners"], [])
            l1_fails = rep_far["layers"]["1_brep_xor_hausdorff"]["failures"]
            self.assertTrue(any(f.get("kind") == "missing_body" and f.get("old_key") == "M3_SHCS_10:1::Body1" for f in l1_fails))

            # 3. Unlinked local COTS at the same pose -> NOT accepted as upgrade, Layer 1 STILL FAILS
            unlinked_at_pose = dict(linked_at_pose, is_linked=False)
            rep_unlinked = _run_with_cots([unlinked_at_pose], [{"old": "M3_SHCS_10", "new": "urn:std:m3x10"}])
            self.assertEqual(rep_unlinked["verdict"], "FAIL")
            self.assertEqual(rep_unlinked["upgraded_local_fasteners"], [])


if __name__ == "__main__":
    unittest.main()

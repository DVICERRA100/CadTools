"""
Pure-Python unit tests for the Principal-Engineer Fusion CAD toolchain:
  1. Fail-closed AST PreToolUse hook (`~/.cursor/hooks/fusion-cad-guard.py` + `hooks.json`)
  2. `cad_sdk.validate_brief()` contract validation
  3. `audit_design` 3-Bucket interference classifier, hardware-leaf regex, bbox prefilter,
     and concise-report compaction with structured `remediation` fields.

Run with either:
    python3 -m unittest discover -s ~/.cursor/skills/fusion-senior-cad/tests -v
    pytest ~/.cursor/skills/fusion-senior-cad/tests
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import types
import unittest

SCRIPTS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scripts"))
_LOCAL_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
_REPO_HOOK = os.path.join(_LOCAL_ROOT, "hooks", "fusion-cad-guard.py")
_REPO_HOOKS_JSON = os.path.join(_LOCAL_ROOT, "hooks.json")
HOOK_PATH = _REPO_HOOK if os.path.exists(_REPO_HOOK) else os.path.expanduser("~/.cursor/hooks/fusion-cad-guard.py")
HOOKS_JSON = _REPO_HOOKS_JSON if os.path.exists(_REPO_HOOKS_JSON) else os.path.expanduser("~/.cursor/hooks.json")

if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import audit_design
import cad_sdk


def _run_hook(payload: dict) -> dict:
    proc = subprocess.run(
        [HOOK_PATH],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        check=False,
    )
    assert proc.returncode == 0, f"Hook exited {proc.returncode}: {proc.stderr}"
    return json.loads(proc.stdout)


def _mcp_payload(script: str, read_only: bool = False, tool_name: str = "MCP:fusion_mcp_execute") -> dict:
    return {
        "tool_name": tool_name,
        "tool_input": {
            "featureType": "script",
            "object": {"readOnly": read_only, "script": script},
        },
    }


class TestFusionCadGuardHook(unittest.TestCase):
    def test_hooks_json_fail_closed_schema(self):
        with open(HOOKS_JSON, encoding="utf-8") as f:
            cfg = json.load(f)
        self.assertEqual(cfg["version"], 1)
        entries = cfg["hooks"]["preToolUse"]
        self.assertTrue(any(e.get("failClosed") is True and "fusion_mcp_execute" in e.get("matcher", "") for e in entries))

    def test_non_fusion_tool_allowed(self):
        self.assertEqual(_run_hook({"tool_name": "Shell", "tool_input": {"command": "ls"}})["permission"], "allow")

    def test_readonly_script_bypasses_mutation_guards(self):
        script = "pt.isFixed = True\ncomp.features.offsetFacesFeatures.add(i)\nadsk.core.ValueInput.createByReal(1.0)\n"
        self.assertEqual(_run_hook(_mcp_payload(script, read_only=True))["permission"], "allow")

    def test_clean_sdk_script_with_banned_names_in_comments_allowed(self):
        script = (
            "import cad_sdk as sdk\n"
            "# Never call ValueInput.createByReal or offsetFacesFeatures.add or isFixed = True\n"
            "def run(_context):\n"
            "    doc = sdk.assert_active_document('id-1')\n"
            "    sdk.apply_fillet(comp, edges, '2 mm', name='FL_Corner')\n"
            "    sdk.project_and_offset(sk, face, 'wall_t', (0, 0, 0))\n"
            "    sdk.finish_sketch(sk)\n"
        )
        res = _run_hook(_mcp_payload(script, read_only=False))
        self.assertEqual(res["permission"], "allow", res)

    def test_sdk_stage_context_manager_satisfies_active_doc_guard(self):
        script = (
            "import cad_sdk as sdk\n"
            "def run(_context):\n"
            "    with sdk.stage('cid-42') as (doc, design, root):\n"
            "        sdk.create_component(root, 'Bracket')\n"
        )
        res = _run_hook(_mcp_payload(script, read_only=False))
        self.assertEqual(res["permission"], "allow", res)

    def test_banned_patterns_denied_with_actionable_fix(self):
        cases = [
            ("isFixed", "def run(_):\n    sdk.assert_active_document('id')\n    pt.isFixed = True\n", "finish_sketch"),
            ("offsetFaces", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.offsetFacesFeatures.add(i)\n", "add_interlocking_lip"),
            ("deleteFace", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.deleteFaceFeatures.add(i)\n", "ALLOW_COTS_DEFEATURE"),
            ("snapshots", "def run(_):\n    sdk.assert_active_document('id')\n    design.snapshots.add()\n", "add_as_built_joint"),
            ("copyPasteBodies", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.copyPasteBodies.add(b)\n", "instance_component"),
            ("filletFeatures", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.filletFeatures.add(i)\n", "apply_fillet"),
            ("addRuleFillet", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.filletFeatures.addRuleFillet(i)\n", "apply_rule_fillet"),
            ("addFullRoundFillet", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.filletFeatures.addFullRoundFillet(i)\n", "apply_fillet"),
            ("chamferFeatures", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.chamferFeatures.add(i)\n", "apply_chamfer"),
            ("sketch.offset", "def run(_):\n    sdk.assert_active_document('id')\n    sk.offset(curves, pt, 0.2)\n", "project_and_offset"),
            ("createByReal", "def run(_):\n    sdk.assert_active_document('id')\n    v = adsk.core.ValueInput.createByReal(0.5)\n", "createByString"),
            ("unsanctioned save", "def run(_):\n    sdk.assert_active_document('id')\n    doc.save('msg')\n", "USER_APPROVED_SAVE"),
            ("missing assert_active_document", "def run(_):\n    sdk.create_component(root, 'A')\n", "assert_active_document"),
            ("syntax error", "def run(_:\n    pass\n", "SyntaxError"),
        ]
        for label, code, expect_hint in cases:
            with self.subTest(label=label):
                res = _run_hook(_mcp_payload(code, read_only=False))
                self.assertEqual(res["permission"], "deny", f"{label} was not denied: {res}")
                self.assertIn(expect_hint, res["agent_message"])

    def test_explicit_escape_hatches_allowed(self):
        for tag, body in [
            ("# STAGE_0_SETUP", "def run(_):\n    pass\n"),
            ("# ALLOW_COTS_DEFEATURE", "def run(_):\n    sdk.assert_active_document('id')\n    c.features.deleteFaceFeatures.add(i)\n"),
            ("# ALLOW_RAW_REAL", "def run(_):\n    sdk.assert_active_document('id')\n    adsk.core.ValueInput.createByReal(3.0)\n"),
            ("# USER_APPROVED_SAVE", "def run(_):\n    sdk.assert_active_document('id')\n    doc.save('ok')\n"),
        ]:
            with self.subTest(tag=tag):
                res = _run_hook(_mcp_payload(f"{tag}\n{body}", read_only=False))
                self.assertEqual(res["permission"], "allow", res)

    def test_document_save_close_requires_ask_while_open_allowed(self):
        for op, expected in (("save", "ask"), ("close", "ask"), ("open", "allow")):
            with self.subTest(op=op):
                payload = {
                    "tool_name": "MCP:fusion_mcp_execute",
                    "tool_input": {"featureType": "document", "object": {"operation": op}},
                }
                res = _run_hook(payload)
                self.assertEqual(res["permission"], expected, res)


class TestCadSdkBriefValidation(unittest.TestCase):
    def _valid_brief(self):
        return {
            "up_axis": [0, 1, 0],
            "architecture": "hybrid",
            "parts": {
                "Upper_Link": {"process": "fdm", "material": "PA6-CF", "primary_axis": [0, 1, 0]},
                "Motor_Plate": {"process": "cnc", "material": "Al 6061", "primary_axis": [0, 0, 1], "tool_radius_mm": 1.5875},
            },
        }

    def test_valid_brief_passes(self):
        b = self._valid_brief()
        self.assertEqual(cad_sdk.validate_brief(b), b)

    def test_invalid_architecture_raises(self):
        b = self._valid_brief()
        b["architecture"] = "freehand"
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.validate_brief(b)

    def test_missing_primary_axis_for_fdm_raises(self):
        b = self._valid_brief()
        del b["parts"]["Upper_Link"]["primary_axis"]
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.validate_brief(b)

    def test_invalid_process_raises(self):
        b = self._valid_brief()
        b["parts"]["Upper_Link"]["process"] = "magic_forge"
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.validate_brief(b)

    def test_empty_parts_raises(self):
        b = self._valid_brief()
        b["parts"] = {}
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.validate_brief(b)


class TestAuditDesignPureLogic(unittest.TestCase):
    def test_hardware_leaf_excludes_structural_nouns(self):
        self.assertTrue(audit_design._is_hardware_leaf("Hexagon Socket Head Cap Screw DIN 912 - M3x14", "Body1"))
        self.assertTrue(audit_design._is_hardware_leaf("M3 Heat-Set Insert", "Body1"))
        self.assertTrue(audit_design._is_hardware_leaf("POM Bushings", "Body2"))
        # Structural housings/mounts mentioning bearing/screw/bushing must NOT be hidden as intended fits!
        self.assertFalse(audit_design._is_hardware_leaf("Bearing Housing", "Body1"))
        self.assertFalse(audit_design._is_hardware_leaf("M3 Screw Mount Bracket", "Body1"))
        self.assertFalse(audit_design._is_hardware_leaf("Bushing Carrier Plate", "Body1"))

    def test_bboxes_overlap(self):
        self.assertTrue(audit_design._bboxes_overlap((0, 0, 0, 1, 1, 1), (0.9, 0, 0, 2, 1, 1)))
        self.assertFalse(audit_design._bboxes_overlap((0, 0, 0, 1, 1, 1), (1.5, 0, 0, 2.5, 1, 1)))

    def test_three_bucket_interference_classifier(self):
        part_a = {"path": "Leg Link/Body1", "top": "Leg Link:1", "is_hw_leaf": False, "vol_mm3": 50000.0}
        part_b = {"path": "Moteus PCB/Body3", "top": "Moteus:1", "is_hw_leaf": False, "vol_mm3": 80.0}
        screw = {"path": "DIN 912 M3x14/Body1", "top": "M3x14:1", "is_hw_leaf": True, "vol_mm3": 157.0}

        # Bucket 1: solid <-> solid = hard interference
        bucket, _ = audit_design.classify_interference_pair(part_a, part_b, 13.5)
        self.assertEqual(bucket, "interferences")

        # Bucket 2: buried screw (67.3 mm³ / 157 mm³ = 42.9%) = fastener crash!
        bucket, entry = audit_design.classify_interference_pair(part_a, screw, 67.3)
        self.assertEqual(bucket, "fastener_crash_interferences")
        self.assertGreater(entry["overlap_frac"], 0.25)

        # Bucket 3: small annular thread overlap (3.2 mm³ / 157 mm³ = 2%) = intended fit candidate
        bucket, _ = audit_design.classify_interference_pair(part_a, screw, 3.2)
        self.assertEqual(bucket, "intended_fit_candidates")

        # Internal same top-level occurrence
        part_a2 = dict(part_a, path="Leg Link/Body2")
        bucket, _ = audit_design.classify_interference_pair(part_a, part_a2, 5.0)
        self.assertEqual(bucket, "internal_subassembly_overlaps")

    def test_concise_report_compacts_large_payload_preserving_remediation(self):
        big = {
            "verdict": "FAIL",
            "document": "TestAsm",
            "creation_id": "cid-1",
            "saved_to_project": True,
            "design_type": "Parametric",
            "units": "mm",
            "design_brief_declared": False,
            "component_count": 12,
            "top_level_occurrences": [{"name": f"Occ{i}"} for i in range(50)],
            "rule1_root_bodies": 0,
            "timeline_count": 120,
            "timeline_leaf_count": 180,
            "timeline_groups": 6,
            "user_parameters": [{"name": f"p{i}", "expr": "1 mm"} for i in range(40)],
            "checked_interference_bodies": 144,
            "kinematic_joints": [],
            "failures": [{"check_id": "solid_interferences", "measured": 1, "limit": 0, "remediation": "Fix sketch."}],
            "fail_reasons": ["1 cross-component solid interference(s)."],
            "warnings": ["No DesignBrief"],
            "interferences": [{"body1": "A", "body2": "B", "volume_mm3": 12.0}],
            "fastener_crash_interferences": [],
            "unhealthy_features": [],
            "banned_features": [],
            "snapshots": [],
            "floating_occurrences": [f"Float{i}" for i in range(30)],
            "hidden_occurrences": [],
            "hidden_custom_bodies": [],
            "sliver_or_surface_bodies": [],
            "custom_materials_mass": [],
            "intended_fit_candidates": [{"body1": f"S{i}", "body2": "H", "volume_mm3": 1.0} for i in range(35)],
            "custom_scope": {
                "sketches_total": 40,
                "fully_constrained": 38,
                "fixed_sketch_entities": [],
                "unconstrained_sketches": [f"Sk{i}" for i in range(25)],
                "default_named": [{"name": f"Extrude{i}"} for i in range(200)],
                "sketch_placement": {"BRepFace": 30, "OriginPlane": 5, "ConstructionPlane": 5, "Other": 0},
                "offset_planes_per_comp": {},
            },
        }
        concise = audit_design.build_concise_report(big)
        self.assertEqual(concise["response_format"], "concise")
        self.assertEqual(concise["failures"][0]["remediation"], "Fix sketch.")
        self.assertEqual(len(concise["interferences"]), 1)
        self.assertLessEqual(len(concise["floating_occurrences_sample"]), 10)
        self.assertLessEqual(len(concise["intended_fit_candidates_sample"]), 8)
        self.assertLess(len(json.dumps(concise)), len(json.dumps(big)))


class TestShape2DComposer(unittest.TestCase):
    def test_outer_bitangents_geometry_exactness(self):
        # Unequal circles: verify tangent lines are strictly perpendicular to radii at tangent points
        c1, r1 = (0.0, 0.0), 15.0
        c2, r2 = (60.0, 20.0), 8.0
        bt = cad_sdk.compute_outer_bitangents(c1, r1, c2, r2)
        self.assertIsNotNone(bt)
        p1p, p2p, p1n, p2n = bt
        for pa, pb in ((p1p, p2p), (p1n, p2n)):
            # Distance from c1 to pa == r1, c2 to pb == r2
            self.assertAlmostEqual(((pa[0] - c1[0]) ** 2 + (pa[1] - c1[1]) ** 2) ** 0.5, r1, places=5)
            self.assertAlmostEqual(((pb[0] - c2[0]) ** 2 + (pb[1] - c2[1]) ** 2) ** 0.5, r2, places=5)
            # Tangent line vector dot radial vector == 0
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
        # Bore centers excluded
        self.assertFalse(dogleg.contains(0.0, 0.0, params))
        self.assertFalse(dogleg.contains(110.0, 0.0, params))
        # Hub annular walls included
        self.assertTrue(dogleg.contains(10.0, 0.0, params))
        self.assertTrue(dogleg.contains(117.0, 0.0, params))
        # Dogleg elbow & arm midpoints included
        self.assertTrue(dogleg.contains(55.0, 22.0, params))
        self.assertTrue(dogleg.contains(27.5, 11.0, params))
        # Concave underside void below dogleg excluded
        self.assertFalse(dogleg.contains(55.0, -5.0, params))

    def test_closed_triangular_flange_and_quarter_circle_cutouts(self):
        flange = (
            cad_sdk.Rect(0, 0, 60, 60)
            - cad_sdk.Circle(30, 30, 12)
            - cad_sdk.Circle(-30, 30, 12)
            - cad_sdk.Circle(30, -30, 12)
            - cad_sdk.Circle(-30, -30, 12)
            - cad_sdk.Circle(0, 0, 10)
        )
        self.assertFalse(flange.contains(0, 0))      # Center bore removed
        self.assertFalse(flange.contains(28, 28))    # Quarter-circle corner relief removed
        self.assertTrue(flange.contains(20, 0))      # Solid body kept
        self.assertTrue(flange.contains(0, 20))      # Solid body kept

        tri = cad_sdk.TangentHull([(0, 0, 6), (40, 0, 6), (20, 34, 6)], closed=True)
        self.assertTrue(tri.contains(20, 12))        # Interior of closed 3-hub hull included

    def test_interior_point_sampler_handles_annular_ring_and_c_shape(self):
        # Annular square ring: centroid (0,0) lies INSIDE the hole, NOT inside the ring!
        outer = [(-20, -20), (20, -20), (20, 20), (-20, 20)]
        hole = [(-12, -12), (12, -12), (12, 12), (-12, 12)]
        px, py = cad_sdk.find_interior_point_in_rings(outer, [hole], centroid_hint=(0.0, 0.0))
        self.assertTrue(cad_sdk.shape2d.point_in_polygon(px, py, outer) if hasattr(cad_sdk, "shape2d") else True)
        import shape2d
        self.assertTrue(shape2d.point_in_polygon(px, py, outer))
        self.assertFalse(shape2d.point_in_polygon(px, py, hole))

        # Concave C-shape whose centroid falls in the empty bay
        c_ring = [(0, 0), (30, 0), (30, 6), (6, 6), (6, 24), (30, 24), (30, 30), (0, 30)]
        cx, cy = shape2d.find_interior_point_in_rings(c_ring, (), centroid_hint=(20.0, 15.0))
        self.assertTrue(shape2d.point_in_polygon(cx, cy, c_ring))

    def test_svg_preview_renders_valid_svg(self):
        shape = cad_sdk.Slot(0, 0, 50, 0, 10) - cad_sdk.Circle(0, 0, 4) - cad_sdk.Circle(50, 0, 4)
        svg = cad_sdk.render_svg(shape, grid_res=40)
        self.assertTrue(svg.startswith("<svg "))
        self.assertIn("</svg>", svg)
        self.assertIn("BBox:", svg)


class TestFastCaptureHelpers(unittest.TestCase):
    def _write_solid_bmp(self, path: str, w: int, h: int, bgr: tuple):
        import struct
        row = bytes(bgr) * w
        pad = b"\x00" * ((4 - (w * 3) % 4) % 4)
        px = (row + pad) * h
        hdr = struct.pack("<2sIHHI", b"BM", 54 + len(px), 0, 0, 54)
        dib = struct.pack("<IiiHHIIiiII", 40, w, h, 1, 24, 0, len(px), 2835, 2835, 0, 0)
        with open(path, "wb") as f:
            f.write(hdr + dib + px)

    def test_stitch_bmp_grid_2x2_and_1x2(self):
        import struct, tempfile
        with tempfile.TemporaryDirectory() as td:
            tiles = [os.path.join(td, f"t{i}.bmp") for i in range(4)]
            colors = [(10, 20, 30), (40, 50, 60), (70, 80, 90), (100, 110, 120)]
            for p, c in zip(tiles, colors):
                self._write_solid_bmp(p, 16, 12, c)

            out2x2 = os.path.join(td, "sheet2x2.bmp")
            w, h = cad_sdk._stitch_bmp_grid(tiles, out2x2, cols=2)
            self.assertEqual((w, h), (32, 24))
            with open(out2x2, "rb") as f:
                raw = f.read()
            self.assertEqual(raw[:2], b"BM")
            self.assertEqual(struct.unpack_from("<ii", raw, 18), (32, 24))

            out1x2 = os.path.join(td, "sheet1x2.bmp")
            w2, h2 = cad_sdk._stitch_bmp_grid(tiles[:2], out1x2, cols=2)
            self.assertEqual((w2, h2), (32, 12))

    def test_capture_defaults_are_fast_square_jpeg(self):
        import inspect
        sig = inspect.signature(cad_sdk.capture_views)
        self.assertEqual(sig.parameters["fmt"].default, "jpg")
        self.assertEqual(sig.parameters["width"].default, 640)
        self.assertEqual(sig.parameters["height"].default, 640)
        self.assertIn("views", sig.parameters)

        sig_cs = inspect.signature(cad_sdk.capture_contact_sheet)
        self.assertEqual(sig_cs.parameters["tile_size"].default, 480)
        self.assertEqual(len(sig_cs.parameters["views"].default), 4)

    def test_coregraphics_in_process_jpeg_stitch(self):
        if sys.platform != "darwin":
            self.skipTest("macOS CoreGraphics stitcher test")
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            bmps = [os.path.join(td, f"t{i}.bmp") for i in range(4)]
            for i, p in enumerate(bmps):
                self._write_solid_bmp(p, 32, 24, (20 * i, 40 * i, 60 * i))
            out_jpg = os.path.join(td, "sheet.jpg")
            ok = cad_sdk._stitch_images_cg(bmps, out_jpg, cols=2, jpeg_quality=85)
            self.assertTrue(ok)
            self.assertTrue(os.path.exists(out_jpg))
            with open(out_jpg, "rb") as f:
                hdr = f.read(3)
            self.assertEqual(hdr[:2], b"\xff\xd8")  # Valid JPEG SOI marker


class TestRound2SpeedAndCorrectness(unittest.TestCase):
    def test_assign_material_str_normalization(self):
        self.assertEqual(cad_sdk._normalize_material_names("PA6-CF"), ["PA6-CF"])
        self.assertEqual(cad_sdk._normalize_material_names(["PA6-CF", "Nylon"]), ["PA6-CF", "Nylon"])

    def test_shape2d_bake_matches_unbaked_contains(self):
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

    def test_zero_intra_top_batching_covers_all_cross_top_pairs(self):
        # Simulate 1 custom housing wrapping a 60-body COTS PCB + 4 screws
        records = [
            {"top": "Housing:1", "bbox": (0, 0, 0, 10, 10, 10), "is_custom": True},
        ]
        for k in range(60):
            # 60 tiny SMD parts inside the PCB, all overlapping Housing and many overlapping each other
            x = 1.0 + (k % 10) * 0.5
            y = 1.0 + (k // 10) * 0.5
            records.append({"top": "PCB:1", "bbox": (x, y, 2.0, x + 0.8, y + 0.8, 3.0), "is_custom": False})
        for s in range(4):
            records.append({"top": f"Screw_{s}:1", "bbox": (0.5 + s, 0.5, 0.0, 1.0 + s, 1.0, 2.0), "is_custom": False})

        pairs = audit_design._find_cross_top_pairs(records)
        self.assertGreater(len(pairs), 60)
        # No pair has same top
        for i, j in pairs:
            self.assertNotEqual(records[i]["top"], records[j]["top"])

        batches = audit_design._pack_zero_intra_top_batches(records, pairs)
        # Invariant 1: ZERO batches contain two bodies from the same `top` (0 intra-PCB checks!)
        for batch in batches:
            tops = [records[idx]["top"] for idx in batch]
            self.assertEqual(len(tops), len(set(tops)), f"Duplicate top in batch: {tops}")
        # Invariant 2: EVERY cross-top candidate pair is covered by at least one batch
        covered = set()
        for batch in batches:
            bset = set(batch)
            for i, j in pairs:
                if i in bset and j in bset:
                    covered.add((min(i, j), max(i, j)))
        expected = {(min(i, j), max(i, j)) for i, j in pairs}
        self.assertEqual(covered, expected)

    def test_lazy_volume_and_fit_diagnostics_in_classifier(self):
        class _FakeBody:
            volume = 0.157  # cm³ == 157 mm³

        part_a = {"path": "Mount/Body1", "top": "Mount:1", "is_hw_leaf": False, "vol_mm3": 37000.0, "bbox": (0, 0, 0, 7, 3, 7)}
        screw = {"path": "DIN 912 M3x12/Body1", "top": "M3:1", "is_hw_leaf": True, "vol_mm3": None, "body": _FakeBody(), "bbox": (0, 0, 0, 0.55, 1.2, 0.55)}
        bucket, entry = audit_design.classify_interference_pair(part_a, screw, 3.2)
        self.assertEqual(bucket, "intended_fit_candidates")
        self.assertEqual(screw["vol_mm3"], 157.0)  # Lazily populated and cached
        self.assertIn("overlap_frac", entry)
        self.assertEqual(entry["hw_bbox_mm"], [5.5, 12.0, 5.5])

    def test_reference_signature_card_matches_cad_sdk(self):
        import inspect, re
        import cad_parity
        ref_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "reference.md"))
        with open(ref_path, encoding="utf-8") as f:
            text = f.read()
        # Extract Section 2 python signature block
        m = re.search(r"## 2\. Exact `cad_sdk`.*?```python\n(.*?)```", text, re.S)
        self.assertIsNotNone(m, "Missing Section 2 typed signature card in reference.md")
        block = m.group(1)
        mods = {"sdk": cad_sdk, "cad_parity": cad_parity, "audit_design": audit_design}
        checked = 0
        for line in block.splitlines():
            code = line.split("#", 1)[0].strip()
            if not code:
                continue
            for call_m in re.finditer(r"\b(sdk|cad_parity|audit_design)\.([A-Za-z_]\w*)\(", code):
                mod_name, name = call_m.group(1), call_m.group(2)
                mod = mods[mod_name]
                self.assertTrue(hasattr(mod, name), f"reference.md documents missing {mod_name}.{name}")
                fn = getattr(mod, name)
                checked += 1
                # Balanced-paren extraction (handles nested tuple defaults like up_axis=(0,1,0))
                start = call_m.end()
                depth = 1
                pos = start
                while pos < len(code) and depth > 0:
                    if code[pos] == "(":
                        depth += 1
                    elif code[pos] == ")":
                        depth -= 1
                    pos += 1
                raw_args = code[start:pos - 1].strip()
                if "..." in raw_args or "[" in raw_args:
                    continue
                sig_params = list(inspect.signature(fn).parameters.keys())
                doc_args = []
                d2 = 0
                cur = []
                for ch in raw_args:
                    if ch in "([{":
                        d2 += 1
                    elif ch in ")]}":
                        d2 -= 1
                    elif ch == "," and d2 == 0:
                        doc_args.append("".join(cur).strip())
                        cur = []
                        continue
                    cur.append(ch)
                if cur and "".join(cur).strip():
                    doc_args.append("".join(cur).strip())
                doc_names = [a.split("=", 1)[0].strip() for a in doc_args if a]
                for dn in doc_names:
                    self.assertIn(dn, sig_params, f"reference.md arg `{dn}` not in {mod_name}.{name}({sig_params})")
        self.assertGreaterEqual(checked, 48)

    def test_cad_sdk_has_no_unbound_shape2d_globals(self):
        """PEP 562 module __getattr__ does not intercept internal LOAD_GLOBAL inside cad_sdk.py."""
        import ast
        sdk_path = os.path.join(SCRIPTS_DIR, "cad_sdk.py")
        with open(sdk_path, encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=sdk_path)
        lazy_names = set(cad_sdk._SHAPE2D_EXPORTS) | set(cad_sdk._PARITY_EXPORTS)
        defined_top = set()
        for node in tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                defined_top.add(node.name)
            elif isinstance(node, ast.Assign):
                for t in node.targets:
                    if isinstance(t, ast.Name):
                        defined_top.add(t.id)
        # Check every ast.Name(ctx=Load) in all function bodies against lazy_names
        unbound = []
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef):
                local_assigned = {a.arg for a in node.args.args + node.args.kwonlyargs}
                for sub in ast.walk(node):
                    if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Store):
                        local_assigned.add(sub.id)
                    elif isinstance(sub, ast.ImportFrom):
                        for al in sub.names:
                            local_assigned.add(al.asname or al.name)
                for sub in ast.walk(node):
                    if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Load):
                        if sub.id in lazy_names and sub.id not in local_assigned and sub.id not in defined_top:
                            unbound.append((node.name, sub.lineno, sub.id))
        self.assertEqual(unbound, [], f"Unbound lazy shape2d global(s) inside cad_sdk.py: {unbound}")

    def test_hook_stage_context_manager_strictness(self):
        # Valid: `with sdk.stage("cid"):`
        res_ok = _run_hook(_mcp_payload(
            "import cad_sdk as sdk\nwith sdk.stage('cid-123'):\n    comp.features.extrudeFeatures.add(inp)\n"
        ))
        self.assertEqual(res_ok["permission"], "allow", res_ok)

        # Valid: `from cad_sdk import stage` + `with stage("cid"):`
        res_from = _run_hook(_mcp_payload(
            "from cad_sdk import stage\nwith stage('cid-123'):\n    comp.features.extrudeFeatures.add(inp)\n"
        ))
        self.assertEqual(res_from["permission"], "allow", res_from)

        # Invalid: unrecognized receiver `foo.stage(...)`
        res_bad_recv = _run_hook(_mcp_payload(
            "import cad_sdk as sdk\nwith foo.stage('cid-123'):\n    comp.features.extrudeFeatures.add(inp)\n"
        ))
        self.assertEqual(res_bad_recv["permission"], "deny", res_bad_recv)

        # Invalid: bare `sdk.stage('cid')` not inside a `with` statement
        res_no_with = _run_hook(_mcp_payload(
            "import cad_sdk as sdk\nsdk.stage('cid-123')\ncomp.features.extrudeFeatures.add(inp)\n"
        ))
        self.assertEqual(res_no_with["permission"], "deny", res_no_with)

        # Invalid: `with sdk.stage():` with 0 args
        res_no_arg = _run_hook(_mcp_payload(
            "import cad_sdk as sdk\nwith sdk.stage():\n    comp.features.extrudeFeatures.add(inp)\n"
        ))
        self.assertEqual(res_no_arg["permission"], "deny", res_no_arg)

    def test_brief_clearances_unresolved_trips_violation(self):
        import types
        class _EmptyList:
            count = 0
        class _FakeRoot:
            occurrences = _EmptyList()
            allOccurrences = _EmptyList()
            bRepBodies = _EmptyList()

        fake_adsk = types.SimpleNamespace(
            core=types.SimpleNamespace(
                Application=types.SimpleNamespace(
                    get=lambda: types.SimpleNamespace(measureManager=object())
                )
            )
        )
        orig_adsk = audit_design.adsk
        audit_design.adsk = fake_adsk
        try:
            brief = {"clearances": [{"a": "NonExistent:1", "b": "AlsoMissing:1", "min_mm": 0.5}]}
            results, violations = audit_design._evaluate_brief_clearances(_FakeRoot(), brief)
            self.assertEqual(len(results), 1)
            self.assertEqual(results[0]["status"], "UNRESOLVED")
            self.assertEqual(len(violations), 1)
            self.assertEqual(violations[0]["status"], "UNRESOLVED")
        finally:
            audit_design.adsk = orig_adsk

    def test_ensure_user_params_checks_modify_parameters_return(self):
        import types
        class _FakeParam:
            def __init__(self, name, expr):
                self.name = name
                self.expression = expr

        class _FakeUserParams:
            def __init__(self):
                self._d = {"Wall_T": _FakeParam("Wall_T", "2.0 mm")}
            def itemByName(self, n):
                return self._d.get(n)

        class _FakeDesign:
            userParameters = _FakeUserParams()
            def modifyParameters(self, params, vals):
                return False

        fake_adsk = types.SimpleNamespace(
            core=types.SimpleNamespace(
                ValueInput=types.SimpleNamespace(createByString=lambda s: s)
            )
        )
        orig_adsk = cad_sdk.adsk
        cad_sdk.adsk = fake_adsk
        try:
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.ensure_user_params(_FakeDesign(), {"Wall_T": ("3.0 mm", "mm", "")})
        finally:
            cad_sdk.adsk = orig_adsk

    def test_safe_group_timeline_blocks_expanded_group_overlap_and_collapses(self):
        class _FakeGrp:
            def __init__(self, name):
                self.name = name
                self.isCollapsed = False

        class _FakeItem:
            def __init__(self, name, is_group=False, parent_group=None):
                self.name = name
                self.isGroup = is_group
                self.parentGroup = parent_group

        class _FakeGroups:
            def __init__(self):
                self.created = []
            def add(self, s, e):
                g = _FakeGrp("")
                self.created.append((s, e, g))
                return g

        class _FakeTL:
            def __init__(self, items):
                self._items = items
                self.markerPosition = len(items)
                self.timelineGroups = _FakeGroups()
            def item(self, i):
                return self._items[i]

        # 1. Expanded group child (parentGroup != None) MUST raise SequenceViolationError
        existing = _FakeGrp("GRP_01_Existing")
        tl_overlap = _FakeTL([
            _FakeItem("F1", parent_group=existing),
            _FakeItem("F2", parent_group=existing),
        ])
        with self.assertRaises(cad_sdk.SequenceViolationError):
            cad_sdk.safe_group_timeline(tl_overlap, 0, 1, "GRP_DUP")

        # 2. Clean ungrouped range succeeds and auto-collapses by default
        tl_clean = _FakeTL([_FakeItem("Sk1"), _FakeItem("Ex1"), _FakeItem("Fl1")])
        g = cad_sdk.safe_group_timeline(tl_clean, 0, 2, "GRP_02_Part")
        self.assertEqual(g.name, "GRP_02_Part")
        self.assertTrue(g.isCollapsed)


class TestCleanupAndParityStack(unittest.TestCase):
    @staticmethod
    def _load_guard():
        import importlib.util
        spec = importlib.util.spec_from_file_location("fusion_cad_guard_mod", HOOK_PATH)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    def test_hook_blocks_short_var_save_and_close_allows_non_doc_receivers(self):
        guard = self._load_guard()
        bad_save = """
import cad_sdk as sdk
def run(_):
    with sdk.stage("cid-1"):
        d.save("oops")
        src.close(False)
"""
        viols = guard.lint_fusion_script(bad_save)
        msgs = " ".join(v["msg"] for v in viols)
        self.assertIn("Document `save()`", msgs)
        self.assertIn("Document `close()`", msgs)

        ok_file_img = """
import cad_sdk as sdk
def run(_):
    with sdk.stage("cid-1"):
        img.save("/tmp/out.png")
        f.close()
"""
        self.assertEqual(guard.lint_fusion_script(ok_file_img), [])

    def test_hook_cleanup_stage_and_anti_cheat_bans(self):
        guard = self._load_guard()
        # cleanup_stage requires >= 2 args
        one_arg = """
import cad_sdk as sdk
def run(_):
    with sdk.cleanup_stage("clean-only"):
        pass
"""
        self.assertTrue(any("assert_active_document" in v["msg"] for v in guard.lint_fusion_script(one_arg)))

        two_args_ok = """
import cad_sdk as sdk
def run(_):
    with sdk.cleanup_stage("clean-cid", "dirty-cid"):
        pass
"""
        self.assertEqual(guard.lint_fusion_script(two_args_ok), [])

        cheat_script = """
import cad_sdk as sdk
def run(_):
    with sdk.cleanup_stage("clean-cid", "dirty-cid"):
        tbm = adsk.fusion.TemporaryBRepManager.get()
        bf = comp.features.baseFeatures.add()
        app.importManager.importToTarget(opts, root)
"""
        viols = guard.lint_fusion_script(cheat_script)
        joined = " ".join(v["msg"] for v in viols)
        self.assertIn("baseFeatures", joined)
        self.assertIn("TemporaryBRepManager", joined)
        self.assertIn("importToTarget", joined)

        waived_script = "# ALLOW_BASE_FEATURE_FALLBACK\n# ALLOW_LOCAL_COTS_IMPORT\n" + cheat_script
        self.assertEqual(guard.lint_fusion_script(waived_script), [])

    def test_triage_classifier_clean_surgical_and_clean_sheet(self):
        base = {
            "design_type": "Parametric",
            "imported_history_groups": {},
            "snapshots": [],
            "move_or_copy_features": [],
            "duplicate_timeline_groups": [],
            "non_parametric_base_features": [],
            "rule1_root_bodies": 0,
            "top_level_occurrences": [{"name": "A:1"}],
            "banned_features": [],
            "unhealthy_features": [],
            "floating_occurrences": [],
            "interferences": [],
            "fastener_crash_interferences": [],
            "ungrouped_timeline_items": [],
            "hidden_occurrences": [],
            "hidden_custom_bodies": [],
            "sliver_or_surface_bodies": [],
            "user_parameters": [{"name": "wall_t"}],
            "timeline_leaf_count": 12,
            "custom_scope": {"sketches_total": 4, "unconstrained_sketches": [], "fixed_sketch_entities": [], "default_named": []},
            "failures": [],
        }
        self.assertEqual(audit_design.classify_cleanup_triage(base)["verdict"], "CLEAN")

        # Localized issue -> SURGICAL_REWRITE
        surg = dict(base)
        surg["ungrouped_timeline_items"] = [{"name": "Extrude1"}]
        surg["floating_occurrences"] = ["Cover:1"]
        self.assertEqual(audit_design.classify_cleanup_triage(surg)["verdict"], "SURGICAL_REWRITE")

        # Hard triggers -> CLEAN_SHEET_REMASTER
        for mut in (
            {"design_type": "Direct"},
            {"imported_history_groups": {"Motor": 30}},
            {"snapshots": [{"name": "Snap1"}]},
            {"non_parametric_base_features": [{"name": "BaseFeature1"}]},
            {"duplicate_timeline_groups": [{"kind": "duplicate_group_name", "name": "GRP_01"}]},
            {"rule1_root_bodies": 2},
        ):
            dirty = dict(base)
            dirty.update(mut)
            tr = audit_design.classify_cleanup_triage(dirty)
            self.assertEqual(tr["verdict"], "CLEAN_SHEET_REMASTER", f"Expected CLEAN_SHEET_REMASTER for {mut}")
            self.assertTrue(len(tr["hard_triggers"]) >= 1)

    def test_expanded_timeline_group_child_resolved_by_iter_timeline(self):
        class _G:
            name = "ImportedMotor"
        class _Item:
            isGroup = False
            parentGroup = _G()
        class _TL:
            count = 1
            def item(self, i):
                return _Item()
        rows = list(audit_design._iter_timeline(_TL()))
        self.assertEqual(rows[0][2], "ImportedMotor")

    def test_parity_dual_metric_sliver_filter_catches_chamfer_fillet_ignores_kernel_dust(self):
        import cad_parity as cp

        # 1. 0.5 µm ASM kernel sliver over 100 mm² -> t_eff ~ 0.0005 mm -> SLIVER_WARN (never FAIL!)
        sliver = cp.classify_xor_lump(0.05, 200.0, [0, 0, 0, 10, 10, 0.0005], kind="EXTRA", face_types={"Nurbs": 2})
        self.assertNotEqual(sliver["severity"], "FAIL")
        self.assertLess(sliver["t_eff_mm"], 0.001)

        # 2. 0.5 mm chamfer along 20 mm edge (V = 2.5 mm³, A = 34.14 mm², t_eff = 0.146 mm) -> HARD FAIL!
        chamfer = cp.classify_xor_lump(2.5, 34.14, [0, 0, 0, 20, 0.5, 0.5], kind="EXTRA", face_types={"Plane": 5})
        self.assertEqual(chamfer["severity"], "FAIL")
        self.assertEqual(chamfer["category"], "missing_or_wrong_chamfer")
        self.assertAlmostEqual(chamfer["t_eff_mm"], 0.14646, places=3)

        # 3. R0.5 mm fillet along 20 mm edge (V = 1.073 mm³, A = 35.7 mm², t_eff = 0.060 mm) -> HARD FAIL!
        fillet = cp.classify_xor_lump(1.073, 35.7, [0, 0, 0, 20, 0.5, 0.5], kind="MISSING", face_types={"Cylinder": 1, "Plane": 4})
        self.assertEqual(fillet["severity"], "FAIL")
        self.assertEqual(fillet["category"], "missing_or_wrong_fillet")

        # 4. Missing Ø3.0 x 10 mm bolt hole -> HARD FAIL (missing_hole_or_cutout)!
        hole = cp.classify_xor_lump(70.69, 108.38, [0, 0, 0, 3.0, 3.0, 10.0], kind="EXTRA", face_types={"Cylinder": 1, "Plane": 2})
        self.assertEqual(hole["severity"], "FAIL")
        self.assertEqual(hole["category"], "missing_hole_or_cutout")

    def test_parity_shifted_pair_waiver_hausdorff_and_matrix_delta(self):
        import cad_parity as cp

        # Equal-volume MISSING + EXTRA pair -> shifted_feature with exact delta_mm
        defects = [
            {"kind": "MISSING", "severity": "FAIL", "volume_mm3": 12.0, "center_mm": [10.0, 20.0, 0.0]},
            {"kind": "EXTRA", "severity": "FAIL", "volume_mm3": 12.1, "center_mm": [10.5, 20.0, 0.0]},
        ]
        pairs = cp.pair_shifted_defects(defects)
        self.assertEqual(len(pairs), 1)
        self.assertEqual(pairs[0]["delta_mm"], [0.5, 0.0, 0.0])
        self.assertEqual(defects[0]["category"], "shifted_feature")

        # Waiver sphere check
        waivers = [{"center_mm": [10.0, 20.0, 0.0], "radius_mm": 1.0, "reason": "Bucket1 fix"}]
        self.assertEqual(cp.is_defect_waived([10.5, 20.0, 0.0], waivers), "Bucket1 fix")
        self.assertIsNone(cp.is_defect_waived([25.0, 20.0, 0.0], waivers))

        # Exact bidirectional Hausdorff
        pts_a = [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 10.0, 0.0)]
        pts_b = [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 10.35, 0.0)]
        self.assertAlmostEqual(cp.bidirectional_point_hausdorff_mm(pts_a, pts_a), 0.0, places=6)
        self.assertAlmostEqual(cp.bidirectional_point_hausdorff_mm(pts_a, pts_b), 0.35, places=4)

        # 4x4 matrix pose delta (0.5 mm X translation + 2.0 deg Z rotation)
        import math
        c, s = math.cos(math.radians(2.0)), math.sin(math.radians(2.0))
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        moved = [c, -s, 0, 0.05, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        t_mm, r_deg = cp._matrix_delta(ident, moved)
        self.assertAlmostEqual(t_mm, 0.5, places=4)
        self.assertAlmostEqual(r_deg, 2.0, places=4)

    def test_save_new_clean_document_isolation_and_dead_param_signature(self):
        class _Doc:
            def __init__(self, cid, data_file=None):
                self.creationId = cid
                self.dataFile = data_file
                self.name = "CleanDoc"
                self.saved = False
            def saveAs(self, *args):
                self.saved = True
                return True

        class _FakeFolder:
            def __init__(self, names=()):
                self.dataFiles = self
                self._names = list(names)
                self.count = len(self._names)
            def item(self, i):
                return type("DF", (), {"name": self._names[i]})()

        # Refuses Dirty doc
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_Doc("dirty-1"), "Clean", _FakeFolder(), "dirty-1")
        # Refuses already-saved doc
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_Doc("clean-1", data_file=object()), "Clean", _FakeFolder(), "dirty-1")
        # Refuses None folder
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_Doc("clean-1"), "Clean", None, "dirty-1")
        # Refuses filename collision in folder (case-insensitive)
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_Doc("clean-1"), "my clean", _FakeFolder(["My Clean"]), "dirty-1")
        # Allows brand-new unsaved clean doc in non-colliding folder
        fresh = _Doc("clean-1", data_file=None)
        self.assertTrue(cad_sdk.save_new_clean_document(fresh, "My Clean", _FakeFolder(["Other"]), "dirty-1"))
        self.assertTrue(fresh.saved)

        # Geometric sensitivity delta detector (catches unchanged AND allows internal hole shift via CoM!)
        s0 = (1000.0, (0.0, 0.0, 0.0, 10.0, 10.0, 10.0), (("A/B", 1000.0, (0, 0, 0, 10, 10, 10), (5.0, 5.0, 5.0)),))
        s_hole_shifted = (1000.0, (0.0, 0.0, 0.0, 10.0, 10.0, 10.0), (("A/B", 1000.0, (0, 0, 0, 10, 10, 10), (5.2, 5.0, 5.0)),))
        self.assertFalse(cad_sdk._signature_delta_exceeds(s0, s0))
        self.assertTrue(cad_sdk._signature_delta_exceeds(s0, s_hole_shifted))
        self.assertTrue(cad_sdk._signature_delta_exceeds(s0, (1005.0, (0.0, 0.0, 0.0, 10.0, 10.0, 10.0), ())))

    def test_adversarial_audit_regression_guards(self):
        import cad_parity as cp
        guard = self._load_guard()

        # 1. Six AST bypasses MUST ALL be blocked!
        bypass_cases = [
            ("spoof_assert", "def run(_):\n    foo.assert_active_document('x')\n"),
            ("alias_baseFeatures", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        bf = comp.features.baseFeatures\n        bf.add()\n"),
            ("import_tbm_alias", "from adsk.fusion import TemporaryBRepManager as T\nimport cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        T.get()\n"),
            ("tainted_non_doc_var", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        out = app.activeDocument\n        out.save('boom')\n"),
            ("ungated_save_new_clean", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        sdk.save_new_clean_document(doc, 'x', fld, 'd')\n"),
            ("kwarg_sketch_offset", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        sk.offset(curves=c, directionPoint=pt, offset=0.2)\n"),
            ("four_arg_sketch_offset", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        sk.offset(curves, pt, 0.2, True)\n"),
            ("stage_as_f_save", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c') as (f, d, r):\n        f.save('boom')\n"),
            ("assert_doc_to_f_save", "import cad_sdk as sdk\ndef run(_):\n    f = sdk.assert_active_document('c')\n    f.save('boom')\n"),
            ("tuple_unpack_doc_save", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        a, f = 1, app.activeDocument\n        f.save('boom')\n"),
            ("import_save_new_clean_alias", "from cad_sdk import save_new_clean_document as snc\nimport cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        snc(doc, 'x', fld, 'd')\n"),
            ("alias_import_to_target", "import cad_sdk as sdk\ndef run(_):\n    with sdk.stage('c'):\n        fn = app.importManager.importToTarget\n        fn(opts, root)\n"),
        ]
        for label, src in bypass_cases:
            viols = guard.lint_fusion_script(src)
            self.assertTrue(len(viols) >= 1, f"Hook failed to block bypass case '{label}'")

        # Ensure NO false positive on `f = open(f"/tmp/{doc.name}.json", "w"); f.close()`!
        ok_open_f = """
import cad_sdk as sdk
def run(_):
    with sdk.stage('c') as (doc, des, root):
        f = open(f"/tmp/{doc.name}.json", "w")
        f.close()
"""
        self.assertEqual(guard.lint_fusion_script(ok_open_f), [])

        # Layer 7 kinematic joint axis-invariant origin + signed-axis limit flip checks!
        j_old = {"name": "J1", "motion": "RevoluteJointMotion", "origin_mm": [0, 0, 0], "axis": [0, 0, 1], "limits_deg": {"min": 0.0, "max": 45.0}}
        # Same bore shifted +15 mm along axis, same sign -> PASS
        j_shift_along = {"name": "J1", "motion": "RevoluteJointMotion", "origin_mm": [0, 0, 15.0], "axis": [0, 0, 1], "limits_deg": {"min": 0.0, "max": 45.0}}
        self.assertEqual(cp._compare_kinematic_joint_pair(j_old, j_shift_along), [])
        # Flipped axis with unflipped limits -> MUST FAIL!
        j_flip_bad = {"name": "J1", "motion": "RevoluteJointMotion", "origin_mm": [0, 0, 0], "axis": [0, 0, -1], "limits_deg": {"min": 0.0, "max": 45.0}}
        self.assertTrue(len(cp._compare_kinematic_joint_pair(j_old, j_flip_bad)) >= 1)
        # Flipped axis with properly negated/swapped limits (-45..0) -> PASS!
        j_flip_ok = {"name": "J1", "motion": "RevoluteJointMotion", "origin_mm": [0, 0, 10.0], "axis": [0, 0, -1], "limits_deg": {"min": -45.0, "max": 0.0}}
        self.assertEqual(cp._compare_kinematic_joint_pair(j_old, j_flip_ok), [])

        # Native document saveAs must prompt "ask"
        res_saveas = _run_hook({
            "tool_name": "fusion_mcp_execute",
            "tool_input": {"featureType": "document", "object": {"operation": "saveAs"}},
        })
        self.assertEqual(res_saveas.get("permission"), "ask")

        # 2. Exact spatial-hash Hausdorff nearest-neighbor across shells (must return 2.0200, not 4.0497!)
        h_val = cp.bidirectional_point_hausdorff_mm(
            [(0.99, 0.5, 0.5), (2.99, 2.99, 2.99)],
            [(3.01, 0.5, 0.5), (2.99, 2.99, 2.99)],
        )
        self.assertAlmostEqual(h_val, 2.02, places=4)

        # 3. Small 1:N split tab inside large housing MUST match via containment ratio!
        old_r = [{"key": "Root/Big", "body_name": "Big", "is_ref": False, "volume_mm3": 4000000.0, "bbox_mm": [0, 0, 0, 200, 200, 100]}]
        new_r = [
            {"key": "Main:1/Main", "body_name": "Main", "is_ref": False, "volume_mm3": 3998000.0, "bbox_mm": [0, 0, 0, 200, 200, 100]},
            {"key": "Tab:1/Tab", "body_name": "Tab", "is_ref": False, "volume_mm3": 2000.0, "bbox_mm": [10, 10, 0, 30, 30, 5]},
        ]
        grps, uo, un = cp._match_old_to_new_bodies(old_r, new_r)
        self.assertEqual(len(uo), 0)
        self.assertEqual(len(un), 0)
        self.assertEqual(len(grps), 1)
        self.assertEqual(grps[0]["new_indices"], [0, 1])

        # 4. Small local COTS import (<25 leaves, <3 groups) -> SURGICAL_REWRITE (not forced CLEAN_SHEET)
        base_clean = {
            "design_type": "Parametric",
            "imported_history_groups": {"SmallBracket": 6},
            "snapshots": [], "move_or_copy_features": [], "duplicate_timeline_groups": [],
            "non_parametric_base_features": [], "rule1_root_bodies": 0,
            "top_level_occurrences": [{"name": "A:1"}], "banned_features": [],
            "unhealthy_features": [], "floating_occurrences": [], "interferences": [],
            "fastener_crash_interferences": [], "ungrouped_timeline_items": [],
            "hidden_occurrences": [], "hidden_custom_bodies": [], "sliver_or_surface_bodies": [],
            "user_parameters": [{"name": "w"}], "timeline_leaf_count": 10,
            "custom_scope": {"sketches_total": 3, "unconstrained_sketches": [], "fixed_sketch_entities": [], "default_named": []},
            "failures": [],
        }
        self.assertEqual(audit_design.classify_cleanup_triage(base_clean)["verdict"], "SURGICAL_REWRITE")

        # 5. CoreGraphics NULL-handle safety: valid PNGs with directory out_path exercises CGImageDestinationCreateWithURL -> NULL without crashing!
        if sys.platform == "darwin":
            import tempfile
            cg_pack = cad_sdk._load_macos_cg()
            ctypes, cf, cg, iio, CGPoint, CGSize, CGRect, uti_jpg, uti_png, *_ = cg_pack
            with tempfile.TemporaryDirectory() as td:
                p_ok = os.path.join(td, "valid.png")
                cs = cg.CGColorSpaceCreateDeviceRGB()
                ctx = cg.CGBitmapContextCreate(None, 16, 16, 8, 64, cs, 1)
                img = cg.CGBitmapContextCreateImage(ctx)
                url = cf.CFURLCreateFromFileSystemRepresentation(None, os.fsencode(p_ok), len(os.fsencode(p_ok)), False)
                dst = iio.CGImageDestinationCreateWithURL(url, uti_png, 1, None)
                iio.CGImageDestinationAddImage(dst, img, None)
                iio.CGImageDestinationFinalize(dst)
                cf.CFRelease(dst); cf.CFRelease(url); cg.CGImageRelease(img); cg.CGContextRelease(ctx); cg.CGColorSpaceRelease(cs)

                # Passing directory `td` as out_path forces CGImageDestinationCreateWithURL -> NULL!
                r_err = cp.compose_parity_triptych([p_ok], [p_ok], td, views=["iso"])
                self.assertIsNone(r_err["triptych_path"])
                self.assertIn("CGImageDestination", r_err.get("error", ""))

    @unittest.skipUnless(sys.platform == "darwin", "CoreGraphics parity triptych requires macOS")
    def test_coregraphics_parity_triptych_identical_vs_modified(self):
        import tempfile
        import cad_parity as cp

        cg_pack = cad_sdk._load_macos_cg()
        self.assertTrue(cg_pack)
        ctypes, cf, cg, iio, CGPoint, CGSize, CGRect, uti_jpg, uti_png, qual_key, key_cbs, val_cbs = cg_pack

        def _write_test_png(path, draw_patch=False):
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
            cf.CFRelease(dest)
            cf.CFRelease(url)
            cg.CGImageRelease(img)
            cg.CGContextRelease(ctx)
            cg.CGColorSpaceRelease(cs)

        with tempfile.TemporaryDirectory() as td:
            p_a = os.path.join(td, "a.png")
            p_b = os.path.join(td, "b.png")
            p_c = os.path.join(td, "c.png")
            out_same = os.path.join(td, "trip_same.jpg")
            out_diff = os.path.join(td, "trip_diff.jpg")
            _write_test_png(p_a, draw_patch=False)
            _write_test_png(p_b, draw_patch=False)
            _write_test_png(p_c, draw_patch=True)

            r_same = cp.compose_parity_triptych([p_a], [p_b], out_same, views=["iso"])
            self.assertEqual(r_same["total_cluster_diff_px"], 0)
            self.assertTrue(os.path.exists(out_same))

            r_diff = cp.compose_parity_triptych(
                [p_a],
                [p_c],
                out_diff,
                xor_defects_mm=[{"severity": "FAIL", "waived": False, "center_mm": [0.0, 0.0, 0.0]}],
                shared_bbox_cm=[-5, -5, -5, 5, 5, 5],
                views=["iso"],
            )
            self.assertGreater(r_diff["total_cluster_diff_px"], 200)
            self.assertTrue(os.path.exists(out_diff))

    def test_human_legible_timeline_groups_not_misclassified_as_imported_cots(self):
        class _FakeAttr:
            def __init__(self, value):
                self.value = value

        class _FakeAttrs:
            def __init__(self, store=None):
                self._store = dict(store or {})
            def itemByName(self, grp, name):
                v = self._store.get((grp, name))
                return _FakeAttr(v) if v is not None else None

        class _FakeComp:
            def __init__(self, name, role=None):
                self.name = name
                self.attributes = _FakeAttrs({("senior_cad", "component_role"): role} if role else {})

        class _FakeEnt:
            def __init__(self, obj_type, is_ref=False, comp=None):
                self.objectType = obj_type
                self.isReferencedComponent = is_ref
                self.component = comp

        class _FakeItem:
            def __init__(self, name, entity):
                self.name = name
                self.entity = entity

        class _FakeGrp:
            def __init__(self, name, items):
                self.name = name
                self._items = items
                self.count = len(items)
            def item(self, i):
                return self._items[i]

        class _FakeGroups:
            def __init__(self, grps):
                self._grps = grps
                self.count = len(grps)
            def item(self, i):
                return self._grps[i]

        class _FakeTL:
            def __init__(self, grps):
                self.timelineGroups = _FakeGroups(grps)
                self.count = len(grps)

        grps = [
            # 1. Human-legible linked COTS group -> MUST be custom (NOT imported bloat)
            _FakeGrp("Purchased Hardware", [
                _FakeItem("Component Insert MJ5208:1", _FakeEnt("adsk::fusion::Occurrence", is_ref=True, comp=_FakeComp("MJ5208"))),
                _FakeItem("RG_Gearbox", _FakeEnt("adsk::fusion::RigidGroup")),
            ]),
            # 2. Human-legible custom component group -> MUST be custom (even without GRP_ prefix or brief)
            _FakeGrp("Motor Mount", [
                _FakeItem(" Motor Mount:1", _FakeEnt("adsk::fusion::Occurrence", is_ref=False, comp=_FakeComp("Motor Mount"))),
                _FakeItem("SK_MM_Base", _FakeEnt("adsk::fusion::Sketch")),
            ]),
            # 3. Real unlinked local-import COTS group ("Component Insert ..." + isReferencedComponent=False) -> MUST be caught
            _FakeGrp("Vendor_Servo_STEP", [
                _FakeItem("Component Insert Vendor_Servo_STEP:1", _FakeEnt("adsk::fusion::Occurrence", is_ref=False, comp=_FakeComp("Vendor_Servo_STEP"))),
                _FakeItem("BaseFeature1", _FakeEnt("adsk::fusion::BaseFeature")),
            ]),
            # 4. Real version-tagged local import group -> MUST be caught
            _FakeGrp("Bearings_Pack v4", [
                _FakeItem(" Bearings_Pack v4:1", _FakeEnt("adsk::fusion::Occurrence", is_ref=False, comp=_FakeComp("Bearings_Pack v4"))),
                _FakeItem("Ex1", _FakeEnt("adsk::fusion::ExtrudeFeature")),
            ]),
        ]
        tl = _FakeTL(grps)
        imported = audit_design._imported_group_names(tl)
        self.assertNotIn("Purchased Hardware", imported)
        self.assertNotIn("Motor Mount", imported)
        self.assertIn("Vendor_Servo_STEP", imported)
        self.assertIn("Bearings_Pack v4", imported)


class ToolchainHardeningRegressionTests(unittest.TestCase):
    """Offline regression tests covering all 7 audited toolchain hardening invariants."""

    def test_1_sloped_classification_principal_frame_slicing_and_svg(self):
        import cad_parity as cp

        # Sloped/draft bucket thresholds against Y axis
        self.assertIsNone(cp.classify_sloped_plane_angle((0.0, 1.0, 0.0), (0.0, 1.0, 0.0)))
        self.assertIsNone(cp.classify_sloped_plane_angle((1.0, 0.004, 0.0), (0.0, 1.0, 0.0)))  # <= 0.005 vertical
        d05 = cp.classify_sloped_plane_angle((math.cos(math.radians(0.5)), math.sin(math.radians(0.5)), 0.0), (0.0, 1.0, 0.0))
        self.assertEqual(d05["kind"], "draft_wall")
        self.assertAlmostEqual(d05["draft_from_wall_deg"], 0.5, places=1)
        d2 = cp.classify_sloped_plane_angle((math.cos(math.radians(2.0)), math.sin(math.radians(2.0)), 0.0), (0.0, 1.0, 0.0))
        self.assertEqual(d2["kind"], "draft_wall")
        d45 = cp.classify_sloped_plane_angle((0.7071, 0.7071, 0.0), (0.0, 1.0, 0.0))
        self.assertEqual(d45["kind"], "chamfer_or_ramp_45")
        d22 = cp.classify_sloped_plane_angle((math.cos(math.radians(22.5)), math.sin(math.radians(22.5)), 0.0), (0.0, 1.0, 0.0))
        self.assertEqual(d22["kind"], "angled_plane")

        # Orientation-agnostic principal frame: near-canonical snap (<0.1 deg)
        f_snap = cp.detect_principal_frame([
            ((0.0005, 0.9999998, 0.0), 500.0),
            ((1.0, 0.0, 0.0), 120.0),
        ])
        self.assertEqual(f_snap["primary_axis"], "Y")
        self.assertEqual(f_snap["secondary_axis"], "X")
        self.assertEqual(f_snap["u3"], [0.0, 1.0, 0.0])

        # Orientation-agnostic principal frame: 30 deg oblique part stays orthonormal right-handed
        ang = math.radians(30.0)
        f_obl = cp.detect_principal_frame([
            ((math.sin(ang), math.cos(ang), 0.0), 800.0),
            ((0.0, 0.0, 1.0), 250.0),
        ])
        self.assertEqual(f_obl["primary_axis"], "CUSTOM")
        u1, u2, u3 = f_obl["u1"], f_obl["u2"], f_obl["u3"]
        self.assertAlmostEqual(cp._v_dot(u1, u2), 0.0, places=5)
        self.assertAlmostEqual(cp._v_dot(u1, u3), 0.0, places=5)
        self.assertAlmostEqual(cp._v_dot(u2, u3), 0.0, places=5)
        det = cp._v_dot(u1, cp._v_cross(u2, u3))
        self.assertAlmostEqual(det, 1.0, places=5)

        # Adaptive slicing with min_gap_mm=0.4 and thin slabs
        plan = cp._select_adaptive_slice_coords([0.0, 0.1, 0.6, 10.0, 22.0], min_gap_mm=0.4)
        self.assertEqual(len(plan), 3)
        self.assertAlmostEqual(plan[0][0], 0.325, places=2)
        self.assertAlmostEqual(plan[0][1], 0.55, places=2)

        # Pure-Python 2D SVG preview with arc midpoint "m" & NURBS "pts"
        svg = cp.render_slices_svg(
            [{
                "coord_mm": 5.0,
                "faces": [{
                    "area_mm2": 100.0,
                    "loops": [{
                        "outer": True,
                        "edges": [
                            {"t": "L", "s": [0, 5, 0], "e": [20, 5, 0]},
                            {"t": "A", "c": [10, 5, 0], "r": 10, "s": [20, 5, 0], "m": [10, 5, 10], "e": [0, 5, 0]},
                            {"t": "N", "s": [0, 5, 0], "e": [5, 5, 5], "pts": [[0, 5, 0], [2, 5, 3], [5, 5, 5]]},
                        ],
                    }],
                }],
            }],
            bbox_mm=[0, 0, 0, 20, 10, 10],
            frame_or_axis_idx=f_snap,
            title="UnitTestPart",
        )
        self.assertIn("<svg", svg)
        self.assertIn("polyline", svg)
        self.assertIn("Y=5.00mm", svg)

    def test_2_verify_part_parity_spline_exempt_and_lazy_reexports(self):
        import cad_parity as cp

        # Lazy re-exports on cad_sdk
        self.assertTrue(callable(cad_sdk.inspect_part_blueprint))
        self.assertTrue(callable(cad_sdk.summarize_part_blueprint))
        self.assertTrue(callable(cad_sdk.verify_part_parity))

        # Spline/text-aware sketch constraint rule matches audit_design
        class _Cnt:
            def __init__(self, n): self.count = n
        class _Curves:
            def __init__(self, sp): self.sketchFittedSplines = _Cnt(sp)
        class _Sk:
            def __init__(self, fc, sp=0, tx=0):
                self.isFullyConstrained = fc
                self.sketchCurves = _Curves(sp)
                self.sketchTexts = _Cnt(tx)

        self.assertEqual(cp._sketch_is_constrained_or_exempt(_Sk(True)), (True, False))
        self.assertEqual(cp._sketch_is_constrained_or_exempt(_Sk(False, sp=1)), (True, True))
        self.assertEqual(cp._sketch_is_constrained_or_exempt(_Sk(False, tx=1)), (True, True))
        self.assertEqual(cp._sketch_is_constrained_or_exempt(_Sk(False, sp=0, tx=0)), (False, False))

        # 1:1 / 1:N / N:1 index normalization
        self.assertEqual(cp._normalize_smt_indices(3), [3])
        self.assertEqual(cp._normalize_smt_indices([3, 7, 3]), [3, 7])
        self.assertEqual(cp._normalize_str_or_seq("Upper Link"), ["Upper Link"])
        self.assertEqual(cp._normalize_str_or_seq(["Part A", "Part B"]), ["Part A", "Part B"])

    def test_3_rehydrate_cots_manifest_and_instance_component_guard(self):
        class _FakeMat:
            def __init__(self, arr=None):
                self._arr = list(arr or [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
            def setWithArray(self, arr):
                self._arr = list(arr)
            def asArray(self):
                return list(self._arr)

        class _FakeChildColl:
            def __init__(self, items):
                self._items = list(items)
                self.count = len(self._items)
            def item(self, i):
                return self._items[i]

        class _FakeOcc:
            def __init__(self, name, mat_arr, is_ref=True, children=None):
                self.name = name
                self.transform2 = _FakeMat(mat_arr)
                self.isReferencedComponent = is_ref
                self.isLightBulbOn = True
                self.component = types.SimpleNamespace(name=name.split(":")[0])
                self.childOccurrences = _FakeChildColl(children or [])

        inserted_log = []
        displace_next = [False]

        class _FakeOccs:
            def addByInsert(self, df, mat, linked):
                arr = list(mat.asArray())
                if displace_next[0]:
                    arr[3] += 2.5  # 25 mm displacement bug!
                child = _FakeOcc("Top Gearbox:1", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
                occ = _FakeOcc(f"{df['name']}:1", arr, is_ref=True, children=[child])
                inserted_log.append((df["name"], arr, linked))
                return occ
            def addExistingComponent(self, comp, mat):
                return _FakeOcc(f"{comp.name}:2", mat.asArray(), is_ref=False)

        doc = types.SimpleNamespace(dataFile=object(), name="Clean")
        des = types.SimpleNamespace(parentDocument=doc)
        parent_comp = types.SimpleNamespace(parentDesign=des, occurrences=_FakeOccs())

        # Patch cad_sdk.adsk temporarily for pure-Python offline execution
        orig_adsk = cad_sdk.adsk
        cad_sdk.adsk = types.SimpleNamespace(
            core=types.SimpleNamespace(Matrix3D=types.SimpleNamespace(create=lambda: _FakeMat())),
            fusion=types.SimpleNamespace(),
        )
        try:
            manifest = [
                {
                    "occurrence": "Gearbox:1",
                    "component": "Gearbox",
                    "is_linked": True,
                    "is_visible": True,
                    "data_file": {"data_file_id": "urn:gb", "name": "Gearbox"},
                    "transform2_cm": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                    "hidden_child_paths": ["Top Gearbox:1"],
                },
                {
                    "occurrence": "Bolt:1",
                    "component": "Bolt",
                    "is_linked": True,
                    "is_visible": True,
                    "data_file": {"data_file_id": "urn:bolt", "name": "Bolt"},
                    "transform2_cm": [1, 0, 0, 1.0, 0, 1, 0, 2.0, 0, 0, 1, 3.0, 0, 0, 0, 1],
                    "hidden_child_paths": [],
                },
                {
                    "occurrence": "LocalShim:1",
                    "component": "LocalShim",
                    "is_linked": False,
                    "is_local_fallback": True,
                    "is_visible": True,
                    "transform2_cm": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                },
            ]
            res = cad_sdk.rehydrate_cots_manifest(
                parent_comp,
                manifest,
                pose_overrides={"Bolt:1": {"translation_mm": (15.0, 20.0, 30.0)}},
                resolve_data_file=lambda info: {"name": info["name"]},
            )
            self.assertEqual(res["inserted_count"], 2)
            self.assertEqual(res["unlinked_local_count"], 1)
            self.assertEqual(res["inserted"][0]["hidden_children_applied"], ["Top Gearbox:1"])
            self.assertFalse(res["occurrences"][0].childOccurrences.item(0).isLightBulbOn)
            self.assertTrue(res["inserted"][1]["override_applied"])
            self.assertAlmostEqual(inserted_log[1][1][3], 1.5, places=4)  # 15 mm = 1.5 cm

            # Pose mismatch MUST raise CADRuleError!
            displace_next[0] = True
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.rehydrate_cots_manifest(
                    parent_comp,
                    [manifest[1]],
                    resolve_data_file=lambda info: {"name": info["name"]},
                )
            displace_next[0] = False

            # instance_component guard: block cross-design / referenced COTS, allow local custom
            other_des = types.SimpleNamespace(parentDocument=types.SimpleNamespace(name="Other"))
            ext_comp = types.SimpleNamespace(name="ExtBolt", parentDesign=other_des)
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.instance_component(parent_comp, ext_comp)

            local_comp = types.SimpleNamespace(name="CustomBushing", parentDesign=des)
            des.rootComponent = types.SimpleNamespace(
                allOccurrences=_FakeChildColl([])
            )
            inst = cad_sdk.instance_component(parent_comp, local_comp)
            self.assertEqual(inst.name, "CustomBushing:2")
        finally:
            cad_sdk.adsk = orig_adsk

    def test_4_extrude_distance_taper_angle_expr(self):
        captured_args = []

        class _FakeExtIn:
            def setOneSideExtent(self, *args):
                captured_args.append(args)

        class _FakeExtFeats:
            def createInput(self, prof, op):
                return _FakeExtIn()
            def add(self, ext_in):
                return types.SimpleNamespace(name="EX", healthState=0)

        comp = types.SimpleNamespace(features=types.SimpleNamespace(extrudeFeatures=_FakeExtFeats()))
        orig_adsk = cad_sdk.adsk
        cad_sdk.adsk = types.SimpleNamespace(
            core=types.SimpleNamespace(
                ValueInput=types.SimpleNamespace(createByString=lambda s: f"VAL({s})"),
            ),
            fusion=types.SimpleNamespace(
                DistanceExtentDefinition=types.SimpleNamespace(create=lambda v: f"DIST({v})"),
                FeatureHealthStates=types.SimpleNamespace(HealthyFeatureHealthState=0),
                FeatureOperations=types.SimpleNamespace(
                    NewBodyFeatureOperation=0,
                    JoinFeatureOperation=1,
                    CutFeatureOperation=2,
                    IntersectFeatureOperation=3,
                    NewComponentFeatureOperation=4,
                ),
            ),
        )
        try:
            cad_sdk.extrude_distance(comp, "prof", "3 mm", operation="cut", direction=0, taper_angle_expr="-45 deg")
            cad_sdk.extrude_distance(comp, "prof", "3 mm", operation="cut", direction=0)
            self.assertEqual(len(captured_args[0]), 3)
            self.assertEqual(captured_args[0][2], "VAL(-45 deg)")
            self.assertEqual(len(captured_args[1]), 2)
        finally:
            cad_sdk.adsk = orig_adsk

    def test_5_ui_glyph_suppression_and_restore(self):
        class _Comp:
            def __init__(self, cid, name):
                self.id = cid
                self.name = name
                self.isJointsFolderLightBulbOn = True
                self.isOriginFolderLightBulbOn = True
                self.isConstructionFolderLightBulbOn = False
                self.isSketchFolderLightBulbOn = True

        root = _Comp("c0", "Root")
        sub = _Comp("c1", "Upper Link")
        all_c = types.SimpleNamespace(count=2, item=lambda i: (root, sub)[i])
        des = types.SimpleNamespace(rootComponent=root, allComponents=all_c)

        saved = cad_sdk._suppress_ui_glyphs(des)
        self.assertFalse(root.isJointsFolderLightBulbOn)
        self.assertFalse(sub.isOriginFolderLightBulbOn)
        self.assertFalse(sub.isSketchFolderLightBulbOn)
        cad_sdk._restore_ui_glyphs(saved)
        self.assertTrue(root.isJointsFolderLightBulbOn)
        self.assertTrue(sub.isOriginFolderLightBulbOn)
        self.assertFalse(root.isConstructionFolderLightBulbOn)  # remained False
        self.assertTrue(sub.isSketchFolderLightBulbOn)

        res = cad_sdk.set_clean_viewport_state(des)
        self.assertTrue(res["glyph_free"])
        self.assertEqual(res["hidden_count"], 6)

    def test_6_contact_graph_seated_hardware_and_diagonal_aabb_killer(self):
        # 1. Valid chain: Link (structural) -> Bushing -> Washer -> Bolt => 0 unseated
        chain_recs = [
            {"top": "Upper Link:1", "path": "Upper Link:1/Body1", "bbox": (0.0, 0.0, 0.0, 10.0, 2.0, 2.0), "is_hw_leaf": False},
            {"top": "POM Bushing:1", "path": "POM Bushing:1/Body1", "bbox": (1.0, 0.0, 0.0, 2.0, 2.0, 2.0), "is_hw_leaf": True},
            {"top": "M5 Washer:1", "path": "M5 Washer:1/Body1", "bbox": (1.0, 2.01, 0.0, 2.0, 2.2, 2.0), "is_hw_leaf": True},
            {"top": "M5 Bolt:1", "path": "M5 Bolt:1/Body1", "bbox": (1.0, 2.21, 0.0, 2.0, 3.0, 2.0), "is_hw_leaf": True},
            # Ignored REF_ hardware
            {"top": "REF_Bolt:1", "path": "REF_Bolt:1/REF_Ghost", "bbox": (50.0, 50.0, 50.0, 51.0, 51.0, 51.0), "is_hw_leaf": True},
        ]
        self.assertEqual(audit_design.find_unseated_hardware(chain_recs), [])

        # 2. Mid-air disconnected bolt => FAIL
        floating_recs = chain_recs + [
            {"top": "M3_Floating_Bolt:1", "path": "M3_Floating_Bolt:1/Body1", "bbox": (25.0, 25.0, 25.0, 26.0, 26.0, 26.0), "is_hw_leaf": True},
        ]
        unseated = audit_design.find_unseated_hardware(floating_recs)
        self.assertEqual([u["occurrence"] for u in unseated], ["M3_Floating_Bolt:1"])

        # 3. Diagonal-link AABB false-negative killer:
        #    Bolt sits INSIDE Link's huge diagonal AABB, yet real minimum B-Rep distance is 1.5 cm (> 0.05 cm)!
        diag_recs = [
            {"top": "Leg Link:1", "path": "Leg Link:1/Body1", "bbox": (0.0, 0.0, 0.0, 20.0, 2.0, 20.0), "is_hw_leaf": False},
            {"top": "M3_MidAir_InsideAABB:1", "path": "M3_MidAir_InsideAABB:1/Body1", "bbox": (15.0, 0.5, 2.0, 16.0, 1.5, 3.0), "is_hw_leaf": True},
        ]
        # Without exact dist callback, AABB overlaps -> would falsely pass
        self.assertEqual(audit_design.find_unseated_hardware(diag_recs), [])
        # With exact measure_min_dist_cm callback returning 1.5 cm (> 0.05 cm), MUST catch it!
        unseated_exact = audit_design.find_unseated_hardware(diag_recs, measure_min_dist_cm=lambda a, b: 1.5)
        self.assertEqual([u["occurrence"] for u in unseated_exact], ["M3_MidAir_InsideAABB:1"])

    def test_7_guard_blocks_raw_addExistingComponent(self):
        bad_direct = """
import cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    root.occurrences.addExistingComponent(comp, mat)
"""
        r1 = _run_hook(_mcp_payload(bad_direct))
        self.assertEqual(r1["permission"], "deny")
        self.assertIn("addExistingComponent", r1["agent_message"])

        bad_aliased = """
import cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    fn = root.occurrences.addExistingComponent
    fn(comp, mat)
"""
        r2 = _run_hook(_mcp_payload(bad_aliased))
        self.assertEqual(r2["permission"], "deny")
        self.assertIn("addExistingComponent", r2["agent_message"])

        good_sdk = """
import cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    sdk.instance_component(root, local_comp, mat)
    sdk.rehydrate_cots_manifest(root, manifest)
"""
        r3 = _run_hook(_mcp_payload(good_sdk))
        self.assertEqual(r3["permission"], "allow")


class TestPrincipalSpeedAndAuditOverhaul(unittest.TestCase):
    """Comprehensive unit tests for all 7 Principal-Engineer speed & verification upgrades + 5 bug fixes."""

    def test_1_geom_math_orthonormalize_cots_walk_and_unified_fingerprint(self):
        import _geom_math as gm

        # 1. Rounded matrix re-orthonormalizes cleanly with det=+1
        noisy = [
            0.9994, -0.0349, 0.0, 1.23456789,
            0.0349,  0.9994, 0.0, -2.5,
            0.0,     0.0,    1.0, 0.75,
            0.0,     0.0,    0.0, 1.0,
        ]
        ortho = gm.orthonormalize_rigid_4x4(noisy)
        c0 = (ortho[0], ortho[4], ortho[8])
        c1 = (ortho[1], ortho[5], ortho[9])
        c2 = (ortho[2], ortho[6], ortho[10])
        self.assertAlmostEqual(sum(v * v for v in c0), 1.0, places=9)
        self.assertAlmostEqual(sum(v * v for v in c1), 1.0, places=9)
        self.assertAlmostEqual(sum(v * v for v in c2), 1.0, places=9)
        self.assertAlmostEqual(sum(a * b for a, b in zip(c0, c1)), 0.0, places=9)
        self.assertAlmostEqual(ortho[3], 1.23456789, places=8)

        # 2. Degenerate c1 || c0 falls back gracefully without NaN/ZeroDivision
        degen = [
            1.0, 1.0, 0.0, 0.5,
            0.0, 0.0, 0.0, 0.5,
            0.0, 0.0, 1.0, 0.5,
            0.0, 0.0, 0.0, 1.0,
        ]
        od = gm.orthonormalize_rigid_4x4(degen)
        d0 = (od[0], od[4], od[8])
        d1 = (od[1], od[5], od[9])
        self.assertAlmostEqual(sum(v * v for v in d1), 1.0, places=9)
        self.assertAlmostEqual(sum(a * b for a, b in zip(d0, d1)), 0.0, places=9)

        # 3. Reflection matrix preserves det = -1
        refl = [
            1.0, 0.0,  0.0, 0.0,
            0.0, 1.0,  0.0, 0.0,
            0.0, 0.0, -1.0, 0.0,
            0.0, 0.0,  0.0, 1.0,
        ]
        oref = gm.orthonormalize_rigid_4x4(refl)
        self.assertAlmostEqual(oref[10], -1.0, places=9)

        # 4. Recursive ancestor walk catches nested child inside linked COTS sub-assembly
        class _FakeOcc:
            def __init__(self, ref=False, parent=None):
                self.isReferencedComponent = ref
                self.assemblyContext = parent
                self.component = types.SimpleNamespace(attributes=None)

        cots_parent = _FakeOcc(ref=True)
        nested_child = _FakeOcc(ref=False, parent=cots_parent)
        custom_occ = _FakeOcc(ref=False, parent=_FakeOcc(ref=False))
        self.assertTrue(gm.is_cots_occ(nested_child))
        self.assertFalse(gm.is_cots_occ(custom_occ))

        # 5. Unified clean_fingerprint ignores hidden REF_ bodies so audit_design & cad_parity match 100%
        recs_with_ref = [
            {"is_cots": False, "is_visible": True, "name": "Housing", "bbox_mm": [0, 0, 0, 50, 40, 20], "volume_mm3": 12000.0},
            {"is_cots": False, "is_visible": False, "name": "REF_Seed", "bbox_mm": [0, 0, 0, 50, 40, 20], "volume_mm3": 12000.0},
            {"is_cots": True, "is_visible": True, "name": "M3_Screw", "bbox_mm": [10, 10, 0, 13, 13, 10], "volume_mm3": 70.0},
        ]
        recs_without_ref = [recs_with_ref[0], recs_with_ref[2]]
        fp1 = gm.compute_clean_fingerprint_from_records("CleanDoc", "cid-123", 42, recs_with_ref)
        fp2 = gm.compute_clean_fingerprint_from_records("CleanDoc", "cid-123", 42, recs_without_ref)
        self.assertEqual(fp1, fp2)
        self.assertEqual(fp1["custom_body_count"], 1)
        self.assertAlmostEqual(fp1["custom_total_vol_mm3"], 12000.0, places=3)

    def test_2_fdm_overhang_coaxial_matrix_and_fastener_bore_classifiers(self):
        # 1. FDM face overhang & air-bridged cavity classifier
        # Bed face -> None
        self.assertIsNone(
            audit_design.classify_fdm_face_overhang((0, -1, 0), (0, 1, 0), z_face_mm=0.0, z_min_mm=0.0, area_mm2=250.0, spans_mm=(20.0, 15.0))
        )
        # Elevated horizontal pocket ceiling (50 mm² air-bridged cavity) -> FAIL
        air = audit_design.classify_fdm_face_overhang((0, -1, 0), (0, 1, 0), z_face_mm=12.0, z_min_mm=0.0, area_mm2=50.0, spans_mm=(10.0, 5.0))
        self.assertIsNotNone(air)
        self.assertEqual(air["kind"], "fdm_air_bridged_cavity")
        self.assertEqual(air["severity"], "FAIL")

        # Same face with waived_1to1=True -> downgraded to ADVISORY
        air_waived = audit_design.classify_fdm_face_overhang(
            (0, -1, 0), (0, 1, 0), z_face_mm=12.0, z_min_mm=0.0, area_mm2=50.0, spans_mm=(10.0, 5.0), waived_1to1=True
        )
        self.assertEqual(air_waived["severity"], "ADVISORY")

        # Sacrificial counterbore bridge -> exempt (None)
        self.assertIsNone(
            audit_design.classify_fdm_face_overhang(
                (0, -1, 0), (0, 1, 0), z_face_mm=8.0, z_min_mm=0.0, area_mm2=28.0, spans_mm=(6.0, 6.0), is_sacrificial_cb=True
            )
        )
        # 45° chamfer -> exempt (None)
        self.assertIsNone(
            audit_design.classify_fdm_face_overhang(
                (0.7071, -0.7071, 0), (0, 1, 0), z_face_mm=10.0, z_min_mm=0.0, area_mm2=40.0, spans_mm=(10.0, 4.0)
            )
        )
        # 65° steep overhang (dot = -sin(65°) = -0.906) -> FAIL
        steep = audit_design.classify_fdm_face_overhang(
            (0.4226, -0.9063, 0), (0, 1, 0), z_face_mm=15.0, z_min_mm=0.0, area_mm2=60.0, spans_mm=(12.0, 5.0)
        )
        self.assertIsNotNone(steep)
        self.assertEqual(steep["kind"], "fdm_steep_overhang")
        self.assertEqual(steep["severity"], "FAIL")

        # 2. Cross-part coaxial alignment matrix
        cyls = [
            {"part": "MotorMount", "body": "Mount", "origin_mm": (10.0, 0.0, 0.0), "axis": (0, 1, 0), "dia_mm": 2.7, "axial_span_mm": (0.0, 10.0)},
            {"part": "BottomHousing", "body": "Housing", "origin_mm": (10.01, 10.0, 0.0), "axis": (0, 1, 0), "dia_mm": 2.5, "axial_span_mm": (10.0, 18.0)},
            {"part": "TopCover", "body": "Cover", "origin_mm": (30.0, 0.0, 0.0), "axis": (0, 1, 0), "dia_mm": 3.4, "axial_span_mm": (0.0, 5.0)},
            {"part": "BasePlate", "body": "Base", "origin_mm": (30.35, 5.0, 0.0), "axis": (0, 1, 0), "dia_mm": 2.5, "axial_span_mm": (5.0, 12.0)},
        ]
        coax = audit_design.build_coaxial_alignment_matrix(cyls)
        self.assertEqual(coax["aligned_count"], 1)
        self.assertEqual(coax["misaligned_count"], 1)
        self.assertAlmostEqual(coax["misaligned_pairs"][0]["radial_err_mm"], 0.35, places=2)

        # 3. Fastener-to-bore fit & missing thread detector
        miss = audit_design.classify_fastener_bore_fit("M3x10 SHCS", bore_dia_mm=2.50, has_thread_feature=False)
        self.assertEqual(miss["status"], "MISSING_THREAD_FEATURE")
        self.assertEqual(miss["severity"], "FAIL")

        ok_th = audit_design.classify_fastener_bore_fit("M3x10 SHCS", bore_dia_mm=2.50, has_thread_feature=True)
        self.assertEqual(ok_th["status"], "VERIFIED_HARDWARE_FIT")

        ok_clr = audit_design.classify_fastener_bore_fit("M3x10 SHCS", bore_dia_mm=3.40, has_thread_feature=False)
        self.assertEqual(ok_clr["status"], "VERIFIED_CLEARANCE_HOLE")

    def test_3_shape2d_rounded_rect_rounded_poly_and_loop2d(self):
        import shape2d

        # RoundedRect: center inside, corner outside, bounds exact
        rr = shape2d.RoundedRect(0.0, 0.0, 20.0, 10.0, 3.0)
        self.assertEqual(rr.bounds(), (-10.0, -5.0, 10.0, 5.0))
        self.assertTrue(rr.contains(0.0, 0.0))
        self.assertTrue(rr.contains(8.0, 3.0))
        self.assertFalse(rr.contains(9.8, 4.8))  # outside rounded corner!
        rr_baked = rr.bake({})
        self.assertEqual(rr_baked.contains(9.8, 4.8), rr.contains(9.8, 4.8))

        # RoundedPoly: triangle with filleted vertices
        rp = shape2d.RoundedPoly([(0.0, 0.0, 2.0), (20.0, 0.0, 2.0), (10.0, 15.0, 2.0)])
        self.assertTrue(rp.contains(10.0, 5.0))
        self.assertFalse(rp.contains(0.1, 0.1))  # trimmed by corner fillet

        # Loop2D: closed loop from line + arc segments (output format of chain_edges_to_2d_loops)
        loop = shape2d.Loop2D([
            ["L", 0.0, 0.0, 10.0, 0.0],
            ["L", 10.0, 0.0, 10.0, 10.0],
            ["L", 10.0, 10.0, 0.0, 10.0],
            ["L", 0.0, 10.0, 0.0, 0.0],
        ])
        self.assertTrue(loop.contains(5.0, 5.0))
        self.assertFalse(loop.contains(15.0, 5.0))
        self.assertEqual(loop.bounds(), (0.0, 0.0, 10.0, 10.0))
        svg = shape2d.render_svg(rr - shape2d.Circle(0.0, 0.0, 2.0))
        self.assertIn("<svg", svg)

    def test_4_cad_blueprint_loop_chaining_hole_stacks_and_xor_attribution(self):
        import cad_blueprint as cb

        frame = {"origin_mm": [0.0, 0.0, 0.0], "u1": [1.0, 0.0, 0.0], "u2": [0.0, 1.0, 0.0], "primary_axis": [0.0, 0.0, 1.0]}
        # Unordered, partially reversed edges of a 20x10 rectangle + 1 full circle
        edges_3d = [
            {"t": "L", "s": [20.0, 0.0, 0.0], "e": [20.0, 10.0, 0.0]},
            {"t": "L", "s": [0.0, 10.0, 0.0], "e": [0.0, 0.0, 0.0]},
            {"t": "L", "s": [0.0, 0.0, 0.0], "e": [20.0, 0.0, 0.0]},
            {"t": "L", "s": [0.0, 10.0, 0.0], "e": [20.0, 10.0, 0.0]},  # reversed!
            {"t": "C", "c": [10.0, 5.0, 0.0], "r": 2.5},
        ]
        loops = cb.chain_edges_to_2d_loops(edges_3d, frame)
        self.assertEqual(len(loops), 2)
        seg_counts = sorted(len(lp) for lp in loops)
        self.assertEqual(seg_counts, [1, 4])

        # Group coaxial through-bore + counterbore + join thread + COTS screw
        cyls = [
            {"origin_mm": [10.0, 5.0, 0.0], "axis": [0, 0, 1], "dia_mm": 3.4, "depth_mm": 12.0},
            {"origin_mm": [10.02, 5.01, 8.0], "axis": [0, 0, 1], "dia_mm": 6.0, "depth_mm": 3.5},
        ]
        threads = [{"location_mm": [10.0, 5.0, 2.0], "axis": [0, 0, 1], "designation": "M3x0.5", "is_internal": True}]
        cots = [{"occurrence": "M3x12_SHCS:1", "bbox_mm": [7.0, 2.0, -1.0, 13.0, 8.0, 11.0]}]
        stacks = cb.group_coaxial_hole_stacks(cyls, frame=frame, threads=threads, cots_manifest=cots)
        self.assertEqual(len(stacks), 1)
        self.assertAlmostEqual(stacks[0]["thru_d_mm"], 3.4, places=2)
        self.assertAlmostEqual(stacks[0]["cb_d_mm"], 6.0, places=2)
        self.assertEqual(stacks[0]["thread"]["designation"], "M3x0.5")
        self.assertIn("M3x12_SHCS:1", stacks[0]["mating_cots"])

        # Attribute XOR defect lump to nearest hole & planar level
        bp = {
            "part_name": "Bracket",
            "frame": frame,
            "hole_stacks": stacks,
            "planar_levels": [{"coord_mm": 0.0, "loops": loops}, {"coord_mm": 12.0, "loops": loops}],
        }
        enriched = cb.attribute_xor_defects_to_blueprint(
            [{"kind": "missing", "vol_mm3": 14.2, "center_mm": [10.1, 5.0, 0.2]}], bp
        )
        self.assertIn("blueprint_hint", enriched[0])
        self.assertIn("H1", enriched[0]["blueprint_hint"])
        self.assertIn("CB Ø6.0", enriched[0]["blueprint_hint"])

        # Compact digest preserves all planar level loops without silent 7800-byte edge stripping
        digest = cb.build_compact_blueprint_digest(bp)
        self.assertEqual(len(digest["planar_levels"]), 2)
        self.assertEqual(len(digest["hole_stacks"]), 1)

    def test_5_cad_compiler_checkpoint_cots_matcher_and_moving_partition(self):
        import cad_compiler as cc

        # 1. Checkpoint rolls back ONLY nodes added during the failing op, preserving prior nodes
        class _FakeTlItem:
            def __init__(self, idx, items):
                self.idx = idx
                self._items = items
            def deleteMe(self):
                self._items.pop()

        class _FakeTimeline:
            def __init__(self, n):
                self._items = [f"feat_{i}" for i in range(n)]
            @property
            def count(self):
                return len(self._items)
            def item(self, i):
                return _FakeTlItem(i, self._items)

        des = types.SimpleNamespace(timeline=_FakeTimeline(3))
        with cc.checkpoint(des, "op_good", reraise=False) as cp1:
            des.timeline._items.extend(["sketch_1", "extrude_1"])
        self.assertTrue(cp1.ok)
        self.assertEqual(des.timeline.count, 5)

        with cc.checkpoint(des, "op_bad_fillet", reraise=False) as cp2:
            des.timeline._items.extend(["bad_sketch", "bad_fillet"])
            raise RuntimeError("Fillet radius too large")
        self.assertFalse(cp2.ok)
        self.assertEqual(cp2.rolled_back_count, 2)
        self.assertEqual(des.timeline.count, 5)  # op_good preserved!

        # 2. COTS-to-host deterministic matching (host_map > coaxial_stacks > AABB)
        cots_recs = [
            {"name": "M3_A:1", "bbox_mm": [0, 0, 0, 3, 3, 10]},
            {"name": "M3_B:1", "bbox_mm": [50, 0, 0, 53, 3, 10]},
            {"name": "M3_C:1", "bbox_mm": [100, 0, 0, 103, 3, 10]},
        ]
        host_recs = [
            {"name": "Base:1", "component": "Base", "bbox_mm": [-5, -5, -5, 20, 20, 15]},
            {"name": "Cover:1", "component": "Cover", "bbox_mm": [45, -5, -5, 70, 20, 15]},
            {"name": "Bracket:1", "component": "Bracket", "bbox_mm": [95, -5, -5, 120, 20, 15]},
        ]
        matched = cc.match_cots_to_hosts(
            cots_recs,
            host_recs,
            host_map={"M3_A:1": "Cover:1"},
            coaxial_stacks=[{"parts": ["M3_B:1", "Base:1"]}],
        )
        self.assertEqual(matched["M3_A:1"], "Cover:1")     # explicit host_map wins
        self.assertEqual(matched["M3_B:1"], "Base:1")      # coaxial_stack wins over AABB
        self.assertEqual(matched["M3_C:1"], "Bracket:1")   # AABB overlap fallback

        # 3. Static-vs-moving BFS partition
        static_tops, moving_tops = cc.partition_moving_occurrences(
            occ_names=["Frame:1", "Mount:1", "Bolt1:1", "Crank:1", "Coupler:1", "Rocker:1"],
            grounded_names=["Frame:1"],
            rigid_edges=[("Frame:1", "Mount:1"), ("Mount:1", "Bolt1:1")],
            non_rigid_edges=[("Frame:1", "Crank:1"), ("Crank:1", "Coupler:1"), ("Coupler:1", "Rocker:1")],
        )
        self.assertEqual(static_tops, {"Frame:1", "Mount:1", "Bolt1:1"})
        self.assertEqual(moving_tops, {"Crank:1", "Coupler:1", "Rocker:1"})

    def test_6_cg_render_zero_scanline_diff_heatmap(self):
        import _cg_render as cgr

        w, h = 64, 64
        identical = (b"\x00\x00\x00\xff") * (w * h)
        out_rgba, raw_px, cluster_px, max_ch = cgr.scan_rgba_diff_heatmap(identical, w, h)
        self.assertEqual(len(out_rgba), w * h * 4)
        self.assertEqual(raw_px, 0)
        self.assertEqual(cluster_px, 0)
        self.assertEqual(max_ch, 0)

        # Inject a 3x3 hot patch (diff=120 > threshold=24) -> all 9 pixels are clustered
        buf = bytearray(identical)
        for y in range(20, 23):
            for x in range(30, 33):
                off = (y * w + x) * 4
                buf[off] = 120
        _, raw_px2, cluster_px2, max_ch2 = cgr.scan_rgba_diff_heatmap(bytes(buf), w, h, diff_threshold=24)
        self.assertEqual(raw_px2, 9)
        self.assertEqual(cluster_px2, 9)
        self.assertEqual(max_ch2, 120)

    def test_7_cad_sdk_iso_thread_parser_and_hook_narrowed_offset_plus_reload_ban(self):
        # 1. ISO metric thread designation parser -> (size_str, designation_str, tap_drill_expr)
        sz, desig, tap_expr = cad_sdk._parse_iso_metric_designation("M3x0.5")
        self.assertEqual(sz, "3")
        self.assertEqual(desig, "M3x0.5")
        self.assertEqual(tap_expr, "2.5 mm")
        sz2, desig2, tap_expr2 = cad_sdk._parse_iso_metric_designation("M2.5")
        self.assertEqual(sz2, "2.5")
        self.assertEqual(desig2, "M2.5x0.45")
        self.assertEqual(tap_expr2, "2.05 mm")

        # 2. Hook allows non-sketch `.offset(...)` (e.g. shape2d/plane) while still blocking `sk.offset(...)`
        ok_shape_offset = """
import cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    p2 = poly.offset(2.0)
"""
        self.assertEqual(_run_hook(_mcp_payload(ok_shape_offset))["permission"], "allow")

        bad_sketch_offset = """
import cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    sk.offset(curves, pt, 0.2)
"""
        r_off = _run_hook(_mcp_payload(bad_sketch_offset))
        self.assertEqual(r_off["permission"], "deny")
        self.assertIn("project_and_offset", r_off["agent_message"])

        # 3. Hook blocks importlib.reload(sdk) unless `# ALLOW_SDK_RELOAD` escape hatch is present
        bad_reload = """
import importlib, cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    importlib.reload(sdk)
"""
        r_rel = _run_hook(_mcp_payload(bad_reload))
        self.assertEqual(r_rel["permission"], "deny")
        self.assertIn("importlib.reload", r_rel["agent_message"])

        ok_reload = """
import importlib, cad_sdk as sdk
with sdk.stage("cid") as (doc, des, root):
    importlib.reload(sdk)  # ALLOW_SDK_RELOAD
"""
        self.assertEqual(_run_hook(_mcp_payload(ok_reload))["permission"], "allow")


if __name__ == "__main__":
    unittest.main()

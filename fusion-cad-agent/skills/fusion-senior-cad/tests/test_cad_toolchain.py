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
import os
import subprocess
import sys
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
        ref_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "reference.md"))
        with open(ref_path, encoding="utf-8") as f:
            text = f.read()
        # Extract Section 2 python signature block
        m = re.search(r"## 2\. Exact `cad_sdk`.*?```python\n(.*?)```", text, re.S)
        self.assertIsNotNone(m, "Missing Section 2 typed signature card in reference.md")
        block = m.group(1)
        checked = 0
        for line in block.splitlines():
            code = line.split("#", 1)[0].strip()
            if not code:
                continue
            for call_m in re.finditer(r"sdk\.([A-Za-z_]\w*)\(([^)]*)\)", code):
                name, raw_args = call_m.group(1), call_m.group(2).strip()
                self.assertTrue(hasattr(cad_sdk, name), f"reference.md documents missing sdk.{name}")
                fn = getattr(cad_sdk, name)
                checked += 1
                if "..." in raw_args or "[" in raw_args:
                    continue
                sig_params = list(inspect.signature(fn).parameters.keys())
                # Split top-level args (ignoring commas inside tuple defaults like (0,1,0))
                doc_args = []
                depth = 0
                cur = []
                for ch in raw_args:
                    if ch in "([{":
                        depth += 1
                    elif ch in ")]}":
                        depth -= 1
                    elif ch == "," and depth == 0:
                        doc_args.append("".join(cur).strip())
                        cur = []
                        continue
                    cur.append(ch)
                if cur and "".join(cur).strip():
                    doc_args.append("".join(cur).strip())
                doc_names = [a.split("=", 1)[0].strip() for a in doc_args if a]
                for dn in doc_names:
                    self.assertIn(dn, sig_params, f"reference.md arg `{dn}` not in sdk.{name}({sig_params})")
        self.assertGreaterEqual(checked, 40)

    def test_cad_sdk_has_no_unbound_shape2d_globals(self):
        """PEP 562 module __getattr__ does not intercept internal LOAD_GLOBAL inside cad_sdk.py."""
        import ast
        sdk_path = os.path.join(SCRIPTS_DIR, "cad_sdk.py")
        with open(sdk_path, encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=sdk_path)
        lazy_names = set(cad_sdk._SHAPE2D_EXPORTS)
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


if __name__ == "__main__":
    unittest.main()

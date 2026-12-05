"""Unit & boundary-threshold tests for `audit_design.py` classifiers, interference batching, and triage."""

from __future__ import annotations

import json
import math
import types
import unittest

import _helpers
import fakes_fusion as ff

import audit_design


class TestAuditDesignInterferencesAndHardware(unittest.TestCase):
    def test_hardware_leaf_excludes_structural_nouns(self):
        for hw in ("Hexagon Socket Head Cap Screw DIN 912 - M3x14", "M3 Heat-Set Insert", "POM Bushings"):
            with self.subTest(hardware=hw):
                self.assertTrue(audit_design._is_hardware_leaf(hw, "Body1"))
        for structural in ("Bearing Housing", "M3 Screw Mount Bracket", "Bushing Carrier Plate"):
            with self.subTest(structural=structural):
                self.assertFalse(audit_design._is_hardware_leaf(structural, "Body1"))

    def test_three_bucket_interference_classifier_and_lazy_volume(self):
        part_a = {"path": "Leg Link/Body1", "top": "Leg Link:1", "is_hw_leaf": False, "vol_mm3": 50000.0}
        part_b = {"path": "Moteus PCB/Body3", "top": "Moteus:1", "is_hw_leaf": False, "vol_mm3": 80.0}
        screw = {
            "path": "DIN 912 M3x14/Body1",
            "top": "M3x14:1",
            "is_hw_leaf": True,
            "vol_mm3": None,
            "body": types.SimpleNamespace(volume=0.157),  # 157 mm³
            "bbox": (0, 0, 0, 0.55, 1.4, 0.55),
        }

        b1, _ = audit_design.classify_interference_pair(part_a, part_b, 13.5)
        self.assertEqual(b1, "interferences")

        b2, e2 = audit_design.classify_interference_pair(part_a, screw, 67.3)
        self.assertEqual(b2, "fastener_crash_interferences")
        self.assertEqual(screw["vol_mm3"], 157.0)  # lazily populated and cached
        self.assertGreater(e2["overlap_frac"], 0.25)

        b3, e3 = audit_design.classify_interference_pair(part_a, screw, 3.2)
        self.assertEqual(b3, "intended_fit_candidates")
        self.assertEqual(e3["hw_bbox_mm"], [5.5, 14.0, 5.5])

        part_a2 = dict(part_a, path="Leg Link/Body2")
        b4, _ = audit_design.classify_interference_pair(part_a, part_a2, 5.0)
        self.assertEqual(b4, "internal_subassembly_overlaps")

    def test_zero_intra_top_batching_covers_all_cross_top_pairs(self):
        records = [{"top": "Housing:1", "bbox": (0, 0, 0, 10, 10, 10), "is_custom": True}]
        for k in range(60):
            x, y = 1.0 + (k % 10) * 0.5, 1.0 + (k // 10) * 0.5
            records.append({"top": "PCB:1", "bbox": (x, y, 2.0, x + 0.8, y + 0.8, 3.0), "is_custom": False})
        for s in range(4):
            records.append({"top": f"Screw_{s}:1", "bbox": (0.5 + s, 0.5, 0.0, 1.0 + s, 1.0, 2.0), "is_custom": False})

        pairs = audit_design._find_cross_top_pairs(records)
        self.assertGreater(len(pairs), 60)
        for i, j in pairs:
            self.assertNotEqual(records[i]["top"], records[j]["top"])

        batches = audit_design._pack_zero_intra_top_batches(records, pairs)
        for batch in batches:
            tops = [records[idx]["top"] for idx in batch]
            self.assertEqual(len(tops), len(set(tops)), f"Duplicate top in batch: {tops}")

        covered = {
            (min(i, j), max(i, j))
            for batch in batches
            for i, j in pairs
            if i in set(batch) and j in set(batch)
        }
        self.assertEqual(covered, {(min(i, j), max(i, j)) for i, j in pairs})

    def test_contact_graph_seated_hardware_and_diagonal_aabb_killer(self):
        chain_recs = [
            {"top": "Upper Link:1", "path": "Upper Link:1/Body1", "bbox": (0.0, 0.0, 0.0, 10.0, 2.0, 2.0), "is_hw_leaf": False},
            {"top": "POM Bushing:1", "path": "POM Bushing:1/Body1", "bbox": (1.0, 0.0, 0.0, 2.0, 2.0, 2.0), "is_hw_leaf": True},
            {"top": "M5 Washer:1", "path": "M5 Washer:1/Body1", "bbox": (1.0, 2.01, 0.0, 2.0, 2.2, 2.0), "is_hw_leaf": True},
            {"top": "M5 Bolt:1", "path": "M5 Bolt:1/Body1", "bbox": (1.0, 2.21, 0.0, 2.0, 3.0, 2.0), "is_hw_leaf": True},
            {"top": "REF_Bolt:1", "path": "REF_Bolt:1/REF_Ghost", "bbox": (50.0, 50.0, 50.0, 51.0, 51.0, 51.0), "is_hw_leaf": True},
        ]
        self.assertEqual(audit_design.find_unseated_hardware(chain_recs), [])

        floating = chain_recs + [
            {"top": "M3_Floating:1", "path": "M3_Floating:1/Body1", "bbox": (25.0, 25.0, 25.0, 26.0, 26.0, 26.0), "is_hw_leaf": True},
        ]
        self.assertEqual([u["occurrence"] for u in audit_design.find_unseated_hardware(floating)], ["M3_Floating:1"])

        diag = [
            {"top": "Leg Link:1", "path": "Leg Link:1/Body1", "bbox": (0.0, 0.0, 0.0, 20.0, 2.0, 20.0), "is_hw_leaf": False},
            {"top": "M3_InsideAABB:1", "path": "M3_InsideAABB:1/Body1", "bbox": (15.0, 0.5, 2.0, 16.0, 1.5, 3.0), "is_hw_leaf": True},
        ]
        self.assertEqual(audit_design.find_unseated_hardware(diag), [])
        self.assertEqual(
            [u["occurrence"] for u in audit_design.find_unseated_hardware(diag, measure_min_dist_cm=lambda a, b: 1.5)],
            ["M3_InsideAABB:1"],
        )


class TestAuditDesignDeterministicClassifiers(unittest.TestCase):
    def test_fdm_overhang_classifier_boundary_matrix(self):
        up = (0.0, 1.0, 0.0)
        def _n_from_overhang_deg(deg: float):
            # Overhang angle from vertical: 0°=vertical wall, 45°=chamfer, 90°=horizontal ceiling
            rad = math.radians(deg)
            return (math.cos(rad), -math.sin(rad), 0.0)

        cases = [
            # (label, normal, z_face, area, spans, kwargs, expected_kind, expected_sev)
            ("bed_face_z029", (0, -1, 0), 0.29, 250.0, (20.0, 15.0), {}, None, None),
            ("air_cavity_z031_hard_fail", (0, -1, 0), 0.31, 15.1, (5.0, 3.1), {}, "fdm_air_bridged_cavity", "FAIL"),
            ("air_cavity_below_area_advisory", (0, -1, 0), 10.0, 14.9, (5.0, 3.1), {}, "fdm_air_bridged_cavity", "ADVISORY"),
            ("air_cavity_waived_1to1", (0, -1, 0), 12.0, 50.0, (10.0, 5.0), {"waived_1to1": True}, "fdm_air_bridged_cavity", "ADVISORY"),
            ("sacrificial_cb_exempt", (0, -1, 0), 8.0, 28.0, (6.0, 6.0), {"is_sacrificial_cb": True}, None, None),
            ("chamfer_44_9_deg_ok", _n_from_overhang_deg(44.9), 10.0, 40.0, (10.0, 4.0), {}, None, None),
            ("overhang_48_deg_advisory", _n_from_overhang_deg(48.0), 10.0, 40.0, (10.0, 4.0), {}, "fdm_steep_overhang", "ADVISORY"),
            ("overhang_60_deg_hard_fail", _n_from_overhang_deg(60.0), 15.0, 60.0, (12.0, 5.0), {}, "fdm_steep_overhang", "FAIL"),
        ]
        for label, normal, z_face, area, spans, kw, exp_kind, exp_sev in cases:
            with self.subTest(case=label):
                res = audit_design.classify_fdm_face_overhang(
                    normal, up, z_face_mm=z_face, z_min_mm=0.0, area_mm2=area, spans_mm=spans, **kw
                )
                if exp_kind is None:
                    self.assertIsNone(res)
                else:
                    self.assertIsNotNone(res)
                    self.assertEqual(res["kind"], exp_kind)
                    self.assertEqual(res["severity"], exp_sev)

    def test_coaxial_alignment_matrix_thresholds(self):
        base_a = {"part": "Mount", "body": "M", "origin_mm": (10.0, 0.0, 0.0), "axis": (0, 1, 0), "dia_mm": 3.2, "axial_span_mm": (0.0, 10.0)}
        cases = [
            ("aligned_0049", 10.049, 1, 0),
            ("misaligned_0051", 10.051, 0, 1),
            ("misaligned_249", 12.49, 0, 1),
            ("outside_search_251", 12.51, 0, 0),
        ]
        for label, x_b, exp_aligned, exp_misaligned in cases:
            with self.subTest(case=label):
                b = {"part": "Housing", "body": "H", "origin_mm": (x_b, 10.0, 0.0), "axis": (0, 1, 0), "dia_mm": 2.5, "axial_span_mm": (10.0, 18.0)}
                res = audit_design.build_coaxial_alignment_matrix([base_a, b])
                self.assertEqual(res["aligned_count"], exp_aligned)
                self.assertEqual(res["misaligned_count"], exp_misaligned)

    def test_fastener_bore_fit_across_iso_metric_sizes(self):
        cases = [
            ("M2_missing_thread", "M2x6 SHCS", 1.60, False, "MISSING_THREAD_FEATURE", "FAIL"),
            ("M2.5_missing_thread", "M2.5x8 SHCS", 2.05, False, "MISSING_THREAD_FEATURE", "FAIL"),
            ("M3_missing_thread", "M3x10 SHCS", 2.50, False, "MISSING_THREAD_FEATURE", "FAIL"),
            ("M4_verified_thread", "M4x12 SHCS", 3.30, True, "VERIFIED_HARDWARE_FIT", "PASS"),
            ("M5_verified_clearance", "M5x16 SHCS", 5.50, False, "VERIFIED_CLEARANCE_HOLE", "PASS"),
            ("M6_missing_thread", "M6x20 SHCS", 5.00, False, "MISSING_THREAD_FEATURE", "FAIL"),
        ]
        for label, name, dia, has_th, exp_status, exp_sev in cases:
            with self.subTest(case=label):
                out = audit_design.classify_fastener_bore_fit(name, bore_dia_mm=dia, has_thread_feature=has_th)
                self.assertEqual(out["status"], exp_status)
                self.assertEqual(out["severity"], exp_sev)


class TestAuditDesignTriageAndReporting(unittest.TestCase):
    @staticmethod
    def _clean_report() -> dict:
        return {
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

    def test_triage_classifier_clean_surgical_and_clean_sheet(self):
        self.assertEqual(audit_design.classify_cleanup_triage(self._clean_report())["verdict"], "CLEAN")

        surg = dict(self._clean_report(), ungrouped_timeline_items=[{"name": "Ex1"}], floating_occurrences=["Cover:1"])
        self.assertEqual(audit_design.classify_cleanup_triage(surg)["verdict"], "SURGICAL_REWRITE")

        small_import = dict(self._clean_report(), imported_history_groups={"SmallBracket": 6})
        self.assertEqual(audit_design.classify_cleanup_triage(small_import)["verdict"], "SURGICAL_REWRITE")

        for mut in (
            {"design_type": "Direct"},
            {"imported_history_groups": {"Motor": 30}},
            {"snapshots": [{"name": "Snap1"}]},
            {"non_parametric_base_features": [{"name": "BaseFeature1"}]},
            {"duplicate_timeline_groups": [{"kind": "duplicate_group_name", "name": "GRP_01"}]},
            {"rule1_root_bodies": 2},
        ):
            with self.subTest(trigger=mut):
                dirty = dict(self._clean_report(), **mut)
                tr = audit_design.classify_cleanup_triage(dirty)
                self.assertEqual(tr["verdict"], "CLEAN_SHEET_REMASTER")
                self.assertGreaterEqual(len(tr["hard_triggers"]), 1)

    def test_concise_report_compacts_payload_preserving_remediation(self):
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
        self.assertLessEqual(len(concise["floating_occurrences_sample"]), 10)
        self.assertLessEqual(len(concise["intended_fit_candidates_sample"]), 8)
        self.assertLess(len(json.dumps(concise)), len(json.dumps(big)))

        # Verify caps + *_total_count + failure-first prioritization on all 6 verbose lists
        huge = dict(big)
        huge["failures"] = [{"check_id": f"f{i}", "remediation": "fix"} for i in range(25)]
        huge["warnings"] = [f"warn_{i}" for i in range(22)]
        huge["interferences"] = [{"body1": f"A{i}", "body2": "B", "volume_mm3": 1.0} for i in range(24)]
        huge["fastener_crash_interferences"] = [{"body1": f"S{i}", "body2": "H", "volume_mm3": 20.0} for i in range(20)]
        huge["clearance_checks"] = (
            [{"a": f"P{i}", "b": "Q", "status": "PASS", "measured_mm": 1.0} for i in range(25)]
            + [{"a": "LateFail", "b": "Q", "status": "FAIL", "measured_mm": 0.0}]
        )
        huge["dfm_findings"] = (
            [{"kind": "fdm_steep_overhang", "severity": "ADVISORY", "idx": i} for i in range(20)]
            + [{"kind": "fdm_air_bridged_cavity", "severity": "FAIL", "idx": 99}]
        )
        c2 = audit_design.build_concise_report(huge)
        self.assertTrue(c2["truncated"])
        self.assertEqual((len(c2["failures"]), c2["failures_total_count"]), (15, 25))
        self.assertEqual((len(c2["warnings"]), c2["warnings_total_count"]), (15, 22))
        self.assertEqual((len(c2["interferences"]), c2["interferences_total_count"]), (15, 24))
        self.assertEqual((len(c2["fastener_crash_interferences"]), c2["fastener_crash_interferences_total_count"]), (15, 20))
        self.assertEqual((len(c2["clearance_checks"]), c2["clearance_checks_total_count"]), (20, 26))
        self.assertEqual(c2["clearance_checks"][0]["status"], "FAIL")  # prioritized ahead of PASSes!
        self.assertEqual((len(c2["dfm_findings"]), c2["dfm_findings_total_count"]), (15, 21))
        self.assertEqual(c2["dfm_findings"][0]["severity"], "FAIL")  # prioritized ahead of ADVISORY!

    def test_expanded_timeline_group_and_human_legible_group_classification(self):
        grp = types.SimpleNamespace(name="ImportedMotor")
        tl_exp = ff.FakeTimeline([ff.FakeTimelineItem("F1", is_group=False, parent_group=grp)])
        rows = list(audit_design._iter_timeline(tl_exp))
        self.assertEqual(rows[0][2], "ImportedMotor")

        def _comp(name):
            return types.SimpleNamespace(name=name, attributes=ff.FakeAttributes())

        def _ent(otype, is_ref=False, comp=None):
            return types.SimpleNamespace(objectType=otype, isReferencedComponent=is_ref, component=comp)

        grps = [
            ff.FakeTimelineGroup("Purchased Hardware", [
                ff.FakeTimelineItem("Component Insert MJ5208:1", entity=_ent("adsk::fusion::Occurrence", is_ref=True, comp=_comp("MJ5208"))),
                ff.FakeTimelineItem("RG_Gearbox", entity=_ent("adsk::fusion::RigidGroup")),
            ]),
            ff.FakeTimelineGroup("Motor Mount", [
                ff.FakeTimelineItem(" Motor Mount:1", entity=_ent("adsk::fusion::Occurrence", is_ref=False, comp=_comp("Motor Mount"))),
                ff.FakeTimelineItem("SK_MM_Base", entity=_ent("adsk::fusion::Sketch")),
            ]),
            ff.FakeTimelineGroup("Vendor_Servo_STEP", [
                ff.FakeTimelineItem("Component Insert Vendor_Servo_STEP:1", entity=_ent("adsk::fusion::Occurrence", is_ref=False, comp=_comp("Vendor_Servo_STEP"))),
                ff.FakeTimelineItem("BaseFeature1", entity=_ent("adsk::fusion::BaseFeature")),
            ]),
            ff.FakeTimelineGroup("Bearings_Pack v4", [
                ff.FakeTimelineItem(" Bearings_Pack v4:1", entity=_ent("adsk::fusion::Occurrence", is_ref=False, comp=_comp("Bearings_Pack v4"))),
                ff.FakeTimelineItem("Ex1", entity=_ent("adsk::fusion::ExtrudeFeature")),
            ]),
        ]
        tl = types.SimpleNamespace(timelineGroups=ff.FakeCollection(grps), count=len(grps))
        imported = audit_design._imported_group_names(tl)
        self.assertNotIn("Purchased Hardware", imported)
        self.assertNotIn("Motor Mount", imported)
        self.assertIn("Vendor_Servo_STEP", imported)
        self.assertIn("Bearings_Pack v4", imported)

    def test_brief_clearances_unresolved_trips_violation(self):
        fake_root = types.SimpleNamespace(
            occurrences=ff.FakeCollection(),
            allOccurrences=ff.FakeCollection(),
            bRepBodies=ff.FakeCollection(),
        )
        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            brief = {"clearances": [{"a": "NonExistent:1", "b": "AlsoMissing:1", "min_mm": 0.5}]}
            results, violations = audit_design._evaluate_brief_clearances(fake_root, brief)
            self.assertEqual(results[0]["status"], "UNRESOLVED")
            self.assertEqual(len(violations), 1)

    def test_check_interferences_focus_tops_unmocked_exercises_real_record_keys(self):
        """Regression: focus_tops branch must use `rec['top']`/`rec['comp']` and `_bboxes_overlap` (no KeyError/NameError)."""
        def _mk_body(name, vol_cm3, bb_cm, tok):
            return types.SimpleNamespace(
                name=name, isSolid=True, isVisible=True, volume=vol_cm3,
                entityToken=tok, nativeObject=None,
                boundingBox=ff.FakeBoundingBox3D(bb_cm[:3], bb_cm[3:]),
            )

        def _mk_occ(name, comp_name, bodies):
            return types.SimpleNamespace(
                name=name, fullPathName=name, isVisible=True, isLightBulbOn=True,
                isReferencedComponent=False,
                component=types.SimpleNamespace(name=comp_name, attributes=ff.FakeAttributes()),
                bRepBodies=ff.FakeCollection(bodies),
                childOccurrences=ff.FakeCollection(),
            )

        b_a = _mk_body("BodyA", 10.0, (0, 0, 0, 2, 2, 2), "tok-a")
        b_b = _mk_body("BodyB", 10.0, (1, 0, 0, 3, 2, 2), "tok-b")
        b_c = _mk_body("BodyC", 10.0, (20, 0, 0, 22, 2, 2), "tok-c")
        occ_a = _mk_occ("Housing:1", "Housing", [b_a])
        occ_b = _mk_occ("Cover:1", "Cover", [b_b])
        occ_c = _mk_occ("FarBracket:1", "FarBracket", [b_c])
        root = types.SimpleNamespace(
            name="Root",
            bRepBodies=ff.FakeCollection(),
            occurrences=ff.FakeCollection([occ_a, occ_b, occ_c]),
            allOccurrences=ff.FakeCollection([occ_a, occ_b, occ_c]),
        )
        captured_batches = []
        inter_body = types.SimpleNamespace(volume=0.005)  # 5 mm^3
        inter_res = types.SimpleNamespace(entityOne=b_a, entityTwo=b_b, interferenceBody=inter_body)

        def _create_inter_in(col):
            captured_batches.append([col.item(i).name for i in range(col.count)])
            return types.SimpleNamespace(areCoincidentFacesIncluded=True)

        des = types.SimpleNamespace(
            rootComponent=root,
            createInterferenceInput=_create_inter_in,
            analyzeInterference=lambda inp: ff.FakeCollection([inter_res]),
        )
        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            out = audit_design.check_interferences(des, focus_tops=["Housing"])
        self.assertEqual(len(captured_batches), 1)
        self.assertEqual(set(captured_batches[0]), {"BodyA", "BodyB"})
        self.assertEqual(len(out["interferences"]), 1)

    def test_horizontal_small_bore_top_crown_exempt_and_underscore_fastener_out_of_band_flagged(self):
        # Top crown of a horizontal Ø3.2 mm bore has normal (0, -1, 0) (dot = -1.0); must be exempt BEFORE Branch 1!
        self.assertIsNone(
            audit_design.classify_fdm_face_overhang(
                (0, -1, 0), (0, 1, 0), 15.0, 0.0, 35.0, (3.2, 12.0),
                is_cylindrical_bore=True, bore_dia_mm=3.2,
            )
        )
        # Underscore-prefixed fastener `DIN912_M3x14` must parse M3 and flag tiny Ø1.4 mm bore as SUSPICIOUS_FIT!
        res = audit_design.classify_fastener_bore_fit("DIN912_M3x14", 1.4, False, overlap_frac=0.05, coaxial_err_mm=0.01)
        self.assertEqual(res["metric_size"], "M3")
        self.assertEqual(res["status"], "SUSPICIOUS_FIT")

    def test_scoped_check_interferences_prunes_disjoint_occs_skips_non_focus_volume_and_avoids_other_pairs(self):
        """Item 8: focus_tops prunes disjoint top-level occs via occ.boundingBox, skips non-focus volume, and checks only focus x (focus U other)."""
        vol_reads = {"focus": 0, "near_other": 0}

        class _VolCountingBody:
            def __init__(self, name, key, vol_cm3, bb_cm, tok):
                self.name = name
                self._key = key
                self._vol = vol_cm3
                self.isSolid = True
                self.isVisible = True
                self.entityToken = tok
                self.nativeObject = None
                self.boundingBox = ff.FakeBoundingBox3D(bb_cm[:3], bb_cm[3:])

            @property
            def volume(self):
                vol_reads[self._key] = vol_reads.get(self._key, 0) + 1
                return self._vol

        class _BoomIfDescendedOcc:
            name = "FarMotor:1"
            fullPathName = "FarMotor:1"
            isVisible = True
            isLightBulbOn = True
            isReferencedComponent = True
            component = types.SimpleNamespace(name="FarMotor", attributes=ff.FakeAttributes())
            boundingBox = ff.FakeBoundingBox3D((50, 50, 50), (60, 60, 60))

            @property
            def bRepBodies(self):
                raise AssertionError("Must prune disjoint top-level occ via occ.boundingBox BEFORE descending!")

            @property
            def childOccurrences(self):
                raise AssertionError("Must prune disjoint top-level occ BEFORE childOccurrences!")

        b_focus = _VolCountingBody("FocusBody", "focus", 10.0, (0, 0, 0, 2, 2, 2), "tok-f")
        b_near = _VolCountingBody("NearBody", "near_other", 8.0, (1, 0, 0, 3, 2, 2), "tok-n")
        occ_focus = types.SimpleNamespace(
            name="Housing:1", fullPathName="Housing:1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (2, 2, 2)),
            component=types.SimpleNamespace(name="Housing", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([b_focus]), childOccurrences=ff.FakeCollection(),
        )
        occ_near = types.SimpleNamespace(
            name="Cover:1", fullPathName="Cover:1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, boundingBox=ff.FakeBoundingBox3D((1, 0, 0), (3, 2, 2)),
            component=types.SimpleNamespace(name="Cover", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([b_near]), childOccurrences=ff.FakeCollection(),
        )
        root = types.SimpleNamespace(
            name="Root",
            bRepBodies=ff.FakeCollection(),
            occurrences=ff.FakeCollection([occ_focus, occ_near, _BoomIfDescendedOcc()]),
        )
        captured_batches = []
        des = types.SimpleNamespace(
            rootComponent=root,
            createInterferenceInput=lambda col: (
                captured_batches.append([col.item(i).name for i in range(col.count)])
                or types.SimpleNamespace(areCoincidentFacesIncluded=True)
            ),
            analyzeInterference=lambda inp: ff.FakeCollection([]),
        )
        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            out = audit_design.check_interferences(des, focus_tops=["Housing"])
        self.assertEqual(len(captured_batches), 1)
        self.assertEqual(set(captured_batches[0]), {"FocusBody", "NearBody"})
        self.assertEqual(vol_reads["near_other"], 0)  # non-focus volume skipped!
        self.assertEqual(out["checked_bodies"], 2)

        # Also verify when `body_records` IS provided: non-focus x non-focus overlapping pairs are NOT checked!
        b_o1 = _VolCountingBody("Other1", "o1", 5.0, (20, 0, 0, 22, 2, 2), "tok-o1")
        b_o2 = _VolCountingBody("Other2", "o2", 5.0, (21, 0, 0, 23, 2, 2), "tok-o2")
        pre_recs = [
            {"body": b_focus, "top": "Housing:1", "comp": "Housing", "path": "Housing:1/FocusBody", "bbox": (0, 0, 0, 2, 2, 2), "vol_mm3": 10000.0, "is_hw_leaf": False, "is_custom": True},
            {"body": b_o1, "top": "FarA:1", "comp": "FarA", "path": "FarA:1/Other1", "bbox": (20, 0, 0, 22, 2, 2), "vol_mm3": None, "is_hw_leaf": False, "is_custom": True},
            {"body": b_o2, "top": "FarB:1", "comp": "FarB", "path": "FarB:1/Other2", "bbox": (21, 0, 0, 23, 2, 2), "vol_mm3": None, "is_hw_leaf": False, "is_custom": True},
        ]
        captured_batches.clear()
        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            out2 = audit_design.check_interferences(des, focus_tops=["Housing"], body_records=pre_recs)
        self.assertEqual(captured_batches, [])
        self.assertEqual(out2["batches"], 0)

    def test_coaxial_collector_single_bbox_focus_pruning_and_matrix_focus_parts(self):
        """Item 8: `_collect_live_cylinders_for_coaxial` reads `f.boundingBox` once, prunes by `focus_bboxes_cm`, and `build_coaxial_alignment_matrix` filters by `focus_parts`."""
        bbox_reads = [0]

        class _CylFace:
            def __init__(self, ori_cm, radius_cm, bb_min_cm, bb_max_cm, area_cm2):
                self.geometry = types.SimpleNamespace(
                    surfaceType=2,
                    origin=ff.FakePoint3D(*ori_cm),
                    axis=ff.FakeVector3D(0.0, 1.0, 0.0),
                    radius=radius_cm,
                )
                self._bb = ff.FakeBoundingBox3D(bb_min_cm, bb_max_cm)
                self.pointOnFace = ff.FakePoint3D(ori_cm[0] + radius_cm, ori_cm[1] + 0.5, ori_cm[2])
                self.area = area_cm2
                # Inward normal (-1, 0, 0) for concave bore
                self.evaluator = types.SimpleNamespace(
                    getNormalAtPoint=lambda pt: (True, ff.FakeVector3D(-1.0, 0.0, 0.0))
                )

            @property
            def boundingBox(self):
                bbox_reads[0] += 1
                return self._bb

        cyl_face = _CylFace((1.0, 0.0, 0.0), 0.16, (0.84, 0.0, -0.16), (1.16, 1.0, 0.16), math.pi * 0.32 * 1.0)
        body_near = types.SimpleNamespace(
            name="NearB", isSolid=True, isVisible=True,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, -1.0), (2.0, 1.0, 1.0)),
            faces=ff.FakeCollection([cyl_face]),
        )
        occ_near = types.SimpleNamespace(
            name="Housing:1", isVisible=True, isLightBulbOn=True, isReferencedComponent=False,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, -1.0), (2.0, 1.0, 1.0)),
            component=types.SimpleNamespace(name="Housing", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([body_near]),
            childOccurrences=ff.FakeCollection(),
        )

        class _FarOcc:
            name = "FarPlate:1"
            isVisible = True
            isLightBulbOn = True
            isReferencedComponent = False
            boundingBox = ff.FakeBoundingBox3D((30.0, 0.0, 0.0), (35.0, 1.0, 1.0))
            component = types.SimpleNamespace(name="FarPlate", attributes=ff.FakeAttributes())
            childOccurrences = ff.FakeCollection()

            @property
            def bRepBodies(self):
                raise AssertionError("Disjoint occurrence must be pruned by focus_bboxes_cm!")

        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_near, _FarOcc()]),
        )
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.SurfaceTypes = types.SimpleNamespace(CylinderSurfaceType=2)
        fake_adsk.core.Cylinder = types.SimpleNamespace(cast=lambda g: g)
        with ff.patch_adsk([audit_design], fake_adsk):
            c_cyls, hw_cyls = audit_design._collect_live_cylinders_for_coaxial(
                root, focus_bboxes_cm=[(0.0, 0.0, -1.0, 2.0, 1.0, 1.0)]
            )
        self.assertEqual(len(c_cyls), 1)
        self.assertEqual(len(hw_cyls), 0)
        self.assertEqual(bbox_reads[0], 1)  # NO duplicate f.boundingBox read!

        # Verify `build_coaxial_alignment_matrix(focus_parts=...)` checks ONLY pairs touching focus_parts
        cyls = [
            {"part": "Housing", "body": "H", "origin_mm": (10.0, 0.0, 0.0), "axis": (0, 1, 0), "dia_mm": 3.2, "axial_span_mm": (0.0, 10.0)},
            {"part": "Cover", "body": "C", "origin_mm": (10.5, 10.0, 0.0), "axis": (0, 1, 0), "dia_mm": 3.2, "axial_span_mm": (10.0, 15.0)},
            {"part": "FarA", "body": "FA", "origin_mm": (90.0, 0.0, 0.0), "axis": (0, 1, 0), "dia_mm": 3.2, "axial_span_mm": (0.0, 10.0)},
            {"part": "FarB", "body": "FB", "origin_mm": (90.6, 10.0, 0.0), "axis": (0, 1, 0), "dia_mm": 3.2, "axial_span_mm": (10.0, 15.0)},
        ]
        full_mat = audit_design.build_coaxial_alignment_matrix(cyls)
        self.assertEqual(full_mat["misaligned_count"], 2)
        scoped_mat = audit_design.build_coaxial_alignment_matrix(cyls, focus_parts=["Housing"])
        self.assertEqual(scoped_mat["misaligned_count"], 1)
        self.assertEqual(scoped_mat["misaligned_pairs"][0]["part_a"], "Housing")
        self.assertEqual(scoped_mat["misaligned_pairs"][0]["part_b"], "Cover")

    def test_single_pass_fdm_static_dfm_scan_and_cots_pruned_walk(self):
        """Items 8 & 10: FDM `_static_dfm_scan` visits `body.faces` strictly ONCE, defers sacrificial CB resolution, and prunes COTS subtrees."""
        class _CountingFaces(ff.FakeCollection):
            def __init__(self, items):
                super().__init__(items)
                self.item_reads = 0

            def item(self, index):
                self.item_reads += 1
                return super().item(index)

        class _Vec(ff.FakeVector3D):
            @property
            def length(self):
                return math.sqrt(self.x ** 2 + self.y ** 2 + self.z ** 2)

            def dotProduct(self, other):
                return self.x * other.x + self.y * other.y + self.z * other.z

            def crossProduct(self, other):
                return _Vec(
                    self.y * other.z - self.z * other.y,
                    self.z * other.x - self.x * other.z,
                    self.x * other.y - self.y * other.x,
                )

        def _planar_face(normal_xyz, pt_cm, bb_min_cm, bb_max_cm, area_cm2):
            n = _Vec(*normal_xyz)
            return types.SimpleNamespace(
                geometry=types.SimpleNamespace(surfaceType=0),
                pointOnFace=ff.FakePoint3D(*pt_cm),
                boundingBox=ff.FakeBoundingBox3D(bb_min_cm, bb_max_cm),
                area=area_cm2,
                edges=ff.FakeCollection(),
                evaluator=types.SimpleNamespace(getNormalAtPoint=lambda p: (True, _Vec(n.x, n.y, n.z))),
            )

        # Order matters: sacrificial CB down-face appears BEFORE its matching up-face (+0.2 mm above)
        f_cb_down = _planar_face((0, -1, 0), (1.0, 1.0, 1.0), (0.7, 1.0, 0.7), (1.3, 1.0, 1.3), 0.28)
        f_air_cavity = _planar_face((0, -1, 0), (5.0, 1.5, 5.0), (4.0, 1.5, 4.0), (6.0, 1.5, 6.0), 4.0)
        f_cb_up = _planar_face((0, 1, 0), (1.0, 1.02, 1.0), (0.7, 1.02, 0.7), (1.3, 1.02, 1.3), 0.28)
        faces = _CountingFaces([f_cb_down, f_air_cavity, f_cb_up])

        body = types.SimpleNamespace(
            name="MountBody", isSolid=True, isVisible=True,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (8, 3, 8)),
            faces=faces,
        )
        comp = types.SimpleNamespace(name="Mount", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([body]))
        occ_custom = types.SimpleNamespace(
            name="Mount:1", isVisible=True, isLightBulbOn=True, isReferencedComponent=False,
            component=comp, bRepBodies=ff.FakeCollection([body]), childOccurrences=ff.FakeCollection(),
        )

        class _LinkedCotsOcc:
            name = "BigMotor:1"
            isVisible = True
            isLightBulbOn = True
            isReferencedComponent = True
            component = types.SimpleNamespace(name="BigMotor", attributes=ff.FakeAttributes())

            @property
            def childOccurrences(self):
                raise AssertionError("Must NOT descend into linked COTS subtree!")

        class _RootNoAllOccs:
            name = "Root"
            occurrences = ff.FakeCollection([occ_custom, _LinkedCotsOcc()])
            bRepBodies = ff.FakeCollection()

            @property
            def allOccurrences(self):
                raise AssertionError("_static_dfm_scan must use top-down _walk_custom_occs, NEVER root.allOccurrences!")

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.Vector3D = _Vec
        fake_adsk.core.SurfaceTypes = types.SimpleNamespace(PlaneSurfaceType=0, CylinderSurfaceType=2, TorusSurfaceType=4)
        brief = {"parts": {"Mount": {"process": "fdm", "primary_axis": [0, 1, 0]}}}

        with ff.patch_adsk([audit_design], fake_adsk):
            findings = audit_design._static_dfm_scan(_RootNoAllOccs(), brief)

        # Strictly ONE pass over `body.faces`!
        self.assertEqual(faces.item_reads, faces.count)
        # Sacrificial CB exempted despite appearing before up-face; real air cavity flagged!
        self.assertEqual(len(findings), 1)
        self.assertEqual(findings[0]["kind"], "fdm_air_bridged_cavity")
        self.assertEqual(findings[0]["severity"], "FAIL")

    def test_evaluate_brief_clearances_uses_one_pass_index_and_resolved_pairs_cache(self):
        """Items 8 & 10: `_evaluate_brief_clearances` resolves via 1-pass index and honors `resolved_pairs`."""
        occ_a = types.SimpleNamespace(name="Housing:1", fullPathName="Housing:1", component=types.SimpleNamespace(name="Housing"))
        occ_b = types.SimpleNamespace(name="Rotor:1", fullPathName="Motor:1+Rotor:1", component=types.SimpleNamespace(name="Rotor"))

        class _CountingColl(ff.FakeCollection):
            def __init__(self, items):
                super().__init__(items)
                self.reads = 0

            def item(self, i):
                self.reads += 1
                return super().item(i)

        all_occs = _CountingColl([occ_a, occ_b])
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_a]),
            allOccurrences=all_occs,
            bRepBodies=ff.FakeCollection(),
        )
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.Application.get().measureManager = types.SimpleNamespace(
            measureMinimumDistance=lambda a, b: types.SimpleNamespace(value=0.12)  # 1.2 mm
        )
        brief = {
            "clearances": [
                {"a": "Housing", "b": "Motor:1+Rotor:1", "min_mm": 0.5},
                {"a": "Housing:1", "b": "Rotor", "min_mm": 0.5},
            ]
        }
        cache = {}
        with ff.patch_adsk([audit_design], fake_adsk):
            checks, viols = audit_design._evaluate_brief_clearances(root, brief, resolved_pairs=cache)
            # 1-pass index built once (2 items read, NOT 4x per spec!)
            self.assertEqual(all_occs.reads, 2)
            self.assertEqual(len(viols), 0)
            self.assertEqual(len(checks), 2)
            self.assertEqual(len(cache), 2)
            # Second call with populated `resolved_pairs` does ZERO occurrence reads!
            checks2, viols2 = audit_design._evaluate_brief_clearances(root, brief, resolved_pairs=cache)
            self.assertEqual(all_occs.reads, 2)
            self.assertEqual(len(viols2), 0)
            self.assertEqual(len(checks2), 2)

    def test_pin_ground_state_node_does_not_trigger_overlapping_group(self):
        occ_ent = types.SimpleNamespace(entityToken="TOK_HOUSING_OCC", objectType="adsk::fusion::Occurrence")
        grp_part = types.SimpleNamespace(
            name="Blower Housing",
            count=1,
            item=lambda k: types.SimpleNamespace(name="Blower Housing:1", entity=occ_ent),
        )
        grp_joints = types.SimpleNamespace(
            name="Assembly Joints",
            count=1,
            item=lambda k: types.SimpleNamespace(name="Pin1", entity=occ_ent),
        )
        tl = types.SimpleNamespace(timelineGroups=ff.FakeCollection([grp_part, grp_joints]))
        issues = audit_design._detect_duplicate_timeline_groups(tl)
        self.assertEqual(issues, [])

    def test_concise_report_clean_pass_omits_empty_failure_lists_and_note(self):
        import json

        clean = {
            "verdict": "PASS",
            "document": "CleanAsm",
            "creation_id": "cid-clean",
            "saved_to_project": True,
            "design_type": "Parametric",
            "units": "mm",
            "design_brief_declared": True,
            "component_count": 3,
            "top_level_occurrences": [{"name": "Housing:1"}, {"name": "Rotor:1"}],
            "rule1_root_bodies": 0,
            "timeline_count": 4,
            "timeline_leaf_count": 18,
            "timeline_groups": 3,
            "user_parameters": [{"name": "wall_t", "expr": "2 mm"}],
            "checked_interference_bodies": 2,
            "kinematic_joints": [],
            "failures": [],
            "fail_reasons": [],
            "warnings": [],
            "interferences": [],
            "fastener_crash_interferences": [],
            "unhealthy_features": [],
            "banned_features": [],
            "snapshots": [],
            "floating_occurrences": [],
            "hidden_occurrences": [],
            "hidden_custom_bodies": [],
            "sliver_or_surface_bodies": [],
            "custom_materials_mass": [],
            "intended_fit_candidates": [],
            "custom_scope": {
                "sketches_total": 6,
                "fully_constrained": 6,
                "fixed_sketch_entities": [],
                "unconstrained_sketches": [],
                "sketch_placement": {},
                "offset_planes_per_comp": {},
            },
        }
        concise = audit_design.build_concise_report(clean)
        self.assertNotIn("note", concise)
        self.assertNotIn("failures", concise)
        self.assertNotIn("interferences", concise)
        self.assertNotIn("keepout_violations", concise)
        self.assertLess(len(json.dumps(concise, separators=(",", ":"))), 1200)

    def test_structural_insert_not_hardware_leaf_and_keepout_helpers(self):
        """Structural parts like 'Battery Insert' must NOT be misclassified as fasteners; keep-outs & Air placeholders must classify cleanly."""
        import _geom_math
        self.assertFalse(audit_design._is_hardware_leaf("Battery Insert:1", "Body1", "Battery Insert:1"))
        self.assertFalse(audit_design._is_hardware_leaf("Battery Door:1", "Body1", "Battery Door:1"))
        self.assertTrue(audit_design._is_hardware_leaf("M3 Heat-Set Insert:1", "Body1", "M3 Heat-Set Insert:1"))
        self.assertTrue(_geom_math.is_keepout_entity("ANTENNA NO GO ZONE"))
        self.assertTrue(_geom_math.is_keepout_entity("USB C CUTAWAY"))
        self.assertTrue(_geom_math.is_keepout_entity("KEEP_OUT_Cable"))
        self.assertTrue(_geom_math.is_keepout_entity("Lidar_FOV"))
        self.assertTrue(_geom_math.is_ref_or_placeholder("Sun Gear Carrier Placeholder"))
        self.assertTrue(_geom_math.is_ref_or_placeholder("Body1", "", "Air"))
        # Real battery stand-ins MUST remain physical solids!
        self.assertFalse(_geom_math.is_ref_or_placeholder("Body1", "Spektrum 22.2V 4000mAh Stand In", "ABS Plastic"))

    def test_keepout_collection_even_when_hidden_and_violation_detection(self):
        """Hidden NO GO zones and visible Air CUTAWAY zones are skipped from physical/hidden buckets and enforced by check_keepout_violations()."""
        ko_hidden = types.SimpleNamespace(
            name="ANTENNA NO GO ZONE", isSolid=True, isVisible=False, entityToken="tok_ko_ant",
            material=types.SimpleNamespace(name="Air"),
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            volume=8.0, nativeObject=None,
        )
        ko_visible = types.SimpleNamespace(
            name="USB C CUTAWAY", isSolid=True, isVisible=True, entityToken="tok_ko_usb",
            material=types.SimpleNamespace(name="Air"),
            boundingBox=ff.FakeBoundingBox3D((5.0, 0.0, 0.0), (6.0, 1.0, 1.0)),
            volume=1.0, nativeObject=None,
        )
        placeholder = types.SimpleNamespace(
            name="Carrier Placeholder", isSolid=True, isVisible=True, entityToken="tok_ph",
            material=types.SimpleNamespace(name="Air"),
            boundingBox=ff.FakeBoundingBox3D((9.0, 0.0, 0.0), (10.0, 1.0, 1.0)),
            volume=1.0, nativeObject=None,
        )
        intruder = types.SimpleNamespace(
            name="Body1", isSolid=True, isVisible=True, entityToken="tok_shroud",
            material=types.SimpleNamespace(name="PA6-CF"),
            boundingBox=ff.FakeBoundingBox3D((1.0, 0.0, 0.0), (3.0, 2.0, 2.0)),
            volume=8.0, nativeObject=None,
        )
        pcb_occ = types.SimpleNamespace(
            name="SCOUT_PCB:1", fullPathName="SCOUT_PCB:1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=True,
            component=types.SimpleNamespace(name="SCOUT_PCB", attributes=ff.FakeAttributes()),
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (10.0, 2.0, 2.0)),
            bRepBodies=ff.FakeCollection([ko_hidden, ko_visible, placeholder]),
            childOccurrences=ff.FakeCollection(),
        )
        shroud_occ = types.SimpleNamespace(
            name="Front Shroud:1", fullPathName="Front Shroud:1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False,
            component=types.SimpleNamespace(name="Front Shroud", attributes=ff.FakeAttributes()),
            boundingBox=ff.FakeBoundingBox3D((1.0, 0.0, 0.0), (3.0, 2.0, 2.0)),
            bRepBodies=ff.FakeCollection([intruder]),
            childOccurrences=ff.FakeCollection(),
        )
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection(),
            occurrences=ff.FakeCollection([pcb_occ, shroud_occ]),
        )
        rep = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
        keepouts = []
        recs = audit_design._collect_all_solids(root, rep, keepout_out=keepouts)
        self.assertEqual([r["path"] for r in recs], ["Front Shroud:1/Body1"])
        self.assertEqual(len(keepouts), 2)
        self.assertEqual({k["path"] for k in keepouts}, {"SCOUT_PCB:1/ANTENNA NO GO ZONE", "SCOUT_PCB:1/USB C CUTAWAY"})
        self.assertEqual(rep["hidden_custom_bodies"], [])

        fake_adsk = ff.build_fake_adsk()

        class _FakeDesign:
            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=True)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                if len(items) == 2 and {items[0].entityToken, items[1].entityToken} == {"tok_ko_ant", "tok_shroud"}:
                    res = types.SimpleNamespace(
                        entityOne=items[0], entityTwo=items[1],
                        interferenceBody=types.SimpleNamespace(volume=0.05),
                    )
                    return ff.FakeCollection([res])
                return ff.FakeCollection([])

        with ff.patch_adsk([audit_design], fake_adsk):
            viols = audit_design.check_keepout_violations(_FakeDesign(), recs, keepouts)
        self.assertEqual(len(viols), 1)
        self.assertEqual(viols[0]["keepout"], "SCOUT_PCB:1/ANTENNA NO GO ZONE")
        self.assertFalse(viols[0]["keepout_visible"])
        self.assertEqual(viols[0]["intruder"], "Front Shroud:1/Body1")
        self.assertEqual(viols[0]["volume_mm3"], 50.0)

    def test_audit_timeline_hygiene_catches_all_bloat_patterns_and_passes_clean_part(self):
        """audit_timeline_hygiene() catches expanded groups, orphans, coplanar cuts, extruded holes, plane spam, mirror dupes, and aux combines."""
        v3 = lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)

        def _make_sk(name, tok, offset_cm=0.0, ref_plane=None):
            return types.SimpleNamespace(
                name=name, entityToken=tok,
                xDirection=v3(1.0, 0.0, 0.0), yDirection=v3(0.0, 1.0, 0.0),
                origin=v3(0.0, 0.0, offset_cm), referencePlane=ref_plane,
            )

        def _make_ext(name, tok, sk, *, op=1, depth_cm=0.5, circle_d_mm=None, bbox_mm=None):
            prof = types.SimpleNamespace(parentSketch=sk, profileLoops=ff.FakeCollection(), circle_diameter_mm=circle_d_mm)
            ed = types.SimpleNamespace(objectType="adsk::fusion::DistanceExtentDefinition", distance=types.SimpleNamespace(value=depth_cm))
            return types.SimpleNamespace(
                name=name, entityToken=tok, operation=op, profile=prof,
                startExtent=None, extentOne=ed, taperAngleOne=None,
                isSuppressed=False, faces=ff.FakeCollection(), bbox_mm=bbox_mm,
            )

        cp1 = types.SimpleNamespace(name="PL_A", entityToken="cp1", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 2.0)))
        cp2 = types.SimpleNamespace(name="PL_B", entityToken="cp2", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 2.0)))
        cp3 = types.SimpleNamespace(name="PL_C", entityToken="cp3", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 3.0)))
        cp4 = types.SimpleNamespace(name="PL_D", entityToken="cp4", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 4.0)))

        sk1 = _make_sk("SK_P1", "sk1", 2.0, cp1)
        sk2 = _make_sk("SK_P2", "sk2", 2.0, cp2)
        sk3 = _make_sk("SK_H1", "sk3", 0.0)
        e1 = _make_ext("CUT_Left", "e1", sk1, op=1, depth_cm=0.5, bbox_mm=[-20.0, -5.0, 15.0, -10.0, 5.0, 20.0])
        e2 = _make_ext("CUT_Right", "e2", sk2, op=1, depth_cm=0.5, bbox_mm=[10.0, -5.0, 15.0, 20.0, 5.0, 20.0])
        e3 = _make_ext("HOLE_M3", "e3", sk3, op=1, depth_cm=1.0, circle_d_mm=3.4)
        cb = types.SimpleNamespace(name="CUT_WedgeBevel", operation=1, isSuppressed=False)

        feats = types.SimpleNamespace(
            count=12,
            extrudeFeatures=ff.FakeCollection([e1, e2, e3]),
            combineFeatures=ff.FakeCollection([cb]),
            mirrorFeatures=ff.FakeCollection(),
            loftFeatures=ff.FakeCollection(),
            shellFeatures=ff.FakeCollection(),
            splitBodyFeatures=ff.FakeCollection(),
        )
        body = types.SimpleNamespace(name="Part", isSolid=True, isVisible=True)
        comp = types.SimpleNamespace(
            name="MessyPart", entityToken="comp_messy",
            constructionPlanes=ff.FakeCollection([cp1, cp2, cp3, cp4]),
            sketches=ff.FakeCollection([sk1, sk2, sk3]),
            features=feats,
            bRepBodies=ff.FakeCollection([body]),
            attributes=ff.FakeAttributes(),
        )
        occ = types.SimpleNamespace(
            name="MessyPart:1", isReferencedComponent=False, component=comp,
            isVisible=True, isLightBulbOn=True,
        )
        root = types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([occ]))

        grp = ff.FakeTimelineGroup("MessyPart", [ff.FakeTimelineItem(f"f{i}") for i in range(6)])
        grp.isCollapsed = False
        orphan = ff.FakeTimelineItem("CUT_Orphan", health_state=1, error_msg="Profile missing")
        tl = types.SimpleNamespace(
            count=2,
            item=lambda i: [grp, orphan][i],
            timelineGroups=ff.FakeCollection([grp]),
        )
        des = types.SimpleNamespace(rootComponent=root, timeline=tl, attributes=ff.FakeAttributes())

        fake_adsk = ff.build_fake_adsk()
        with ff.patch_adsk([audit_design], fake_adsk):
            res = audit_design.audit_timeline_hygiene(des, packet={"part_feature_counts": {"MessyPart": 6}})
        self.assertEqual(res["verdict"], "FAIL")
        self.assertEqual(len(res["expanded_groups"]), 1)
        self.assertEqual(len(res["global_unhealthy"]), 1)
        self.assertEqual(len(res["ungrouped_items"]), 1)
        self.assertEqual(len(res["coplanar_duplicate_cuts"]), 1)
        self.assertEqual(len(res["extruded_fastener_holes"]), 1)
        self.assertEqual(len(res["duplicate_construction_planes"]), 1)
        self.assertEqual(len(res["high_plane_ratio_components"]), 1)
        self.assertEqual(len(res["mirror_duplicate_features"]), 1)
        self.assertEqual(len(res["aux_cutter_combines"]), 1)
        self.assertEqual(len(res["feature_budget_exceeded"]), 1)

        # Clean consolidated component passes with zero failures
        clean_feats = types.SimpleNamespace(
            count=3,
            extrudeFeatures=ff.FakeCollection([_make_ext("CUT_AllPockets", "ce1", sk1, op=1, depth_cm=0.5)]),
            combineFeatures=ff.FakeCollection([types.SimpleNamespace(name="Lip_Combine", operation=1, isSuppressed=False)]),
            mirrorFeatures=ff.FakeCollection(),
            loftFeatures=ff.FakeCollection(),
            shellFeatures=ff.FakeCollection(),
            splitBodyFeatures=ff.FakeCollection(),
        )
        clean_comp = types.SimpleNamespace(
            name="CleanPart", entityToken="comp_clean",
            constructionPlanes=ff.FakeCollection([cp1]),
            sketches=ff.FakeCollection([sk1]),
            features=clean_feats,
            bRepBodies=ff.FakeCollection([body]),
            attributes=ff.FakeAttributes(),
        )
        clean_occ = types.SimpleNamespace(name="CleanPart:1", isReferencedComponent=False, component=clean_comp)
        cgrp = ff.FakeTimelineGroup("CleanPart", [ff.FakeTimelineItem("c1"), ff.FakeTimelineItem("c2")])
        cgrp.isCollapsed = True
        ctl = types.SimpleNamespace(count=1, item=lambda i: cgrp, timelineGroups=ff.FakeCollection([cgrp]))
        cdes = types.SimpleNamespace(
            rootComponent=types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([clean_occ])),
            timeline=ctl,
            attributes=ff.FakeAttributes(),
        )
        with ff.patch_adsk([audit_design], fake_adsk):
            cres = audit_design.audit_timeline_hygiene(cdes)
        self.assertEqual(cres["verdict"], "PASS", cres["reasons"])

    def test_wave2_hygiene_edge_cases_annulus_boss_lip_nested_cp_fallback_and_budget(self):
        """Wave-2 fixes: C1 plane-sig fallback, C2 nested/Root walk, H7 annulus & boss clearance, H8 CB_Lip_Cut & Intersect, H10 Hole/Mirror budget exemption."""
        v3 = lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)

        class _ThrowingSketch:
            def __init__(self, name, tok, offset_cm):
                self.name = name
                self.entityToken = tok
                self.xDirection = v3(1.0, 0.0, 0.0)
                self.yDirection = v3(0.0, 1.0, 0.0)
                self.origin = v3(0.0, 0.0, offset_cm)

            @property
            def referencePlane(self):
                raise RuntimeError("InternalValidationError: face/plane inaccessible")

        # 1. Annular O-ring groove (2 loops!) and Ø10mm RearBoss cut are NOT fastener holes
        circ_curve = types.SimpleNamespace(geometry=types.SimpleNamespace(curveType=2, objectType="adsk::core::Circle3D", radius=0.5))
        lp_out = types.SimpleNamespace(isOuter=True, profileCurves=ff.FakeCollection([circ_curve]))
        lp_in = types.SimpleNamespace(isOuter=False, profileCurves=ff.FakeCollection([circ_curve]))
        annular_prof = types.SimpleNamespace(profileLoops=ff.FakeCollection([lp_out, lp_in]))
        single_10mm_prof = types.SimpleNamespace(profileLoops=ff.FakeCollection([lp_out]))
        f_oring = types.SimpleNamespace(name="CUT_ORingGroove", profile=annular_prof)
        f_boss = types.SimpleNamespace(name="CUT_BattInsert_RearBoss", profile=single_10mm_prof)
        f_m3 = types.SimpleNamespace(name="CUT_M3_Bolt", profile=types.SimpleNamespace(
            profileLoops=ff.FakeCollection([types.SimpleNamespace(
                isOuter=True,
                profileCurves=ff.FakeCollection([types.SimpleNamespace(geometry=types.SimpleNamespace(curveType=2, objectType="adsk::core::Circle3D", radius=0.17))])
            )])
        ))
        self.assertIsNone(audit_design._extrude_fastener_circle_diameters_mm(f_oring))
        self.assertIsNone(audit_design._extrude_fastener_circle_diameters_mm(f_boss))
        self.assertEqual(audit_design._extrude_fastener_circle_diameters_mm(f_m3), [3.4])

        # 2. C1 + C2 + H8 + H10: nested sub-assembly comp with throwing referencePlane, CB_Lip_Cut exempt, Intersect flagged, Hole/Mirror excluded from budget
        cp_a = types.SimpleNamespace(name="PL_A", entityToken="t_cpa", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 1.5)))
        cp_b = types.SimpleNamespace(name="PL_B", entityToken="t_cpb", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 2.5)))
        cp_c = types.SimpleNamespace(name="PL_C", entityToken="t_cpc", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, 3.5)))
        sks = [_ThrowingSketch(f"SK_{i}", f"sk_{i}", off) for i, off in enumerate((1.5, 2.5, 3.5, 0.0))]
        sub_feats = types.SimpleNamespace(
            count=11,  # 11 total, minus 4 holes/mirrors -> 7 <= limit 8!
            extrudeFeatures=ff.FakeCollection([]),
            holeFeatures=ff.FakeCollection([1, 2, 3]),
            mirrorFeatures=ff.FakeCollection([1]),
            combineFeatures=ff.FakeCollection([
                types.SimpleNamespace(name="CB_Lip_Cut", operation=1, isSuppressed=False),
                types.SimpleNamespace(name="COMB_TrimIntersect", operation=2, isSuppressed=False),
            ]),
            loftFeatures=ff.FakeCollection([]),
            shellFeatures=ff.FakeCollection([]),
            splitBodyFeatures=ff.FakeCollection([]),
        )
        sub_comp = types.SimpleNamespace(
            name="NestedLeaf", entityToken="comp_nested",
            constructionPlanes=ff.FakeCollection([cp_a, cp_b, cp_c]),
            sketches=ff.FakeCollection(sks),
            features=sub_feats,
            bRepBodies=ff.FakeCollection([
                types.SimpleNamespace(name="NestedLeaf", isSolid=True, isVisible=True),
                types.SimpleNamespace(name="REF_Keepout", isSolid=True, isVisible=True),
            ]),
            attributes=ff.FakeAttributes(),
        )
        leaf_occ = types.SimpleNamespace(name="NestedLeaf:1", isReferencedComponent=False, component=sub_comp, childOccurrences=ff.FakeCollection([]))
        asm_comp = types.SimpleNamespace(name="SubAsm", entityToken="comp_asm", constructionPlanes=ff.FakeCollection([]), sketches=ff.FakeCollection([]), features=None, bRepBodies=ff.FakeCollection([]), attributes=ff.FakeAttributes())
        asm_occ = types.SimpleNamespace(name="SubAsm:1", isReferencedComponent=False, component=asm_comp, childOccurrences=ff.FakeCollection([leaf_occ]))
        tl = types.SimpleNamespace(count=0, item=lambda i: None, timelineGroups=ff.FakeCollection([]))
        des = types.SimpleNamespace(
            rootComponent=types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([asm_occ]), bRepBodies=ff.FakeCollection([])),
            timeline=tl,
            attributes=ff.FakeAttributes(),
        )
        res = audit_design.audit_timeline_hygiene(des, packet={"part_feature_counts": {"NestedLeaf": 8}})
        # C1 fallback caught 3/4 = 0.75 > 0.35 local_cp_sketches!
        self.assertEqual(len(res["high_plane_ratio_components"]), 1)
        self.assertEqual(res["high_plane_ratio_components"][0]["local_cp_sketches"], 3)
        # H8: CB_Lip_Cut exempt, COMB_TrimIntersect flagged (even with REF_Keepout present!)
        self.assertEqual([a["feature"] for a in res["aux_cutter_combines"]], ["COMB_TrimIntersect"])
        # H10: HoleFeature + MirrorFeature excluded -> 11 - 4 = 7 <= 8 (PASS!)
        self.assertEqual(res["feature_budget_exceeded"], [])


if __name__ == "__main__":
    unittest.main()

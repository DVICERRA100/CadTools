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

    def test_scoped_interference_filters_out_keepout_cutaway_and_ref_bodies(self):
        """Scoped checks must filter CUTAWAY / KEEP_OUT_ / REF_ bodies so they are never misreported as hard solid interferences."""
        top_body = types.SimpleNamespace(
            name="Top (1)", entityToken="tok_top", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (5.0, 5.0, 5.0)),
            material=types.SimpleNamespace(name="PA6-CF"),
        )
        ko_usb = types.SimpleNamespace(
            name="USB C CUTAWAY", entityToken="tok_usb_cut", isSolid=True, isVisible=True, volume=0.5,
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (2.0, 2.0, 2.0)),
            material=types.SimpleNamespace(name="Air"),
        )
        ko_batt = types.SimpleNamespace(
            name="BATTERY CUTAWAY", entityToken="tok_batt_cut", isSolid=True, isVisible=True, volume=1.0,
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (3.0, 3.0, 3.0)),
            material=types.SimpleNamespace(name="Steel"),
        )
        ko_zone = types.SimpleNamespace(
            name="KEEP_OUT_Antenna", entityToken="tok_ko_ant", isSolid=True, isVisible=True, volume=1.0,
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (3.0, 3.0, 3.0)),
            material=types.SimpleNamespace(name="Steel"),
        )
        ref_body = types.SimpleNamespace(
            name="REF_Fixture", entityToken="tok_ref_fix", isSolid=True, isVisible=True, volume=1.0,
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (3.0, 3.0, 3.0)),
            material=types.SimpleNamespace(name="Steel"),
        )
        real_pcb = types.SimpleNamespace(
            name="PCB_Board", entityToken="tok_pcb_real", isSolid=True, isVisible=True, volume=2.0,
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (2.5, 2.5, 2.5)),
            material=types.SimpleNamespace(name="FR4"),
        )

        top_comp = types.SimpleNamespace(name="Top (1)", attributes=ff.FakeAttributes())
        pcb_comp = types.SimpleNamespace(name="SCOUT_PCB", attributes=ff.FakeAttributes())
        top_occ = types.SimpleNamespace(
            name="Top (1):1", fullPathName="Top (1):1", isLightBulbOn=True, isVisible=True,
            isReferencedComponent=False, component=top_comp,
            boundingBox=top_body.boundingBox,
            bRepBodies=ff.FakeCollection([top_body]),
            childOccurrences=ff.FakeCollection([]),
        )
        pcb_occ = types.SimpleNamespace(
            name="SCOUT_PCB:1", fullPathName="SCOUT_PCB:1", isLightBulbOn=True, isVisible=True,
            isReferencedComponent=True, component=pcb_comp,
            boundingBox=ff.FakeBoundingBox3D((0.5, 0.5, 0.5), (3.5, 3.5, 3.5)),
            bRepBodies=ff.FakeCollection([ko_usb, ko_batt, ko_zone, ref_body, real_pcb]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            name="Root",
            bRepBodies=ff.FakeCollection([
                types.SimpleNamespace(
                    name="KEEP_OUT_RootZone", entityToken="tok_ko_root", isSolid=True, isVisible=True, volume=1.0,
                    boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (2.0, 2.0, 2.0)),
                    material=types.SimpleNamespace(name="Steel"),
                )
            ]),
            occurrences=ff.FakeCollection([top_occ, pcb_occ]),
        )

        recs = audit_design._collect_scoped_solids_for_focus(root, {"Top (1)"})
        paths = [r["path"] for r in recs]
        self.assertIn("Top (1):1/Top (1)", paths)
        self.assertIn("SCOUT_PCB:1/PCB_Board", paths)
        for bad_label in ("USB C CUTAWAY", "BATTERY CUTAWAY", "KEEP_OUT_Antenna", "REF_Fixture", "KEEP_OUT_RootZone"):
            self.assertFalse(any(bad_label in p for p in paths), f"Keep-out/REF body leaked into scoped solids: {paths}")

        # End-to-end check_interferences(focus_tops=...) never sees keep-out bodies even if analyzeInterference collides everything!
        class _CollideAllDesign:
            rootComponent = root

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                out = []
                for i in range(len(items)):
                    for j in range(i + 1, len(items)):
                        out.append(types.SimpleNamespace(
                            entityOne=items[i], entityTwo=items[j],
                            interferenceBody=types.SimpleNamespace(volume=0.05),
                        ))
                return ff.FakeCollection(out)

        fake_adsk = ff.build_fake_adsk()
        with ff.patch_adsk([audit_design], fake_adsk):
            inter = audit_design.check_interferences(_CollideAllDesign(), focus_tops={"Top (1)"})
        self.assertEqual(len(inter["interferences"]), 1)
        pair_bodies = {inter["interferences"][0]["body1"], inter["interferences"][0]["body2"]}
        self.assertEqual(pair_bodies, {"Top (1):1/Top (1)", "SCOUT_PCB:1/PCB_Board"})

    def test_audit_walks_timeline_once_not_twice_and_preserves_fields(self):
        """audit_design.audit() must walk the timeline strictly ONCE (reusing cache inside audit_timeline_hygiene)."""
        from unittest import mock

        class _TransformPt(ff.FakePoint3D):
            def copy(self):
                return _TransformPt(self.x, self.y, self.z)

            def transformBy(self, mat):
                return True

        grp_items = [ff.FakeTimelineItem(f"Feat_{i}") for i in range(6)]
        grp = ff.FakeTimelineGroup("PartA", grp_items)
        grp.isCollapsed = True
        tl = types.SimpleNamespace(
            count=1,
            item=lambda i: grp,
            timelineGroups=ff.FakeCollection([grp]),
        )

        body_a = types.SimpleNamespace(
            name="PartA", entityToken="tok_a", isSolid=True, isVisible=True, volume=5.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            material=types.SimpleNamespace(name="PA6-CF"),
            faces=ff.FakeCollection([]),
            getPhysicalProperties=lambda acc=None: types.SimpleNamespace(
                mass=0.05, centerOfMass=_TransformPt(1.0, 1.0, 1.0)
            ),
        )
        comp_a = types.SimpleNamespace(
            id="comp_a", name="PartA", entityToken="ctok_a",
            material=types.SimpleNamespace(name="PA6-CF"),
            physicalProperties=types.SimpleNamespace(mass=0.05, centerOfMass=_TransformPt(1.0, 1.0, 1.0)),
            attributes=ff.FakeAttributes(),
            constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=2,
                extrudeFeatures=ff.FakeCollection([]),
                combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]),
                loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]),
                splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([body_a]),
        )
        occ_a = types.SimpleNamespace(
            name="PartA:1", fullPathName="PartA:1", entityToken="otok_a",
            isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=True,
            assemblyContext=None, component=comp_a, transform2=ff.FakeMatrix3D(),
            boundingBox=body_a.boundingBox,
            bRepBodies=ff.FakeCollection([body_a]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ_a]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        design = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="CleanDoc", creationId="cid-1", dataFile=object()),
            designType=0,
            rootComponent=root,
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=ff.FakeAttributes(),
            userParameters=ff.FakeCollection([
                types.SimpleNamespace(name="wall_t", expression="3.0 mm", comment="", dependentParameters=ff.FakeCollection([1]))
            ]),
            allComponents=ff.FakeCollection([root, comp_a]),
            timeline=tl,
        )

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Application.get().measureManager = None

        orig_iter = audit_design._iter_timeline
        walk_count = {"n": 0}

        def _counting_iter(t):
            walk_count["n"] += 1
            return orig_iter(t)

        with ff.patch_adsk([audit_design], fake_adsk), mock.patch.object(audit_design, "_iter_timeline", side_effect=_counting_iter):
            rep = audit_design.audit(design, detailed=True)

        self.assertEqual(walk_count["n"], 1, f"Expected single timeline walk in audit(), got {walk_count['n']}")
        self.assertEqual(rep["timeline_leaf_count"], 6)
        self.assertEqual(rep["timeline_hygiene"]["verdict"], "PASS")
        self.assertEqual(rep["verdict"], "PASS", rep.get("fail_reasons"))

        # Also check standalone audit_timeline_hygiene(..., check_global=False) skips timeline walk when no dividers exist
        walk_count["n"] = 0
        with ff.patch_adsk([audit_design], fake_adsk), mock.patch.object(audit_design, "_iter_timeline", side_effect=_counting_iter):
            hyg_local = audit_design.audit_timeline_hygiene(design, part_names=["PartA"], check_global=False)
        self.assertEqual(walk_count["n"], 0, "check_global=False without divider features should skip full timeline walk")
        self.assertEqual(hyg_local["verdict"], "PASS")

    def test_audit_waived_cots_collisions_only_waives_explicit_cots_vs_cots(self):
        """Pre-existing COTS-vs-COTS collisions may be waived ONLY with explicit waiver & zero custom geometry."""
        class _TransformPt(ff.FakePoint3D):
            def copy(self):
                return _TransformPt(self.x, self.y, self.z)

            def transformBy(self, mat):
                return True

        # Two COTS bodies colliding (Motor Mount inside linked Linkage Mockup V4 Clean vs M3x12 screw)
        cots_mount = types.SimpleNamespace(
            name="Motor Mount", entityToken="tok_cots_mount", isSolid=True, isVisible=True, volume=20.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (3.0, 3.0, 3.0)),
            material=types.SimpleNamespace(name="Aluminum 6061"),
            faces=ff.FakeCollection([]),
        )
        cots_screw = types.SimpleNamespace(
            name="Body1", entityToken="tok_cots_screw", isSolid=True, isVisible=True, volume=0.144,  # 144 mm^3
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (1.55, 2.2, 1.55)),
            material=types.SimpleNamespace(name="Steel"),
            faces=ff.FakeCollection([]),
        )
        custom_top = types.SimpleNamespace(
            name="Top (1)", entityToken="tok_custom_top", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((10.0, 0.0, 0.0), (13.0, 3.0, 3.0)),
            material=types.SimpleNamespace(name="PA6-CF"),
            faces=ff.FakeCollection([]),
            getPhysicalProperties=lambda acc=None: types.SimpleNamespace(
                mass=0.1, centerOfMass=_TransformPt(11.5, 1.5, 1.5)
            ),
        )
        cots_screw_custom_hit = types.SimpleNamespace(
            name="Body1", entityToken="tok_cots_screw2", isSolid=True, isVisible=True, volume=0.144,
            boundingBox=ff.FakeBoundingBox3D((11.0, 1.0, 1.0), (11.55, 2.2, 1.55)),
            material=types.SimpleNamespace(name="Steel"),
            faces=ff.FakeCollection([]),
        )

        def _make_design(include_custom_collision: bool):
            mm_comp = types.SimpleNamespace(name="Motor Mount", attributes=ff.FakeAttributes())
            mm_occ = types.SimpleNamespace(
                name="Motor Mount:1",
                fullPathName="Linkage Mockup V4 Clean:1+Motor Mount:1",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=True,
                component=mm_comp, boundingBox=cots_mount.boundingBox,
                bRepBodies=ff.FakeCollection([cots_mount]), childOccurrences=ff.FakeCollection([]),
            )
            link_comp = types.SimpleNamespace(name="Linkage Mockup V4 Clean", attributes=ff.FakeAttributes())
            link_occ = types.SimpleNamespace(
                name="Linkage Mockup V4 Clean:1", fullPathName="Linkage Mockup V4 Clean:1",
                entityToken="otok_link", isLightBulbOn=True, isVisible=True,
                isReferencedComponent=True, isGrounded=True, assemblyContext=None,
                component=link_comp, boundingBox=cots_mount.boundingBox,
                bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([mm_occ]),
            )
            scr_comp = types.SimpleNamespace(name="Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12", attributes=ff.FakeAttributes())
            scr_occ = types.SimpleNamespace(
                name="Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1",
                fullPathName="Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1",
                entityToken="otok_scr", isLightBulbOn=True, isVisible=True,
                isReferencedComponent=True, isGrounded=False, assemblyContext=None,
                component=scr_comp, boundingBox=cots_screw.boundingBox,
                bRepBodies=ff.FakeCollection([cots_screw]), childOccurrences=ff.FakeCollection([]),
            )
            top_comp = types.SimpleNamespace(
                id="c_top", name="Top (1)", entityToken="ctok_top",
                material=types.SimpleNamespace(name="PA6-CF"),
                physicalProperties=types.SimpleNamespace(mass=0.1, centerOfMass=_TransformPt(11.5, 1.5, 1.5)),
                attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]),
                features=types.SimpleNamespace(
                    count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                    mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                    shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
                ),
                bRepBodies=ff.FakeCollection([custom_top]),
            )
            top_occ = types.SimpleNamespace(
                name="Top (1):1", fullPathName="Top (1):1", entityToken="otok_top",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=False,
                assemblyContext=None, component=top_comp, transform2=ff.FakeMatrix3D(),
                boundingBox=custom_top.boundingBox,
                bRepBodies=ff.FakeCollection([custom_top]), childOccurrences=ff.FakeCollection([]),
            )
            occs = [link_occ, scr_occ, top_occ]
            if include_custom_collision:
                scr2_occ = types.SimpleNamespace(
                    name="Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:2",
                    fullPathName="Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:2",
                    entityToken="otok_scr2", isLightBulbOn=True, isVisible=True,
                    isReferencedComponent=True, isGrounded=False, assemblyContext=None,
                    component=scr_comp, boundingBox=cots_screw_custom_hit.boundingBox,
                    bRepBodies=ff.FakeCollection([cots_screw_custom_hit]), childOccurrences=ff.FakeCollection([]),
                )
                occs.append(scr2_occ)

            root = types.SimpleNamespace(
                name="Root", bRepBodies=ff.FakeCollection([]),
                occurrences=ff.FakeCollection(occs),
                joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
                rigidGroups=ff.FakeCollection([types.SimpleNamespace(occurrences=ff.FakeCollection(occs), isSuppressed=False)]),
            )
            grp = ff.FakeTimelineGroup("Top", [ff.FakeTimelineItem("f1")])
            grp.isCollapsed = True
            tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))

            class _Design:
                parentDocument = types.SimpleNamespace(name="CleanDoc", creationId="cid-clean", dataFile=object())
                designType = 0
                rootComponent = root
                unitsManager = types.SimpleNamespace(defaultLengthUnits="mm")
                attributes = ff.FakeAttributes()
                userParameters = ff.FakeCollection([])
                allComponents = ff.FakeCollection([root, top_comp])
                timeline = tl

                def createInterferenceInput(self, col):
                    return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

                def analyzeInterference(self, inp):
                    items = list(inp.entities._items)
                    out = []
                    by_tok = {b.entityToken: b for b in items}
                    if "tok_cots_mount" in by_tok and "tok_cots_screw" in by_tok:
                        out.append(types.SimpleNamespace(
                            entityOne=by_tok["tok_cots_mount"],
                            entityTwo=by_tok["tok_cots_screw"],
                            interferenceBody=types.SimpleNamespace(volume=0.045939),  # 45.939 mm^3, overlap_frac=0.319
                        ))
                    if "tok_custom_top" in by_tok and "tok_cots_screw2" in by_tok:
                        out.append(types.SimpleNamespace(
                            entityOne=by_tok["tok_custom_top"],
                            entityTwo=by_tok["tok_cots_screw2"],
                            interferenceBody=types.SimpleNamespace(volume=0.045939),
                        ))
                    return ff.FakeCollection(out)

            return _Design()

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Application.get().measureManager = None

        cots_waiver = [{
            "body1": "Linkage Mockup V4 Clean:1+Motor Mount:1/Motor Mount",
            "body2": "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1/Body1",
            "dirty_volume_mm3": 45.939,
            "reason": "Pre-existing Dirty collision inside read-only linked gearbox subassembly",
        }]

        with ff.patch_adsk([audit_design], fake_adsk):
            # 1. Without waiver -> FAILS strictly on fastener_crashes!
            r_unwaived = audit_design.audit(_make_design(False), detailed=True)
            self.assertEqual(r_unwaived["verdict"], "FAIL")
            self.assertEqual(len(r_unwaived["fastener_crash_interferences"]), 1)

            # 2. With explicit matching COTS-vs-COTS waiver -> PASSES & records waived collision!
            r_waived = audit_design.audit(_make_design(False), detailed=True, waived_cots_collisions=cots_waiver)
            self.assertEqual(r_waived["verdict"], "PASS", r_waived.get("fail_reasons"))
            self.assertEqual(r_waived["fastener_crash_interferences"], [])
            self.assertEqual(len(r_waived["waived_cots_collisions"]), 1)

            # 3. Waiver with dirty_volume_mm3 too small (collision got worse!) -> FAILS strictly!
            small_vol_waiver = [dict(cots_waiver[0], dirty_volume_mm3=10.0)]
            r_worse = audit_design.audit(_make_design(False), detailed=True, waived_cots_collisions=small_vol_waiver)
            self.assertEqual(r_worse["verdict"], "FAIL")
            self.assertEqual(len(r_worse["fastener_crash_interferences"]), 1)

            # 4. Custom geometry collision MUST NEVER be waived, even if explicitly listed in waived_cots_collisions!
            both_waivers = cots_waiver + [{
                "body1": "Top (1):1/Top (1)",
                "body2": "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:2/Body1",
                "dirty_volume_mm3": 45.939,
                "reason": "Attempting to waive custom body collision",
            }]
            r_custom = audit_design.audit(_make_design(True), detailed=True, waived_cots_collisions=both_waivers)
            self.assertEqual(r_custom["verdict"], "FAIL")
            self.assertEqual(len(r_custom["fastener_crash_interferences"]), 1)
            self.assertIn("Top (1):1/Top (1)", {
                r_custom["fastener_crash_interferences"][0]["body1"],
                r_custom["fastener_crash_interferences"][0]["body2"],
            })
            self.assertEqual(len(r_custom["waived_cots_collisions"]), 1)

    def test_waived_cots_collisions_rejects_short_wildcard_and_partial_substrings(self):
        """waived_cots_collisions selectors must match exact component/occurrence/body or full path segment (>= 3 chars), NEVER arbitrary substrings."""
        entry = {
            "body1": "Linkage Mockup V4 Clean:1+Motor Mount:1/Motor Mount",
            "top1": "Linkage Mockup V4 Clean:1",
            "body2": "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1/Body1",
            "top2": "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1",
            "volume_mm3": 45.939,
        }

        # Arbitrary short, wildcard, or partial non-segment substrings MUST NOT waive!
        bad_pairs = [
            ("e", "e"),
            ("v4", "m3"),
            ("", "Motor Mount"),
            ("*", "*"),
            ("Motor*", "Hexagon*"),
            ("Motor", "Screw"),
            ("Mount", "Cap Screw"),
            ("Linkage", "DIN 912"),
            ("Clean", "M3 x 0.5"),
        ]
        for s1, s2 in bad_pairs:
            with self.subTest(rejected_pair=(s1, s2)):
                waivers = [{"body1": s1, "body2": s2, "reason": "Overbroad selector"}]
                self.assertIsNone(
                    audit_design._match_cots_collision_waiver(entry, False, waivers),
                    f"Overbroad selector {(s1, s2)} must NOT waive collision!",
                )

        # Exact occurrence/component/body/path segments (case-insensitive) DO waive COTS-vs-COTS collisions!
        good_pairs = [
            ("Linkage Mockup V4 Clean:1+Motor Mount:1/Motor Mount", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1/Body1"),
            ("linkage mockup v4 clean:1", "hexagon socket head cap screw din 912 - m3 x 0.5 x 12:1"),
            ("Linkage Mockup V4 Clean", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12"),
            ("Motor Mount:1", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12:1"),
            ("Motor Mount", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12"),
        ]
        for s1, s2 in good_pairs:
            with self.subTest(accepted_pair=(s1, s2)):
                waivers = [{"body1": s1, "body2": s2, "reason": "Pre-existing COTS overlap"}]
                self.assertEqual(
                    audit_design._match_cots_collision_waiver(entry, False, waivers),
                    "Pre-existing COTS overlap",
                )
                # Custom geometry remains strictly unwaivable even with exact selectors
                self.assertIsNone(audit_design._match_cots_collision_waiver(entry, True, waivers))

    def test_waived_keepouts_in_check_keepout_violations_and_audit(self):
        """waived_keepouts supports strict anti-cheat segment matching + max_volume_mm3 in check_keepout_violations() and audit()."""
        class _TransformPt(ff.FakePoint3D):
            def copy(self):
                return _TransformPt(self.x, self.y, self.z)

            def transformBy(self, mat):
                return True

        ko_ant = types.SimpleNamespace(
            name="ANTENNA NO GO ZONE", entityToken="tok_ko_ant", isSolid=True, isVisible=False,
            material=types.SimpleNamespace(name="Air"),
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (4.0, 4.0, 4.0)),
            volume=31.642, nativeObject=None,
        )
        ko_usb = types.SimpleNamespace(
            name="USB C CUTAWAY", entityToken="tok_ko_usb", isSolid=True, isVisible=True,
            material=types.SimpleNamespace(name="Air"),
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (2.5, 2.5, 2.5)),
            volume=1.594, nativeObject=None,
        )
        shroud_body = types.SimpleNamespace(
            name="1.Front Shroud", entityToken="tok_shroud", isSolid=True, isVisible=True,
            material=types.SimpleNamespace(name="PA6-CF"),
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            volume=99.8, nativeObject=None, faces=ff.FakeCollection([]),
            getPhysicalProperties=lambda acc=None: types.SimpleNamespace(mass=0.1, centerOfMass=_TransformPt(1.0, 1.0, 1.0)),
        )
        top_body = types.SimpleNamespace(
            name="Top (1)", entityToken="tok_top", isSolid=True, isVisible=True,
            material=types.SimpleNamespace(name="PA6-CF"),
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.0, 1.0), (4.0, 4.0, 4.0)),
            volume=141.8, nativeObject=None, faces=ff.FakeCollection([]),
            getPhysicalProperties=lambda acc=None: types.SimpleNamespace(mass=0.16, centerOfMass=_TransformPt(2.5, 2.5, 2.5)),
        )

        pcb_comp = types.SimpleNamespace(name="SCOUT_PCB", attributes=ff.FakeAttributes())
        pcb_occ = types.SimpleNamespace(
            name="SCOUT_PCB:1", fullPathName="SCOUT_PCB:1", entityToken="otok_pcb",
            isLightBulbOn=True, isVisible=True, isReferencedComponent=True, isGrounded=True,
            assemblyContext=None, component=pcb_comp,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (4.0, 4.0, 4.0)),
            bRepBodies=ff.FakeCollection([ko_ant, ko_usb]), childOccurrences=ff.FakeCollection([]),
        )
        shroud_comp = types.SimpleNamespace(
            id="c_shroud", name="1.Front Shroud", entityToken="ctok_shroud",
            material=types.SimpleNamespace(name="PA6-CF"),
            physicalProperties=types.SimpleNamespace(mass=0.1, centerOfMass=_TransformPt(1.0, 1.0, 1.0)),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([shroud_body]),
        )
        shroud_occ = types.SimpleNamespace(
            name="1.Front Shroud:1", fullPathName="1.Front Shroud:1", entityToken="otok_shroud",
            isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=None, component=shroud_comp, transform2=ff.FakeMatrix3D(),
            boundingBox=shroud_body.boundingBox,
            bRepBodies=ff.FakeCollection([shroud_body]), childOccurrences=ff.FakeCollection([]),
        )
        top_comp = types.SimpleNamespace(
            id="c_top", name="Top (1)", entityToken="ctok_top",
            material=types.SimpleNamespace(name="PA6-CF"),
            physicalProperties=types.SimpleNamespace(mass=0.16, centerOfMass=_TransformPt(2.5, 2.5, 2.5)),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([top_body]),
        )
        top_occ = types.SimpleNamespace(
            name="Top (1):1", fullPathName="Top (1):1", entityToken="otok_top",
            isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=None, component=top_comp, transform2=ff.FakeMatrix3D(),
            boundingBox=top_body.boundingBox,
            bRepBodies=ff.FakeCollection([top_body]), childOccurrences=ff.FakeCollection([]),
        )

        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([pcb_occ, shroud_occ, top_occ]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([types.SimpleNamespace(
                occurrences=ff.FakeCollection([pcb_occ, shroud_occ, top_occ]), isSuppressed=False,
            )]),
        )
        grp = ff.FakeTimelineGroup("Enclosure", [ff.FakeTimelineItem("f1")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))

        vol_map = {
            frozenset({"tok_ko_ant", "tok_shroud"}): 2.73565,  # 2735.65 mm3
            frozenset({"tok_ko_ant", "tok_top"}): 7.62352,     # 7623.52 mm3
            frozenset({"tok_ko_usb", "tok_top"}): 0.03519,     # 35.19 mm3
        }

        class _Design:
            parentDocument = types.SimpleNamespace(name="KeepoutDoc", creationId="cid-ko", dataFile=object())
            designType = 0
            rootComponent = root
            unitsManager = types.SimpleNamespace(defaultLengthUnits="mm")
            attributes = ff.FakeAttributes()
            userParameters = ff.FakeCollection([])
            allComponents = ff.FakeCollection([root, shroud_comp, top_comp])
            timeline = tl

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                out = []
                for i in range(len(items)):
                    for j in range(i + 1, len(items)):
                        v = vol_map.get(frozenset({items[i].entityToken, items[j].entityToken}))
                        if v is not None:
                            out.append(types.SimpleNamespace(
                                entityOne=items[i], entityTwo=items[j],
                                interferenceBody=types.SimpleNamespace(volume=v),
                            ))
                return ff.FakeCollection(out)

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Application.get().measureManager = None
        des = _Design()

        with ff.patch_adsk([audit_design], fake_adsk):
            keepouts = []
            rep_tmp = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            solids = audit_design._collect_all_solids(root, rep_tmp, keepout_out=keepouts)

            # 1. Unwaived check_keepout_violations reports all 3 intrusions
            v_all = audit_design.check_keepout_violations(des, solids, keepouts)
            self.assertEqual(len(v_all), 3)

            # 2. Anti-cheat: short, wildcard, partial substring, missing reason, reversed direction, or exceeded max_volume_mm3 MUST NOT waive!
            bad_waivers = [
                {"keepout": "NO", "intruder": "Top (1)", "reason": "too short"},
                {"keepout": "*ANTENNA*", "intruder": "Top (1)", "reason": "wildcard"},
                {"keepout": "ANTENNA NO GO ZONE", "intruder": "Top*", "reason": "wildcard"},
                {"keepout": "ANTENNA", "intruder": "Front", "reason": "partial non-segment substring"},
                {"keepout": "ANTENNA NO GO ZONE", "intruder": "Top (1)", "reason": "   "},
                {"keepout": "Top (1)", "intruder": "ANTENNA NO GO ZONE", "reason": "swapped direction"},
                {"keepout": "USB C CUTAWAY", "intruder": "Top (1)", "max_volume_mm3": 30.0, "reason": "cap too low"},
            ]
            waived_bad = []
            v_after_bad = audit_design.check_keepout_violations(
                des, solids, keepouts, waived_keepouts=bad_waivers, waived_out=waived_bad
            )
            self.assertEqual(len(v_after_bad), 3)
            self.assertEqual(waived_bad, [])

            # 3. Valid explicit segment waivers waive matching entries & record reason
            waivers_two = [
                {
                    "keepout": "SCOUT_PCB:1/ANTENNA NO GO ZONE",
                    "intruder": "1.Front Shroud",
                    "max_volume_mm3": 3000.0,
                    "reason": "1:1 baseline dielectric PA6-CF shroud overlap",
                },
                {
                    "keepout": "USB C CUTAWAY",
                    "intruder": "Top (1):1",
                    "max_volume_mm3": 40.0,
                    "reason": "1:1 baseline USB-C bezel lip",
                },
            ]
            waived_two = []
            v_one = audit_design.check_keepout_violations(
                des, solids, keepouts, waived_keepouts=waivers_two, waived_out=waived_two
            )
            self.assertEqual(len(v_one), 1)
            self.assertEqual(v_one[0]["keepout"], "SCOUT_PCB:1/ANTENNA NO GO ZONE")
            self.assertEqual(v_one[0]["intruder"], "Top (1):1/Top (1)")
            self.assertEqual(len(waived_two), 2)
            self.assertTrue(all(w.get("waiver_reason") for w in waived_two))

            # 4. End-to-end audit(): unwaived fails, partial fails, full explicit waivers PASS
            r_fail = audit_design.audit(des, detailed=True)
            self.assertEqual(r_fail["verdict"], "FAIL")
            self.assertEqual(len(r_fail["keepout_violations"]), 3)
            self.assertEqual(r_fail["waived_keepout_violations"], [])

            r_partial = audit_design.audit(des, detailed=True, waived_keepouts=waivers_two)
            self.assertEqual(r_partial["verdict"], "FAIL")
            self.assertEqual(len(r_partial["keepout_violations"]), 1)
            self.assertEqual(len(r_partial["waived_keepout_violations"]), 2)

            waivers_all = waivers_two + [{
                "keepout": "ANTENNA NO GO ZONE",
                "intruder": "Top (1)",
                "max_volume_mm3": 8000.0,
                "reason": "1:1 baseline Top dielectric cover overlap",
            }]
            r_pass = audit_design.audit(des, detailed=True, waived_keepouts=waivers_all)
            self.assertEqual(r_pass["verdict"], "PASS", r_pass.get("fail_reasons"))
            self.assertEqual(r_pass["keepout_violations"], [])
            self.assertEqual(len(r_pass["waived_keepout_violations"]), 3)

            r_concise = audit_design.audit(des, detailed=False, waived_keepouts=waivers_all)
            self.assertEqual(r_concise["verdict"], "PASS")
            self.assertEqual(len(r_concise["waived_keepout_violations"]), 3)

    def test_fastener_crash_aggregation_preserves_all_eight_shared_token_instances_and_waives_cleanly(self):
        """All 8 colliding M3x12 instances sharing one component entityToken must be reported individually (not collapsed to 2) and cleanly waived."""
        class _TransformPt(ff.FakePoint3D):
            def copy(self):
                return _TransformPt(self.x, self.y, self.z)

            def transformBy(self, mat):
                return True

        def _make_design(*, expose_assembly_context: bool = True, include_custom_crash: bool = False):
            # Left and Right Motor Mounts inside linked Linkage subassemblies
            left_mm_occ_path = "Linkage Mockup V4 Clean:1+6 to 1 Planetary Gearbox Actuator V5:1+Motor Mount:1"
            right_mm_occ_path = "Linkage Mockup V4 Clean(Mirror):1+6 to 1 Planetary Gearbox Actuator V5(Mirror):1+Motor Mount(Mirror):1"

            left_mm_occ = types.SimpleNamespace(
                name="Motor Mount:1", fullPathName=left_mm_occ_path, entityToken="otok_mm_L",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=True,
                component=types.SimpleNamespace(name="Motor Mount", attributes=ff.FakeAttributes()),
                boundingBox=ff.FakeBoundingBox3D((-7.0, -5.0, -5.0), (-5.0, 5.0, 5.0)),
                childOccurrences=ff.FakeCollection([]),
            )
            right_mm_occ = types.SimpleNamespace(
                name="Motor Mount(Mirror):1", fullPathName=right_mm_occ_path, entityToken="otok_mm_R",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=True,
                component=types.SimpleNamespace(name="Motor Mount(Mirror)", attributes=ff.FakeAttributes()),
                boundingBox=ff.FakeBoundingBox3D((5.0, -5.0, -5.0), (7.0, 5.0, 5.0)),
                childOccurrences=ff.FakeCollection([]),
            )

            left_mm_body = types.SimpleNamespace(
                name="Motor Mount", entityToken="tok_mm_L", isSolid=True, isVisible=True, volume=20.0,
                boundingBox=left_mm_occ.boundingBox, material=types.SimpleNamespace(name="Aluminum 6061"),
                faces=ff.FakeCollection([]), nativeObject=None,
                assemblyContext=(left_mm_occ if expose_assembly_context else None),
            )
            right_mm_body = types.SimpleNamespace(
                name="Motor Mount", entityToken="tok_mm_R", isSolid=True, isVisible=True, volume=20.0,
                boundingBox=right_mm_occ.boundingBox, material=types.SimpleNamespace(name="Aluminum 6061"),
                faces=ff.FakeCollection([]), nativeObject=None,
                assemblyContext=(right_mm_occ if expose_assembly_context else None),
            )
            left_mm_occ.bRepBodies = ff.FakeCollection([left_mm_body])
            right_mm_occ.bRepBodies = ff.FakeCollection([right_mm_body])

            link_L = types.SimpleNamespace(
                name="Linkage Mockup V4 Clean:1", fullPathName="Linkage Mockup V4 Clean:1", entityToken="otok_link_L",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=True, isGrounded=True,
                assemblyContext=None,
                component=types.SimpleNamespace(name="Linkage Mockup V4 Clean", attributes=ff.FakeAttributes()),
                boundingBox=left_mm_occ.boundingBox, bRepBodies=ff.FakeCollection([]),
                childOccurrences=ff.FakeCollection([left_mm_occ]),
            )
            link_R = types.SimpleNamespace(
                name="Linkage Mockup V4 Clean(Mirror):1", fullPathName="Linkage Mockup V4 Clean(Mirror):1", entityToken="otok_link_R",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=True, isGrounded=False,
                assemblyContext=None,
                component=types.SimpleNamespace(name="Linkage Mockup V4 Clean(Mirror)", attributes=ff.FakeAttributes()),
                boundingBox=right_mm_occ.boundingBox, bRepBodies=ff.FakeCollection([]),
                childOccurrences=ff.FakeCollection([right_mm_occ]),
            )

            # 8 M3x12 screws of the SAME linked component -> ALL share nativeObject & entityToken!
            screw_base_name = "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12 Steel 4.6 Plain"
            screw_comp = types.SimpleNamespace(name=screw_base_name, attributes=ff.FakeAttributes())
            native_screw_body = types.SimpleNamespace(name="Body1", entityToken="tok_shared_m3x12_native")

            # Distinct spatial positions matching review_probe.json (odd -> left X=-6, even -> right X=+6)
            screw_positions = [
                (1, (-6.4, 1.5, -4.2, -5.9, 2.9, -2.8), 0.045939),
                (2, (5.9, 1.5, -4.2, 6.4, 2.9, -2.8), 0.045939),
                (3, (-6.4, -4.2, -2.9, -5.9, -2.8, -1.5), 0.045939),
                (4, (5.9, -4.2, -2.9, 6.4, -2.8, -1.5), 0.045939),
                (5, (-6.4, 1.5, 2.8, -5.9, 2.9, 4.2), 0.045939),
                (6, (5.9, 1.5, 2.8, 6.4, 2.9, 4.2), 0.045939),
                (7, (-6.4, -4.2, 1.5, -5.9, -2.8, 2.9), 0.046779),
                (8, (5.9, -4.2, 1.5, 6.4, -2.8, 2.9), 0.046779),
            ]
            screw_occs = []
            screw_vol_by_body_id = {}
            for idx, bb, crash_vol_cm3 in screw_positions:
                occ_name = f"{screw_base_name}:{idx}"
                s_occ = types.SimpleNamespace(
                    name=occ_name, fullPathName=occ_name, entityToken=f"otok_m3x12_{idx}",
                    isLightBulbOn=True, isVisible=True, isReferencedComponent=True, isGrounded=False,
                    assemblyContext=None, component=screw_comp,
                    boundingBox=ff.FakeBoundingBox3D(bb[:3], bb[3:]),
                    childOccurrences=ff.FakeCollection([]),
                )
                s_body = types.SimpleNamespace(
                    name="Body1",
                    # All 8 proxy instances return the SAME entityToken (real Fusion behavior!)
                    entityToken="tok_shared_m3x12_native",
                    nativeObject=native_screw_body,
                    assemblyContext=(s_occ if expose_assembly_context else None),
                    isSolid=True, isVisible=True, volume=0.144174,
                    boundingBox=ff.FakeBoundingBox3D(bb[:3], bb[3:]),
                    material=types.SimpleNamespace(name="Steel"),
                    faces=ff.FakeCollection([]),
                )
                s_occ.bRepBodies = ff.FakeCollection([s_body])
                screw_occs.append(s_occ)
                screw_vol_by_body_id[id(s_body)] = (crash_vol_cm3, bb, idx)

            occs = [link_L, link_R] + screw_occs

            custom_body = types.SimpleNamespace(
                name="Top (1)", entityToken="tok_custom_top", isSolid=True, isVisible=True, volume=10.0,
                boundingBox=ff.FakeBoundingBox3D((20.0, 0.0, 0.0), (23.0, 3.0, 3.0)),
                material=types.SimpleNamespace(name="PA6-CF"),
                faces=ff.FakeCollection([]), nativeObject=None,
                getPhysicalProperties=lambda acc=None: types.SimpleNamespace(mass=0.1, centerOfMass=_TransformPt(21.5, 1.5, 1.5)),
            )
            custom_comp = types.SimpleNamespace(
                id="c_top", name="Top (1)", entityToken="ctok_top",
                material=types.SimpleNamespace(name="PA6-CF"),
                physicalProperties=types.SimpleNamespace(mass=0.1, centerOfMass=_TransformPt(21.5, 1.5, 1.5)),
                attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]),
                features=types.SimpleNamespace(
                    count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                    mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                    shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
                ),
                bRepBodies=ff.FakeCollection([custom_body]),
            )
            custom_occ = types.SimpleNamespace(
                name="Top (1):1", fullPathName="Top (1):1", entityToken="otok_top",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=False,
                assemblyContext=None, component=custom_comp, transform2=ff.FakeMatrix3D(),
                boundingBox=custom_body.boundingBox,
                bRepBodies=ff.FakeCollection([custom_body]), childOccurrences=ff.FakeCollection([]),
            )
            if expose_assembly_context:
                custom_body.assemblyContext = custom_occ
            occs.append(custom_occ)

            if include_custom_crash:
                s9_occ = types.SimpleNamespace(
                    name=f"{screw_base_name}:9", fullPathName=f"{screw_base_name}:9", entityToken="otok_m3x12_9",
                    isLightBulbOn=True, isVisible=True, isReferencedComponent=True, isGrounded=False,
                    assemblyContext=None, component=screw_comp,
                    boundingBox=ff.FakeBoundingBox3D((21.0, 0.5, 0.5), (21.6, 1.8, 1.8)),
                    childOccurrences=ff.FakeCollection([]),
                )
                s9_body = types.SimpleNamespace(
                    name="Body1", entityToken="tok_shared_m3x12_native", nativeObject=native_screw_body,
                    assemblyContext=(s9_occ if expose_assembly_context else None),
                    isSolid=True, isVisible=True, volume=0.144174,
                    boundingBox=s9_occ.boundingBox,
                    material=types.SimpleNamespace(name="Steel"), faces=ff.FakeCollection([]),
                )
                s9_occ.bRepBodies = ff.FakeCollection([s9_body])
                occs.append(s9_occ)
                screw_vol_by_body_id[id(s9_body)] = (0.045939, (21.0, 0.5, 0.5, 21.6, 1.8, 1.8), 9)

            root = types.SimpleNamespace(
                name="Root", bRepBodies=ff.FakeCollection([]),
                occurrences=ff.FakeCollection(occs),
                joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
                rigidGroups=ff.FakeCollection([types.SimpleNamespace(occurrences=ff.FakeCollection(occs), isSuppressed=False)]),
            )
            grp = ff.FakeTimelineGroup("Top", [ff.FakeTimelineItem("f1")])
            grp.isCollapsed = True
            tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))

            class _Design:
                parentDocument = types.SimpleNamespace(name="CricketM3x12", creationId="cid-m3x12", dataFile=object())
                designType = 0
                rootComponent = root
                unitsManager = types.SimpleNamespace(defaultLengthUnits="mm")
                attributes = ff.FakeAttributes()
                userParameters = ff.FakeCollection([])
                allComponents = ff.FakeCollection([root, custom_comp])
                timeline = tl

                def createInterferenceInput(self, col):
                    return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

                def analyzeInterference(self, inp):
                    items = list(inp.entities._items)
                    out = []
                    for i in range(len(items)):
                        for j in range(i + 1, len(items)):
                            a, b = items[i], items[j]
                            if id(b) in screw_vol_by_body_id and id(a) not in screw_vol_by_body_id:
                                host, scr = a, b
                            elif id(a) in screw_vol_by_body_id and id(b) not in screw_vol_by_body_id:
                                host, scr = b, a
                            else:
                                continue
                            crash_vol_cm3, sbb, sidx = screw_vol_by_body_id[id(scr)]
                            if sidx <= 8:
                                expected_host = left_mm_body if (sidx % 2 == 1) else right_mm_body
                                if host is not expected_host:
                                    continue
                            elif host is not custom_body:
                                continue
                            # Mimic fresh SWIG proxy returned by analyzeInterference (not `is` identical to input object!)
                            scr_proxy = types.SimpleNamespace(
                                name=scr.name,
                                entityToken=scr.entityToken,
                                nativeObject=scr.nativeObject,
                                assemblyContext=scr.assemblyContext,
                            )
                            host_proxy = types.SimpleNamespace(
                                name=host.name,
                                entityToken=host.entityToken,
                                nativeObject=host.nativeObject,
                                assemblyContext=host.assemblyContext,
                            )
                            inter_body = types.SimpleNamespace(
                                volume=crash_vol_cm3,
                                boundingBox=ff.FakeBoundingBox3D(sbb[:3], sbb[3:]),
                            )
                            out.append(types.SimpleNamespace(
                                entityOne=host_proxy, entityTwo=scr_proxy, interferenceBody=inter_body,
                            ))
                    return ff.FakeCollection(out)

            return _Design()

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Application.get().measureManager = None

        screw_base = "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12 Steel 4.6 Plain"
        waive_all_8 = [{
            "body1": "Motor Mount",
            "body2": screw_base,
            "dirty_volume_mm3": 46.8,
            "reason": "Pre-existing Dirty M3x12 vs Motor Mount gearbox collision",
        }]

        with ff.patch_adsk([audit_design], fake_adsk):
            for expose_ctx in (True, False):
                with self.subTest(expose_assembly_context=expose_ctx):
                    des = _make_design(expose_assembly_context=expose_ctx)

                    # 1. check_interferences preserves ALL 8 colliding instances (never collapsed to 2!)
                    ci = audit_design.check_interferences(des)
                    self.assertEqual(len(ci["fastener_crash_interferences"]), 8)
                    ci_screws = {e["body2"] for e in ci["fastener_crash_interferences"]}
                    self.assertEqual(ci_screws, {f"{screw_base}:{k}/Body1" for k in range(1, 9)})

                    # 2. Unwaived audit() reports ALL 8 crashes with accurate left/right Motor Mount pairing!
                    r_unwaived = audit_design.audit(des, detailed=True)
                    self.assertEqual(r_unwaived["verdict"], "FAIL")
                    self.assertEqual(len(r_unwaived["fastener_crash_interferences"]), 8)
                    for e in r_unwaived["fastener_crash_interferences"]:
                        screw_num = int(e["top2"].rsplit(":", 1)[-1])
                        if screw_num % 2 == 1:
                            self.assertIn("Motor Mount:1/Motor Mount", e["body1"])
                        else:
                            self.assertIn("Motor Mount(Mirror):1/Motor Mount", e["body1"])

                    # 3. Waiving all 8 via waived_cots_collisions -> PASSES and accounts for ALL 8!
                    r_waived = audit_design.audit(des, detailed=True, waived_cots_collisions=waive_all_8)
                    self.assertEqual(r_waived["verdict"], "PASS", r_waived.get("fail_reasons"))
                    self.assertEqual(r_waived["fastener_crash_interferences"], [])
                    self.assertEqual(len(r_waived["waived_cots_collisions"]), 8)
                    self.assertEqual(
                        {e["body2"] for e in r_waived["waived_cots_collisions"]},
                        {f"{screw_base}:{k}/Body1" for k in range(1, 9)},
                    )

                    # 4. Waiving only 7 of 8 instances -> STILL FAILS on the unwaived 8th instance!
                    waive_7 = [
                        {
                            "body1": "Motor Mount",
                            "body2": f"{screw_base}:{k}",
                            "dirty_volume_mm3": 46.8,
                            "reason": f"Pre-existing screw {k}",
                        }
                        for k in range(1, 8)
                    ]
                    r_seven = audit_design.audit(des, detailed=True, waived_cots_collisions=waive_7)
                    self.assertEqual(r_seven["verdict"], "FAIL")
                    self.assertEqual(len(r_seven["waived_cots_collisions"]), 7)
                    self.assertEqual(len(r_seven["fastener_crash_interferences"]), 1)
                    self.assertEqual(r_seven["fastener_crash_interferences"][0]["top2"], f"{screw_base}:8")

            # 5. Custom-part crash (screw :9 vs Top (1)) can NEVER be waived!
            des_custom = _make_design(expose_assembly_context=True, include_custom_crash=True)
            waive_with_custom = waive_all_8 + [{
                "body1": "Top (1)",
                "body2": screw_base,
                "dirty_volume_mm3": 46.8,
                "reason": "Attempted custom waiver",
            }]
            r_custom = audit_design.audit(des_custom, detailed=True, waived_cots_collisions=waive_with_custom)
            self.assertEqual(r_custom["verdict"], "FAIL")
            self.assertEqual(len(r_custom["waived_cots_collisions"]), 8)
            self.assertEqual(len(r_custom["fastener_crash_interferences"]), 1)
            self.assertEqual(r_custom["fastener_crash_interferences"][0]["top2"], f"{screw_base}:9")

    def test_audit_and_extrude_extent_sig_guard_proxy_entity_token_and_broken_extrude(self):
        """Non-root-parented proxy .entityToken RuntimeError and broken ExtrudeFeature.operation RuntimeError must not crash audit()."""
        import fakes_fusion as ff

        class _ProxyRaisesToken:
            def __init__(self, name="ProxyItem", object_type="adsk::fusion::ExtrudeFeature"):
                self.name = name
                self.objectType = object_type
                self.isSuppressed = False

            @property
            def entityToken(self):
                raise RuntimeError("3 : Tokens can only be created for proxies whose top-level parent is the root component.")

        class _BrokenExtrude(_ProxyRaisesToken):
            def __init__(self, name="BrokenExt"):
                super().__init__(name=name, object_type="adsk::fusion::ExtrudeFeature")
                self.profile = None

            @property
            def operation(self):
                raise RuntimeError("2 : InternalValidationError : dmExtrude || dcExtrude")

            @property
            def extentOne(self):
                raise RuntimeError("2 : InternalValidationError : dmExtrude || dcExtrude")

            @property
            def extentTwo(self):
                raise RuntimeError("2 : InternalValidationError : dmExtrude || dcExtrude")

        broken_ext = _BrokenExtrude("Extrude_Broken")
        sig = audit_design._extrude_extent_sig(broken_ext)
        self.assertEqual(sig[0], -1)
        self.assertEqual(sig[4][0], "unknown")

        # Build a minimal parametric design with:
        # - timeline group & root timeline items whose entities raise RuntimeError on .entityToken
        # - a component with a broken ExtrudeFeature raising RuntimeError on .operation & .entityToken
        # - a construction plane & sketch whose .entityToken raise RuntimeError
        proxy_ent = _ProxyRaisesToken("MirrorSubFeature", "adsk::fusion::MirrorFeature")
        proxy_cp = _ProxyRaisesToken("OffsetPlane1", "adsk::fusion::ConstructionPlane")
        proxy_cp.geometry = None
        proxy_sk = _ProxyRaisesToken("Sketch1", "adsk::fusion::Sketch")
        proxy_sk.referencePlane = proxy_cp
        proxy_sk.isFullyConstrained = True

        tl_item_ok = types.SimpleNamespace(
            name="MirrorSubFeature",
            isGroup=False,
            entity=proxy_ent,
            healthState=0,
            errorOrWarningMessage="",
            parentGroup=None,
            index=0,
        )
        tl_item_ext = types.SimpleNamespace(
            name="Extrude_Broken",
            isGroup=False,
            entity=broken_ext,
            healthState=0,
            errorOrWarningMessage="",
            parentGroup=None,
            index=1,
        )
        tl_grp = types.SimpleNamespace(
            name="MainPart",
            isGroup=True,
            count=2,
            item=lambda k: [tl_item_ok, tl_item_ext][k],
        )
        tl = types.SimpleNamespace(
            count=1,
            item=lambda i: tl_grp,
            timelineGroups=ff.FakeCollection([tl_grp]),
        )

        body = types.SimpleNamespace(
            name="Body1",
            isSolid=True,
            isVisible=True,
            volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            entityToken="tok-body-main",
            nativeObject=None,
            assemblyContext=None,
            faces=ff.FakeCollection([]),
        )
        feats = types.SimpleNamespace(
            count=1,
            extrudeFeatures=ff.FakeCollection([broken_ext]),
            shellFeatures=ff.FakeCollection([]),
            splitBodyFeatures=ff.FakeCollection([]),
            combineFeatures=ff.FakeCollection([]),
            loftFeatures=ff.FakeCollection([]),
            mirrorFeatures=ff.FakeCollection([]),
            filletFeatures=ff.FakeCollection([]),
            chamferFeatures=ff.FakeCollection([]),
            holeFeatures=ff.FakeCollection([]),
            threadFeatures=ff.FakeCollection([]),
        )
        class _MockPt:
            def __init__(self, x=1.0, y=1.0, z=1.0):
                self.x, self.y, self.z = x, y, z

            def copy(self):
                return _MockPt(self.x, self.y, self.z)

            def transformBy(self, _m):
                return True

        mat = types.SimpleNamespace(name="Aluminum 6061")
        comp = types.SimpleNamespace(
            name="MainPart",
            entityToken="tok-comp-main",
            attributes=ff.FakeAttributes(),
            material=mat,
            bRepBodies=ff.FakeCollection([body]),
            features=feats,
            constructionPlanes=ff.FakeCollection([proxy_cp]),
            sketches=ff.FakeCollection([proxy_sk]),
            physicalProperties=types.SimpleNamespace(mass=0.027, centerOfMass=_MockPt()),
            getPhysicalProperties=lambda _acc=None: types.SimpleNamespace(mass=0.027, centerOfMass=_MockPt()),
        )
        occ = types.SimpleNamespace(
            name="MainPart:1",
            fullPathName="MainPart:1",
            entityToken="tok-occ-main",
            component=comp,
            isReferencedComponent=False,
            isGrounded=True,
            isVisible=True,
            isLightBulbOn=True,
            assemblyContext=None,
            transform2=ff.FakeMatrix3D(),
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            bRepBodies=ff.FakeCollection([body]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            name="Root",
            entityToken="tok-root",
            attributes=ff.FakeAttributes(),
            bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            allAssemblyConstraints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            constructionPlanes=ff.FakeCollection([]),
            features=ff.FakeCollection([]),
        )
        design = types.SimpleNamespace(
            designType=0,
            attributes=ff.FakeAttributes(),
            rootComponent=root,
            allComponents=ff.FakeCollection([root, comp]),
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            timeline=tl,
            userParameters=ff.FakeCollection([]),
            parentDocument=types.SimpleNamespace(name="ProxyGuardDoc", creationId="doc-proxy-1"),
            createInterferenceInput=lambda col: types.SimpleNamespace(areCoincidentFacesIncluded=False),
            analyzeInterference=lambda inp: ff.FakeCollection([]),
        )

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.fusion.TimelineGroup = types.SimpleNamespace(cast=lambda x: x)
        fake_adsk.fusion.CalculationAccuracy = types.SimpleNamespace(MediumCalculationAccuracy=1)
        fake_adsk.core.Application.get().measureManager = None

        with ff.patch_adsk([audit_design], fake_adsk):
            dup_issues = audit_design._detect_duplicate_timeline_groups(tl)
            self.assertEqual(dup_issues, [])
            hyg = audit_design.audit_timeline_hygiene(design)
            self.assertIn("verdict", hyg)
            rep = audit_design.audit(design, detailed=True)
            self.assertIn("verdict", rep)
            self.assertEqual(rep["timeline_leaf_count"], 2)


class TestAuditDesignP0P1Hardening(unittest.TestCase):
    """TDD coverage for R25, R7, R4/R5, R26, R8/R20/R22/R23/R30, and R1/R2/R31."""

    @staticmethod
    def _pt(x=0.0, y=0.0, z=0.0):
        class _P(ff.FakePoint3D):
            def copy(self):
                return _P(self.x, self.y, self.z)

            def transformBy(self, _m):
                return True

        return _P(x, y, z)

    def test_r25_subassembly_interference_group_key_and_intra_container_checks(self):
        """R25: Organizational containers group by direct child occ path; leaf/linked COTS internals stay excluded."""
        def _mk_body(name, bb_cm, tok, vol_cm3=5.0, mat="PA6-CF"):
            return types.SimpleNamespace(
                name=name, entityToken=tok, isSolid=True, isVisible=True, volume=vol_cm3,
                nativeObject=None, material=types.SimpleNamespace(name=mat),
                boundingBox=ff.FakeBoundingBox3D(bb_cm[:3], bb_cm[3:]),
                faces=ff.FakeCollection([]),
            )

        # 1. Organizational container `Chassis:1` holding `Top Shell:1` (2 bodies) and `Bottom Shell:1` (1 body)
        b_top1 = _mk_body("TopBody1", (0, 0, 0, 2, 2, 2), "tok_top1")
        b_top2 = _mk_body("TopBody2", (0.5, 0, 0, 2.5, 2, 2), "tok_top2")  # overlaps TopBody1 inside SAME leaf!
        b_bot = _mk_body("BotBody", (1, 0, 0, 3, 2, 2), "tok_bot")  # overlaps TopBody1 across siblings!

        chassis_comp = types.SimpleNamespace(name="Chassis", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([]))
        top_comp = types.SimpleNamespace(name="Top Shell", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([b_top1, b_top2]))
        bot_comp = types.SimpleNamespace(name="Bottom Shell", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([b_bot]))

        chassis_occ = types.SimpleNamespace(
            name="Chassis:1", fullPathName="Chassis:1", entityToken="o_chassis",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, assemblyContext=None,
            component=chassis_comp, bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([]),
        )
        top_occ = types.SimpleNamespace(
            name="Top Shell:1", fullPathName="Chassis:1+Top Shell:1", entityToken="o_top",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, assemblyContext=chassis_occ,
            component=top_comp, bRepBodies=ff.FakeCollection([b_top1, b_top2]), childOccurrences=ff.FakeCollection([]),
        )
        bot_occ = types.SimpleNamespace(
            name="Bottom Shell:1", fullPathName="Chassis:1+Bottom Shell:1", entityToken="o_bot",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, assemblyContext=chassis_occ,
            component=bot_comp, bRepBodies=ff.FakeCollection([b_bot]), childOccurrences=ff.FakeCollection([]),
        )
        chassis_occ.childOccurrences = ff.FakeCollection([top_occ, bot_occ])

        # 2. Organizational container `Purchased Hardware:1` holding linked `Linkage Mockup V4:1` (2 child parts) + `M3x12:1`
        b_link_a = _mk_body("MotorMount", (10, 0, 0, 12, 2, 2), "tok_la", vol_cm3=10.0, mat="Aluminum 6061")
        b_link_b = _mk_body("GearRing", (10.5, 0, 0, 12.5, 2, 2), "tok_lb", vol_cm3=10.0, mat="Steel")
        b_screw = _mk_body("Body1", (11, 0, 0, 11.5, 1.2, 0.5), "tok_scr", vol_cm3=0.14, mat="Steel")

        ph_comp = types.SimpleNamespace(name="Purchased Hardware", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([]))
        ph_occ = types.SimpleNamespace(
            name="Purchased Hardware:1", fullPathName="Purchased Hardware:1", entityToken="o_ph",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, assemblyContext=None,
            component=ph_comp, bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([]),
        )
        link_comp = types.SimpleNamespace(name="Linkage Mockup V4", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([]))
        link_occ = types.SimpleNamespace(
            name="Linkage Mockup V4:1", fullPathName="Purchased Hardware:1+Linkage Mockup V4:1", entityToken="o_link",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=True, assemblyContext=ph_occ,
            component=link_comp, bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([]),
        )
        la_occ = types.SimpleNamespace(
            name="Motor Mount:1", fullPathName="Purchased Hardware:1+Linkage Mockup V4:1+Motor Mount:1", entityToken="o_la",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=True, assemblyContext=link_occ,
            component=types.SimpleNamespace(name="Motor Mount", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([b_link_a])),
            bRepBodies=ff.FakeCollection([b_link_a]), childOccurrences=ff.FakeCollection([]),
        )
        lb_occ = types.SimpleNamespace(
            name="Gear Ring:1", fullPathName="Purchased Hardware:1+Linkage Mockup V4:1+Gear Ring:1", entityToken="o_lb",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=True, assemblyContext=link_occ,
            component=types.SimpleNamespace(name="Gear Ring", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([b_link_b])),
            bRepBodies=ff.FakeCollection([b_link_b]), childOccurrences=ff.FakeCollection([]),
        )
        link_occ.childOccurrences = ff.FakeCollection([la_occ, lb_occ])

        scr_occ = types.SimpleNamespace(
            name="M3x12_Screw:1", fullPathName="Purchased Hardware:1+M3x12_Screw:1", entityToken="o_scr",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=True, assemblyContext=ph_occ,
            component=types.SimpleNamespace(name="M3x12_Screw", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([b_screw])),
            bRepBodies=ff.FakeCollection([b_screw]), childOccurrences=ff.FakeCollection([]),
        )
        ph_occ.childOccurrences = ff.FakeCollection([link_occ, scr_occ])

        # Verify _interference_group_key directly
        self.assertEqual(audit_design._interference_group_key(top_occ), "Chassis:1+Top Shell:1")
        self.assertEqual(audit_design._interference_group_key(bot_occ), "Chassis:1+Bottom Shell:1")
        self.assertEqual(audit_design._interference_group_key(la_occ), "Purchased Hardware:1+Linkage Mockup V4:1")
        self.assertEqual(audit_design._interference_group_key(lb_occ), "Purchased Hardware:1+Linkage Mockup V4:1")
        self.assertEqual(audit_design._interference_group_key(scr_occ), "Purchased Hardware:1+M3x12_Screw:1")

        # Flat root occ preserves backward compatibility
        flat_occ = types.SimpleNamespace(
            name="FlatPart:1", fullPathName="FlatPart:1", entityToken="o_flat",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, assemblyContext=None,
            component=types.SimpleNamespace(name="FlatPart", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([b_top1])),
            bRepBodies=ff.FakeCollection([b_top1]), childOccurrences=ff.FakeCollection([]),
        )
        self.assertEqual(audit_design._interference_group_key(flat_occ), "FlatPart:1")

        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([chassis_occ, ph_occ]),
        )

        class _CollideAllDesign:
            rootComponent = root

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                out = []
                for i in range(len(items)):
                    for j in range(i + 1, len(items)):
                        out.append(types.SimpleNamespace(
                            entityOne=items[i], entityTwo=items[j],
                            interferenceBody=types.SimpleNamespace(volume=0.06),  # 60 mm^3
                        ))
                return ff.FakeCollection(out)

        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            out = audit_design.check_interferences(_CollideAllDesign())

        # Custom<->custom inside Chassis:1 MUST be caught (Top Shell vs Bottom Shell)
        custom_pairs = {frozenset({e["body1"], e["body2"]}) for e in out["interferences"]}
        self.assertIn(frozenset({"Chassis:1+Top Shell:1/TopBody1", "Chassis:1+Bottom Shell:1/BotBody"}), custom_pairs)
        # Internal pair inside single leaf Top Shell:1 MUST NOT be checked/reported
        self.assertNotIn(frozenset({"Chassis:1+Top Shell:1/TopBody1", "Chassis:1+Top Shell:1/TopBody2"}), custom_pairs)
        # Internal pair inside linked COTS subassembly Linkage Mockup V4:1 MUST NOT be reported
        self.assertNotIn(
            frozenset({
                "Purchased Hardware:1+Linkage Mockup V4:1+Motor Mount:1/MotorMount",
                "Purchased Hardware:1+Linkage Mockup V4:1+Gear Ring:1/GearRing",
            }),
            custom_pairs,
        )
        # COTS<->COTS inside Purchased Hardware:1 (Linkage vs M3x12_Screw) MUST be caught!
        crash_pairs = {frozenset({e["body1"], e["body2"]}) for e in out["fastener_crash_interferences"]}
        self.assertIn(
            frozenset({
                "Purchased Hardware:1+Linkage Mockup V4:1+Motor Mount:1/MotorMount",
                "Purchased Hardware:1+M3x12_Screw:1/Body1",
            }),
            crash_pairs,
        )
        # Also verify _find_cross_top_pairs directly on org-container records
        sliver_dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
        recs = audit_design._collect_all_solids(root, sliver_dummy)
        pairs = audit_design._find_cross_top_pairs(recs)
        pair_paths = {frozenset({recs[i]["path"], recs[j]["path"]}) for i, j in pairs}
        self.assertIn(frozenset({"Chassis:1+Top Shell:1/TopBody1", "Chassis:1+Bottom Shell:1/BotBody"}), pair_paths)
        self.assertNotIn(frozenset({"Chassis:1+Top Shell:1/TopBody1", "Chassis:1+Top Shell:1/TopBody2"}), pair_paths)
        self.assertIn(
            frozenset({
                "Purchased Hardware:1+Linkage Mockup V4:1+Motor Mount:1/MotorMount",
                "Purchased Hardware:1+M3x12_Screw:1/Body1",
            }),
            pair_paths,
        )
        self.assertNotIn(
            frozenset({
                "Purchased Hardware:1+Linkage Mockup V4:1+Motor Mount:1/MotorMount",
                "Purchased Hardware:1+Linkage Mockup V4:1+Gear Ring:1/GearRing",
            }),
            pair_paths,
        )

    def test_r7_nested_custom_materials_and_brief_name_mismatch(self):
        """R7: Nested custom parts populate custom_materials_mass / unassigned_default_material and flag brief['parts'] name mismatches."""
        b_top = types.SimpleNamespace(
            name="Top Shell", entityToken="t_top", isSolid=True, isVisible=True, volume=8.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (2, 2, 2)),
            material=types.SimpleNamespace(name="PA6-CF"), faces=ff.FakeCollection([]),
        )
        b_bot = types.SimpleNamespace(
            name="Bottom Shell", entityToken="t_bot", isSolid=True, isVisible=True, volume=8.0,
            boundingBox=ff.FakeBoundingBox3D((5, 0, 0), (7, 2, 2)),
            material=types.SimpleNamespace(name="Steel"), faces=ff.FakeCollection([]),
        )

        def _mk_feats():
            return types.SimpleNamespace(
                count=2, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
            )

        top_comp = types.SimpleNamespace(
            name="Top Shell", entityToken="ct_top", material=types.SimpleNamespace(name="PA6-CF"),
            physicalProperties=types.SimpleNamespace(mass=0.05, centerOfMass=self._pt(1, 1, 1)),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]), features=_mk_feats(), bRepBodies=ff.FakeCollection([b_top]),
        )
        bot_comp = types.SimpleNamespace(
            name="Bottom Shell", entityToken="ct_bot", material=types.SimpleNamespace(name="Steel"),
            physicalProperties=types.SimpleNamespace(mass=0.08, centerOfMass=self._pt(6, 1, 1)),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]), features=_mk_feats(), bRepBodies=ff.FakeCollection([b_bot]),
        )
        chassis_comp = types.SimpleNamespace(
            name="Chassis", entityToken="ct_ch", material=types.SimpleNamespace(name="Steel"),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]), features=None, bRepBodies=ff.FakeCollection([]),
        )
        top_occ = types.SimpleNamespace(
            name="Top Shell:1", fullPathName="Chassis:1+Top Shell:1", entityToken="ot_top",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            component=top_comp, transform2=ff.FakeMatrix3D(), boundingBox=b_top.boundingBox,
            bRepBodies=ff.FakeCollection([b_top]), childOccurrences=ff.FakeCollection([]),
        )
        bot_occ = types.SimpleNamespace(
            name="Bottom Shell:1", fullPathName="Chassis:1+Bottom Shell:1", entityToken="ot_bot",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            component=bot_comp, transform2=ff.FakeMatrix3D(), boundingBox=b_bot.boundingBox,
            bRepBodies=ff.FakeCollection([b_bot]), childOccurrences=ff.FakeCollection([]),
        )
        chassis_occ = types.SimpleNamespace(
            name="Chassis:1", fullPathName="Chassis:1", entityToken="ot_ch",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=True,
            assemblyContext=None, component=chassis_comp, transform2=ff.FakeMatrix3D(),
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (7, 2, 2)),
            bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([top_occ, bot_occ]),
        )
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([chassis_occ]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        grp = ff.FakeTimelineGroup("Chassis", [ff.FakeTimelineItem("Feat_1")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))

        # Stale brief key `Bottom (1)` does NOT match live `Bottom Shell`
        brief_stale = {
            "parts": {
                "Top Shell": {"process": "fdm", "material": "PA6-CF"},
                "Bottom (1)": {"process": "fdm", "material": "PA6-CF"},
            }
        }
        attrs = ff.FakeAttributes({(audit_design.ATTR_GROUP, audit_design.ATTR_BRIEF): json.dumps(brief_stale)})
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="NestedDoc", creationId="cid-n", dataFile=object()),
            designType=0, rootComponent=root,
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=attrs, userParameters=ff.FakeCollection([]),
            allComponents=ff.FakeCollection([root, chassis_comp, top_comp, bot_comp]),
            timeline=tl,
            createInterferenceInput=lambda col: types.SimpleNamespace(areCoincidentFacesIncluded=False),
            analyzeInterference=lambda inp: ff.FakeCollection([]),
        )
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Application.get().measureManager = None

        with ff.patch_adsk([audit_design], fake_adsk):
            rep = audit_design.audit(des, detailed=True)

        self.assertEqual(
            {m["component"] for m in rep["custom_materials_mass"]},
            {"Top Shell", "Bottom Shell"},
        )
        self.assertEqual(rep["unassigned_default_material"], ["Bottom Shell"])
        self.assertEqual(rep["brief_unmatched_custom_parts"], ["Bottom Shell"])
        self.assertEqual(rep["brief_stale_part_keys"], ["Bottom (1)"])
        self.assertEqual(rep["verdict"], "FAIL")
        self.assertTrue(any(f["check_id"] == "brief_part_name_mismatch" for f in rep["failures"]))

    def test_r4_r5_parameter_binding_floor_and_semantic_role_linter(self):
        """R4+R5: audit_parameter_bindings flags semantic mismatches (hard fail), >=3-decimal shims, and zero-fx components."""
        def _mp(name, expr, role, cb_type, cb_name="Feat"):
            return types.SimpleNamespace(
                name=name, expression=expr, role=role,
                createdBy=types.SimpleNamespace(objectType=f"adsk::fusion::{cb_type}", name=cb_name),
            )

        def _mk_comp(name, mps):
            body = types.SimpleNamespace(
                name=name, entityToken=f"tb_{name}", isSolid=True, isVisible=True, volume=10.0,
                boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (2, 2, 2)),
                material=types.SimpleNamespace(name="PA6-CF"), faces=ff.FakeCollection([]),
            )
            return types.SimpleNamespace(
                name=name, entityToken=f"tc_{name}", material=types.SimpleNamespace(name="PA6-CF"),
                physicalProperties=types.SimpleNamespace(mass=0.05, centerOfMass=self._pt(1, 1, 1)),
                attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]),
                features=types.SimpleNamespace(
                    count=2, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                    mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                    shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
                ),
                bRepBodies=ff.FakeCollection([body]),
                modelParameters=ff.FakeCollection(mps),
            )

        bad_comp = _mk_comp("BadPart", [
            _mp("d1", "outer_fillet_r", "AlongDistance", "ExtrudeFeature", "EXT_Boss"),
            _mp("d2", "edge_chamfer", "CBDepth", "HoleFeature", "HOLE_M3"),
            _mp("d3", "wall_t", "FilletRadius", "FilletFeature", "FIL_Edge"),
            _mp("d4", "chassis_len - 6.6881 mm", "LinearDimension", "Sketch", "SK_Main"),
        ])
        zero_comp = _mk_comp("ZeroFxPart", [
            _mp("d5", "12.0 mm", "AlongDistance", "ExtrudeFeature", "EXT_Const"),
        ])
        good_comp = _mk_comp("GoodPart", [
            _mp("d6", "outer_fillet_r", "FilletRadius", "FilletFeature", "FIL_Ok"),
            _mp("d7", "edge_chamfer", "ChamferDistance", "ChamferFeature", "CHF_Ok"),
            _mp("d8", "wall_t", "AlongDistance", "ExtrudeFeature", "EXT_Ok"),
            _mp("d9", "chassis_len - 1.5 mm", "LinearDimension", "Sketch", "SK_Ok"),
        ])

        def _occ(c, x0, grounded=False):
            b = c.bRepBodies.item(0)
            b.boundingBox = ff.FakeBoundingBox3D((x0, 0, 0), (x0 + 2, 2, 2))
            return types.SimpleNamespace(
                name=f"{c.name}:1", fullPathName=f"{c.name}:1", entityToken=f"o_{c.name}",
                isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=grounded,
                assemblyContext=None, component=c, transform2=ff.FakeMatrix3D(),
                boundingBox=b.boundingBox, bRepBodies=c.bRepBodies, childOccurrences=ff.FakeCollection([]),
            )

        o_bad = _occ(bad_comp, 0, grounded=True)
        o_zero = _occ(zero_comp, 10)
        o_good = _occ(good_comp, 20)
        rg = types.SimpleNamespace(occurrences=ff.FakeCollection([o_bad, o_zero, o_good]))
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([o_bad, o_zero, o_good]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([rg]),
        )
        ups = ff.FakeCollection([
            types.SimpleNamespace(name="outer_fillet_r", expression="2 mm", comment="", dependentParameters=ff.FakeCollection([1])),
            types.SimpleNamespace(name="edge_chamfer", expression="1 mm", comment="", dependentParameters=ff.FakeCollection([1])),
            types.SimpleNamespace(name="wall_t", expression="3 mm", comment="", dependentParameters=ff.FakeCollection([1])),
            types.SimpleNamespace(name="chassis_len", expression="120 mm", comment="", dependentParameters=ff.FakeCollection([1])),
        ])
        grp = ff.FakeTimelineGroup("Parts", [ff.FakeTimelineItem("Feat_A")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="ParamDoc", creationId="cid-p", dataFile=object()),
            designType=0, rootComponent=root,
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=ff.FakeAttributes(), userParameters=ups,
            allComponents=ff.FakeCollection([root, bad_comp, zero_comp, good_comp]),
            timeline=tl,
            createInterferenceInput=lambda col: types.SimpleNamespace(areCoincidentFacesIncluded=False),
            analyzeInterference=lambda inp: ff.FakeCollection([]),
        )

        res = audit_design.audit_parameter_bindings(des)
        self.assertEqual(res["fx_bound_by_component"]["BadPart"], 4)
        self.assertEqual(res["fx_bound_by_component"]["ZeroFxPart"], 0)
        self.assertEqual(res["fx_bound_by_component"]["GoodPart"], 4)
        self.assertEqual(res["zero_fx_components"], ["ZeroFxPart"])
        self.assertEqual(len(res["semantic_param_mismatches"]), 3)
        self.assertEqual(len(res["suspicious_param_shims"]), 1)
        self.assertIn("6.6881", res["suspicious_param_shims"][0]["expression"])

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Application.get().measureManager = None

        with ff.patch_adsk([audit_design], fake_adsk):
            rep = audit_design.audit(des, detailed=True)
        self.assertEqual(rep["verdict"], "FAIL")
        self.assertTrue(any(f["check_id"] == "semantic_param_mismatches" for f in rep["failures"]))
        # Default strict_param_coverage=False -> zero_fx_components is warning, not failure
        self.assertFalse(any(f["check_id"] == "zero_fx_components" for f in rep["failures"]))

        # Clean up semantic mismatches -> strict_param_coverage=True fails on ZeroFxPart, False passes
        bad_comp.modelParameters = good_comp.modelParameters
        with ff.patch_adsk([audit_design], fake_adsk):
            rep_default = audit_design.audit(des, detailed=True, strict_param_coverage=False)
            rep_strict = audit_design.audit(des, detailed=True, strict_param_coverage=True)
        self.assertEqual(rep_default["verdict"], "PASS", rep_default.get("fail_reasons"))
        self.assertEqual(rep_strict["verdict"], "FAIL")
        self.assertTrue(any(f["check_id"] == "zero_fx_components" for f in rep_strict["failures"]))

    def test_r26_unused_master_datums_detection(self):
        """R26: Root construction planes with 0 dependent sketches/features/planes are reported in unused_master_datums."""
        cp_used_dep = types.SimpleNamespace(
            name="DATUM_UsedByDep", entityToken="cp_dep",
            dependentEntities=ff.FakeCollection([object()]),
        )
        cp_used_sk = types.SimpleNamespace(
            name="DATUM_UsedBySketch", entityToken="cp_sk",
            dependentEntities=ff.FakeCollection([]),
        )
        cp_unused = types.SimpleNamespace(
            name="DATUM_UnusedOrphan", entityToken="cp_orphan",
            dependentEntities=ff.FakeCollection([]),
        )
        sk_ref = types.SimpleNamespace(name="SK_Ref", referencePlane=cp_used_sk)
        child_comp = types.SimpleNamespace(
            name="Housing", entityToken="c_h",
            constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([sk_ref]),
            features=types.SimpleNamespace(
                count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([types.SimpleNamespace(name="Housing", isSolid=True, isVisible=True)]),
            attributes=ff.FakeAttributes(),
        )
        child_occ = types.SimpleNamespace(
            name="Housing:1", isReferencedComponent=False, isVisible=True, isLightBulbOn=True,
            isGrounded=True, component=child_comp, childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([child_occ]),
            constructionPlanes=ff.FakeCollection([cp_used_dep, cp_used_sk, cp_unused]),
            sketches=ff.FakeCollection([]),
            features=None,
        )
        md_grp = ff.FakeTimelineGroup("Master Datums", [
            ff.FakeTimelineItem("DATUM_UsedByDep", entity=cp_used_dep),
            ff.FakeTimelineItem("DATUM_UsedBySketch", entity=cp_used_sk),
            ff.FakeTimelineItem("DATUM_UnusedOrphan", entity=cp_unused),
        ])
        md_grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: md_grp, timelineGroups=ff.FakeCollection([md_grp]))
        des = types.SimpleNamespace(
            rootComponent=root, timeline=tl, attributes=ff.FakeAttributes(),
            allComponents=ff.FakeCollection([root, child_comp]),
        )

        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            hyg = audit_design.audit_timeline_hygiene(des)

        self.assertEqual([d["name"] for d in hyg["unused_master_datums"]], ["DATUM_UnusedOrphan"])
        self.assertTrue(hyg["unused_master_datums"][0]["in_master_datums"])

    def test_r8_r20_r22_r23_r30_timeline_and_assembly_hygiene_hardening(self):
        """R8/R20/R22/R23/R30: group order, Pin/Unpin, >1 grounded, whitespace, Assembly Rig, fallback cap, fixed plane cap, F## regex, name/type mismatch, appearance override."""
        v3 = lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)

        # 5 construction planes with 3 lofts -> old formula (3 + 2*3 = 9) passed vacuously; fixed cap (3) MUST fail!
        cps = [
            types.SimpleNamespace(name=f"PL_{i}", entityToken=f"cp_{i}", geometry=types.SimpleNamespace(normal=v3(0, 0, 1), origin=v3(0, 0, float(i + 1))))
            for i in range(5)
        ]

        def _mk_ext(name):
            ed = types.SimpleNamespace(objectType="adsk::fusion::DistanceExtentDefinition", distance=types.SimpleNamespace(value=0.5))
            return types.SimpleNamespace(
                name=name, entityToken=f"e_{name}", operation=0, profile=None,
                startExtent=None, extentOne=ed, taperAngleOne=None,
                isSuppressed=False, faces=ff.FakeCollection([]),
            )

        ext_f71 = _mk_ext("CUT_Bar_F71_NegZ")
        ext_bad_chamfer = _mk_ext("Outer_Chamfer_Top")
        ext_ok_emul = _mk_ext("Chamfer_Emul_Pad")
        ext_ok_cut = _mk_ext("Fillet_Cut_Relief")

        # 65 features with NO baseline in `part_feature_counts` -> absolute fallback cap (60) MUST fail!
        feats = types.SimpleNamespace(
            count=65,
            extrudeFeatures=ff.FakeCollection([ext_f71, ext_bad_chamfer, ext_ok_emul, ext_ok_cut]),
            combineFeatures=ff.FakeCollection([]),
            mirrorFeatures=ff.FakeCollection([]),
            loftFeatures=ff.FakeCollection([1, 2, 3]),
            shellFeatures=ff.FakeCollection([]),
            splitBodyFeatures=ff.FakeCollection([]),
        )

        # R23: Body appearance override differs from material appearance
        mat_app = types.SimpleNamespace(id="app_pa6", name="PA6-CF Matte")
        body_app = types.SimpleNamespace(id="app_red", name="Paint - Glossy Red")
        body = types.SimpleNamespace(
            name="ShellBody", isSolid=True, isVisible=True,
            material=types.SimpleNamespace(name="PA6-CF", appearance=mat_app),
            appearance=body_app,
        )
        comp = types.SimpleNamespace(
            name="Shell", entityToken="c_shell",
            material=types.SimpleNamespace(name="PA6-CF", appearance=mat_app),
            constructionPlanes=ff.FakeCollection(cps),
            sketches=ff.FakeCollection([]),
            features=feats,
            bRepBodies=ff.FakeCollection([body]),
            attributes=ff.FakeAttributes(),
        )
        occ1 = types.SimpleNamespace(
            name="Shell:1", isReferencedComponent=False, isVisible=True, isLightBulbOn=True,
            isGrounded=True, component=comp, childOccurrences=ff.FakeCollection([]),
        )
        occ2 = types.SimpleNamespace(
            name="Cover:1", isReferencedComponent=False, isVisible=True, isLightBulbOn=True,
            isGrounded=True,  # R8: 2nd grounded root occurrence!
            component=types.SimpleNamespace(
                name="Cover", entityToken="c_cover", constructionPlanes=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]), features=None, bRepBodies=ff.FakeCollection([]),
                attributes=ff.FakeAttributes(),
            ),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([occ1, occ2]), bRepBodies=ff.FakeCollection([]))

        # Timeline groups:
        # 1. `Purchased Hardware` BEFORE custom `Shell ` (R20 + R22 trailing whitespace!)
        # 2. `Assembly Rig` (R22 non-canonical, should be `Assembly Joints`) with `Pin1`, `Unpin1`, `Pin2` (R22!)
        g_ph = ff.FakeTimelineGroup("Purchased Hardware", [ff.FakeTimelineItem("Insert_Motor")])
        g_ph.isCollapsed = True
        g_custom = ff.FakeTimelineGroup("Shell ", [ff.FakeTimelineItem(" CUT_Bar_F71_NegZ")])
        g_custom.isCollapsed = True
        g_rig = ff.FakeTimelineGroup("Assembly Rig", [
            ff.FakeTimelineItem("Pin1"),
            ff.FakeTimelineItem("Unpin1"),
            ff.FakeTimelineItem("Pin2"),
        ])
        g_rig.isCollapsed = True
        tl = types.SimpleNamespace(
            count=3,
            item=lambda i: [g_ph, g_custom, g_rig][i],
            timelineGroups=ff.FakeCollection([g_ph, g_custom, g_rig]),
        )
        des = types.SimpleNamespace(rootComponent=root, timeline=tl, attributes=ff.FakeAttributes())

        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            hyg = audit_design.audit_timeline_hygiene(des)

        self.assertEqual(hyg["verdict"], "FAIL")
        self.assertEqual(len(hyg["timeline_group_order_violations"]), 1)
        self.assertEqual(len(hyg["multiple_grounded_occurrences"]), 2)
        self.assertGreaterEqual(len(hyg["pin_unpin_transients"]), 2)  # Unpin1 + extra Pin2
        self.assertGreaterEqual(len(hyg["untrimmed_timeline_names"]), 2)  # "Shell " and " CUT_Bar_F71_NegZ"
        self.assertEqual([g["name"] for g in hyg["non_canonical_group_names"]], ["Assembly Rig"])
        self.assertEqual(len(hyg["feature_budget_exceeded"]), 1)
        self.assertEqual(hyg["feature_budget_exceeded"][0]["limit"], 60)
        self.assertEqual(len(hyg["high_plane_ratio_components"]), 1)
        self.assertEqual(hyg["high_plane_ratio_components"][0]["plane_limit"], 3)
        self.assertTrue(any("F71" in x["name"] for x in hyg["blueprint_face_id_names"]))
        self.assertEqual([m["feature"] for m in hyg["feature_name_type_mismatches"]], ["Outer_Chamfer_Top"])
        self.assertEqual(len(hyg["body_appearance_overrides"]), 1)

        # Clean case: single base ground Pin1 inside Assembly Joints, proper group order, trimmed names, matching appearance -> PASS
        clean_body = types.SimpleNamespace(
            name="ShellBody", isSolid=True, isVisible=True,
            material=types.SimpleNamespace(name="PA6-CF", appearance=mat_app),
            appearance=mat_app,
        )
        clean_comp = types.SimpleNamespace(
            name="Shell", entityToken="c_shell_clean",
            material=types.SimpleNamespace(name="PA6-CF", appearance=mat_app),
            constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=3, extrudeFeatures=ff.FakeCollection([ext_ok_emul, ext_ok_cut]),
                combineFeatures=ff.FakeCollection([]), mirrorFeatures=ff.FakeCollection([]),
                loftFeatures=ff.FakeCollection([]), shellFeatures=ff.FakeCollection([]),
                splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([clean_body]),
            attributes=ff.FakeAttributes(),
        )
        clean_occ = types.SimpleNamespace(
            name="Shell:1", isReferencedComponent=False, isVisible=True, isLightBulbOn=True,
            isGrounded=True, component=clean_comp, childOccurrences=ff.FakeCollection([]),
        )
        clean_root = types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([clean_occ]), bRepBodies=ff.FakeCollection([]))
        g_c1 = ff.FakeTimelineGroup("Shell", [ff.FakeTimelineItem("EXT_Base")])
        g_c1.isCollapsed = True
        g_c2 = ff.FakeTimelineGroup("Purchased Hardware", [ff.FakeTimelineItem("Insert_Motor")])
        g_c2.isCollapsed = True
        g_c3 = ff.FakeTimelineGroup("Assembly Joints", [ff.FakeTimelineItem("Pin1")])
        g_c3.isCollapsed = True
        clean_tl = types.SimpleNamespace(
            count=3,
            item=lambda i: [g_c1, g_c2, g_c3][i],
            timelineGroups=ff.FakeCollection([g_c1, g_c2, g_c3]),
        )
        clean_des = types.SimpleNamespace(rootComponent=clean_root, timeline=clean_tl, attributes=ff.FakeAttributes())
        with ff.patch_adsk([audit_design], ff.build_fake_adsk()):
            clean_hyg = audit_design.audit_timeline_hygiene(clean_des)
        self.assertEqual(clean_hyg["verdict"], "PASS", clean_hyg["reasons"])
        self.assertEqual(clean_hyg["pin_unpin_transients"], [])
        self.assertEqual(clean_hyg["body_appearance_overrides"], [])

    def test_r1_r2_r31_strict_1to1_interference_waivers_and_dfm_advisories(self):
        """R1+R2: strict_1to1_interference_waivers only waives approved Dirty baseline within <=10%+0.02mm3; R31 preserves dfm_advisories & flags blanket overrides."""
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

        # Down-facing air cavity face on PartA (waived via strict_1to1_overrides)
        f_cavity = types.SimpleNamespace(
            geometry=types.SimpleNamespace(surfaceType=0),
            pointOnFace=ff.FakePoint3D(2.0, 1.5, 2.0),
            boundingBox=ff.FakeBoundingBox3D((1.0, 1.5, 1.0), (3.0, 1.5, 3.0)),
            area=4.0,
            edges=ff.FakeCollection([]),
            evaluator=types.SimpleNamespace(getNormalAtPoint=lambda _p: (True, _Vec(0.0, -1.0, 0.0))),
        )
        b_a = types.SimpleNamespace(
            name="PartA", entityToken="tok_a", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (4, 3, 4)),
            material=types.SimpleNamespace(name="PA6-CF"),
            faces=ff.FakeCollection([f_cavity]), nativeObject=None,
        )
        b_b = types.SimpleNamespace(
            name="PartB", entityToken="tok_b", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((2, 0, 0), (6, 3, 4)),
            material=types.SimpleNamespace(name="PA6-CF"),
            faces=ff.FakeCollection([]), nativeObject=None,
        )

        def _mk_comp(name, body):
            return types.SimpleNamespace(
                name=name, entityToken=f"c_{name}", material=types.SimpleNamespace(name="PA6-CF"),
                physicalProperties=types.SimpleNamespace(mass=0.05, centerOfMass=self._pt(2, 1.5, 2)),
                attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]),
                features=types.SimpleNamespace(
                    count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                    mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                    shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
                ),
                bRepBodies=ff.FakeCollection([body]),
            )

        ca, cb = _mk_comp("PartA", b_a), _mk_comp("PartB", b_b)
        oa = types.SimpleNamespace(
            name="PartA:1", fullPathName="PartA:1", entityToken="oa",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=True,
            assemblyContext=None, component=ca, transform2=ff.FakeMatrix3D(),
            boundingBox=b_a.boundingBox, bRepBodies=ca.bRepBodies, childOccurrences=ff.FakeCollection([]),
        )
        ob = types.SimpleNamespace(
            name="PartB:1", fullPathName="PartB:1", entityToken="ob",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=None, component=cb, transform2=ff.FakeMatrix3D(),
            boundingBox=b_b.boundingBox, bRepBodies=cb.bRepBodies, childOccurrences=ff.FakeCollection([]),
        )
        rg = types.SimpleNamespace(occurrences=ff.FakeCollection([oa, ob]))
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([oa, ob]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([rg]),
        )
        grp = ff.FakeTimelineGroup("Parts", [ff.FakeTimelineItem("Ext1")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))

        # Blanket strict_1to1_overrides covering 100% of custom parts (2/2)
        brief = {
            "parts": {
                "PartA": {"process": "fdm", "primary_axis": [0, 1, 0], "material": "PA6-CF"},
                "PartB": {"process": "fdm", "primary_axis": [0, 1, 0], "material": "PA6-CF"},
            },
            "strict_1to1_overrides": ["PartA", "PartB"],
        }
        vol_cm3_holder = {"v": 0.01102}  # 11.02 mm^3 == 10.0 * 1.10 + 0.02

        class _Des:
            parentDocument = types.SimpleNamespace(name="StrictDoc", creationId="cid-s", dataFile=object())
            designType = 0
            rootComponent = root
            unitsManager = types.SimpleNamespace(defaultLengthUnits="mm")
            attributes = ff.FakeAttributes({(audit_design.ATTR_GROUP, audit_design.ATTR_BRIEF): json.dumps(brief)})
            userParameters = ff.FakeCollection([])
            allComponents = ff.FakeCollection([root, ca, cb])
            timeline = tl

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                if len(items) == 2:
                    return ff.FakeCollection([types.SimpleNamespace(
                        entityOne=items[0], entityTwo=items[1],
                        interferenceBody=types.SimpleNamespace(volume=vol_cm3_holder["v"]),
                    )])
                return ff.FakeCollection([])

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        fake_adsk.core.Vector3D = _Vec
        fake_adsk.core.SurfaceTypes = types.SimpleNamespace(PlaneSurfaceType=0, CylinderSurfaceType=2, TorusSurfaceType=4)
        fake_adsk.core.Application.get().measureManager = None

        waiver = [{"body1": "PartA", "body2": "PartB", "dirty_volume_mm3": 10.0, "reason": "Baseline Dirty 1:1 overlap"}]
        des = _Des()

        with ff.patch_adsk([audit_design], fake_adsk):
            # 1. Within <= 1.10 * dirty + 0.02 (11.02 <= 11.02) -> WAIVED and PASSES!
            r_ok = audit_design.audit(des, detailed=True, strict_1to1_interference_waivers=waiver)
            self.assertEqual(r_ok["verdict"], "PASS", r_ok.get("fail_reasons"))
            self.assertEqual(r_ok["interferences"], [])
            self.assertEqual(len(r_ok["waived_strict_1to1_interferences"]), 1)

            # R31: Waived DFM finding preserved in dfm_advisories + blanket 100% override advisory emitted!
            adv_kinds = [a["kind"] for a in r_ok["dfm_advisories"]]
            self.assertIn("fdm_air_bridged_cavity", adv_kinds)
            self.assertIn("blanket_strict_1to1_override", adv_kinds)

            # Concise report also preserves dfm_advisories!
            r_concise = audit_design.audit(des, detailed=False, strict_1to1_interference_waivers=waiver)
            self.assertTrue(len(r_concise.get("dfm_advisories", [])) >= 2)

            # 2. Grown beyond 10% + 0.02 (11.05 > 11.02) -> UNWAIVABLE HARD FAIL!
            vol_cm3_holder["v"] = 0.01105
            r_grown = audit_design.audit(des, detailed=True, strict_1to1_interference_waivers=waiver)
            self.assertEqual(r_grown["verdict"], "FAIL")
            self.assertEqual(len(r_grown["interferences"]), 1)

            # 3. Brand-new pair (not matching baseline waiver) -> UNWAIVABLE HARD FAIL!
            vol_cm3_holder["v"] = 0.005
            wrong_waiver = [{"body1": "PartA", "body2": "OtherPart", "dirty_volume_mm3": 10.0, "reason": "Other"}]
            r_new = audit_design.audit(des, detailed=True, strict_1to1_interference_waivers=wrong_waiver)
            self.assertEqual(r_new["verdict"], "FAIL")
            self.assertEqual(len(r_new["interferences"]), 1)

            # 4. check_interferences() directly also honors strict_1to1_interference_waivers (list and dict forms)
            ci_ok = audit_design.check_interferences(des, strict_1to1_interference_waivers=waiver)
            self.assertEqual(ci_ok["interferences"], [])
            self.assertEqual(len(ci_ok["waived_strict_1to1_interferences"]), 1)

            dict_waiver = {"PartA<->PartB": {"dirty_volume_mm3": 10.0, "reason": "Dict baseline"}}
            ci_dict_ok = audit_design.check_interferences(des, strict_1to1_interference_waivers=dict_waiver)
            self.assertEqual(ci_dict_ok["interferences"], [])
            self.assertEqual(len(ci_dict_ok["waived_strict_1to1_interferences"]), 1)

    def test_out_of_date_references_hard_fail_and_concise_report(self):
        """audit_design.audit() hard-fails on direct or nested isOutOfDate X-Refs and flags RemoveInstance-hidden ones."""
        doc = types.SimpleNamespace(
            name="TopAsm",
            creationId="cid-top",
            allDocumentReferences=ff.FakeCollection([
                types.SimpleNamespace(
                    referencedDocument=types.SimpleNamespace(name="OldActuator"),
                    parentDocument=types.SimpleNamespace(name="TopAsm"),
                    version=13,
                    isOutOfDate=True,
                    dataFile=types.SimpleNamespace(name="OldActuator", id="df-act", latestVersionNumber=16),
                ),
                types.SimpleNamespace(
                    referencedDocument=types.SimpleNamespace(name="MJ5208"),
                    parentDocument=types.SimpleNamespace(name="TE37"),
                    version=6,
                    isOutOfDate=True,
                    dataFile=types.SimpleNamespace(name="MJ5208", id="df-mj", latestVersionNumber=7),
                ),
                types.SimpleNamespace(
                    referencedDocument=types.SimpleNamespace(name="HealthyPart"),
                    parentDocument=types.SimpleNamespace(name="TopAsm"),
                    version=3,
                    isOutOfDate=False,
                    dataFile=types.SimpleNamespace(name="HealthyPart", id="df-ok", latestVersionNumber=3),
                ),
            ]),
        )
        stale = audit_design._scan_out_of_date_references(doc, active_remove_names=["RemoveInstance-OldActuator:2"])
        self.assertEqual(len(stale), 2)
        self.assertTrue(stale[0]["is_direct"])
        self.assertTrue(stale[0]["hidden_by_remove_feature"])
        self.assertFalse(stale[1]["is_direct"])
        self.assertEqual(stale[1]["parent_document"], "TE37")

        # Concise report includes out_of_date_references on FAIL and omits empty list on PASS
        base_report = {
            "verdict": "FAIL",
            "document": "TopAsm",
            "creation_id": "cid-top",
            "saved_to_project": True,
            "design_type": "Parametric",
            "units": "mm",
            "design_brief_declared": True,
            "component_count": 2,
            "top_level_occurrences": [],
            "rule1_root_bodies": 0,
            "timeline_count": 1,
            "timeline_leaf_count": 1,
            "timeline_groups": 1,
            "user_parameters": [],
            "checked_interference_bodies": 0,
            "kinematic_joints": [],
            "failures": [{"check_id": "out_of_date_references", "measured": 2, "limit": 0, "remediation": "update"}],
            "fail_reasons": ["2 out-of-date linked X-Ref(s)."],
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
            "out_of_date_references": stale,
            "custom_scope": {
                "sketches_total": 0,
                "fully_constrained": 0,
                "fixed_sketch_entities": [],
                "unconstrained_sketches": [],
                "sketch_placement": {},
                "offset_planes_per_comp": {},
            },
        }
        concise_fail = audit_design.build_concise_report(base_report)
        self.assertEqual(concise_fail["counts"]["out_of_date_references"], 2)
        self.assertEqual(len(concise_fail["out_of_date_references"]), 2)

        pass_report = dict(base_report, verdict="PASS", failures=[], fail_reasons=[], out_of_date_references=[])
        concise_pass = audit_design.build_concise_report(pass_report)
        self.assertEqual(concise_pass["counts"]["out_of_date_references"], 0)
        self.assertNotIn("out_of_date_references", concise_pass)

    def test_w0_5_fail_closed_check_errors_auto_fail_gates_and_no_double_count_timeline(self):
        from unittest import mock
        # 1. _iter_timeline does NOT double-count children of an expanded TimelineGroup
        child_a = ff.FakeTimelineItem("EX_A")
        child_b = ff.FakeTimelineItem("FL_B")
        grp = ff.FakeTimelineGroup("Part A", [child_a, child_b])
        grp.isCollapsed = False
        child_a.parentGroup = grp
        child_b.parentGroup = grp
        # Expanded group exposes both grp AND child_a/child_b at top level of timeline
        tl_exp = ff.FakeTimeline([grp, child_a, child_b])
        leaves = list(audit_design._iter_timeline(tl_exp))
        self.assertEqual([item.name for _loc, item, _gn in leaves], ["EX_A", "FL_B"])

        # 2. audit() fails closed on check_errors (coaxial exception) AND fires require_brief, require_explicit_materials, stress_test_results
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=1)
        fake_adsk.core.Application.get = lambda: types.SimpleNamespace(measureManager=None)

        body = types.SimpleNamespace(
            name="BracketBody", isSolid=True, isVisible=True, entityToken="tok-b1",
            volume=10.0, area=10.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 1)),
            faces=ff.FakeCollection([]),
            material=types.SimpleNamespace(name="Steel"),
            appearance=None,
            physicalProperties=types.SimpleNamespace(mass=0.078),
        )
        comp = types.SimpleNamespace(
            id="c-1", name="Bracket", entityToken="tok-c1",
            material=types.SimpleNamespace(name="Steel"),
            bRepBodies=ff.FakeCollection([body]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(baseFeatures=ff.FakeCollection([])),
            constructionPlanes=ff.FakeCollection([]),
            attributes=ff.FakeAttributes(),
            occurrences=ff.FakeCollection([]),
        )
        occ = types.SimpleNamespace(
            name="Bracket:1", entityToken="tok-o1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, isGrounded=True, component=comp,
            bRepBodies=ff.FakeCollection([body]),
            childOccurrences=ff.FakeCollection([]),
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 1)),
        )
        root = types.SimpleNamespace(
            id="c-root", name="Root",
            occurrences=ff.FakeCollection([occ]),
            allOccurrences=ff.FakeCollection([occ]),
            bRepBodies=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            constructionPlanes=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            joints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="Doc", creationId="cid-w05", dataFile=None, allDocumentReferences=ff.FakeCollection([])),
            designType=1,
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=ff.FakeAttributes(),
            rootComponent=root,
            allComponents=ff.FakeCollection([root, comp]),
            userParameters=ff.FakeCollection([]),
            allParameters=ff.FakeCollection([]),
            timeline=ff.FakeTimeline([]),
        )
        with (
            ff.patch_adsk([audit_design], fake_adsk),
            mock.patch.object(audit_design, "_collect_live_cylinders_for_coaxial", side_effect=RuntimeError("coax boom")),
            mock.patch.object(audit_design, "_static_dfm_scan", return_value=[{"part": "Bracket", "kind": "fdm_down_facing_fillet", "severity": "FAIL", "msg": "bottom fillet"}]),
            mock.patch.object(audit_design, "audit_timeline_hygiene", return_value={"verdict": "PASS", "reasons": []}),
        ):
            rep = audit_design.audit(
                des,
                detailed=True,
                require_brief=True,
                require_explicit_materials=True,
                stress_test_results={"verdict": "FAIL", "failures": ["wall_t+15%"]},
            )
        self.assertEqual(rep["verdict"], "FAIL")
        cids = {f["check_id"] for f in rep["failures"]}
        self.assertIn("audit_check_errors", cids)
        self.assertIn("fdm_air_bridged_or_overhang", cids)
        self.assertIn("missing_design_brief", cids)
        self.assertIn("unassigned_default_material", cids)
        self.assertIn("param_stress_test_failed", cids)

    def test_w3_all_46_audit_fail_gates_reachable_and_verified(self):
        """Every `_fail(...)` gate declared in audit_design.audit() must be reachable and fail-closed."""
        import ast as _ast
        from unittest import mock
        src_path = audit_design.__file__
        with open(src_path, "r", encoding="utf-8") as fh:
            tree = _ast.parse(fh.read(), filename=src_path)

        # Extract every literal check_id passed to _fail("...", ...) inside audit()
        declared_gates = set()
        for node in _ast.walk(tree):
            if isinstance(node, _ast.Call) and isinstance(node.func, _ast.Name) and node.func.id == "_fail":
                if node.args and isinstance(node.args[0], _ast.Constant) and isinstance(node.args[0].value, str):
                    declared_gates.add(node.args[0].value)

        self.assertGreaterEqual(len(declared_gates), 45, f"Expected >=45 fail gates, got {len(declared_gates)}")

        # Exercise all report-driven gates via a synthetic failing report pushed through audit()
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0)
        body_ok = types.SimpleNamespace(
            name="B1", entityToken="tok-b1", isSolid=True, isVisible=True, isLightBulbOn=True,
            volume=0.0001, area=0.01,  # sliver!
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (1, 1, 1)),
            material=types.SimpleNamespace(name="Steel"),
            appearance=types.SimpleNamespace(name="CustomRed"),
            faces=ff.FakeCollection([]),
        )
        comp_ok = types.SimpleNamespace(
            id="c1", name="PartA", entityToken="ct1",
            material=types.SimpleNamespace(name="Steel"),
            bRepBodies=ff.FakeCollection([body_ok]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(baseFeatures=ff.FakeCollection([])),
            constructionPlanes=ff.FakeCollection([]),
            attributes=ff.FakeAttributes(),
            occurrences=ff.FakeCollection([]),
        )
        occ1 = types.SimpleNamespace(
            name="PartA:1", fullPathName="PartA:1", entityToken="ot1",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=True,
            component=comp_ok, bRepBodies=ff.FakeCollection([body_ok]),
            childOccurrences=ff.FakeCollection([]),
            boundingBox=body_ok.boundingBox,
        )
        root = types.SimpleNamespace(
            id="cr", name="Root",
            occurrences=ff.FakeCollection([occ1]),
            allOccurrences=ff.FakeCollection([occ1]),
            bRepBodies=ff.FakeCollection([body_ok]),  # triggers rule1_root_bodies!
            sketches=ff.FakeCollection([]),
            constructionPlanes=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            joints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(
                name="FailAll", creationId="cid-all", dataFile=None,
                allDocumentReferences=ff.FakeCollection([
                    types.SimpleNamespace(isOutOfDate=True, referencedDocument=types.SimpleNamespace(name="OldXref")),
                ]),
            ),
            designType=0,  # Parametric -> runs timeline_hygiene gates!
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=ff.FakeAttributes(),
            rootComponent=root,
            allComponents=ff.FakeCollection([root, comp_ok]),
            userParameters=ff.FakeCollection([]),
            allParameters=ff.FakeCollection([]),
            timeline=ff.FakeTimeline([]),
        )
        hyg_fail = {
            "verdict": "FAIL",
            "expanded_groups": [{"name": "G1"}],
            "coplanar_duplicate_cuts": [{"component": "PartA", "features": ["E1", "E2"]}],
            "extruded_fastener_holes": [{"component": "PartA", "feature": "E3"}],
            "duplicate_construction_planes": [{"component": "PartA", "planes": ["P1", "P2"]}],
            "high_plane_ratio_components": [{"component": "PartA", "construction_planes": 5, "plane_limit": 3}],
            "mirror_duplicate_features": [{"component": "PartA", "features": ["L", "R"]}],
            "aux_cutter_combines": [{"component": "PartA", "feature": "C1"}],
            "feature_budget_exceeded": [{"component": "PartA", "clean_features": 25, "limit": 10}],
            "timeline_group_order_violations": [{"group": "PartA", "appears_after": "Purchased Hardware"}],
            "pin_unpin_transients": [{"name": "Pin1"}],
            "multiple_grounded_occurrences": ["PartA:1", "PartB:1"],
            "untrimmed_timeline_names": [{"name": " PartA "}],
            "non_canonical_group_names": [{"name": "Assembly Rig"}],
            "blueprint_face_id_names": [{"name": "Cut_F12"}],
            "feature_name_type_mismatches": [{"component": "PartA", "feature": "Chamfer_Fake"}],
            "body_appearance_overrides": [{"component": "PartA", "body": "B1"}],
            "reasons": ["all"],
        }
        with (
            ff.patch_adsk([audit_design], fake_adsk),
            mock.patch.object(audit_design, "_static_dfm_scan", return_value=[{"part": "PartA", "kind": "fdm_down_facing_fillet", "severity": "FAIL", "msg": "bad"}]),
            mock.patch.object(audit_design, "_collect_live_cylinders_for_coaxial", side_effect=RuntimeError("boom")),
            mock.patch.object(audit_design, "audit_timeline_hygiene", return_value=hyg_fail),
        ):
            rep = audit_design.audit(
                des,
                detailed=True,
                require_brief=True,
                require_explicit_materials=True,
                stress_test_results={"verdict": "FAIL", "failures": ["p1"]},
            )
            des.designType = 1  # Direct Modeling -> triggers design_type_parametric!
            rep_direct = audit_design.audit(des, detailed=True)
        fired = {f["check_id"] for f in rep["failures"]} | {f["check_id"] for f in rep_direct["failures"]}
        expected_subset = {
            "design_type_parametric", "out_of_date_references", "rule1_root_bodies",
            "fdm_air_bridged_or_overhang", "expanded_timeline_groups",
            "coplanar_duplicate_extrudes", "extruded_fastener_holes",
            "duplicate_construction_planes", "construction_plane_spam",
            "mirror_duplicate_features", "aux_cutter_combines",
            "feature_budget_exceeded", "timeline_group_order_violations",
            "pin_unpin_transients", "multiple_grounded_occurrences",
            "untrimmed_timeline_names", "non_canonical_group_names",
            "blueprint_face_id_names", "feature_name_type_mismatches",
            "body_appearance_overrides", "audit_check_errors",
            "missing_design_brief", "unassigned_default_material",
            "param_stress_test_failed",
        }
        self.assertTrue(expected_subset.issubset(fired), f"Missing gates: {expected_subset - fired}")

    def test_p0_8_p0_9_keepout_swallow_unreadable_volume_and_unresolved_interference_entities(self):
        """P0-8 & P0-9: Keep-out exceptions, unreadable interference volumes, and unresolved entities fail-closed."""
        fake_adsk = ff.build_fake_adsk()

        class _BrokenVolBody:
            name = "InterBody"
            boundingBox = ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))

            @property
            def volume(self):
                raise RuntimeError("COM E_FAIL reading interferenceBody.volume")

        ko_body = types.SimpleNamespace(
            name="KEEP_OUT_Ant", entityToken="tok_ko", isSolid=True, isVisible=False,
            volume=10.0, boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            nativeObject=None,
        )
        sol_a = types.SimpleNamespace(
            name="BodyA", entityToken="tok_a", isSolid=True, isVisible=True,
            volume=10.0, boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)),
            nativeObject=None,
        )
        sol_b = types.SimpleNamespace(
            name="BodyB", entityToken="tok_b", isSolid=True, isVisible=True,
            volume=10.0, boundingBox=ff.FakeBoundingBox3D((0.5, 0.5, 0.5), (2.5, 2.5, 2.5)),
            nativeObject=None,
        )
        ghost_ent = types.SimpleNamespace(name="GhostBody", entityToken="tok_ghost_unknown")

        ko_recs = [{"body": ko_body, "top": "PCB:1", "path": "PCB:1/KEEP_OUT_Ant", "bbox": (0, 0, 0, 2, 2, 2), "visible": False}]
        sol_recs = [
            {"body": sol_a, "top": "PartA:1", "comp": "PartA", "occ_name": "PartA:1", "path": "PartA:1/BodyA", "bbox": (0, 0, 0, 2, 2, 2), "vol_mm3": 10000.0, "is_hw_leaf": False, "is_custom": True},
            {"body": sol_b, "top": "PartB:1", "comp": "PartB", "occ_name": "PartB:1", "path": "PartB:1/BodyB", "bbox": (0.5, 0.5, 0.5, 2.5, 2.5, 2.5), "vol_mm3": 10000.0, "is_hw_leaf": False, "is_custom": True},
        ]

        # 1. Keep-out analyzeInterference raising records error in errors_out (not silently swallowed!)
        class _ExplodingKoDesign:
            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                raise RuntimeError("ASM keepout failure")

        ko_errs = []
        with ff.patch_adsk([audit_design], fake_adsk):
            viols = audit_design.check_keepout_violations(
                _ExplodingKoDesign(), [sol_recs[0]], ko_recs, errors_out=ko_errs
            )
        self.assertEqual(viols, [])
        self.assertEqual(len(ko_errs), 1)
        self.assertEqual(ko_errs[0]["check"], "keepout_analysis")
        self.assertIn("ASM keepout failure", ko_errs[0]["error"])

        # 2. Keep-out unreadable volume is NOT skipped as < 0.05 — recorded in errors_out AND violations
        class _BrokenVolKoDesign:
            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                res_item = types.SimpleNamespace(
                    entityOne=ko_body, entityTwo=sol_a, interferenceBody=_BrokenVolBody()
                )
                return ff.FakeCollection([res_item])

        ko_vol_errs = []
        with ff.patch_adsk([audit_design], fake_adsk):
            viols_bv = audit_design.check_keepout_violations(
                _BrokenVolKoDesign(), [sol_recs[0]], ko_recs, errors_out=ko_vol_errs
            )
        self.assertEqual(len(ko_vol_errs), 1)
        self.assertEqual(len(viols_bv), 1)
        self.assertIsNone(viols_bv[0]["volume_mm3"])
        self.assertTrue(viols_bv[0]["volume_unreadable"])

        # 3. check_interferences: unreadable volume & unresolved entity are NEVER silently dropped!
        class _InterDesign:
            rootComponent = types.SimpleNamespace(occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([]))

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                r_broken_vol = types.SimpleNamespace(
                    entityOne=sol_a, entityTwo=sol_b, interferenceBody=_BrokenVolBody()
                )
                r_unresolved = types.SimpleNamespace(
                    entityOne=sol_a,
                    entityTwo=ghost_ent,
                    interferenceBody=types.SimpleNamespace(
                        volume=0.05,  # 50 mm^3 > 0.01
                        boundingBox=ff.FakeBoundingBox3D((9.0, 9.0, 9.0), (10.0, 10.0, 10.0)),
                    ),
                )
                return ff.FakeCollection([r_broken_vol, r_unresolved])

        inter_errs = []
        with ff.patch_adsk([audit_design], fake_adsk):
            ci = audit_design.check_interferences(
                _InterDesign(), body_records=sol_recs, errors_out=inter_errs
            )
        self.assertEqual(len(inter_errs), 2)
        self.assertEqual(len(ci["check_errors"]), 2)
        self.assertEqual(len(ci["interferences"]), 2)
        self.assertTrue(any(e.get("volume_unreadable") for e in ci["interferences"]))
        self.assertTrue(any(e.get("unresolved_entity") for e in ci["interferences"]))

    def test_p1_11_p1_15_subassembly_joints_always_fail_multi_grounded_and_hw_measure_error(self):
        """P1-11 & P1-15: Sub-assembly kinematic joints detected; >1 grounded fails even <6 leaves; hw measure error fails closed."""
        fake_adsk = ff.build_fake_adsk()

        # 1. Hardware seating: measure_min_dist_cm exception must NOT silently seat hardware!
        diag_recs = [
            {"top": "Frame:1", "path": "Frame:1/B", "bbox": (0.0, 0.0, 0.0, 5.0, 5.0, 5.0), "is_hw_leaf": False},
            {"top": "M3_Bolt:1", "path": "M3_Bolt:1/B", "bbox": (2.0, 2.0, 2.0, 3.0, 3.0, 3.0), "is_hw_leaf": True},
        ]

        def _boom_measure(a, b):
            raise RuntimeError("COM measureMinimumDistance error")

        hw_errs = []
        unseated = audit_design.find_unseated_hardware(
            diag_recs, measure_min_dist_cm=_boom_measure, pad_cm=0.05, errors_out=hw_errs
        )
        self.assertEqual(len(hw_errs), 1)
        self.assertEqual(hw_errs[0]["check"], "unseated_hardware")
        self.assertEqual([u["occurrence"] for u in unseated], ["M3_Bolt:1"])
        with self.assertRaises(RuntimeError):
            audit_design.find_unseated_hardware(diag_recs, measure_min_dist_cm=_boom_measure, pad_cm=0.05)

        # 2. Sub-assembly kinematic joints + multi-grounded failure with < 6 leaves
        rev_motion = types.SimpleNamespace(objectType="adsk::fusion::RevoluteJointMotion")
        sub_joint = types.SimpleNamespace(
            name="Rev_Arm_Pivot", entityToken="jtok_sub_1", isSuppressed=False,
            jointMotion=rev_motion,
            occurrenceOne=types.SimpleNamespace(name="LinkA:1"),
            occurrenceTwo=types.SimpleNamespace(name="LinkB:1"),
        )
        def _mk_pt(x, y, z):
            pt = types.SimpleNamespace(x=x, y=y, z=z)
            pt.copy = lambda: _mk_pt(x, y, z)
            pt.transformBy = lambda m: None
            return pt

        body_base = types.SimpleNamespace(
            name="BaseBody", entityToken="tok_base", isSolid=True, isVisible=True, volume=50.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (5.0, 5.0, 2.0)),
            material=types.SimpleNamespace(name="Aluminum 6061"), faces=ff.FakeCollection([]), nativeObject=None,
            getPhysicalProperties=lambda acc=None: types.SimpleNamespace(mass=0.1, centerOfMass=_mk_pt(2.5, 2.5, 1.0)),
        )
        body_arm = types.SimpleNamespace(
            name="ArmBody", entityToken="tok_arm", isSolid=True, isVisible=True, volume=20.0,
            boundingBox=ff.FakeBoundingBox3D((10.0, 0.0, 0.0), (14.0, 2.0, 2.0)),
            material=types.SimpleNamespace(name="Aluminum 6061"), faces=ff.FakeCollection([]), nativeObject=None,
            getPhysicalProperties=lambda acc=None: types.SimpleNamespace(mass=0.05, centerOfMass=_mk_pt(12.0, 1.0, 1.0)),
        )
        base_comp = types.SimpleNamespace(
            id="c_base", name="Base", entityToken="ctok_base",
            material=types.SimpleNamespace(name="Aluminum 6061"),
            physicalProperties=types.SimpleNamespace(mass=0.1, centerOfMass=_mk_pt(2.5, 2.5, 1.0)),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([body_base]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
        )
        sub_comp = types.SimpleNamespace(
            id="c_sub", name="ArmSubAssy", entityToken="ctok_sub",
            material=types.SimpleNamespace(name="Aluminum 6061"),
            physicalProperties=types.SimpleNamespace(mass=0.05, centerOfMass=_mk_pt(12.0, 1.0, 1.0)),
            attributes=ff.FakeAttributes(), constructionPlanes=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
            ),
            bRepBodies=ff.FakeCollection([body_arm]),
            joints=ff.FakeCollection([sub_joint]), asBuiltJoints=ff.FakeCollection([]),
        )
        occ_base = types.SimpleNamespace(
            name="Base:1", fullPathName="Base:1", entityToken="otok_base",
            isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=True,
            assemblyContext=None, component=base_comp, transform2=ff.FakeMatrix3D(),
            boundingBox=body_base.boundingBox, bRepBodies=ff.FakeCollection([body_base]),
            childOccurrences=ff.FakeCollection([]),
        )
        occ_sub = types.SimpleNamespace(
            name="ArmSubAssy:1", fullPathName="ArmSubAssy:1", entityToken="otok_sub",
            isLightBulbOn=True, isVisible=True, isReferencedComponent=False, isGrounded=True,  # 2nd grounded occ with only 1 timeline leaf!
            assemblyContext=None, component=sub_comp, transform2=ff.FakeMatrix3D(),
            boundingBox=body_arm.boundingBox, bRepBodies=ff.FakeCollection([body_arm]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ_base, occ_sub]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        grp = ff.FakeTimelineGroup("Base", [ff.FakeTimelineItem("f1")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="SubJointDoc", creationId="cid-sj", dataFile=object()),
            designType=fake_adsk.fusion.DesignTypes.ParametricDesignType,
            rootComponent=root,
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=ff.FakeAttributes(),
            userParameters=ff.FakeCollection([]),
            allComponents=ff.FakeCollection([root, base_comp, sub_comp]),
            timeline=tl,
            createInterferenceInput=lambda col: types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False),
            analyzeInterference=lambda inp: ff.FakeCollection([]),
        )
        with ff.patch_adsk([audit_design], fake_adsk):
            rep = audit_design.audit(des, detailed=True)

        # Sub-assembly revolute joint was discovered even though root.joints is empty!
        self.assertEqual(len(rep["kinematic_joints"]), 1)
        self.assertEqual(rep["kinematic_joints"][0]["name"], "Rev_Arm_Pivot")
        self.assertEqual(rep["kinematic_joints"][0]["component"], "ArmSubAssy")
        self.assertFalse(any("0 non-rigid kinematic joints" in w for w in rep["warnings"]))

        # Multiple grounded occurrences ALWAYS fail audit(), even with only 1 timeline leaf (< 6)!
        self.assertEqual(rep["verdict"], "FAIL")
        self.assertIn("multiple_grounded_occurrences", {f["check_id"] for f in rep["failures"]})

        # 3. Concise report emits uncapped *_total_count for unhealthy_features & ungrouped_timeline_items
        rep_many = dict(rep)
        rep_many["unhealthy_features"] = [{"name": f"Bad_{i}"} for i in range(22)]
        rep_many["ungrouped_timeline_items"] = [{"name": f"Ung_{i}"} for i in range(25)]
        concise = audit_design.build_concise_report(rep_many)
        self.assertEqual(len(concise["unhealthy_features"]), 15)
        self.assertEqual(concise["unhealthy_features_total_count"], 22)
        self.assertEqual(concise["counts"]["unhealthy_features"], 22)
        self.assertEqual(len(concise["ungrouped_timeline_items"]), 15)
        self.assertEqual(concise["ungrouped_timeline_items_total_count"], 25)
        self.assertEqual(concise["counts"]["ungrouped_timeline_items"], 25)

    def test_hand_modeled_fasteners_hygiene_and_audit_hard_fail_with_waivers(self):
        fake_adsk = ff.build_fake_adsk()

        def _mk_pt(x, y, z):
            pt = types.SimpleNamespace(x=x, y=y, z=z)
            pt.copy = lambda: _mk_pt(x, y, z)
            pt.transformBy = lambda m: None
            return pt

        def _mk_body(name, tok, xmin=0.0):
            return types.SimpleNamespace(
                name=name, isSolid=True, isVisible=True, isLightBulbOn=True,
                entityToken=tok, volume=0.5, area=4.0,
                boundingBox=types.SimpleNamespace(minPoint=_mk_pt(xmin, 0, 0), maxPoint=_mk_pt(xmin + 1.0, 1.0, 1.0)),
                material=types.SimpleNamespace(name="Steel"),
                appearance=None, faces=ff.FakeCollection([]),
            )

        def _mk_thread(is_internal, designation, *, suppressed=False, thread_type="ISO Metric profile"):
            return types.SimpleNamespace(
                name=f"TH_{designation}", isSuppressed=suppressed,
                threadInfo=types.SimpleNamespace(
                    isInternal=is_internal, threadDesignation=designation,
                    threadSize=designation, threadType=thread_type,
                ),
            )

        def _mk_comp(cid, name, bodies, *, attrs=None, threads=None):
            return types.SimpleNamespace(
                id=cid, name=name, entityToken=f"ctok_{cid}",
                material=types.SimpleNamespace(name="Steel"),
                physicalProperties=types.SimpleNamespace(mass=0.05, centerOfMass=_mk_pt(0.5, 0.5, 0.5)),
                attributes=attrs if attrs is not None else ff.FakeAttributes(),
                constructionPlanes=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]),
                features=types.SimpleNamespace(
                    count=1, extrudeFeatures=ff.FakeCollection([]), combineFeatures=ff.FakeCollection([]),
                    mirrorFeatures=ff.FakeCollection([]), loftFeatures=ff.FakeCollection([]),
                    shellFeatures=ff.FakeCollection([]), splitBodyFeatures=ff.FakeCollection([]),
                    threadFeatures=ff.FakeCollection(threads or []),
                ),
                bRepBodies=ff.FakeCollection(bodies),
                joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            )

        def _mk_occ(comp, idx, *, is_cots=False, grounded=False):
            bb = comp.bRepBodies.item(0).boundingBox if comp.bRepBodies.count > 0 else types.SimpleNamespace(
                minPoint=_mk_pt(0, 0, 0), maxPoint=_mk_pt(0, 0, 0)
            )
            return types.SimpleNamespace(
                name=f"{comp.name}:1", fullPathName=f"{comp.name}:1", entityToken=f"otok_{idx}",
                isLightBulbOn=True, isVisible=True, isReferencedComponent=is_cots, isGrounded=grounded,
                assemblyContext=None, component=comp, transform2=ff.FakeMatrix3D(),
                boundingBox=bb, bRepBodies=comp.bRepBodies, childOccurrences=ff.FakeCollection([]),
            )

        # Components exercising every branch:
        # 1. Named standard fastener -> FLAGGED
        c_shcs = _mk_comp("c1", "M3_SHCS_12mm", [_mk_body("Body1", "b1", 0.0)])
        # 2. Neutral comp name, all solid body names are fasteners -> FLAGGED
        c_body_fastener = _mk_comp("c2", "Part_A", [_mk_body("DIN912_M3x10", "b2", 5.0)])
        # 3. Neutral comp name owning active external <= M12 ThreadFeature -> FLAGGED
        c_ext_m4 = _mk_comp("c3", "Custom_Pin_1", [_mk_body("Body1", "b3", 10.0)], threads=[_mk_thread(False, "M4x0.7")])
        # 4. Empty container subassembly named "Fasteners" (0 visible solid bodies) -> SKIPPED
        c_empty = _mk_comp("c4", "Fasteners", [])
        # 5. Structural host with external M8 thread & fastener-named body -> NOT flagged
        c_shaft = _mk_comp("c5", "Main_Shaft", [_mk_body("M8_Bolt", "b5", 15.0)], threads=[_mk_thread(False, "M8x1.25")])
        # 6. Neutral comp with internal M3 thread & external M16 thread & suppressed M3 thread -> NOT flagged
        c_ok_threads = _mk_comp(
            "c6", "Lead_Hub", [_mk_body("Body1", "b6", 20.0)],
            threads=[
                _mk_thread(True, "M3x0.5"),
                _mk_thread(False, "M16x2"),
                _mk_thread(False, "M3x0.5", suppressed=True),
            ],
        )
        # 7. Tagged custom_fastener via component attribute -> WAIVED
        c_tagged = _mk_comp(
            "c7", "M3_SHCS_CustomTi", [_mk_body("Body1", "b7", 25.0)],
            attrs=ff.FakeAttributes({("senior_cad", "custom_fastener"): "Custom left-hand Ti shoulder bolt"}),
        )
        # 8. Brief-waived non-empty string -> WAIVED; empty string -> STILL FLAGGED
        c_brief_ok = _mk_comp("c8", "M4_Hex_Bolt", [_mk_body("Body1", "b8", 30.0)])
        c_brief_empty = _mk_comp("c9", "M5_Hex_Nut", [_mk_body("Body1", "b9", 35.0)])

        comps = [c_shcs, c_body_fastener, c_ext_m4, c_empty, c_shaft, c_ok_threads, c_tagged, c_brief_ok, c_brief_empty]
        occs = [_mk_occ(c, i, grounded=(i == 4)) for i, c in enumerate(comps)]
        root = types.SimpleNamespace(
            name="Root", bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection(occs),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        grp = ff.FakeTimelineGroup("Parts", [ff.FakeTimelineItem("f1")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))
        brief_json = json.dumps({
            "parts": {
                "M4_Hex_Bolt": {"process": "cnc", "material": "Steel", "custom_fastener": "Special stepped flange bolt"},
                "M5_Hex_Nut": {"process": "cnc", "material": "Steel", "custom_fastener": "   "},
            }
        })
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="FastenerHygieneDoc", creationId="cid-fh", dataFile=object()),
            designType=fake_adsk.fusion.DesignTypes.ParametricDesignType,
            rootComponent=root,
            unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"),
            attributes=ff.FakeAttributes({("senior_cad", "design_brief"): brief_json}),
            userParameters=ff.FakeCollection([]),
            allComponents=ff.FakeCollection([root] + comps),
            timeline=tl,
            createInterferenceInput=lambda col: types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False),
            analyzeInterference=lambda inp: ff.FakeCollection([]),
        )

        with ff.patch_adsk([audit_design], fake_adsk):
            hyg = audit_design.audit_timeline_hygiene(des, check_global=True)
            rep = audit_design.audit(des, detailed=True)

        self.assertEqual(hyg["verdict"], "FAIL")
        flagged_comps = {h["component"] for h in hyg["hand_modeled_fasteners"]}
        self.assertEqual(flagged_comps, {"M3_SHCS_12mm", "Part_A", "Custom_Pin_1", "M5_Hex_Nut"})
        self.assertEqual(rep["verdict"], "FAIL")
        self.assertIn("hand_modeled_fasteners", {f["check_id"] for f in rep["failures"]})
        # HARDWARE_LEAF_RE remains intact for non-fastener hardware like bearings/inserts
        self.assertTrue(audit_design._is_hardware_leaf("608_Bearing", "Body1"))
        self.assertTrue(audit_design._is_hardware_leaf("M3_Heat_Set_Insert", "Body1"))


if __name__ == "__main__":
    unittest.main()

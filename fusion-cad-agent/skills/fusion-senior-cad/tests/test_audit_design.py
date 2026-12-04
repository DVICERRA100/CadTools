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


if __name__ == "__main__":
    unittest.main()

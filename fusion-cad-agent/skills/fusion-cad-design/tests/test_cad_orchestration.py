"""
Orchestration & glue-code unit tests using shared Fusion fakes (`fakes_fusion.py`).
Exercises the high-leverage coordination paths where real bugs hide:
  - `mate_coaxial_rigid` fresh `JointGeometry` recreation on flip
  - `assign_material` document-local, library, alias, custom-density `addByCopy`, and `strict=True`
  - `compile_part` full happy path AND partial rollback on op #3
  - `verify_part_gate` greenfield multi-check failure aggregation
  - `run_kinematic_sweep` static-vs-moving pruning + non-aborting 5-pose matrix + nominal restore
  - `full_signoff_bundle` end-to-end orchestration, stress-fail non-abort, JSON cache & fingerprint
  - `rehydrate_cots_manifest`, `instance_component`, `ensure_user_params`, `safe_group_timeline`,
    `save_new_clean_document`, `extrude_distance(taper_angle_expr=...)`, `match_cots_to_hosts`,
    and `partition_moving_occurrences`.
"""

from __future__ import annotations

import json
import math
import os
import tempfile
import types
import unittest
from unittest import mock

import _helpers
import fakes_fusion as ff

import audit_design
import cad_compiler as cc
import cad_sdk


class TestMateCoaxialRigidAndMaterialAssignment(unittest.TestCase):
    def test_mate_coaxial_rigid_recreates_fresh_joint_geometry_on_flip(self):
        fake_adsk = ff.build_fake_adsk()
        deleted = []
        created_joints = []
        flipped_state = [False]

        class _FakeJointInput:
            def __init__(self, jg1, jg2):
                # Enforce Fusion's real rule: each JointGeometry handle can only be consumed once!
                if jg1.consumed or jg2.consumed:
                    raise RuntimeError("STALE_JOINT_GEOMETRY_REUSED")
                jg1.consumed = True
                jg2.consumed = True
                self.jg1, self.jg2 = jg1, jg2
                self.isFlipped = False
                self.rigid_set = False

            def setAsRigidJointMotion(self):
                self.rigid_set = True

        class _FakeJoint:
            def __init__(self, ji):
                self.name = ""
                self.healthState = 0
                self.errorOrWarningMessage = ""
                self.isFlipped = ji.isFlipped
                flipped_state[0] = ji.isFlipped

            def deleteMe(self):
                deleted.append(self)

        class _FakeJoints:
            def createInput(self, jg1, jg2):
                return _FakeJointInput(jg1, jg2)

            def add(self, ji):
                j = _FakeJoint(ji)
                created_joints.append(j)
                return j

        class _FakeMovingOcc:
            @property
            def boundingBox(self):
                # First placement lands on -Z (-1.0..-0.2 cm); flipped lands on +Z (+0.2..+1.0 cm)
                if not flipped_state[0]:
                    return ff.FakeBoundingBox3D((0, 0, -1.0), (0.5, 0.5, -0.2))
                return ff.FakeBoundingBox3D((0, 0, 0.2), (0.5, 0.5, 1.0))

        parent_comp = types.SimpleNamespace(joints=_FakeJoints())
        target_edge = types.SimpleNamespace(geometry=types.SimpleNamespace(center=ff.FakePoint3D(0, 0, 0)))
        moving_edge = types.SimpleNamespace(geometry=types.SimpleNamespace(center=ff.FakePoint3D(0, 0, 0)))

        with ff.patch_adsk([cad_sdk], fake_adsk):
            joint = cad_sdk.mate_coaxial_rigid(
                parent_comp,
                _FakeMovingOcc(),
                moving_edge,
                target_edge,
                "J_M3_Screw",
                axis_vec=(0, 0, 1),
                expect_centroid_sign=+1,
            )

        self.assertEqual(len(fake_adsk.fusion.JointGeometry.created_calls), 4)
        self.assertEqual(len(deleted), 1)
        self.assertEqual(len(created_joints), 2)
        self.assertTrue(joint.isFlipped)
        self.assertEqual(joint.name, "J_M3_Screw")

    def test_assign_material_doc_local_library_alias_clone_and_strict(self):
        doc_mats = ff.FakeDocumentMaterials([ff.FakeMaterial("Custom_PA12_CF", 1.21e-6)])
        lib_mats = [ff.FakeMaterial("Nylon 6/6", 1.14e-6), ff.FakeMaterial("Aluminum 6061", 2.70e-6)]
        fake_adsk = ff.build_fake_adsk(libraries=[lib_mats])
        design = types.SimpleNamespace(materials=doc_mats)

        def _mk_comp():
            return types.SimpleNamespace(name="Part", parentDesign=design, material=None)

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 1. Document-local material wins first
            c1 = _mk_comp()
            self.assertEqual(cad_sdk.assign_material(c1, "Custom_PA12_CF"), "Custom_PA12_CF")

            # 2. Exact library match
            c2 = _mk_comp()
            self.assertEqual(cad_sdk.assign_material(c2, ["MissingMat", "Aluminum 6061"]), "Aluminum 6061")

            # 3. Alias + custom density clones via addByCopy into design.materials with SI kg/m^3 density!
            c3 = _mk_comp()
            assigned = cad_sdk.assign_material(c3, "PA6-CF", fallback_base="Nylon 6/6", density_g_cm3=1.24)
            self.assertEqual(assigned, "PA6-CF")
            self.assertEqual(c3.material.name, "PA6-CF")
            self.assertIn(("Nylon 6/6", "PA6-CF"), doc_mats.copied)
            self.assertAlmostEqual(
                c3.material.materialProperties.itemById("structural_Density").value,
                1240.0,
                places=6,
            )

            # 4. Missing material: strict=False returns None; strict=True raises CADRuleError
            c4 = _mk_comp()
            self.assertIsNone(cad_sdk.assign_material(c4, "Unobtanium_9000", strict=False))
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.assign_material(c4, "Unobtanium_9000", strict=True)


class TestCompilePartAndCheckpoints(unittest.TestCase):
    def test_checkpoint_rolls_back_only_failing_op_and_preserves_prior_ops(self):
        tl = ff.FakeTimeline()
        for i in range(3):
            tl.push_item(f"prior_{i}")
        des = types.SimpleNamespace(timeline=tl)

        with cc.checkpoint(des, "op_good", reraise=False) as cp1:
            tl.push_item("sk_1")
            tl.push_item("ex_1")
        self.assertTrue(cp1.ok)
        self.assertEqual(tl.count, 5)

        with cc.checkpoint(des, "op_bad_fillet", reraise=False) as cp2:
            tl.push_item("sk_bad")
            tl.push_item("fillet_bad")
            raise RuntimeError("Fillet radius too large")
        self.assertFalse(cp2.ok)
        self.assertEqual(cp2.rolled_back_count, 2)
        self.assertEqual(tl.count, 5)

    def test_compile_part_happy_path_and_partial_rollback_on_op3(self):
        tl = ff.FakeTimeline()
        doc_mats = ff.FakeDocumentMaterials([ff.FakeMaterial("PA6-CF", 1.24e-6)])
        des = types.SimpleNamespace(timeline=tl, materials=doc_mats)
        comp = types.SimpleNamespace(
            name="Upper Link",
            parentDesign=des,
            material=None,
            bRepBodies=ff.FakeCollection(),
        )
        occ = types.SimpleNamespace(name="Upper Link:1", component=comp)
        root = types.SimpleNamespace(parentDesign=des)

        def _op1(c, ctx):
            tl.push_item("SK_Base")
            tl.push_item("EX_Base")
            return "base_ok"

        def _op2(c, ctx):
            tl.push_item("HOLE_Mounts")
            return "holes_ok"

        def _op3_fail(c, ctx):
            tl.push_item("FILLET_Bad1")
            tl.push_item("FILLET_Bad2")
            raise RuntimeError("Self-intersecting fillet")

        # 1. Partial rollback: ops 1 & 2 stay committed, op 3 rolled back, verdict=FAIL
        with mock.patch.object(cad_sdk, "create_component", return_value=occ), \
             mock.patch.object(cad_sdk, "assign_material", return_value="PA6-CF"), \
             mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS"}):
            res_fail = cc.compile_part(
                root,
                {
                    "name": "Upper Link",
                    "material": "PA6-CF",
                    "ops": [
                        {"name": "Base", "fn": _op1},
                        {"name": "Holes", "fn": _op2},
                        {"name": "BadFillet", "fn": _op3_fail},
                    ],
                },
                verify=True,
            )

        self.assertEqual(res_fail["verdict"], "FAIL")
        self.assertEqual(res_fail["ops_completed"], 2)
        self.assertEqual(res_fail["ops_total"], 3)
        self.assertEqual(res_fail["failed_op"]["name"], "BadFillet")
        self.assertEqual(res_fail["failed_op"]["rolled_back_count"], 2)
        self.assertEqual(tl.count, 3)  # Base (2) + Holes (1) preserved!

        # 2. Happy path: all ops commit, material assigned, timeline grouped, gate passes
        tl2 = ff.FakeTimeline()
        des2 = types.SimpleNamespace(timeline=tl2, materials=doc_mats)
        comp2 = types.SimpleNamespace(name="Bracket", parentDesign=des2, material=None, bRepBodies=ff.FakeCollection())
        occ2 = types.SimpleNamespace(name="Bracket:1", component=comp2)
        root2 = types.SimpleNamespace(parentDesign=des2)

        def _ok1(c, ctx):
            tl2.push_item("SK_1")
            tl2.push_item("EX_1")

        with mock.patch.object(cad_sdk, "create_component", return_value=occ2), \
             mock.patch.object(cad_sdk, "assign_material", return_value="PA6-CF") as m_mat, \
             mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS", "reasons": []}) as m_gate:
            res_ok = cc.compile_part(
                root2,
                {"name": "Bracket", "material": "PA6-CF", "ops": [{"name": "Body", "fn": _ok1}]},
                verify=True,
            )

        self.assertEqual(res_ok["verdict"], "PASS")
        self.assertEqual(res_ok["material"], "PA6-CF")
        self.assertTrue(res_ok["grouped"])
        m_mat.assert_called_once()
        m_gate.assert_called_once()


class TestVerifyPartGateSweepAndSignoffBundle(unittest.TestCase):
    def test_verify_part_gate_greenfield_aggregates_all_local_failures(self):
        fake_adsk = ff.build_fake_adsk()
        bad_sk = types.SimpleNamespace(
            name="SK_Loose",
            isFullyConstrained=False,
            sketchCurves=types.SimpleNamespace(sketchFittedSplines=ff.FakeCollection()),
            sketchTexts=ff.FakeCollection(),
        )
        bad_feat = types.SimpleNamespace(name="Fillet_Bad", healthState=2, errorOrWarningMessage="Cannot blend")
        comp = types.SimpleNamespace(
            name="Motor Mount",
            material=types.SimpleNamespace(name="Steel"),
            sketches=ff.FakeCollection([bad_sk]),
            features=ff.FakeCollection([bad_feat]),
        )
        occ = types.SimpleNamespace(name="Motor Mount:1", component=comp)
        root = types.SimpleNamespace(occurrences=ff.FakeCollection([occ]), allOccurrences=ff.FakeCollection([occ]))
        des = types.SimpleNamespace(rootComponent=root)
        brief = {"parts": {"Motor Mount": {"process": "FDM", "material": "PA6-CF", "primary_axis": "+Y"}}}

        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "load_brief", return_value=brief), \
             mock.patch.object(audit_design, "check_interferences", return_value={
                 "interferences": [{"body1": "Motor Mount:1/Body1", "body2": "Stator:1/Body1", "volume_mm3": 14.0}],
                 "fastener_crash_interferences": [],
             }), \
             mock.patch.object(audit_design, "_static_dfm_scan", return_value=[{"kind": "fdm_air_bridged_cavity", "severity": "FAIL", "part": "Motor Mount"}]), \
             mock.patch.object(audit_design, "_collect_live_cylinders_for_coaxial", return_value=([], [])):
            gate = cad_sdk.verify_part_gate(des, "Motor Mount")

        self.assertEqual(gate["verdict"], "FAIL")
        self.assertEqual(gate["unconstrained_sketches"], ["Motor Mount::SK_Loose"])
        self.assertEqual(len(gate["unhealthy_features"]), 1)
        self.assertEqual(len(gate["material_mismatches"]), 1)
        self.assertEqual(len(gate["neighbor_interferences"]), 1)
        self.assertEqual(len(gate["dfm_findings"]), 1)

    def test_run_kinematic_sweep_prunes_static_pairs_is_non_aborting_and_restores_pose(self):
        fake_adsk = ff.build_fake_adsk()

        # 1. Purely static assembly -> SKIPPED
        static_root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([types.SimpleNamespace(name="Frame:1", isGrounded=True)]),
            joints=ff.FakeCollection(),
            asBuiltJoints=ff.FakeCollection(),
            rigidGroups=ff.FakeCollection(),
        )
        static_des = types.SimpleNamespace(rootComponent=static_root)
        with ff.patch_adsk([cad_sdk], fake_adsk), mock.patch.object(cad_sdk, "load_brief", return_value=None):
            skip_res = cad_sdk.run_kinematic_sweep(static_des)
        self.assertEqual(skip_res["status"], "SKIPPED")
        self.assertEqual(skip_res["reason"], "no_moving_joints")

        # 2. Moving revolute joint -> evaluates all 5 poses, passes ONLY moving_tops, restores nominal angle!
        rot_limits = types.SimpleNamespace(
            isMinimumValueEnabled=True,
            isMaximumValueEnabled=True,
            minimumValue=math.radians(-20.0),
            maximumValue=math.radians(20.0),
        )
        rev_motion = types.SimpleNamespace(
            objectType="adsk::fusion::RevoluteJointMotion",
            rotationValue=0.0,
            rotationLimits=rot_limits,
        )
        occ_frame = types.SimpleNamespace(name="Frame:1", isGrounded=True, assemblyContext=None)
        occ_mount = types.SimpleNamespace(name="Mount:1", isGrounded=False, assemblyContext=None)
        occ_arm = types.SimpleNamespace(name="Arm:1", isGrounded=False, assemblyContext=None)

        j_rigid = types.SimpleNamespace(
            name="RIGID_Frame_Mount",
            jointMotion=types.SimpleNamespace(objectType="adsk::fusion::RigidJointMotion"),
            occurrenceOne=occ_frame,
            occurrenceTwo=occ_mount,
        )
        j_rev = types.SimpleNamespace(
            name="REV_Frame_Arm",
            jointMotion=rev_motion,
            occurrenceOne=occ_frame,
            occurrenceTwo=occ_arm,
        )
        moving_root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_frame, occ_mount, occ_arm]),
            joints=ff.FakeCollection([j_rigid, j_rev]),
            asBuiltJoints=ff.FakeCollection(),
            rigidGroups=ff.FakeCollection(),
        )
        moving_des = types.SimpleNamespace(rootComponent=moving_root, timeline=ff.FakeTimeline())

        seen_focus_tops = []
        pose_call_idx = [0]

        def _fake_check_int(des_arg, *, focus_tops=None, interference_scope="full", **kw):
            seen_focus_tops.append(set(focus_tops or ()))
            pose_call_idx[0] += 1
            # Fail on pose #2 to verify non-aborting sweep still evaluates poses #3, #4, #5!
            if pose_call_idx[0] == 2:
                return {"interferences": [{"body1": "Arm:1/B", "body2": "Frame:1/B", "volume_mm3": 5.0}], "fastener_crash_interferences": []}
            return {"interferences": [], "fastener_crash_interferences": []}

        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "load_brief", return_value=None), \
             mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]), \
             mock.patch.object(audit_design, "check_interferences", side_effect=_fake_check_int):
            sw = cad_sdk.run_kinematic_sweep(moving_des)

        self.assertEqual(sw["status"], "FAIL")
        self.assertEqual(len(sw["poses"]), 5)  # ALL 5 poses evaluated despite pose #2 failure!
        self.assertTrue(all(ft == {"Arm:1"} for ft in seen_focus_tops))  # Static Frame & Mount pruned!
        self.assertAlmostEqual(rev_motion.rotationValue, 0.0, places=9)  # Nominal restored!

    def test_full_signoff_bundle_writes_cache_and_propagates_stress_failure_without_abort(self):
        fake_adsk = ff.build_fake_adsk()
        fp = {"document_name": "CleanDoc", "creation_id": "clean-1", "timeline_count": 20, "custom_body_count": 2, "custom_total_vol_mm3": 12345.0}
        des = types.SimpleNamespace(rootComponent=types.SimpleNamespace(xYConstructionPlane="XY"))

        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "sheet.jpg")
            json_p = os.path.join(td, "bundle.json")

            with ff.patch_adsk([cad_sdk], fake_adsk), \
                 mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}), \
                 mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True, "hidden_count": 0}), \
                 mock.patch.object(cad_sdk, "stress_test_params_batch", side_effect=cad_sdk.CADRuleError("DEAD_PARAMETER_FAILURE")), \
                 mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}), \
                 mock.patch.object(audit_design, "audit", return_value={
                     "verdict": "PASS",
                     "clean_fingerprint": fp,
                     "failures": [],
                     "fail_reasons": [],
                     "counts": {"interferences": 0},
                     "clearance_checks": [],
                     "dfm_findings": [],
                     "verified_hardware_fits_count": 4,
                     "suspicious_fit_candidates": [],
                     "brief_material_mismatches": [],
                     "coaxial_alignment": {"aligned_count": 4, "misaligned_count": 0, "misaligned_pairs": []},
                     "custom_materials_mass": [],
                 }), \
                 mock.patch.object(cad_sdk, "auto_section_plane", return_value="XY"), \
                 mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=sheet_p):
                res = cad_sdk.full_signoff_bundle(
                    des,
                    sheet_path=sheet_p,
                    json_path=json_p,
                    stress_deltas={"Wall_T": "1 mm"},
                )

            self.assertEqual(res["verdict"], "FAIL")
            self.assertEqual(res["stress_test"]["status"], "FAIL")
            self.assertEqual(res["clean_fingerprint"], fp)
            self.assertTrue(os.path.exists(json_p))
            with open(json_p, encoding="utf-8") as f:
                cached = json.load(f)
            self.assertEqual(cached["clean_fingerprint"], fp)
            self.assertEqual(cached["verdict"], "FAIL")

    def test_full_signoff_bundle_propagates_parity_failure_and_respects_section_plane_false(self):
        import cad_parity as cp_mod
        des = types.SimpleNamespace(rootComponent=types.SimpleNamespace())
        fp = {"doc": "Clean", "custom_body_count": 1}
        fake_audit = {
            "verdict": "PASS", "fail_reasons": [], "failures": [], "clean_fingerprint": fp,
            "counts": {}, "clearance_checks": [], "dfm_findings": [],
            "verified_hardware_fits_count": 0, "suspicious_fit_candidates": [],
            "brief_material_mismatches": [], "coaxial_alignment": {}, "custom_materials_mass": [],
        }
        fake_parity = {
            "verdict": "FAIL",
            "clean_fingerprint": fp,
            "layers": {
                "1_brep_xor_hausdorff": {"status": "FAIL"},
                "2_cots_linkage_pose": {"status": "PASS"},
            },
            "triptych": {"triptych_path": "/tmp/does_not_exist_triptych.jpg", "worst_diff_pct": 4.2},
        }
        seen_section = []
        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "sheet.jpg")
            json_p = os.path.join(td, "signoff.json")
            pkt_p = os.path.join(td, "spec_packet.json")
            with open(pkt_p, "w", encoding="utf-8") as fh:
                json.dump({}, fh)
            with (
                mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}),
                mock.patch.object(audit_design, "audit", return_value=fake_audit),
                mock.patch.object(cp_mod, "verify_cad_parity", return_value=fake_parity),
                mock.patch.object(cad_sdk, "auto_section_plane", side_effect=AssertionError("must not auto-pick when False")),
                mock.patch.object(
                    cad_sdk, "capture_composite_sheet",
                    side_effect=lambda *a, **kw: (seen_section.append(kw.get("section_plane")) or sheet_p),
                ),
            ):
                res = cad_sdk.full_signoff_bundle(
                    des, sheet_path=sheet_p, json_path=json_p,
                    parity_packet_path=pkt_p, section_plane=False,
                )
            self.assertEqual(seen_section, [None])
            self.assertEqual(res["verdict"], "FAIL")
            self.assertEqual(res["parity_summary"]["failed_layers"], ["1_brep_xor_hausdorff"])
            self.assertIsNone(res["artifacts"]["triptych_path"])  # nonexistent path must NOT be reported!
            self.assertEqual(res["parity_summary"]["visual_diff"]["worst_diff_pct"], 4.2)

    def test_full_signoff_bundle_precollects_solids_once_and_writes_exhaustive_audit_to_disk(self):
        import cad_parity as cp_mod

        walk_count = [0]

        class _CountingOccs(ff.FakeCollection):
            def item(self, i):
                walk_count[0] += 1
                return super().item(i)

        body = types.SimpleNamespace(
            name="Body1", isSolid=True, isVisible=True, volume=5.0, area=20.0,
            entityToken="tok-b1", nativeObject=None, material=types.SimpleNamespace(name="PA6-CF"),
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (2, 2, 2)),
            faces=ff.FakeCollection(), edges=ff.FakeCollection(), vertices=ff.FakeCollection(),
        )
        comp = types.SimpleNamespace(name="Housing", attributes=ff.FakeAttributes())
        occ = types.SimpleNamespace(
            name="Housing:1", fullPathName="Housing:1",
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False,
            component=comp, bRepBodies=ff.FakeCollection([body]),
            childOccurrences=ff.FakeCollection(),
        )
        root = types.SimpleNamespace(
            name="Root",
            bRepBodies=ff.FakeCollection(),
            occurrences=_CountingOccs([occ]),
        )
        doc = types.SimpleNamespace(documentReferences=ff.FakeCollection())
        des = types.SimpleNamespace(rootComponent=root, parentDocument=doc)

        fp = {"document_name": "Clean", "creation_id": "clean-1", "timeline_count": 10, "custom_body_count": 1, "custom_total_vol_mm3": 5000.0}
        # Full (detailed=True) audit with 25 warnings & 20 DFM findings to verify disk=exhaustive vs inline=concise
        detailed_audit = {
            "verdict": "PASS", "document": "Clean", "creation_id": "clean-1",
            "saved_to_project": True, "design_type": "Parametric", "units": "mm",
            "design_brief_declared": True, "component_count": 1,
            "top_level_occurrences": [{"name": "Housing:1"}], "rule1_root_bodies": 0,
            "timeline_count": 10, "timeline_leaf_count": 10, "timeline_groups": 1,
            "user_parameters": [], "checked_interference_bodies": 1, "kinematic_joints": [],
            "failures": [], "fail_reasons": [],
            "warnings": [f"w{i}" for i in range(25)],
            "interferences": [], "fastener_crash_interferences": [],
            "clearance_checks": [],
            "dfm_findings": [{"kind": "fdm_steep_overhang", "severity": "ADVISORY", "id": i} for i in range(20)],
            "unhealthy_features": [], "banned_features": [], "snapshots": [],
            "floating_occurrences": [], "hidden_occurrences": [], "hidden_custom_bodies": [],
            "sliver_or_surface_bodies": [], "custom_materials_mass": [],
            "intended_fit_candidates": [], "verified_hardware_fits_count": 0,
            "suspicious_fit_candidates": [], "brief_material_mismatches": [],
            "coaxial_alignment": {}, "clean_fingerprint": fp,
            "custom_scope": {"sketches_total": 2, "fully_constrained": 2},
        }
        seen_audit_kw = {}
        seen_parity_kw = {}

        def _fake_audit(d, **kw):
            seen_audit_kw.update(kw)
            return detailed_audit

        def _fake_parity(d, pkt, **kw):
            seen_parity_kw.update(kw)
            return {"verdict": "PASS", "clean_fingerprint": fp, "layers": {"1_brep_xor_hausdorff": {"status": "PASS"}}}

        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "sheet.jpg")
            json_p = os.path.join(td, "signoff.json")
            pkt_p = os.path.join(td, "spec_packet.json")
            with open(pkt_p, "w", encoding="utf-8") as fh:
                json.dump({}, fh)

            with (
                mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}),
                mock.patch.object(audit_design, "audit", side_effect=_fake_audit),
                mock.patch.object(cp_mod, "verify_cad_parity", side_effect=_fake_parity),
                mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=sheet_p),
            ):
                res = cad_sdk.full_signoff_bundle(
                    des, sheet_path=sheet_p, json_path=json_p,
                    parity_packet_path=pkt_p, section_plane=False,
                )

            # Assembly walked strictly ONCE for both audit and parity!
            self.assertEqual(walk_count[0], 1)
            self.assertTrue(seen_audit_kw.get("detailed"))
            pre_a = seen_audit_kw.get("precollected")
            pre_p = seen_parity_kw.get("precollected")
            self.assertIsNotNone(pre_a)
            self.assertIs(pre_a, pre_p)
            self.assertEqual(len(pre_a["body_records"]), 1)
            self.assertIsNotNone(pre_a["live_parity_tuple"])
            self.assertEqual(len(pre_a["live_parity_tuple"][0]), 1)

            # Disk JSON has exhaustive audit (20 DFM findings, 25 warnings); inline summary is capped!
            with open(json_p, encoding="utf-8") as fh:
                disk = json.load(fh)
            self.assertEqual(len(disk["audit"]["dfm_findings"]), 20)
            self.assertEqual(len(disk["audit"]["warnings"]), 25)
            self.assertEqual(len(res["dfm_findings"]), 10)
            self.assertEqual(res["dfm_findings_total_count"], 20)
            self.assertTrue(res["truncated"])

    def test_session_state_save_load_corrupt_missing_and_sanitization(self):
        import uuid

        cid = f"doc-{uuid.uuid4().hex[:10]}"
        fp = {"creation_id": cid, "timeline_count": 12, "custom_body_count": 2, "custom_total_vol_mm3": 1234.5}
        path = cad_sdk.save_session_state(
            cid,
            up_axis=[0, 1, 0],
            params={"wall_t": "3 mm", "clr_slip": "0.25 mm"},
            completed_parts=["Motor Mount", "Heat Spreader"],
            last_clean_fingerprint=fp,
        )
        try:
            self.assertTrue(os.path.isfile(path))
            raw_size = os.path.getsize(path)
            self.assertLess(raw_size, 650)  # compact JSON ~250-500 bytes
            loaded = cad_sdk.load_session_state(cid)
            self.assertIsNotNone(loaded)
            self.assertEqual(loaded["creation_id"], cid)
            self.assertEqual(loaded["up_axis"], [0.0, 1.0, 0.0])
            self.assertEqual(loaded["params"]["wall_t"], "3 mm")
            self.assertEqual(loaded["completed_parts"], ["Motor Mount", "Heat Spreader"])
            self.assertEqual(loaded["last_clean_fingerprint"], fp)

            # Corrupt JSON returns None cleanly
            with open(path, "w", encoding="utf-8") as fh:
                fh.write("{corrupt json")
            self.assertIsNone(cad_sdk.load_session_state(cid))

            # Mismatched creation_id returns None when validate_id=True
            with open(path, "w", encoding="utf-8") as fh:
                json.dump({"creation_id": "other-doc", "params": {}}, fh)
            self.assertIsNone(cad_sdk.load_session_state(cid, validate_id=True))
            self.assertIsNotNone(cad_sdk.load_session_state(cid, validate_id=False))
        finally:
            try:
                os.unlink(path)
            except OSError:
                pass

        # Missing file returns None
        self.assertIsNone(cad_sdk.load_session_state(f"missing-{uuid.uuid4().hex}"))

        # Path traversal characters are safely sanitized inside /tmp
        tricky_cid = f"../evil/path:{uuid.uuid4().hex[:8]}"
        tricky_path = cad_sdk.save_session_state(tricky_cid, up_axis=[0, 0, 1])
        try:
            self.assertEqual(os.path.dirname(os.path.abspath(tricky_path)), "/tmp")
            self.assertNotIn("..", os.path.basename(tricky_path))
            self.assertEqual(cad_sdk.load_session_state(tricky_cid)["creation_id"], tricky_cid)
        finally:
            try:
                os.unlink(tricky_path)
            except OSError:
                pass


class TestCompilerMatchersAndSdkPrimitives(unittest.TestCase):
    def test_match_cots_to_hosts_priority_order(self):
        cots = [
            {"name": "M3_A:1", "bbox_mm": [0, 0, 0, 3, 3, 10]},
            {"name": "M3_B:1", "bbox_mm": [50, 0, 0, 53, 3, 10]},
            {"name": "M3_C:1", "bbox_mm": [100, 0, 0, 103, 3, 10]},
        ]
        hosts = [
            {"name": "Base:1", "component": "Base", "bbox_mm": [-5, -5, -5, 20, 20, 15]},
            {"name": "Cover:1", "component": "Cover", "bbox_mm": [45, -5, -5, 70, 20, 15]},
            {"name": "Bracket:1", "component": "Bracket", "bbox_mm": [95, -5, -5, 120, 20, 15]},
        ]
        matched = cc.match_cots_to_hosts(
            cots, hosts,
            host_map={"M3_A:1": "Cover:1"},
            coaxial_stacks=[{"parts": ["M3_B:1", "Base:1"]}],
        )
        self.assertEqual(matched, {"M3_A:1": "Cover:1", "M3_B:1": "Base:1", "M3_C:1": "Bracket:1"})

    def test_partition_moving_occurrences_splits_grounded_rigid_subgraph(self):
        static_tops, moving_tops = cc.partition_moving_occurrences(
            occ_names=["Frame:1", "Mount:1", "Bolt1:1", "Crank:1", "Coupler:1", "Rocker:1"],
            grounded_names=["Frame:1"],
            rigid_edges=[("Frame:1", "Mount:1"), ("Mount:1", "Bolt1:1")],
            non_rigid_edges=[("Frame:1", "Crank:1"), ("Crank:1", "Coupler:1"), ("Coupler:1", "Rocker:1")],
        )
        self.assertEqual(static_tops, {"Frame:1", "Mount:1", "Bolt1:1"})
        self.assertEqual(moving_tops, {"Crank:1", "Coupler:1", "Rocker:1"})

    def test_rehydrate_cots_manifest_and_instance_component_guard(self):
        inserted_log = []
        displace_next = [False]

        class _Occ:
            def __init__(self, name, arr, is_ref=True, children=()):
                self.name = name
                self.transform2 = ff.FakeMatrix3D(arr)
                self.isReferencedComponent = is_ref
                self.isLightBulbOn = True
                self.component = types.SimpleNamespace(name=name.split(":")[0])
                self.childOccurrences = ff.FakeCollection(children)

        class _Occs:
            def addByInsert(self, df, mat, linked):
                arr = mat.asArray()
                if displace_next[0]:
                    arr[3] += 2.5
                child = _Occ("Top Gearbox:1", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
                inserted_log.append((df["name"], arr, linked))
                return _Occ(f"{df['name']}:1", arr, is_ref=True, children=[child])

            def addExistingComponent(self, comp, mat):
                return _Occ(f"{comp.name}:2", mat.asArray(), is_ref=False)

        doc = types.SimpleNamespace(dataFile=object(), name="Clean")
        des = types.SimpleNamespace(parentDocument=doc, rootComponent=types.SimpleNamespace(allOccurrences=ff.FakeCollection()))
        parent_comp = types.SimpleNamespace(parentDesign=des, occurrences=_Occs())
        manifest = [
            {
                "occurrence": "Gearbox:1", "component": "Gearbox", "is_linked": True, "is_visible": True,
                "data_file": {"data_file_id": "urn:gb", "name": "Gearbox"},
                "transform2_cm": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                "hidden_child_paths": ["Top Gearbox:1"],
            },
            {
                "occurrence": "Bolt:1", "component": "Bolt", "is_linked": True, "is_visible": True,
                "data_file": {"data_file_id": "urn:bolt", "name": "Bolt"},
                "transform2_cm": [1, 0, 0, 1.0, 0, 1, 0, 2.0, 0, 0, 1, 3.0, 0, 0, 0, 1],
                "hidden_child_paths": [],
            },
            {
                "occurrence": "LocalShim:1", "component": "LocalShim", "is_linked": False,
                "is_local_fallback": True, "is_visible": True,
                "transform2_cm": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
            },
        ]

        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            res = cad_sdk.rehydrate_cots_manifest(
                parent_comp, manifest,
                pose_overrides={"Bolt:1": {"translation_mm": (15.0, 20.0, 30.0)}},
                resolve_data_file=lambda info: {"name": info["name"]},
            )
            self.assertEqual((res["inserted_count"], res["unlinked_local_count"]), (2, 1))
            self.assertFalse(res["occurrences"][0].childOccurrences.item(0).isLightBulbOn)
            self.assertAlmostEqual(inserted_log[1][1][3], 1.5, places=4)

            displace_next[0] = True
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.rehydrate_cots_manifest(parent_comp, [manifest[1]], resolve_data_file=lambda info: {"name": info["name"]})
            displace_next[0] = False

            ext_comp = types.SimpleNamespace(name="ExtBolt", parentDesign=types.SimpleNamespace(parentDocument=types.SimpleNamespace(name="Other")))
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.instance_component(parent_comp, ext_comp)

            local_comp = types.SimpleNamespace(name="CustomBushing", parentDesign=des)
            self.assertEqual(cad_sdk.instance_component(parent_comp, local_comp).name, "CustomBushing:2")

    def test_ensure_user_params_safe_group_save_new_clean_extrude_taper_and_iso_parser(self):
        # 1. ensure_user_params raises if modifyParameters returns False
        fake_ups = ff.FakeCollection([types.SimpleNamespace(name="Wall_T", expression="2.0 mm")])
        bad_des = types.SimpleNamespace(userParameters=fake_ups, modifyParameters=lambda p, v: False)
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.ensure_user_params(bad_des, {"Wall_T": ("3.0 mm", "mm", "")})

        # 2. safe_group_timeline blocks expanded-group overlap and collapses clean group
        existing_grp = ff.FakeTimelineGroup("GRP_01")
        tl_overlap = ff.FakeTimeline([
            ff.FakeTimelineItem("F1", parent_group=existing_grp),
            ff.FakeTimelineItem("F2", parent_group=existing_grp),
        ])
        with self.assertRaises(cad_sdk.SequenceViolationError):
            cad_sdk.safe_group_timeline(tl_overlap, 0, 1, "GRP_DUP")

        tl_clean = ff.FakeTimeline([ff.FakeTimelineItem("Sk1"), ff.FakeTimelineItem("Ex1")])
        g = cad_sdk.safe_group_timeline(tl_clean, 0, 1, "GRP_02")
        self.assertEqual((g.name, g.isCollapsed), ("GRP_02", True))

        # 3. save_new_clean_document isolation guards
        def _doc(cid, df=None):
            d = types.SimpleNamespace(creationId=cid, dataFile=df, name="CleanDoc", saved=False)
            d.saveAs = lambda *a: (setattr(d, "saved", True) or True)
            return d

        def _folder(names=()):
            return types.SimpleNamespace(dataFiles=ff.FakeCollection([types.SimpleNamespace(name=n) for n in names]))

        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_doc("dirty-1"), "Clean", _folder(), "dirty-1")
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_doc("clean-1", df=object()), "Clean", _folder(), "dirty-1")
        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.save_new_clean_document(_doc("clean-1"), "my clean", _folder(["My Clean"]), "dirty-1")
        fresh = _doc("clean-1")
        self.assertTrue(cad_sdk.save_new_clean_document(fresh, "My Clean", _folder(["Other"]), "dirty-1"))
        self.assertTrue(fresh.saved)

        # 4. extrude_distance taper_angle_expr forwarding
        captured = []
        ext_feats = types.SimpleNamespace(
            createInput=lambda p, op: types.SimpleNamespace(setOneSideExtent=lambda *a: captured.append(a)),
            add=lambda inp: types.SimpleNamespace(name="EX", healthState=0),
        )
        comp = types.SimpleNamespace(features=types.SimpleNamespace(extrudeFeatures=ext_feats))
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            cad_sdk.extrude_distance(comp, "prof", "3 mm", operation="cut", direction=0, taper_angle_expr="-45 deg")
            cad_sdk.extrude_distance(comp, "prof", "3 mm", operation="cut", direction=0)
        self.assertEqual(len(captured[0]), 3)
        self.assertEqual(captured[0][2], "VAL(-45 deg)")
        self.assertEqual(len(captured[1]), 2)

        # 5. ISO metric designation parser (coarse + fine pitch!) & sensitivity signature delta
        self.assertEqual(cad_sdk._parse_iso_metric_designation("M3x0.5"), ("3", "M3x0.5", "2.5 mm"))
        self.assertEqual(cad_sdk._parse_iso_metric_designation("M2.5"), ("2.5", "M2.5x0.45", "2.05 mm"))
        self.assertEqual(cad_sdk._parse_iso_metric_designation("M6x0.5"), ("6", "M6x0.5", "5.5 mm"))
        s0 = (1000.0, (0, 0, 0, 10, 10, 10), (("A/B", 1000.0, (0, 0, 0, 10, 10, 10), (5.0, 5.0, 5.0)),))
        s1 = (1000.0, (0, 0, 0, 10, 10, 10), (("A/B", 1000.0, (0, 0, 0, 10, 10, 10), (5.2, 5.0, 5.0)),))
        self.assertFalse(cad_sdk._signature_delta_exceeds(s0, s0))
        self.assertTrue(cad_sdk._signature_delta_exceeds(s0, s1))

    def test_add_thread_calls_4_arg_create_thread_info(self):
        calls = []
        tf = types.SimpleNamespace(
            threadDataQuery=types.SimpleNamespace(defaultMetricThreadType="ISO Metric profile"),
            createThreadInfo=lambda *a: (calls.append(a) or types.SimpleNamespace(designation=a[2])),
            createInput=lambda faces, info: types.SimpleNamespace(isFullLength=False, isModeled=False),
            add=lambda inp: types.SimpleNamespace(name="TH_M3", healthState=0),
        )
        comp = types.SimpleNamespace(features=types.SimpleNamespace(threadFeatures=tf))
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            feat = cad_sdk.add_thread(comp, [object()], "M3x0.5", thread_class="6H", is_internal=True, name="TH_M3")
        self.assertEqual(feat.name, "TH_M3")
        self.assertEqual(calls, [(True, "ISO Metric profile", "M3x0.5", "6H")])

    def test_rig_joints_from_packet_canonical_schema_and_bore_distance_cap(self):
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.Curve3DTypes = types.SimpleNamespace(Circle3DCurveType=1)
        fake_adsk.core.Circle3D = types.SimpleNamespace(cast=lambda g: g)

        def _circle_edge(cx_mm, cy_mm, cz_mm, nx=0.0, ny=1.0, nz=0.0):
            g = types.SimpleNamespace(
                curveType=1,
                center=ff.FakePoint3D(cx_mm / 10.0, cy_mm / 10.0, cz_mm / 10.0),
                normal=ff.FakeVector3D(nx, ny, nz),
            )
            return types.SimpleNamespace(geometry=g)

        b_bh = types.SimpleNamespace(edges=ff.FakeCollection([_circle_edge(0.0, 30.0, 0.0)]))
        b_arm = types.SimpleNamespace(edges=ff.FakeCollection([_circle_edge(80.0, 30.0, 0.0)]))
        occ_bh = types.SimpleNamespace(
            name="Bottom Housing:1", fullPathName="Bottom Housing:1",
            component=types.SimpleNamespace(name="Bottom Housing"),
            bRepBodies=ff.FakeCollection([b_bh]),
        )
        occ_arm = types.SimpleNamespace(
            name="Output Arm:1", fullPathName="Output Arm:1",
            component=types.SimpleNamespace(name="Output Arm"),
            bRepBodies=ff.FakeCollection([b_arm]),
        )
        des = types.SimpleNamespace(timeline=ff.FakeTimeline())
        root = types.SimpleNamespace(
            parentDesign=des,
            occurrences=ff.FakeCollection([occ_bh, occ_arm]),
            allOccurrences=ff.FakeCollection([occ_bh, occ_arm]),
        )
        created = []
        packet = ff.golden_forensic_packet()
        # Add a second joint whose origin is 50 mm away from any bore -> must be skipped, NEVER randomly bound!
        packet["kinematic_joints"].append({
            "name": "REV_MissingBore",
            "motion": "RevoluteJointMotion",
            "occ_one": "Bottom Housing:1",
            "occ_two": "Output Arm:1",
            "origin_mm": [500.0, 500.0, 500.0],
            "axis": [0.0, 1.0, 0.0],
            "limits_deg": {"min": -10.0, "max": 10.0},
        })
        with ff.patch_adsk([cc], fake_adsk), mock.patch.object(
            cad_sdk, "add_as_built_joint",
            side_effect=lambda r, o1, o2, m, name, **kw: (created.append((name, m, kw)) or types.SimpleNamespace(name=name)),
        ):
            res = cc.rig_joints_from_packet(root, packet)
        self.assertEqual(len(res["created"]), 1)
        self.assertEqual(created[0][0], "REV_Output")
        self.assertEqual(created[0][2]["min_deg"], -45.0)
        self.assertEqual(created[0][2]["max_deg"], 45.0)
        self.assertIsNotNone(created[0][2]["pivot_edge"])
        self.assertEqual(len(res["skipped"]), 1)
        self.assertIn("no_matching_bore_edge", res["skipped"][0]["reason"])

    def test_match_cots_to_hosts_dict_members_and_ungrounded_moving_propagation(self):
        cots = [{"name": "M3x12_SHCS:1", "component": "M3x12_SHCS", "bbox_mm": [0, 0, 0, 5, 5, 5]}]
        hosts = [
            {"name": "Motor Mount:1", "component": "Motor Mount", "bbox_mm": [50, 50, 50, 60, 60, 60]},
            {"name": "Other:1", "component": "Other", "bbox_mm": [0, 0, 0, 5, 5, 5]},
        ]
        stacks = ff.golden_forensic_packet()["coaxial_stacks"]
        self.assertEqual(cc.match_cots_to_hosts(cots, hosts, coaxial_stacks=stacks)["M3x12_SHCS:1"], "Motor Mount:1")

        # Ungrounded assembly: fastener rigidly tied to moving link must stay in moving_set!
        static_s, moving_s = cc.partition_moving_occurrences(
            ["Base:1", "Arm:1", "ArmBolt:1", "FloatingSpare:1"],
            grounded_names=[],
            rigid_edges=[("Arm:1", "ArmBolt:1")],
            non_rigid_edges=[("Base:1", "Arm:1")],
        )
        self.assertIn("ArmBolt:1", moving_s)
        self.assertIn("FloatingSpare:1", static_s)


class TestOptimizationsAndDiagnostics(unittest.TestCase):
    def test_sdk_ctx_returns_app_doc_design_root(self):
        fake_adsk = ff.build_fake_adsk()
        root = types.SimpleNamespace(name="Root")
        des = types.SimpleNamespace(rootComponent=root)
        doc = types.SimpleNamespace(name="CleanDoc")
        app = fake_adsk.core.Application.get()
        app.activeDocument = doc
        app.activeProduct = des
        fake_adsk.fusion.Design = types.SimpleNamespace(cast=lambda p: p)

        with ff.patch_adsk([cad_sdk], fake_adsk):
            got = cad_sdk.ctx()
        self.assertEqual(got, (app, doc, des, root))

    def test_find_planar_face_candidates_find_edges_funnel_and_strict_selectors(self):
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.SurfaceTypes = types.SimpleNamespace(PlaneSurfaceType=1)
        fake_adsk.core.Curve3DTypes = types.SimpleNamespace(Circle3DCurveType=1, Line3DCurveType=2)
        fake_adsk.core.Plane = types.SimpleNamespace(cast=lambda g: g)

        class _Vec(ff.FakeVector3D):
            def dotProduct(self, other):
                return self.x * other.x + self.y * other.y + self.z * other.z

            def copy(self):
                return _Vec(self.x, self.y, self.z)

            def crossProduct(self, other):
                return _Vec(
                    self.y * other.z - self.z * other.y,
                    self.z * other.x - self.x * other.z,
                    self.x * other.y - self.y * other.x,
                )

            def scaleBy(self, s):
                self.x *= s
                self.y *= s
                self.z *= s

            @property
            def length(self):
                return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

        fake_adsk.core.Vector3D = _Vec

        def _mk_plane_face(nx, ny, nz, coord_mm, area=10.0):
            n = _Vec(nx, ny, nz)
            pt = ff.FakePoint3D(nx * coord_mm / 10.0, ny * coord_mm / 10.0, nz * coord_mm / 10.0)
            ev = types.SimpleNamespace(getNormalAtPoint=lambda p: (True, _Vec(nx, ny, nz)))
            return types.SimpleNamespace(
                geometry=types.SimpleNamespace(surfaceType=1, normal=n),
                pointOnFace=pt,
                centroid=pt,
                area=area,
                evaluator=ev,
            )

        body = types.SimpleNamespace(
            name="Plate",
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (5.0, 4.0, 1.0)),
            faces=ff.FakeCollection([
                _mk_plane_face(0, 0, 1, 10.0, area=20.0),
                _mk_plane_face(0, 0, -1, 0.0, area=20.0),
                _mk_plane_face(1, 0, 0, 50.0, area=5.0),
            ]),
        )

        # 1. find_planar_face failure includes body bbox_mm + planar (normal, coord_mm) candidates
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError) as ctx_err:
                cad_sdk.find_planar_face(body, normal=(0, 1, 0), mode="max")
        msg = str(ctx_err.exception)
        self.assertIn("bbox_mm=[0.0, 0.0, 0.0, 50.0, 40.0, 10.0]", msg)
        self.assertIn("(0.0, 0.0, 1.0)", msg)

        # 2. find_edges checks length/bbox BEFORE geometry, records funnel, and apply_fillet/apply_chamfer surface it
        geom_accesses = [0]

        class _Edge:
            def __init__(self, length_cm, bbox_cm, is_line=True, p1=(0, 0, 0), p2=(0, 0, 1)):
                self.length = length_cm
                self.boundingBox = ff.FakeBoundingBox3D(bbox_cm[0], bbox_cm[1])
                self._is_line = is_line
                self.startVertex = types.SimpleNamespace(geometry=ff.FakePoint3D(*p1))
                self.endVertex = types.SimpleNamespace(geometry=ff.FakePoint3D(*p2))
                self.pointOnEdge = ff.FakePoint3D(*p1)

            @property
            def geometry(self):
                geom_accesses[0] += 1
                return types.SimpleNamespace(curveType=2 if self._is_line else 1)

        e_short = _Edge(0.1, ((0, 0, 0), (0.1, 0, 0)))          # fails min_len_mm=5 -> geometry NEVER accessed!
        e_far = _Edge(1.0, ((10, 10, 10), (11, 10, 10)))        # fails near_pt bbox -> geometry NEVER accessed!
        e_wrong_axis = _Edge(1.0, ((0, 0, 0), (1, 0, 0)), p1=(0, 0, 0), p2=(1, 0, 0))  # fails Z-axis check

        ebody = types.SimpleNamespace(name="Block", edges=ff.FakeCollection([e_short, e_far, e_wrong_axis]))
        comp = types.SimpleNamespace(name="BlockComp", parentDesign=None)

        with ff.patch_adsk([cad_sdk], fake_adsk):
            found = cad_sdk.find_edges(
                ebody,
                axis_parallel=(0, 0, 1),
                min_len_mm=5.0,
                near_pt_mm=(0.0, 0.0, 0.0),
                max_dist_mm=20.0,
            )
            self.assertEqual(found.count, 0)
            self.assertEqual(geom_accesses[0], 1)  # Only e_wrong_axis touched .geometry!
            self.assertEqual(cad_sdk._LAST_FIND_EDGES_DIAG["dropped_by"]["length"], 1)
            self.assertEqual(cad_sdk._LAST_FIND_EDGES_DIAG["dropped_by"]["near_pt"], 1)
            self.assertEqual(cad_sdk._LAST_FIND_EDGES_DIAG["dropped_by"]["axis"], 1)

            with self.assertRaises(cad_sdk.CADRuleError) as f_err:
                cad_sdk.apply_fillet(comp, found, "1 mm")
            self.assertIn("Last find_edges funnel:", str(f_err.exception))
            self.assertIn("axis=1", str(f_err.exception))

            with self.assertRaises(cad_sdk.CADRuleError) as c_err:
                cad_sdk.apply_chamfer(comp, found, "0.5 mm")
            self.assertIn("Last find_edges funnel:", str(c_err.exception))

        # 3. find_occ(strict=True) & find_body(strict=True) list available names
        b1 = types.SimpleNamespace(name="HousingBody", isSolid=True, isVisible=True)
        occ1 = types.SimpleNamespace(
            name="Housing:1", isVisible=True, isLightBulbOn=True,
            component=types.SimpleNamespace(name="Housing"),
            bRepBodies=ff.FakeCollection([b1]),
        )
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ1]),
            allOccurrences=ff.FakeCollection([occ1]),
            bRepBodies=ff.FakeCollection(),
        )
        self.assertIsNone(cad_sdk.find_occ(root, "Missing"))
        with self.assertRaises(cad_sdk.CADRuleError) as o_err:
            cad_sdk.find_occ(root, "Missing", strict=True)
        self.assertIn("Housing:1", str(o_err.exception))

        self.assertIsNone(cad_sdk.find_body(root, "Missing"))
        with self.assertRaises(cad_sdk.CADRuleError) as b_err:
            cad_sdk.find_body(root, "Missing", strict=True)
        self.assertIn("Housing/HousingBody", str(b_err.exception))

    def test_datafile_cache_bfs_multi_index_stale_evict_and_assign_material_fast_return(self):
        # 1. _DATAFILE_CACHE indexes ALL files during 1 BFS so subsequent files are O(1) hits (zero extra BFS!)
        bfs_folder_reads = [0]

        class _CountingFiles(ff.FakeCollection):
            def item(self, idx):
                bfs_folder_reads[0] += 1
                return super().item(idx)

        df_a = types.SimpleNamespace(id="urn:a", name="Bolt_A")
        df_b = types.SimpleNamespace(id="urn:b", name="Nut_B")
        sub_fld = types.SimpleNamespace(dataFiles=_CountingFiles([df_b]), dataFolders=ff.FakeCollection())
        root_fld = types.SimpleNamespace(dataFiles=_CountingFiles([df_a]), dataFolders=ff.FakeCollection([sub_fld]))
        proj = types.SimpleNamespace(id="proj-1", rootFolder=root_fld)

        fake_adsk = ff.build_fake_adsk()
        app = fake_adsk.core.Application.get()
        app.data = types.SimpleNamespace(
            findFileById=lambda fid: None,  # Force project BFS fallback!
            activeProject=proj,
        )

        class _Occ:
            def __init__(self, name, arr):
                self.name = name
                self.transform2 = ff.FakeMatrix3D(arr)
                self.childOccurrences = ff.FakeCollection()

        class _Occs:
            def addByInsert(self, df, mat, linked):
                return _Occ(f"{df.name}:1", mat.asArray())

        doc = types.SimpleNamespace(dataFile=object(), name="Clean")
        des = types.SimpleNamespace(parentDocument=doc)
        parent_comp = types.SimpleNamespace(parentDesign=des, occurrences=_Occs())
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        manifest = [
            {"occurrence": "Bolt_A:1", "component": "Bolt_A", "is_linked": True, "is_visible": True, "data_file": {"data_file_id": "urn:a", "name": "Bolt_A"}, "transform2_cm": ident},
            {"occurrence": "Nut_B:1", "component": "Nut_B", "is_linked": True, "is_visible": True, "data_file": {"data_file_id": "urn:b", "name": "Nut_B"}, "transform2_cm": ident},
        ]

        with ff.patch_adsk([cad_sdk], fake_adsk):
            res = cad_sdk.rehydrate_cots_manifest(parent_comp, manifest)
            self.assertEqual(res["inserted_count"], 2)
            # Only 1 BFS visited the 2 files (Nut_B was an instant O(1) cache hit!)
            self.assertEqual(bfs_folder_reads[0], 2)

            # Evict stale proxy when `.id` becomes None -> triggers clean re-fetch
            cad_sdk._DATAFILE_CACHE[("proj-1", "urn:a")] = types.SimpleNamespace(id=None, name="Stale")
            cad_sdk._DATAFILE_CACHE[("proj-1", "Bolt_A")] = types.SimpleNamespace(id=None, name="Stale")
            res2 = cad_sdk.rehydrate_cots_manifest(parent_comp, [manifest[0]])
            self.assertEqual(res2["inserted_count"], 1)
            self.assertEqual(cad_sdk._DATAFILE_CACHE[("proj-1", "urn:a")], df_a)

        # 2. assign_material fast-returns on case-insensitive match + caches library lookups
        lib_lookups = [0]

        class _CountingMats(ff.FakeCollection):
            def itemByName(self, name):
                lib_lookups[0] += 1
                return super().itemByName(name)

        lib_mats = _CountingMats([ff.FakeMaterial("Aluminum 6061", 2.7e-6)])
        fake_adsk2 = ff.build_fake_adsk()
        fake_adsk2.core.Application.get().materialLibraries = ff.FakeCollection([types.SimpleNamespace(materials=lib_mats)])
        des2 = types.SimpleNamespace(materials=ff.FakeDocumentMaterials())

        with ff.patch_adsk([cad_sdk], fake_adsk2):
            c_already = types.SimpleNamespace(name="PartA", parentDesign=des2, material=ff.FakeMaterial("pa6-cf"))
            # Fast-return: zero library lookups!
            self.assertEqual(cad_sdk.assign_material(c_already, "PA6-CF"), "pa6-cf")
            self.assertEqual(lib_lookups[0], 0)

            # First library lookup caches handle; second call hits _MAT_LIB_CACHE!
            c_b = types.SimpleNamespace(name="PartB", parentDesign=des2, material=None)
            c_c = types.SimpleNamespace(name="PartC", parentDesign=des2, material=None)
            self.assertEqual(cad_sdk.assign_material(c_b, "Aluminum 6061"), "Aluminum 6061")
            self.assertEqual(cad_sdk.assign_material(c_c, "Aluminum 6061"), "Aluminum 6061")
            self.assertEqual(lib_lookups[0], 1)

    def test_full_signoff_bundle_tile384_1x2_strip_slim_pass_and_temp_cleanup(self):
        import cad_parity as cp_mod

        des = types.SimpleNamespace(rootComponent=types.SimpleNamespace(xYConstructionPlane="XY"))
        fp = {"document_name": "Clean", "creation_id": "c1", "timeline_count": 10, "custom_body_count": 1, "custom_total_vol_mm3": 1000.0}
        fake_audit = {
            "verdict": "PASS",
            "clean_fingerprint": fp,
            "failures": [],
            "fail_reasons": [],
            "counts": {"interferences": 0},
            "clearance_checks": [],
            "dfm_findings": [],
            "verified_hardware_fits_count": 2,
            "suspicious_fit_candidates": [],
            "brief_material_mismatches": [],
            "coaxial_alignment": {"aligned_count": 6, "misaligned_count": 0, "aligned_sample": [{"a": "x", "b": "y"}]},
            "custom_materials_mass": [],
        }
        fake_sweep = {
            "status": "PASS",
            "joint": "REV_Main",
            "moving_occurrences": ["Arm:1"],
            "poses_deg": [-20.0, -10.0, 0.0, 10.0, 20.0],
            "worst_clearance_mm": 0.45,
            "poses": [{"delta_deg": d, "ok": True} for d in (-20, -10, 0, 10, 20)],
        }

        seen_sheet_kw = {}
        seen_parity_kw = {}

        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "clean_sheet.jpg")
            json_p = os.path.join(td, "signoff_bundle.json")
            pkt_p = os.path.join(td, "spec_packet.json")
            trip_p = os.path.join(td, "parity_triptych.jpg")
            tmp_locked = os.path.join(td, "clean_locked_iso.png")
            with open(pkt_p, "w", encoding="utf-8") as fh:
                json.dump({}, fh)
            with open(trip_p, "wb") as fh:
                fh.write(b"fakejpg")
            with open(tmp_locked, "wb") as fh:
                fh.write(b"fakepng")

            def _fake_parity(d, pkt, **kw):
                seen_parity_kw.update(kw)
                return {
                    "verdict": "PASS",
                    "clean_fingerprint": fp,
                    "layers": {"1_brep_xor_hausdorff": {"status": "PASS"}},
                    "triptych": {"triptych_path": trip_p, "worst_diff_pct": 0.1},
                }

            def _fake_sheet(d, out_p, **kw):
                seen_sheet_kw.update(kw)
                return out_p

            with (
                mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value=fake_sweep),
                mock.patch.object(audit_design, "audit", return_value=fake_audit),
                mock.patch.object(cp_mod, "verify_cad_parity", side_effect=_fake_parity),
                mock.patch.object(cad_sdk, "auto_section_plane", return_value="YZ"),
                mock.patch.object(cad_sdk, "capture_composite_sheet", side_effect=_fake_sheet),
            ):
                res = cad_sdk.full_signoff_bundle(
                    des,
                    sheet_path=sheet_p,
                    json_path=json_p,
                    parity_packet_path=pkt_p,
                    triptych_path=trip_p,
                )

            # 1. Default tile_size is 384, Cleanup renders 1x2 strip, hide_ui_glyphs=False forwarded!
            self.assertEqual(seen_sheet_kw["tile_size"], 384)
            self.assertEqual(seen_sheet_kw["layout"], "1x2")
            self.assertFalse(seen_sheet_kw["hide_ui_glyphs"])
            self.assertEqual(seen_parity_kw["tile_size"], 384)
            self.assertFalse(seen_parity_kw["hide_ui_glyphs"])

            # 2. Temporary clean_locked_*.png cleaned up after triptych exists
            self.assertFalse(os.path.exists(tmp_locked))
            self.assertTrue(os.path.exists(trip_p))

            # 3. Slim PASS inline handoff drops heavy sub-payloads while disk JSON keeps full data (compact!)
            self.assertEqual(res["verdict"], "PASS")
            self.assertEqual(res["coaxial_alignment"], {"aligned_count": 6, "misaligned_count": 0})
            self.assertEqual(res["kinematic_sweep"], {
                "status": "PASS", "joint": "REV_Main",
                "poses_deg": [-20.0, -10.0, 0.0, 10.0, 20.0], "worst_clearance_mm": 0.45,
            })
            self.assertNotIn("triptych_path", res["parity_summary"]["visual_diff"])
            self.assertNotIn("brief_material_mismatches", res)
            self.assertNotIn("suspicious_fit_candidates", res)
            self.assertNotIn("failures", res)

            with open(json_p, encoding="utf-8") as fh:
                raw_json = fh.read()
            self.assertNotIn("\n  ", raw_json)  # Compact separators=(",", ":")
            disk = json.loads(raw_json)
            self.assertEqual(len(disk["kinematic_sweep"]["poses"]), 5)  # Disk keeps exhaustive rows!

    def test_compile_part_forwards_hole_params_skips_partial_group_and_merges_retry(self):
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())
        body = types.SimpleNamespace(name="Body1", isSolid=True, isVisible=True)
        comp = types.SimpleNamespace(name="Bracket", parentDesign=des, material=None, bRepBodies=ff.FakeCollection([body]))
        occ = types.SimpleNamespace(name="Bracket:1", component=comp)
        root = types.SimpleNamespace(parentDesign=des)

        captured_simple = {}
        captured_cb = {}
        captured_tap = {}

        def _fake_simple(c, pts, dia, **kw):
            captured_simple.update(kw)
            tl.push_item("HL_Simple")
            return "hl_s"

        def _fake_cb(c, pts, dia, cb_dia, cb_depth, **kw):
            captured_cb.update(kw)
            tl.push_item("HL_CB")
            return "hl_cb"

        def _fake_tap(c, pts, desig, **kw):
            captured_tap.update(kw)
            tl.push_item("HL_Tap")
            return "hl_t"

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "find_planar_face", return_value="FACE"),
            mock.patch.object(cad_sdk, "sketch_on_face", return_value="SK"),
            mock.patch.object(cad_sdk, "add_hole_points", return_value=["P1"]),
            mock.patch.object(cad_sdk, "finish_sketch"),
            mock.patch.object(cad_sdk, "add_simple_holes", side_effect=_fake_simple),
            mock.patch.object(cad_sdk, "add_counterbored_holes", side_effect=_fake_cb),
            mock.patch.object(cad_sdk, "add_tapped_holes", side_effect=_fake_tap),
            mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS"}),
        ):
            res = cc.compile_part(
                root,
                {
                    "name": "Bracket",
                    "ops": [
                        {"op": "holes", "name": "H1", "points": [(0, 0)], "dia": "3.2 mm", "drill_dir_xyz": (0, -1, 0)},
                        {"op": "counterbored_holes", "name": "H2", "points": [(10, 0)], "dia": "3.2 mm", "cb_dia": "6.0 mm", "cb_depth": "3.2 mm", "drill_dir_xyz": (0, -1, 0), "screw_head_od_mm": 5.5},
                        {"op": "tapped_holes", "name": "H3", "points": [(20, 0)], "designation": "M3x0.5", "drill_dir_xyz": (0, 1, 0)},
                    ],
                },
                verify=True,
            )

        self.assertEqual(res["verdict"], "PASS")
        self.assertEqual(captured_simple["drill_dir_xyz"], (0, -1, 0))
        self.assertEqual(captured_cb["drill_dir_xyz"], (0, -1, 0))
        self.assertEqual(captured_cb["screw_head_od_mm"], 5.5)
        self.assertEqual(captured_tap["drill_dir_xyz"], (0, 1, 0))
        self.assertEqual(len(tl._groups), 1)
        self.assertEqual(tl._groups[0].count, 3)

        # Retry adding 1 more op onto existing_occ merges into the SINGLE "Bracket" group via merge_existing=True!
        def _extra_op(c, ctx):
            tl.push_item("FILLET_Extra")

        with mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS"}):
            res_retry = cc.compile_part(
                root,
                {"name": "Bracket", "existing_occ": occ, "ops": [{"name": "Extra", "fn": _extra_op}]},
                verify=True,
            )
        self.assertEqual(res_retry["verdict"], "PASS")
        self.assertTrue(res_retry["grouped"])
        self.assertEqual(len(tl._groups), 1)  # Merged cleanly, NOT 2 duplicate groups!
        self.assertEqual(tl._groups[0].name, "Bracket")
        self.assertEqual(tl._groups[0].count, 4)

        # Partial failure must NOT collapse partial features into a finalized TimelineGroup!
        tl_p = ff.FakeTimeline()
        des_p = types.SimpleNamespace(timeline=tl_p, materials=ff.FakeDocumentMaterials())
        comp_p = types.SimpleNamespace(name="PartP", parentDesign=des_p, material=None, bRepBodies=ff.FakeCollection())
        occ_p = types.SimpleNamespace(name="PartP:1", component=comp_p)
        root_p = types.SimpleNamespace(parentDesign=des_p)

        def _ok_two(c, ctx):
            tl_p.push_item("SK_Base")
            tl_p.push_item("EX_Base")

        def _boom(c, ctx):
            tl_p.push_item("BAD_Op")
            raise RuntimeError("boom")

        with mock.patch.object(cad_sdk, "create_component", return_value=occ_p):
            res_partial = cc.compile_part(
                root_p,
                {"name": "PartP", "ops": [{"name": "Base", "fn": _ok_two}, {"name": "Bad", "fn": _boom}]},
                verify=False,
            )
        self.assertEqual(res_partial["verdict"], "FAIL")
        self.assertFalse(res_partial["grouped"])
        self.assertEqual(len(tl_p._groups), 0)  # Partial items left ungrouped for clean retry!
        self.assertEqual(tl_p.count, 2)

    def test_compile_parts_and_assemble_from_packet_checkpoint_isolation(self):
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())
        root = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection())

        # 1. compile_parts isolates each part: PartA passes, PartB raises unhandled -> rolled back, PartA preserved!
        def _fake_compile_part(r, spec, **kw):
            if spec["name"] == "PartA":
                tl.push_item("PartA_Sk")
                tl.push_item("PartA_Ex")
                return {"verdict": "PASS", "part": "PartA"}
            tl.push_item("PartB_DirtyNode")
            raise RuntimeError("unhandled_part_b_crash")

        with mock.patch.object(cc, "compile_part", side_effect=_fake_compile_part):
            batch = cc.compile_parts(root, [{"name": "PartA"}, {"name": "PartB"}], verify_each=True)

        self.assertEqual(batch["verdict"], "FAIL")
        self.assertEqual(batch["passed"], ["PartA"])
        self.assertEqual(batch["failed"], ["PartB"])
        self.assertEqual(batch["results"][1]["rolled_back_count"], 1)
        self.assertEqual(tl.count, 2)  # PartA's 2 items preserved, PartB's 1 dirty node rolled back!

        # 2. assemble_from_packet chains rehydrate -> anchor -> rig_joints -> sweep with checkpoint isolation
        tl2 = ff.FakeTimeline()
        des2 = types.SimpleNamespace(timeline=tl2)
        root2 = types.SimpleNamespace(parentDesign=des2, occurrences=ff.FakeCollection())
        pkt = ff.golden_forensic_packet()
        fake_occ = types.SimpleNamespace(name="M3x12_SHCS:1")

        def _fake_rehydrate(r, manifest, **kw):
            tl2.push_item("Rehydrate_1")
            return {"inserted_count": 1, "unlinked_local_count": 0, "skipped_count": 0, "occurrences": [fake_occ]}

        def _fake_anchor(r, occs, **kw):
            tl2.push_item("Anchor_1")
            return {"anchored_count": 1, "unmatched": [], "grouped": True, "anchored": []}

        def _fake_rig_fail(r, p, **kw):
            tl2.push_item("BadJoint_Partial")
            raise RuntimeError("joint_rig_boom")

        with (
            mock.patch.object(cad_sdk, "rehydrate_cots_manifest", side_effect=_fake_rehydrate),
            mock.patch.object(cc, "anchor_rehydrated_cots", side_effect=_fake_anchor),
            mock.patch.object(cc, "rig_joints_from_packet", side_effect=_fake_rig_fail),
            mock.patch.object(cad_sdk, "run_kinematic_sweep") as m_sweep,
        ):
            asm = cc.assemble_from_packet(root2, pkt)

        self.assertEqual(asm["verdict"], "FAIL")
        self.assertEqual(asm["rehydrate"]["status"], "PASS")
        self.assertEqual(asm["anchor"]["status"], "PASS")
        self.assertEqual(asm["rig_joints"]["status"], "FAIL")
        self.assertEqual(asm["rig_joints"]["rolled_back_count"], 1)
        self.assertEqual(asm["sweep"]["status"], "SKIPPED")
        m_sweep.assert_not_called()
        self.assertEqual(tl2.count, 2)  # Rehydrate + Anchor stayed committed!

    def test_stress_test_param_lazy_com_fallback(self):
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.CalculationAccuracy = types.SimpleNamespace(LowCalculationAccuracy=0)
        phys_calls = [0]

        class _Param:
            def __init__(self, name, expr):
                self.name = name
                self.expression = expr
                self.dependentParameters = ff.FakeCollection(["dep1"])

        class _Body:
            def __init__(self, mode_ref):
                self.name = "Plate"
                self.isSolid = True
                self.isVisible = True
                self._mode = mode_ref

            @property
            def volume(self):
                return 10.5 if (self._mode["bumped"] and self._mode["kind"] == "vol") else 10.0

            @property
            def boundingBox(self):
                return ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 1))

            def getPhysicalProperties(self, acc=None):
                phys_calls[0] += 1
                cx = 2.8 if (self._mode["bumped"] and self._mode["kind"] == "hole_shift") else 2.5
                return types.SimpleNamespace(centerOfMass=ff.FakePoint3D(cx, 2.5, 0.5))

        mode = {"kind": "vol", "bumped": False}
        body = _Body(mode)

        class _TrackedParam(_Param):
            @property
            def expression(self):
                return self._expr

            @expression.setter
            def expression(self, v):
                self._expr = v
                mode["bumped"] = ("+" in str(v))

        p = _TrackedParam("Hole_X", "10 mm")
        comp = types.SimpleNamespace(name="PlateComp", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([body]))
        occ = types.SimpleNamespace(
            name="PlateComp:1", fullPathName="PlateComp:1",
            isReferencedComponent=False, isVisible=True, isLightBulbOn=True,
            component=comp, bRepBodies=ff.FakeCollection([body]), childOccurrences=ff.FakeCollection(),
        )
        root = types.SimpleNamespace(
            bRepBodies=ff.FakeCollection(),
            occurrences=ff.FakeCollection([occ]),
            joints=ff.FakeCollection(),
            asBuiltJoints=ff.FakeCollection(),
        )
        des = types.SimpleNamespace(
            rootComponent=root,
            userParameters=ff.FakeCollection([p]),
            timeline=ff.FakeTimeline(),
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # Case 1: Volume changes -> ZERO getPhysicalProperties calls!
            mode["kind"] = "vol"
            cad_sdk.stress_test_param(des, "Hole_X", "1 mm")
            self.assertEqual(phys_calls[0], 0)

            # Case 2: Internal hole shift (vol & bbox unchanged, CoM shifts) -> lazy CoM runs & PASSES!
            mode["kind"] = "hole_shift"
            cad_sdk.stress_test_param(des, "Hole_X", "1 mm")
            self.assertEqual(phys_calls[0], 2)  # 1 at bumped + 1 after restore

            # Case 3: Truly dead param (vol, bbox, AND CoM unchanged) -> raises DEAD_PARAMETER_FAILURE!
            mode["kind"] = "dead"
            with self.assertRaises(cad_sdk.CADRuleError) as err:
                cad_sdk.stress_test_param(des, "Hole_X", "1 mm")
            self.assertIn("DEAD_PARAMETER_FAILURE", str(err.exception))

    def test_shape2d_eval_cache_bbox_prefilter_and_unconstrained_diagnostics(self):
        import shape2d as s2d

        eval_calls = []

        class _FakeUnitsMgr:
            def evaluateExpression(self, expr, unit):
                eval_calls.append(expr)
                return {"r_hub": 1.0, "w_plate": 4.0}.get(expr, 0.5)

        des = types.SimpleNamespace(unitsManager=_FakeUnitsMgr())
        # Repeated expression "r_hub" across 3 leaves -> evaluated ONCE across bake when sharing eval_cache!
        tree = s2d.Circle(0, 0, "r_hub") | s2d.Circle(20, 0, "r_hub") | s2d.Rect(10, 0, "w_plate", "r_hub")
        cache = {}
        baked = tree.bake(design=des, eval_cache=cache)
        self.assertEqual(eval_calls.count("r_hub"), 1)
        self.assertEqual(eval_calls.count("w_plate"), 1)
        self.assertTrue(baked.contains(0.0, 0.0))

        # Unconstrained error includes details from cad_sdk._describe_unconstrained_entities(sk)
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.CalculationAccuracy = types.SimpleNamespace(LowCalculationAccuracy=0)
        sk_bad = types.SimpleNamespace(
            name="SK_Bad",
            parentComponent=types.SimpleNamespace(parentDesign=des),
            isComputeDeferred=False,
            isFullyConstrained=False,
            originPoint=object(),
            geometricConstraints=types.SimpleNamespace(addCoincident=lambda *a: None),
            sketchDimensions=types.SimpleNamespace(
                addDiameterDimension=lambda *a: types.SimpleNamespace(parameter=types.SimpleNamespace(expression=""))
            ),
            sketchCurves=types.SimpleNamespace(
                sketchCircles=types.SimpleNamespace(
                    addByCenterRadius=lambda *a: types.SimpleNamespace(centerSketchPoint=object())
                ),
                sketchLines=types.SimpleNamespace(),
            ),
            sketchPoints=ff.FakeCollection(),
            profiles=ff.FakeCollection(),
        )
        with ff.patch_adsk([s2d], fake_adsk), \
             mock.patch.object(cad_sdk, "_describe_unconstrained_entities", return_value=["Line (0.0,0.0)->(10.0,0.0)"]):
            with self.assertRaises(RuntimeError) as sk_err:
                s2d.compose_sketch_profiles(sk_bad, s2d.Circle(0, 0, 5.0), design=des)
        self.assertIn("Unconstrained entities (mm): ['Line (0.0,0.0)->(10.0,0.0)']", str(sk_err.exception))

        # find_profile_containing pre-filters disjoint profiles via prof.boundingBox BEFORE stroking!
        far_loops_touched = [0]

        class _FarProf:
            boundingBox = ff.FakeBoundingBox3D((10.0, 10.0, 0.0), (12.0, 12.0, 0.0))

            @property
            def profileLoops(self):
                far_loops_touched[0] += 1
                return ff.FakeCollection()

        near_line_g = lambda p0, p1: types.SimpleNamespace(curveType=2, startPoint=ff.FakePoint3D(*p0), endPoint=ff.FakePoint3D(*p1))
        fake_adsk.core.Curve3DTypes = types.SimpleNamespace(Line3DCurveType=2, Circle3DCurveType=1)
        fake_adsk.core.Line3D = types.SimpleNamespace(cast=lambda g: g)
        near_loop = types.SimpleNamespace(
            isOuter=True,
            profileCurves=ff.FakeCollection([
                types.SimpleNamespace(geometry=near_line_g((0, 0, 0), (2, 0, 0))),
                types.SimpleNamespace(geometry=near_line_g((2, 0, 0), (2, 2, 0))),
                types.SimpleNamespace(geometry=near_line_g((2, 2, 0), (0, 2, 0))),
                types.SimpleNamespace(geometry=near_line_g((0, 2, 0), (0, 0, 0))),
            ]),
        )
        near_prof = types.SimpleNamespace(
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 0.0)),
            profileLoops=ff.FakeCollection([near_loop]),
        )
        sk_profs = types.SimpleNamespace(name="SK_Profs", profiles=ff.FakeCollection([_FarProf(), near_prof]))
        with ff.patch_adsk([s2d], fake_adsk):
            picked = s2d.find_profile_containing(sk_profs, 10.0, 10.0)
        self.assertIs(picked, near_prof)
        self.assertEqual(far_loops_touched[0], 0)  # Far profile skipped by boundingBox pre-filter!

    def test_run_kinematic_sweep_reuses_body_records_skips_static_clearances_and_check_fillet_dfm_single_normal(self):
        fake_adsk = ff.build_fake_adsk()

        class _Vec(ff.FakeVector3D):
            def dotProduct(self, other):
                return self.x * other.x + self.y * other.y + self.z * other.z

            def crossProduct(self, other):
                return _Vec(
                    self.y * other.z - self.z * other.y,
                    self.z * other.x - self.x * other.z,
                    self.x * other.y - self.y * other.x,
                )

            def scaleBy(self, s):
                self.x *= s
                self.y *= s
                self.z *= s

            @property
            def length(self):
                return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

        fake_adsk.core.Vector3D = _Vec

        # 1. _check_fillet_dfm calls getNormalAtPoint ONCE per adjacent face (not twice!)
        normal_calls = [0]

        def _mk_face(nx, ny, nz):
            def _get_n(p):
                normal_calls[0] += 1
                return True, _Vec(nx, ny, nz)

            return types.SimpleNamespace(
                evaluator=types.SimpleNamespace(getNormalAtPoint=_get_n),
                centroid=ff.FakePoint3D(0, 0, 0),
            )

        f0 = _mk_face(0, -1, 0)  # Down-facing (-Y)
        f1 = _mk_face(1, 0, 0)
        co0 = types.SimpleNamespace(loop=types.SimpleNamespace(face=f0), isOpposedToEdge=False)
        co1 = types.SimpleNamespace(loop=types.SimpleNamespace(face=f1), isOpposedToEdge=True)
        edge_ev = types.SimpleNamespace(
            getParameterAtPoint=lambda p: (True, 0.0),
            getTangent=lambda prm: (True, _Vec(0, 0, -1)),  # n0 x tang = (0,-1,0)x(0,0,-1) = (1,0,0)? Wait: want convex dot < 0 -> tang=(0,0,1) => (0,-1,0)x(0,0,1)=(-1,0,0), dot f1=-1 < -0.02 (convex!)
        )
        edge_ev.getTangent = lambda prm: (True, _Vec(0, 0, 1))
        body_fdm = types.SimpleNamespace(name="Mount")
        edge_fdm = types.SimpleNamespace(
            body=body_fdm,
            faces=ff.FakeCollection([f0, f1]),
            coEdges=ff.FakeCollection([co0, co1]),
            pointOnEdge=ff.FakePoint3D(0, 0, 0),
            evaluator=edge_ev,
        )
        des_fdm = types.SimpleNamespace(
            attributes=ff.FakeAttributes(),
            unitsManager=types.SimpleNamespace(evaluateExpression=lambda e, u: 2.0),
        )
        comp_fdm = types.SimpleNamespace(name="Mount", parentDesign=des_fdm)
        brief_fdm = {"parts": {"Mount": {"process": "fdm", "primary_axis": [0, 1, 0]}}}

        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "load_brief", return_value=brief_fdm):
            with self.assertRaises(cad_sdk.DFMViolationError):
                cad_sdk._check_fillet_dfm(comp_fdm, [edge_fdm], "2 mm")
        self.assertEqual(normal_calls[0], 2)  # Exactly 1 getNormalAtPoint per face (2 total, NOT 4!)

        # 2. run_kinematic_sweep pre-collects body_records once, refreshes ONLY moving bbox, skips static<->static clearances after pose 0
        rot_limits = types.SimpleNamespace(
            isMinimumValueEnabled=True, isMaximumValueEnabled=True,
            minimumValue=math.radians(-10.0), maximumValue=math.radians(10.0),
        )
        rev_motion = types.SimpleNamespace(
            objectType="adsk::fusion::RevoluteJointMotion",
            rotationValue=0.0, rotationLimits=rot_limits,
        )
        occ_frame = types.SimpleNamespace(name="Frame:1", isGrounded=True, assemblyContext=None)
        occ_mount = types.SimpleNamespace(name="Mount:1", isGrounded=False, assemblyContext=None)
        occ_arm = types.SimpleNamespace(name="Arm:1", isGrounded=False, assemblyContext=None)
        j_rigid = types.SimpleNamespace(
            name="RIGID_FM",
            jointMotion=types.SimpleNamespace(objectType="adsk::fusion::RigidJointMotion"),
            occurrenceOne=occ_frame, occurrenceTwo=occ_mount,
        )
        j_rev = types.SimpleNamespace(
            name="REV_FA", jointMotion=rev_motion, occurrenceOne=occ_frame, occurrenceTwo=occ_arm,
        )
        static_bb_reads = [0]
        moving_bb_reads = [0]

        class _LiveBody:
            def __init__(self, counter):
                self._counter = counter

            @property
            def boundingBox(self):
                self._counter[0] += 1
                return ff.FakeBoundingBox3D((0, 0, 0), (1, 1, 1))

        fake_records = [
            {"body": _LiveBody(static_bb_reads), "top": "Frame:1", "comp": "Frame", "bbox": (0, 0, 0, 1, 1, 1)},
            {"body": _LiveBody(moving_bb_reads), "top": "Arm:1", "comp": "Arm", "bbox": (0, 0, 0, 1, 1, 1)},
        ]
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_frame, occ_mount, occ_arm]),
            bRepBodies=ff.FakeCollection(),
            joints=ff.FakeCollection([j_rigid, j_rev]),
            asBuiltJoints=ff.FakeCollection(),
            rigidGroups=ff.FakeCollection(),
        )
        des = types.SimpleNamespace(rootComponent=root, timeline=ff.FakeTimeline())
        brief = {
            "clearances": [
                {"a": "Frame:1", "b": "Mount:1", "min_mm": 0.5},  # static <-> static (run ONCE at pose 0!)
                {"a": "Frame:1", "b": "Arm:1", "min_mm": 0.5},    # static <-> moving (run every pose!)
            ]
        }
        seen_clr_pairs = []
        seen_body_recs = []

        def _fake_eval_clr(r, b, resolved_pairs=None):
            seen_clr_pairs.append([f"{s['a']}<->{s['b']}" for s in b.get("clearances", [])])
            return ([{"a": s["a"], "b": s["b"], "measured_mm": 1.0, "status": "PASS"} for s in b.get("clearances", [])], [])

        def _fake_check_int(d, *, focus_tops=None, body_records=None, **kw):
            seen_body_recs.append(body_records)
            return {"interferences": [], "fastener_crash_interferences": []}

        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "load_brief", return_value=brief), \
             mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]), \
             mock.patch.object(audit_design, "_collect_all_solids", return_value=fake_records) as m_collect, \
             mock.patch.object(audit_design, "_resolve_entity_by_name", return_value=None), \
             mock.patch.object(audit_design, "_evaluate_brief_clearances", side_effect=_fake_eval_clr), \
             mock.patch.object(audit_design, "check_interferences", side_effect=_fake_check_int):
            sw = cad_sdk.run_kinematic_sweep(des)

        self.assertEqual(sw["status"], "PASS")
        m_collect.assert_called_once()
        self.assertEqual(static_bb_reads[0], 0)   # Static body bbox NEVER re-read in pose loop!
        self.assertEqual(moving_bb_reads[0], 5)   # Moving body bbox refreshed once per pose!
        self.assertTrue(all(br is fake_records for br in seen_body_recs))
        # Static clearance evaluated ONCE (pose 0); moving clearance evaluated all 5 poses!
        flat_clrs = [c for batch in seen_clr_pairs for c in batch]
        self.assertEqual(flat_clrs.count("Frame:1<->Mount:1"), 1)
        self.assertEqual(flat_clrs.count("Frame:1<->Arm:1"), 5)

    def test_compile_part_coalesces_coplanar_ops_isolates_viewport_and_purges_on_replace(self):
        import cad_compiler
        import shape2d

        # 1. Coplanar adjacent cuts coalesce into 1 op; distinct depths stay separate
        ops = [
            {"op": "extrude", "name": "CUT_L", "operation": "cut", "face_normal": (0, 0, 1), "distance": "3 mm", "shape": shape2d.Rect(-10, 0, 5, 5)},
            {"op": "extrude", "name": "CUT_R", "operation": "cut", "face_normal": (0, 0, 1), "distance": "3 mm", "shape": shape2d.Rect(10, 0, 5, 5)},
            {"op": "extrude", "name": "CUT_Deep", "operation": "cut", "face_normal": (0, 0, 1), "distance": "8 mm", "shape": shape2d.Rect(0, 0, 4, 4)},
        ]
        merged = cad_compiler._coalesce_coplanar_extrude_ops(ops)
        self.assertEqual(len(merged), 2)
        self.assertTrue(merged[0]["shape"].contains(-10, 0))
        self.assertTrue(merged[0]["shape"].contains(10, 0))

        # 2. compile_part(replace=True, isolate_viewport=True) purges, hides sibling during ops, and restores in finally
        sib = types.SimpleNamespace(name="Linkage:1", isLightBulbOn=True, component=types.SimpleNamespace(name="Linkage", entityToken="t_sib"))
        new_comp = types.SimpleNamespace(name="Plate", entityToken="t_new", bRepBodies=ff.FakeCollection())
        new_occ = types.SimpleNamespace(name="Plate:1", isLightBulbOn=True, component=new_comp)
        tl = ff.FakeTimeline()
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([sib]),
            parentDesign=types.SimpleNamespace(timeline=tl, rootComponent=None),
        )
        root.parentDesign.rootComponent = root

        observed = {}

        def _op_fn(comp, ctx):
            observed["sib_visible_during_op"] = sib.isLightBulbOn
            tl.push_item("EXT_Base")
            return "ok"

        with mock.patch.object(cad_sdk, "purge_part", return_value={"purged": True}) as m_purge, \
             mock.patch.object(cad_sdk, "create_component", return_value=new_occ), \
             mock.patch.object(cad_sdk, "safe_group_timeline", return_value=types.SimpleNamespace(name="Plate")):
            res = cad_compiler.compile_part(
                root,
                {"name": "Plate", "ops": [{"name": "EXT_Base", "fn": _op_fn}]},
                verify=False,
                replace=True,
                isolate_viewport=True,
            )
        self.assertEqual(res["verdict"], "PASS")
        m_purge.assert_called_once()
        self.assertFalse(observed["sib_visible_during_op"])
        self.assertTrue(sib.isLightBulbOn)  # unconditionally restored!

    def test_wave2_compile_part_mirror_revolve_group_error_and_purge_boundary(self):
        """Wave-2: string plane shortcuts, declarative mirror op, group_error fails verdict, and purge_part boundary safety."""
        import cad_compiler
        import shape2d as s2d

        # 1. Coalescing preserves mirror-referenced op names & records aliases on merged ops
        ops = [
            {"op": "extrude", "name": "EX_Rib", "plane": "xy", "operation": "join", "distance": "5 mm", "shape": s2d.Rect(0, 0, 10, 5)},
            {"op": "extrude", "name": "EX_TabA", "plane": "xy", "operation": "join", "distance": "5 mm", "shape": s2d.Rect(20, 0, 4, 4)},
            {"op": "extrude", "name": "EX_TabB", "plane": "xy", "operation": "join", "distance": "5 mm", "shape": s2d.Rect(30, 0, 4, 4)},
            {"op": "mirror", "name": "MIR_Rib", "features": ["EX_Rib"], "plane": "yz"},
        ]
        merged = cad_compiler._coalesce_coplanar_extrude_ops(ops)
        # EX_Rib is referenced by mirror -> NOT coalesced with EX_TabA; EX_TabA + EX_TabB ARE coalesced!
        self.assertEqual(len(merged), 3)
        self.assertEqual(merged[0]["name"], "EX_Rib")
        self.assertEqual(merged[1]["_aliases"], ["EX_TabB"])

        # 2. compile_part fails when safe_group_timeline raises (C3 fail-closed)
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials([]))
        comp = types.SimpleNamespace(
            name="Cover", parentDesign=des, bRepBodies=ff.FakeCollection([]),
            xYConstructionPlane="PL_XY", xZConstructionPlane="PL_XZ", yZConstructionPlane="PL_YZ",
        )
        occ = types.SimpleNamespace(name="Cover:1", component=comp, isLightBulbOn=True)
        root = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection([occ]))

        def _op_two(c, ctx):
            tl.push_item("SK_1")
            tl.push_item("EX_1")
            return "f1"

        with mock.patch.object(cad_sdk, "create_component", return_value=occ), \
             mock.patch.object(cad_sdk, "mirror_features", return_value="mir1") as m_mir, \
             mock.patch.object(cad_sdk, "safe_group_timeline", side_effect=RuntimeError("group overlap")):
            res = cad_compiler.compile_part(
                root,
                {"name": "Cover", "ops": [
                    {"name": "EX_1", "fn": _op_two},
                    {"op": "mirror", "name": "MIR_1", "features": ["EX_1"], "plane": "yz"},
                ]},
                verify=False,
            )
        m_mir.assert_called_once_with(comp, ["f1"], "PL_YZ", name="MIR_1")
        self.assertEqual(res["verdict"], "FAIL")
        self.assertIn("group overlap", res["group_error"])

        # 3. purge_part uses boundary matching ("Handle" must NOT delete "Handle Bar" orphan) + deletes dangling joint
        deleted = []
        occ_h = types.SimpleNamespace(
            name="Handle:1", entityToken="occ_h",
            component=types.SimpleNamespace(name="Handle", entityToken="comp_h"),
            deleteMe=lambda: deleted.append("occ:Handle"),
        )
        occ_hb = types.SimpleNamespace(
            name="Handle Bar:1", entityToken="occ_hb",
            component=types.SimpleNamespace(name="Handle Bar", entityToken="comp_hb"),
            deleteMe=lambda: deleted.append("occ:Handle Bar"),
        )
        jt_h = types.SimpleNamespace(
            name="J_Handle", occurrenceOne=occ_h, occurrenceTwo=None,
            deleteMe=lambda: deleted.append("joint:J_Handle"),
        )
        it_hb = types.SimpleNamespace(
            name="CUT_Handle Bar_Slot", isGroup=False, healthState=2, parentGroup=None,
            entity=types.SimpleNamespace(parentComponent=occ_hb.component, deleteMe=lambda: deleted.append("orphan:HB")),
        )
        it_h = types.SimpleNamespace(
            name="CUT_Handle_Slot", isGroup=False, healthState=2, parentGroup=None,
            entity=types.SimpleNamespace(parentComponent=None, deleteMe=lambda: deleted.append("orphan:H")),
        )
        tl_p = types.SimpleNamespace(count=2, item=lambda i: [it_hb, it_h][i], timelineGroups=ff.FakeCollection([]))
        root_p = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_h, occ_hb]),
            joints=ff.FakeCollection([jt_h]),
            asBuiltJoints=ff.FakeCollection([]),
        )
        des_p = types.SimpleNamespace(rootComponent=root_p, timeline=tl_p)
        with mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]):
            pres = cad_sdk.purge_part(des_p, "Handle")
        self.assertTrue(pres["purged"])
        self.assertIn("joint:J_Handle", deleted)
        self.assertIn("orphan:H", deleted)
        self.assertIn("occ:Handle", deleted)
        self.assertNotIn("orphan:HB", deleted)
        self.assertNotIn("occ:Handle Bar", deleted)


if __name__ == "__main__":
    unittest.main()

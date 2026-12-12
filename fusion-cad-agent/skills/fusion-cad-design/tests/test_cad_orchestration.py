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
import re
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
        doc_mats = ff.FakeDocumentMaterials([ff.FakeMaterial("Custom_PA12_CF", 1210.0)])
        lib_mats = [ff.FakeMaterial("Nylon 6/6", 1140.0), ff.FakeMaterial("Aluminum 6061", 2700.0)]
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

    def test_full_signoff_bundle_rejects_retired_parity_packet_and_supports_greenfield(self):
        des = types.SimpleNamespace(rootComponent=types.SimpleNamespace())
        fp = {"doc": "Clean", "custom_body_count": 1}
        fake_audit = {
            "verdict": "PASS", "fail_reasons": [], "failures": [], "clean_fingerprint": fp,
            "counts": {}, "clearance_checks": [], "dfm_findings": [],
            "verified_hardware_fits_count": 0, "suspicious_fit_candidates": [],
            "brief_material_mismatches": [], "coaxial_alignment": {}, "custom_materials_mass": [],
        }
        seen_section = []
        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "sheet.jpg")
            json_p = os.path.join(td, "signoff.json")
            with (
                mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}),
                mock.patch.object(audit_design, "audit", return_value=fake_audit),
                mock.patch.object(cad_sdk, "auto_section_plane", side_effect=AssertionError("must not auto-pick when False")),
                mock.patch.object(
                    cad_sdk, "capture_composite_sheet",
                    side_effect=lambda *a, **kw: (seen_section.append(kw.get("section_plane")) or sheet_p),
                ),
            ):
                res = cad_sdk.full_signoff_bundle(
                    des, sheet_path=sheet_p, json_path=json_p, section_plane=False,
                )
            self.assertEqual(seen_section, [None])
            self.assertEqual(res["verdict"], "PASS")

            import cad_parity as cp_mod
            pkt_p = os.path.join(td, "spec_packet.json")
            with open(pkt_p, "w", encoding="utf-8") as fh:
                json.dump({}, fh)
            with (
                mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}),
                mock.patch.object(audit_design, "audit", return_value=fake_audit),
                mock.patch.object(cp_mod, "verify_cad_parity", return_value={"verdict": "FAIL", "layers": {"1_brep_xor_hausdorff": {"status": "FAIL"}}}),
                mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=sheet_p),
            ):
                res_fail = cad_sdk.full_signoff_bundle(
                    des, sheet_path=sheet_p, json_path=json_p,
                    parity_packet_path=pkt_p, section_plane=False,
                )
            self.assertEqual(res_fail["verdict"], "FAIL")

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


class TestCricketV4ToolchainOverhaul(unittest.TestCase):
    """TDD regression suite for Cricket Prototype V4 overhaul items 1-4."""

    def test_rehydrate_cots_real_spec_packet_schema_dedup_viewport_and_fallback(self):
        """Item 1: real spec_packet schema (`linked`+flat `data_file_id`), cloud dedup via `addExistingComponent` with pose compensation, fallback, and viewport suppression."""
        def _mat_mul(a, b):
            out = [0.0] * 16
            for r in range(4):
                for c in range(4):
                    out[r * 4 + c] = sum(a[r * 4 + k] * b[k * 4 + c] for k in range(4))
            return out

        class _DedupOcc:
            def __init__(self, name, arr, comp, *, is_ref=True, deleted_log=None):
                self.name = name
                self.transform2 = ff.FakeMatrix3D(arr)
                self.component = comp
                self.isReferencedComponent = is_ref
                self.isLightBulbOn = True
                self.childOccurrences = ff.FakeCollection()
                self._deleted_log = deleted_log

            def deleteMe(self):
                if self._deleted_log is not None:
                    self._deleted_log.append(self.name)
                return True

        # Pre-existing occurrences: one visible (should be suppressed during insert & restored), one already hidden (must stay hidden)
        vis_existing = types.SimpleNamespace(name="Chassis:1", isLightBulbOn=True, entityToken="tok_chassis")
        hid_existing = types.SimpleNamespace(name="HiddenRef:1", isLightBulbOn=False, entityToken="tok_hidden")
        vis_seen_during_insert = []
        add_by_insert_calls = []
        add_existing_calls = []
        deleted_trials = []

        # Mode per component name: "compose_left" (Fusion composes T1 * M), "non_ref" (returns isReferencedComponent=False), "raise"
        existing_behavior = {"M3_SHCS": "compose_left", "M2_SHCS": "non_ref", "M16_SHCS": "raise"}
        first_pose_by_comp = {}
        occ_list = [vis_existing, hid_existing]

        class _DedupOccs:
            @property
            def count(self):
                return len(occ_list)

            def item(self, i):
                return occ_list[i]

            def addByInsert(self, df, mat, linked):
                vis_seen_during_insert.append((vis_existing.isLightBulbOn, hid_existing.isLightBulbOn))
                arr = mat.asArray()
                cname = df["name"]
                add_by_insert_calls.append((df["id"], cname, list(arr), linked))
                comp = types.SimpleNamespace(name=cname, entityToken=f"comp_{cname}")
                occ = _DedupOcc(f"{cname}:{len(add_by_insert_calls)}", arr, comp, is_ref=True, deleted_log=deleted_trials)
                first_pose_by_comp.setdefault(cname, list(arr))
                occ_list.append(occ)
                return occ

            def addExistingComponent(self, comp, mat):
                vis_seen_during_insert.append((vis_existing.isLightBulbOn, hid_existing.isLightBulbOn))
                arr = mat.asArray()
                add_existing_calls.append((comp.name, list(arr)))
                beh = existing_behavior.get(comp.name, "direct")
                if beh == "raise":
                    raise RuntimeError("Fusion addExistingComponent unsupported for this external file")
                if beh == "non_ref":
                    occ = _DedupOcc(f"{comp.name}:bad_nonref", arr, comp, is_ref=False, deleted_log=deleted_trials)
                    return occ
                if beh == "compose_left":
                    # Simulate Fusion composing first occurrence transform T1 * M!
                    actual = _mat_mul(first_pose_by_comp[comp.name], arr)
                    occ = _DedupOcc(f"{comp.name}:inst_{len(add_existing_calls)}", actual, comp, is_ref=True, deleted_log=deleted_trials)
                    occ_list.append(occ)
                    return occ
                occ = _DedupOcc(f"{comp.name}:inst_{len(add_existing_calls)}", arr, comp, is_ref=True, deleted_log=deleted_trials)
                occ_list.append(occ)
                return occ

        doc = types.SimpleNamespace(dataFile=object(), name="Cricket Clean")
        des = types.SimpleNamespace(parentDocument=doc)
        parent_comp = types.SimpleNamespace(parentDesign=des, occurrences=_DedupOccs())

        # Exact real spec_packet.json schema: `linked` (not `is_linked`) + flat `data_file_id`/`data_file_name` (not nested `data_file`)
        # Rotated 90 deg around Y at (10, 20, 30) mm for #1, and distinct rigid transforms for #2, #3, #4
        t_m3_1 = [0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 2.0, -1.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 1.0]
        t_m3_2 = [0.0, 0.0, -1.0, -1.0, 0.0, 1.0, 0.0, 2.0, 1.0, 0.0, 0.0, -3.0, 0.0, 0.0, 0.0, 1.0]
        t_m3_3 = [1.0, 0.0, 0.0, 4.0, 0.0, 0.0, -1.0, -2.0, 0.0, 1.0, 0.0, 1.5, 0.0, 0.0, 0.0, 1.0]
        t_m3_4 = [-1.0, 0.0, 0.0, -4.0, 0.0, 1.0, 0.0, 0.5, 0.0, 0.0, -1.0, -1.5, 0.0, 0.0, 0.0, 1.0]
        ident = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        shift_x = [1.0, 0.0, 0.0, 2.5, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        manifest = [
            {"occurrence": "M3_SHCS:1", "component": "M3_SHCS", "linked": True, "data_file_id": "urn:m3", "data_file_name": "M3_SHCS", "transform2_cm": t_m3_1, "is_visible": True},
            {"occurrence": "M3_SHCS:2", "component": "M3_SHCS", "linked": True, "data_file_id": "urn:m3", "data_file_name": "M3_SHCS", "transform2_cm": t_m3_2, "is_visible": True},
            {"occurrence": "M3_SHCS:3", "component": "M3_SHCS", "linked": True, "data_file_id": "urn:m3", "data_file_name": "M3_SHCS", "transform2_cm": t_m3_3, "is_visible": True},
            {"occurrence": "M3_SHCS:4", "component": "M3_SHCS", "linked": True, "data_file_id": "urn:m3", "data_file_name": "M3_SHCS", "transform2_cm": t_m3_4, "is_visible": True},
            # Legacy nested schema mixed in: non_ref triggers deleteMe + fallback to addByInsert
            {"occurrence": "M2_SHCS:1", "component": "M2_SHCS", "is_linked": True, "data_file": {"data_file_id": "urn:m2", "name": "M2_SHCS"}, "transform2_cm": ident, "is_visible": True},
            {"occurrence": "M2_SHCS:2", "component": "M2_SHCS", "is_linked": True, "data_file": {"data_file_id": "urn:m2", "name": "M2_SHCS"}, "transform2_cm": shift_x, "is_visible": True},
            # addExistingComponent raises -> clean fallback to addByInsert
            {"occurrence": "M16_SHCS:1", "component": "M16_SHCS", "linked": True, "data_file_id": "urn:m16", "data_file_name": "M16_SHCS", "transform2_cm": ident, "is_visible": True},
            {"occurrence": "M16_SHCS:2", "component": "M16_SHCS", "linked": True, "data_file_id": "urn:m16", "data_file_name": "M16_SHCS", "transform2_cm": shift_x, "is_visible": True},
        ]

        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            res = cad_sdk.rehydrate_cots_manifest(
                parent_comp,
                manifest,
                resolve_data_file=lambda info: {"id": info["data_file_id"], "name": info["name"]},
            )

        self.assertEqual(res["inserted_count"], 8)
        self.assertEqual(res["unlinked_local_count"], 0)
        # M3_SHCS had 4 occurrences -> addByInsert called STRICTLY ONCE for urn:m3!
        m3_inserts = [c for c in add_by_insert_calls if c[0] == "urn:m3"]
        self.assertEqual(len(m3_inserts), 1)
        # M2_SHCS:2 failed isReferencedComponent check -> trial deleted & fell back to addByInsert!
        self.assertIn("M2_SHCS:bad_nonref", deleted_trials)
        m2_inserts = [c for c in add_by_insert_calls if c[0] == "urn:m2"]
        self.assertEqual(len(m2_inserts), 2)
        # M16_SHCS:2 raised in addExistingComponent -> fell back to addByInsert!
        m16_inserts = [c for c in add_by_insert_calls if c[0] == "urn:m16"]
        self.assertEqual(len(m16_inserts), 2)
        # Every single inserted occurrence met <= 0.01 mm / 0.01 deg pose parity!
        for item in res["inserted"]:
            self.assertLessEqual(item["pose_err_mm"], 0.01)
            self.assertLessEqual(item["pose_err_deg"], 0.01)
        # Viewport suppression: vis_existing was hidden during all insertions & restored to True afterwards; hid_existing stayed False!
        self.assertTrue(vis_seen_during_insert)
        self.assertTrue(all(v is False and h is False for v, h in vis_seen_during_insert))
        self.assertTrue(vis_existing.isLightBulbOn)
        self.assertFalse(hid_existing.isLightBulbOn)

        # Also validate parsing against real Cricket Prototype V4 spec_packet.json if present on disk
        real_pkt_path = "/tmp/cricket_v4_parity_baseline/spec_packet.json"
        if os.path.exists(real_pkt_path):
            with open(real_pkt_path, encoding="utf-8") as fh:
                real_pkt = json.load(fh)
            real_cots = real_pkt.get("cots_manifest", [])
            linked_real = [e for e in real_cots if e.get("linked") and e.get("is_visible", True)]
            unique_ids = {e["data_file_id"] for e in linked_real if e.get("data_file_id")}
            real_inserts = []

            class _FastOccs:
                def addByInsert(self, df, mat, linked):
                    real_inserts.append(df["id"])
                    comp = types.SimpleNamespace(name=df["name"])
                    return _DedupOcc(f"{df['name']}:1", mat.asArray(), comp, is_ref=True)

                def addExistingComponent(self, comp, mat):
                    return _DedupOcc(f"{comp.name}:n", mat.asArray(), comp, is_ref=True)

            p_real = types.SimpleNamespace(parentDesign=des, occurrences=_FastOccs())
            with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
                r_real = cad_sdk.rehydrate_cots_manifest(
                    p_real,
                    real_cots,
                    resolve_data_file=lambda info: {"id": info.get("data_file_id"), "name": info.get("name")},
                )
            self.assertEqual(r_real["inserted_count"], len(linked_real))
            self.assertEqual(len(real_inserts), len(unique_ids))

    def test_cleanup_transient_pin_items_on_rerig(self):
        """Item 1: stale ungrouped Pin/Unpin items cleaned automatically without ungrounding active pins or deleting user features."""
        deleted = []
        occ_ungrounded = types.SimpleNamespace(name="Bottom:1", isGrounded=False, objectType="adsk::fusion::Occurrence")
        occ_grounded = types.SimpleNamespace(name="Frame:1", isGrounded=True, objectType="adsk::fusion::Occurrence")

        class _TlItem:
            def __init__(self, name, *, entity=None, parent_group=None, use_delete_object=True):
                self.name = name
                self.entity = entity
                self.isGroup = False
                self.parentGroup = parent_group
                self._use_do = use_delete_object

            def deleteObject(self):
                if not self._use_do:
                    raise AttributeError("no deleteObject")
                deleted.append(self.name)
                items.remove(self)
                return True

            def deleteMe(self):
                deleted.append(self.name)
                items.remove(self)
                return True

        items = [
            _TlItem("Pin1", entity=occ_ungrounded),          # stale inactive Pin -> DELETE
            _TlItem("Unpin1", entity=occ_ungrounded),        # stale Unpin -> DELETE
            _TlItem("Pin2", entity=None),                    # orphan Pin -> DELETE
            _TlItem("Pin3", entity=occ_grounded),            # active Pin on grounded occ -> KEEP
            _TlItem("Pin_Clevis_Boss", entity=None),         # user feature -> KEEP
            _TlItem("Unpin2", entity=occ_ungrounded, parent_group="Grp"),  # grouped -> KEEP
        ]
        tl = types.SimpleNamespace(count=property(lambda self: len(items)))

        class _Tl:
            @property
            def count(self):
                return len(items)

            def item(self, i):
                return items[i]

        des = types.SimpleNamespace(timeline=_Tl())
        removed = cad_sdk.cleanup_transient_pin_items(des)
        self.assertEqual(set(removed), {"Pin1", "Unpin1", "Pin2"})
        self.assertEqual([it.name for it in items], ["Pin3", "Pin_Clevis_Boss", "Unpin2"])

        # Also verify rig_joints_from_packet cleans stale Pin/Unpin items automatically before rigging!
        items.append(_TlItem("Unpin9", entity=occ_ungrounded))
        root_rig = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection(), allOccurrences=ff.FakeCollection())
        cc.rig_joints_from_packet(root_rig, {"kinematic_joints": []}, group_name="")
        self.assertNotIn("Unpin9", [it.name for it in items])

    def test_precollect_signoff_solids_keepouts_and_tile_size_320(self):
        """Item 2: `_precollect_signoff_solids` collects visible & hidden keep-outs via `is_keepout_entity`, excludes them from physical solids, and `full_signoff_bundle` defaults to `tile_size=320`."""
        import inspect

        sig = inspect.signature(cad_sdk.full_signoff_bundle)
        self.assertEqual(sig.parameters["tile_size"].default, 320)

        b_phys = types.SimpleNamespace(
            name="Top (1)", isSolid=True, isVisible=True, volume=50.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 5)),
            material=types.SimpleNamespace(name="PA6-CF"),
        )
        b_cutaway = types.SimpleNamespace(
            name="USB C CUTAWAY", isSolid=True, isVisible=True, volume=5.0,
            boundingBox=ff.FakeBoundingBox3D((1, 1, 1), (2, 2, 2)),
            material=types.SimpleNamespace(name="Air"),
        )
        b_hidden_nogo = types.SimpleNamespace(
            name="NO GO FOV", isSolid=True, isVisible=False, volume=8.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, -5), (2, 2, -1)),
            material=types.SimpleNamespace(name="Air"),
        )
        b_ref = types.SimpleNamespace(
            name="REF_Envelope", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (10, 10, 10)),
            material=types.SimpleNamespace(name="Air"),
        )
        occ_top = types.SimpleNamespace(
            name="Top (1):1", fullPathName="Top (1):1", isLightBulbOn=True, isVisible=True,
            isReferencedComponent=False,
            component=types.SimpleNamespace(name="Top (1)", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([b_phys, b_ref]),
            childOccurrences=ff.FakeCollection(),
            transform2=ff.FakeMatrix3D(),
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 5)),
        )
        occ_hidden_child = types.SimpleNamespace(
            name="FOV_Zone:1", fullPathName="Lidar:1+FOV_Zone:1", isLightBulbOn=False, isVisible=False,
            isReferencedComponent=False,
            component=types.SimpleNamespace(name="FOV_Zone", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([b_hidden_nogo]),
            childOccurrences=ff.FakeCollection(),
            transform2=ff.FakeMatrix3D(),
            boundingBox=ff.FakeBoundingBox3D((0, 0, -5), (2, 2, -1)),
        )
        occ_pcb = types.SimpleNamespace(
            name="SCOUT_PCB:1", fullPathName="SCOUT_PCB:1", isLightBulbOn=True, isVisible=True,
            isReferencedComponent=True,
            component=types.SimpleNamespace(name="SCOUT_PCB", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([b_cutaway]),
            childOccurrences=ff.FakeCollection([occ_hidden_child]),
            transform2=ff.FakeMatrix3D(),
            boundingBox=ff.FakeBoundingBox3D((0, 0, -5), (3, 3, 3)),
        )
        root = types.SimpleNamespace(
            name="Root",
            bRepBodies=ff.FakeCollection(),
            occurrences=ff.FakeCollection([occ_top, occ_pcb]),
        )
        des = types.SimpleNamespace(rootComponent=root, parentDocument=types.SimpleNamespace(documentReferences=ff.FakeCollection()))

        pre = cad_sdk._precollect_signoff_solids(des, include_parity=False)
        self.assertIn("keepout_records", pre)
        ko_paths = {k["path"] for k in pre["keepout_records"]}
        self.assertEqual(ko_paths, {"SCOUT_PCB:1/USB C CUTAWAY", "Lidar:1+FOV_Zone:1/NO GO FOV"})
        # Physical body_records must ONLY contain Top (1), NOT the CUTAWAY/NO GO/REF bodies!
        phys_paths = [r["path"] for r in pre["body_records"]]
        self.assertEqual(phys_paths, ["Top (1):1/Top (1)"])

    def test_rigid_group_consolidation_with_minimal_as_built_joints(self):
        """Item 3: `mode='rigid_group'` collapses non-jointed occurrences into 1 `root.rigidGroups.add(col, False)` while keeping `AsBuiltJoint`s for subassemblies with `has_internal_joints == True`."""
        tl = ff.FakeTimeline()
        rg_calls = []
        abj_calls = []

        class _FakeRigidGroups:
            def __init__(self):
                self._items = []

            @property
            def count(self):
                return len(self._items)

            def add(self, col, include_children):
                members = [col.item(i) for i in range(col.count)]
                rg = types.SimpleNamespace(
                    name="RigidGroup1",
                    healthState=0,
                    occurrences=col,
                    isIncludeChildren=include_children,
                )
                rg_calls.append((members, include_children))
                self._items.append(rg)
                tl.push_item("RigidGroup1")
                return rg

        def _mk_occ(name, bb_cm, *, is_ref=False, internal_joints=0):
            comp = types.SimpleNamespace(
                name=name.split(":")[0],
                attributes=ff.FakeAttributes(),
                joints=ff.FakeCollection([object()] * internal_joints),
                asBuiltJoints=ff.FakeCollection(),
                rigidGroups=ff.FakeCollection(),
            )
            return types.SimpleNamespace(
                name=name,
                entityToken=f"tok_{name}",
                component=comp,
                isVisible=True,
                isLightBulbOn=True,
                isReferencedComponent=is_ref,
                assemblyContext=None,
                childOccurrences=ff.FakeCollection(),
                boundingBox=ff.FakeBoundingBox3D(bb_cm[:3], bb_cm[3:]),
            )

        host_bot = _mk_occ("Bottom (1):1", (-5, -5, -5, 5, 0, 5), is_ref=False)
        host_top = _mk_occ("Top (1):1", (-5, 0, -5, 5, 5, 5), is_ref=False)
        screw_1 = _mk_occ("M3x12:1", (-4, -1, -4, -3, 1, -3), is_ref=True)
        screw_2 = _mk_occ("M3x12:2", (3, -1, 3, 4, 1, 4), is_ref=True)
        pcb = _mk_occ("SCOUT_PCB:1", (-2, 1, -2, 2, 4, 2), is_ref=True)
        linkage_l = _mk_occ("Linkage_L:1", (-10, -4, -4, -5, 4, 4), is_ref=True, internal_joints=3)
        linkage_r = _mk_occ("Linkage_R:1", (5, -4, -4, 10, 4, 4), is_ref=True, internal_joints=3)

        des = types.SimpleNamespace(timeline=tl)
        root = types.SimpleNamespace(
            parentDesign=des,
            occurrences=ff.FakeCollection([host_bot, host_top, screw_1, screw_2, pcb, linkage_l, linkage_r]),
            rigidGroups=_FakeRigidGroups(),
        )

        def _fake_abj(r, o1, o2, motion, name, **kw):
            abj_calls.append((o1.name, o2.name, motion, name))
            tl.push_item(name)
            return types.SimpleNamespace(name=name, healthState=0)

        with ff.patch_adsk([cad_sdk, cc], ff.build_fake_adsk()), \
             mock.patch.object(cad_sdk, "add_as_built_joint", side_effect=_fake_abj), \
             self.assertWarns(UserWarning):
            res = cc.anchor_rehydrated_cots(
                root,
                [screw_1, screw_2, pcb, linkage_l, linkage_r],
                host_map={
                    "M3x12:1": "Bottom (1):1",
                    "M3x12:2": "Bottom (1):1",
                    "SCOUT_PCB:1": "Top (1):1",
                    "Linkage_L:1": "Bottom (1):1",
                    "Linkage_R:1": "Bottom (1):1",
                },
                mode="rigid_group",
                group_name="Assembly Joints",
            )

        # Strictly ONE RigidGroup with include_children=False containing hosts + non-jointed COTS only!
        self.assertEqual(len(rg_calls), 1)
        rg_members, inc_children = rg_calls[0]
        self.assertFalse(inc_children)
        rg_names = {o.name for o in rg_members}
        self.assertEqual(rg_names, {"Bottom (1):1", "Top (1):1", "M3x12:1", "M3x12:2", "SCOUT_PCB:1"})
        self.assertNotIn("Linkage_L:1", rg_names)
        self.assertNotIn("Linkage_R:1", rg_names)
        # Minimal AsBuiltJoints ONLY for the 2 internally-jointed linkage subassemblies!
        self.assertEqual(len(abj_calls), 2)
        self.assertEqual({c[0] for c in abj_calls}, {"Linkage_L:1", "Linkage_R:1"})
        self.assertEqual(res["anchored_count"], 5)
        self.assertEqual(res["rigid_group_count"], 1)
        self.assertEqual(res["as_built_joint_count"], 2)

    def test_compile_part_atomic_rollback_skips_assign_material_and_swig_proxy_isolation(self):
        """Item 4: `atomic_part=True` rollback skips `assign_material`, SWIG proxy wrappers with same `entityToken` stay visible, and `compile_parts` isolates once at batch level."""
        # 1. atomic_part=True rollback must NOT call assign_material on rolled-back component!
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())
        comp = types.SimpleNamespace(name="Shroud", parentDesign=des, bRepBodies=ff.FakeCollection())
        occ = types.SimpleNamespace(name="Shroud:1", entityToken="tok_shroud", isLightBulbOn=True, component=comp)
        root = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection())

        def _op_ok(c, ctx):
            tl.push_item("EX_1")
            return "ok"

        def _op_boom(c, ctx):
            tl.push_item("BAD_2")
            raise RuntimeError("kernel_fail")

        with mock.patch.object(cad_sdk, "create_component", return_value=occ), \
             mock.patch.object(cad_sdk, "assign_material") as m_mat:
            res = cc.compile_part(
                root,
                {"name": "Shroud", "material": "PA6-CF", "ops": [{"name": "Base", "fn": _op_ok}, {"name": "Fail", "fn": _op_boom}]},
                verify=False,
                atomic_part=True,
            )
        self.assertEqual(res["verdict"], "FAIL")
        self.assertIsNone(res["material"])
        m_mat.assert_not_called()

        # 2. SWIG proxy identity bug: root.occurrences.item(i) returns DISTINCT Python wrappers with same entityToken!
        shared_bulb = {"tok_active": True, "tok_sib": True}

        class _SwigProxyOcc:
            def __init__(self, name, tok, comp_obj):
                self.name = name
                self.entityToken = tok
                self.component = comp_obj

            @property
            def isLightBulbOn(self):
                return shared_bulb[self.entityToken]

            @isLightBulbOn.setter
            def isLightBulbOn(self, v):
                shared_bulb[self.entityToken] = bool(v)

        class _SwigOccs:
            @property
            def count(self):
                return 2

            def item(self, i):
                # Fresh Python object every call, mimicking Fusion SWIG bindings!
                if i == 0:
                    return _SwigProxyOcc("ActivePart:1", "tok_active", comp_a)
                return _SwigProxyOcc("Sibling:1", "tok_sib", comp_s)

        tl2 = ff.FakeTimeline()
        des2 = types.SimpleNamespace(timeline=tl2)
        comp_a = types.SimpleNamespace(name="ActivePart", parentDesign=des2, bRepBodies=ff.FakeCollection())
        comp_s = types.SimpleNamespace(name="Sibling", parentDesign=des2, bRepBodies=ff.FakeCollection())
        occ_a = _SwigProxyOcc("ActivePart:1", "tok_active", comp_a)
        root2 = types.SimpleNamespace(parentDesign=des2, occurrences=_SwigOccs())

        seen_vis = {}

        def _check_vis(c, ctx):
            seen_vis["active"] = shared_bulb["tok_active"]
            seen_vis["sib"] = shared_bulb["tok_sib"]
            tl2.push_item("EX_A")
            return "ok"

        with mock.patch.object(cad_sdk, "create_component", return_value=occ_a):
            res2 = cc.compile_part(
                root2,
                {"name": "ActivePart", "ops": [{"name": "Check", "fn": _check_vis}]},
                verify=False,
                isolate_viewport=True,
            )
        self.assertEqual(res2["verdict"], "PASS")
        self.assertTrue(seen_vis["active"])   # Active part stayed VISIBLE despite distinct SWIG wrapper!
        self.assertFalse(seen_vis["sib"])     # Sibling was hidden during compile
        self.assertTrue(shared_bulb["tok_sib"])  # Sibling restored in finally

    def test_compile_part_fixed_ops_and_sdk_extensions(self):
        """Item 4: circular_pattern, revolve, shell, pocket, direction strings, tuple feature refs, hole tip_angle/flat_bottom/points_3d_mm/near_pt_mm, loft start_offset_expr, multi-edge-set apply_chamfer + is_flipped."""
        fake_adsk = ff.build_fake_adsk()
        # Extend fake_adsk with ValueInput, ExtentDirections, HoleFeatureInput, ChamferFeatureInput2, RevolveFeatures, ExtrudeFeatures
        fake_adsk.core.ValueInput = types.SimpleNamespace(createByString=lambda s: ("VI", s))
        fake_adsk.fusion.ExtentDirections = types.SimpleNamespace(
            PositiveExtentDirection=0, NegativeExtentDirection=1, SymmetricExtentDirection=2
        )
        fake_adsk.fusion.FeatureOperations = types.SimpleNamespace(
            JoinFeatureOperation=0,
            CutFeatureOperation=1,
            IntersectFeatureOperation=2,
            NewBodyFeatureOperation=3,
            NewComponentFeatureOperation=4,
        )
        fake_adsk.fusion.ThroughAllExtentDefinition = types.SimpleNamespace(create=lambda: "THRU_ALL")
        fake_adsk.fusion.ToEntityExtentDefinition = types.SimpleNamespace(create=lambda face, ch: ("TO_ENT", face, ch))
        fake_adsk.fusion.DistanceExtentDefinition = types.SimpleNamespace(create=lambda vi: ("DIST", vi))

        # 1. Verify sdk.extrude_through_all, extrude_to_face, extrude_distance convert "pos"/"neg" -> ExtentDirections enum!
        ext_calls = []

        class _FakeExtInput:
            def setOneSideExtent(self, ext_def, direction, taper=None):
                ext_calls.append((ext_def, direction, taper))

            def setSymmetricExtent(self, dist, full, taper=None):
                ext_calls.append(("SYM", dist, full, taper))

        class _FakeExtFeats:
            def createInput(self, prof, op):
                return _FakeExtInput()

            def add(self, inp):
                return types.SimpleNamespace(name="EX", healthState=0)

        # Verify revolve_profile converts numeric angle to str
        rev_angles = []

        class _FakeRevInput:
            def setAngleExtent(self, is_sym, val_in):
                rev_angles.append(val_in)

        class _FakeRevFeats:
            def createInput(self, prof, axis, op):
                return _FakeRevInput()

            def add(self, inp):
                return types.SimpleNamespace(name="REV", healthState=0)

        # Verify HoleFeature tip_angle / flat_bottom ("180 deg")
        hole_inputs = []

        class _FakeHoleInput:
            def __init__(self, kind):
                self.kind = kind
                self.tipAngle = None
                self.isDefaultDirection = True
                self.participantBodies = None

            def setPositionBySketchPoints(self, pts):
                pass

            def setDistanceExtent(self, d):
                self.dist = d

            def setAllExtent(self, d):
                self.all_dir = d

        class _FakeHoleFeats:
            def createSimpleInput(self, dia):
                hi = _FakeHoleInput("simple")
                hole_inputs.append(hi)
                return hi

            def createCounterboreInput(self, dia, cb_dia, cb_depth):
                hi = _FakeHoleInput("cb")
                hole_inputs.append(hi)
                return hi

            def add(self, hi):
                # Shrink body volume on add so _verify_hole_cut passes
                if hi.participantBodies:
                    for b in hi.participantBodies:
                        b.volume -= 0.1
                return types.SimpleNamespace(name="HL", healthState=0, faces=ff.FakeCollection())

        # Verify multi-edge-set apply_chamfer + is_flipped
        chamfer_sets_log = []

        class _FakeChamferEdgeSets:
            def addEqualDistanceChamferEdgeSet(self, col, d, tc):
                chamfer_sets_log.append(("equal", col.count, d, tc))

            def addTwoDistancesChamferEdgeSet(self, col, d1, d2, flipped, tc):
                chamfer_sets_log.append(("two_dist", col.count, d1, d2, flipped, tc))

            def addDistanceAndAngleChamferEdgeSet(self, col, d, ang, flipped, tc):
                chamfer_sets_log.append(("dist_ang", col.count, d, ang, flipped, tc))

        class _FakeChamferFeats:
            def createInput2(self):
                return types.SimpleNamespace(chamferEdgeSets=_FakeChamferEdgeSets())

            def add(self, inp):
                return types.SimpleNamespace(name="CH", healthState=0)

        dummy_body = types.SimpleNamespace(name="Body1", isSolid=True, isVisible=True, volume=10.0)
        dummy_comp = types.SimpleNamespace(
            name="TestPart",
            parentDesign=types.SimpleNamespace(
                unitsManager=types.SimpleNamespace(evaluateExpression=lambda e, u: 6.0),
                attributes=ff.FakeAttributes(),
            ),
            features=types.SimpleNamespace(
                extrudeFeatures=_FakeExtFeats(),
                revolveFeatures=_FakeRevFeats(),
                holeFeatures=_FakeHoleFeats(),
                chamferFeatures=_FakeChamferFeats(),
            ),
        )

        with ff.patch_adsk([cad_sdk, cc], fake_adsk):
            cad_sdk.extrude_through_all(dummy_comp, "P", operation="cut", direction="neg")
            cad_sdk.extrude_to_face(dummy_comp, "P", "FACE_T", operation="join", direction="pos")
            cad_sdk.extrude_distance(dummy_comp, "P", "5 mm", operation="cut", direction="neg")
            cad_sdk.extrude_distance(dummy_comp, "P", "5 mm", operation="join", direction="pos")
            cad_sdk.revolve_profile(dummy_comp, "P", "AX", angle_expr=180)
            cad_sdk.add_simple_holes(dummy_comp, ["pt1"], "3 mm", depth_expr="5 mm", participant_bodies=[dummy_body], flat_bottom=True)
            cad_sdk.add_counterbored_holes(dummy_comp, ["pt1"], "3 mm", "6 mm", "3 mm", depth_expr="8 mm", participant_bodies=[dummy_body], tip_angle_expr="140 deg")
            cad_sdk.apply_chamfer(
                dummy_comp,
                edge_sets=[
                    {"edges": ["e1", "e2"], "dist": "1 mm"},
                    {"edges": ["e3"], "dist": "2 mm", "dist2": "4 mm", "is_flipped": True},
                    {"edges": ["e4"], "dist": "1.5 mm", "angle": "30 deg", "is_flipped": True, "tangent_chain": True},
                ],
                name="CH_Multi",
            )

        self.assertEqual([c[1] for c in ext_calls], [1, 0, 1, 0])
        self.assertEqual(rev_angles, [("VI", "180")])
        self.assertEqual(hole_inputs[0].tipAngle, ("VI", "180 deg"))
        self.assertEqual(hole_inputs[1].tipAngle, ("VI", "140 deg"))
        self.assertEqual(
            chamfer_sets_log,
            [
                ("equal", 2, ("VI", "1 mm"), False),
                ("two_dist", 1, ("VI", "2 mm"), ("VI", "4 mm"), True, False),
                ("dist_ang", 1, ("VI", "1.5 mm"), ("VI", "30 deg"), True, True),
            ],
        )

        # Verify add_hole_points_3d projects 3D model mm -> sketch 2D mm via modelToSketchSpace
        proj_received = []
        fake_sk_3d = types.SimpleNamespace(
            parentComponent=types.SimpleNamespace(parentDesign=dummy_comp.parentDesign),
            modelToSketchSpace=lambda p: ff.FakePoint3D(p.z, p.y, 0.0),
        )
        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "add_hole_points", side_effect=lambda sk, pts, design=None: proj_received.extend(pts) or ["P3D"]):
            res_pts3d = cad_sdk.add_hole_points_3d(fake_sk_3d, [(10.0, 20.0, 35.0), (-5.0, 12.5, -15.0)], design=dummy_comp.parentDesign)
        self.assertEqual(res_pts3d, ["P3D"])
        self.assertEqual(proj_received, [(35.0, 20.0), (-15.0, 12.5)])

        # 2. Verify cad_compiler ops dispatch to real SDK verbs + unpack pocket 3-tuple + flatten tuple refs + points_3d_mm + near_pt_mm + loft start_offset_expr + chamfer is_flipped/edge_sets!
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())
        b1 = types.SimpleNamespace(name="TestBody", isSolid=True, isVisible=True)
        comp = types.SimpleNamespace(
            name="Bracket", parentDesign=des, bRepBodies=ff.FakeCollection([b1]),
            xYConstructionPlane="PL_XY", xZConstructionPlane="PL_XZ", yZConstructionPlane="PL_YZ",
            xConstructionAxis="AX_X", yConstructionAxis="AX_Y", zConstructionAxis="AX_Z",
        )
        occ = types.SimpleNamespace(name="Bracket:1", entityToken="tok_br", isLightBulbOn=True, component=comp)
        root = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection([occ]))

        recorded_calls = {}

        def _fake_add_hole_points_3d(sk, pts3d, design=None):
            recorded_calls["pts3d"] = list(pts3d)
            return ["SP_3D"]

        def _fake_find_face(body, **kw):
            recorded_calls.setdefault("find_face_kw", []).append(kw)
            return "FACE_FOUND"

        def _fake_offset_plane(c, base_pl, off_expr, name=None):
            recorded_calls.setdefault("offset_planes", []).append((base_pl, off_expr, name))
            return f"OFF_PL({off_expr})"

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "find_planar_face", side_effect=_fake_find_face),
            mock.patch.object(cad_sdk, "sketch_on_face", side_effect=lambda c, pl, n: f"SK({pl})"),
            mock.patch.object(cad_sdk, "compose_sketch_profiles", side_effect=lambda sk, sh, design=None: f"PROF({sk})"),
            mock.patch.object(cad_sdk, "add_hole_points_3d", side_effect=_fake_add_hole_points_3d),
            mock.patch.object(cad_sdk, "finish_sketch"),
            mock.patch.object(cad_sdk, "add_tapped_holes", return_value=("HL_TAP", "TH_TAP")) as m_tap,
            mock.patch.object(cad_sdk, "mirror_features", return_value="MIR_OK") as m_mir,
            mock.patch.object(cad_sdk, "circular_pattern_features", return_value="CP_OK") as m_cp,
            mock.patch.object(cad_sdk, "revolve_profile", return_value="REV_OK") as m_rev,
            mock.patch.object(cad_sdk, "shell_body", return_value="SH_OK") as m_sh,
            mock.patch.object(cad_sdk, "cut_constant_wall_pocket", return_value=("SK_P", "EX_POCKET", "FLOOR_F")) as m_pock,
            mock.patch.object(cad_sdk, "offset_plane", side_effect=_fake_offset_plane),
            mock.patch.object(cad_sdk, "loft_profiles", return_value="LOFT_OK") as m_loft,
            mock.patch.object(cad_sdk, "apply_chamfer", return_value="CH_OK") as m_ch,
        ):
            res = cc.compile_part(
                root,
                {
                    "name": "Bracket",
                    "ops": [
                        {
                            "op": "tapped_holes",
                            "name": "H_Tap",
                            "face_normal": (0, 0, 1),
                            "near_pt_mm": (10.0, 20.0, 5.0),
                            "points_3d_mm": [(10.0, 20.0, 5.0)],
                            "designation": "M3x0.5",
                            "depth": "6 mm",
                            "flat_bottom": True,
                        },
                        {"op": "mirror", "name": "MIR_Tap", "features": ["H_Tap"], "plane": "yz"},
                        {"op": "pocket", "name": "PK_1", "face_normal": (0, 0, 1), "wall_t": "2 mm", "depth": "4 mm"},
                        {"op": "circular_pattern", "name": "CP_1", "features": ["PK_1"], "axis": "z", "qty": "4"},
                        {"op": "revolve", "name": "REV_1", "plane": "xz", "axis": "z", "shape": "SH", "angle": 180, "operation": "cut"},
                        {"op": "shell", "name": "SH_1", "thickness": "2 mm", "face_normal": (0, 1, 0)},
                        {
                            "op": "loft",
                            "name": "LF_1",
                            "sections": [
                                {"plane": "xy", "shape": "S0"},
                                {"plane": "xy", "start_offset_expr": "25 mm", "shape": "S1"},
                            ],
                        },
                        {
                            "op": "chamfer",
                            "name": "CH_1",
                            "edges": ["e1"],
                            "dist": "1 mm",
                            "dist2": "2 mm",
                            "is_flipped": True,
                        },
                        {
                            "op": "chamfer",
                            "name": "CH_MultiDecl",
                            "edge_sets": [
                                {"edges_fn": lambda b: [f"top:{b.name}"], "dist": "1.5 mm"},
                                {"edges": ["e_side"], "dist": "1 mm", "dist2": "3 mm", "is_flipped": True},
                            ],
                        },
                    ],
                },
                verify=False,
            )

        self.assertEqual(res["verdict"], "PASS", res.get("failed_op"))
        self.assertEqual(recorded_calls["pts3d"], [(10.0, 20.0, 5.0)])
        self.assertEqual(recorded_calls["find_face_kw"][0]["near_pt_mm"], (10.0, 20.0, 5.0))
        self.assertTrue(m_tap.call_args.kwargs["flat_bottom"])
        # Tuple feature ref ("HL_TAP", "TH_TAP") was flattened into ["HL_TAP", "TH_TAP"]!
        m_mir.assert_called_once_with(comp, ["HL_TAP", "TH_TAP"], "PL_YZ", name="MIR_Tap")
        # Pocket passed (comp, body, face, wall_t, depth, ...) and recorded unpacked cut_feat "EX_POCKET"!
        m_pock.assert_called_once_with(comp, b1, "FACE_FOUND", "2 mm", "4 mm", name="PK_1", floor_fillet_expr=None, taper_angle_expr=None)
        m_cp.assert_called_once_with(comp, ["EX_POCKET"], "AX_Z", "4", angle_expr="360 deg", name="CP_1")
        m_rev.assert_called_once_with(comp, "PROF(SK(PL_XZ))", "AX_Z", angle_expr="180", operation="cut", name="REV_1", participant_bodies=[b1])
        m_sh.assert_called_once_with(comp, ["FACE_FOUND"], "2 mm", direction="inside", name="SH_1")
        self.assertEqual(recorded_calls["offset_planes"], [("PL_XY", "25 mm", "PL_LF_1_2")])
        m_loft.assert_called_once_with(comp, ["PROF(SK(PL_XY))", "PROF(SK(OFF_PL(25 mm)))"], operation="join", name="LF_1")
        self.assertEqual(m_ch.call_count, 2)
        self.assertTrue(m_ch.call_args_list[0].kwargs["is_flipped"])
        multi_sets = m_ch.call_args_list[1].kwargs["edge_sets"]
        self.assertEqual(multi_sets[0]["edges"], ["top:TestBody"])
        self.assertTrue(multi_sets[1]["is_flipped"])

    def test_sdk_emit_flush_fillet_dfm_fast_skip_and_greenfield_replace_false(self):
        """Item 4: `sdk.emit` flushes stdout, `_check_fillet_dfm` fast-skips all override formats safely without false prefix matches, and `replace=False` skips `purge_part()`."""
        # 1. sdk.emit uses flush=True
        with mock.patch("builtins.print") as m_print:
            s = cad_sdk.emit({"a": 1})
        self.assertEqual(s, '{"a":1}')
        m_print.assert_called_once_with('{"a":1}', flush=True)

        # 2. _check_fillet_dfm fast-skip matching across dict, list-of-dicts, case-insensitive strings, colon-prefixed strings, and waive_fdm_overhangs
        eval_calls = [0]

        class _TrackingUM:
            def evaluateExpression(self, expr, unit):
                eval_calls[0] += 1
                return 2.0

        des = types.SimpleNamespace(unitsManager=_TrackingUM())
        comp_top = types.SimpleNamespace(name="Top (1)", parentDesign=des)
        edge_top = types.SimpleNamespace(body=types.SimpleNamespace(name="Top (1)"), faces=ff.FakeCollection())

        skip_briefs = [
            {"parts": {"Top (1)": {"process": "fdm", "primary_axis": [0, 1, 0]}}, "strict_1to1_overrides": [{"part": "Top (1)", "reason": "1:1"}]},
            {"parts": {"Top (1)": {"process": "fdm", "primary_axis": [0, 1, 0]}}, "strict_1to1_overrides": ["top (1)"]},
            {"parts": {"Top (1)": {"process": "fdm", "primary_axis": [0, 1, 0]}}, "strict_1to1_overrides": ["Top (1): bottom fillet preserved 1:1"]},
            {"parts": {"Top (1)": {"process": "fdm", "primary_axis": [0, 1, 0]}}, "strict_1to1_overrides": {"top (1)": "1:1"}},
            {"parts": {"Top (1)": {"process": "fdm", "primary_axis": [0, 1, 0], "waive_fdm_overhangs": True}}},
        ]
        for br in skip_briefs:
            eval_calls[0] = 0
            with mock.patch.object(cad_sdk, "load_brief", return_value=br):
                cad_sdk._check_fillet_dfm(comp_top, [edge_top], "2 mm")
            self.assertEqual(eval_calls[0], 0, f"Expected fast-skip before evaluateExpression for brief={br}")

        # Must NOT false-match "Handle" against "Handle Bar"!
        comp_hb = types.SimpleNamespace(name="Handle Bar", parentDesign=des)
        edge_hb = types.SimpleNamespace(body=types.SimpleNamespace(name="Handle Bar"), faces=ff.FakeCollection())
        br_no_match = {
            "parts": {"Handle Bar": {"process": "fdm", "primary_axis": [0, 1, 0]}},
            "strict_1to1_overrides": ["Handle"],
        }
        eval_calls[0] = 0
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()), \
             mock.patch.object(cad_sdk, "load_brief", return_value=br_no_match):
            cad_sdk._check_fillet_dfm(comp_hb, [edge_hb], "2 mm")
        self.assertEqual(eval_calls[0], 1)  # Did NOT falsely fast-skip "Handle Bar"!

        # 3. replace=False greenfield path skips purge_part() in compile_part
        tl_g = ff.FakeTimeline()
        des_g = types.SimpleNamespace(timeline=tl_g)
        comp_g = types.SimpleNamespace(name="CleanPart", parentDesign=des_g, bRepBodies=ff.FakeCollection())
        occ_g = types.SimpleNamespace(name="CleanPart:1", entityToken="tok_g", isLightBulbOn=True, component=comp_g)
        root_g = types.SimpleNamespace(parentDesign=des_g, occurrences=ff.FakeCollection())

        with mock.patch.object(cad_sdk, "purge_part") as m_purge, \
             mock.patch.object(cad_sdk, "create_component", return_value=occ_g):
            r1 = cc.compile_part(root_g, {"name": "CleanPart", "ops": [{"name": "A", "fn": lambda c, x: "ok"}]}, verify=False, replace=False)
            r2 = cc.compile_part(root_g, {"name": "CleanPart", "replace": False, "ops": [{"name": "A", "fn": lambda c, x: "ok"}]}, verify=False, replace=True)
        self.assertEqual((r1["verdict"], r2["verdict"]), ("PASS", "PASS"))
        m_purge.assert_not_called()

    def test_cleanup_transient_pin_items_preserves_cots_components_and_features(self):
        """Wave-1 audit regression: cleanup_transient_pin_items deletes ONLY stale Fusion Pin<N>/Unpin<N> markers, never real COTS inserts, components, or features."""
        items = []

        class _Item:
            def __init__(self, name, entity):
                self.name = name
                self.entity = entity
                self.isGroup = False
                self.parentGroup = None

            def deleteMe(self):
                items.remove(self)
                return True

        dowel = types.SimpleNamespace(
            name="Pin 3mm Dowel:1",
            isGrounded=False,
            objectType="adsk::fusion::Occurrence",
            component=types.SimpleNamespace(name="Pin 3mm Dowel"),
        )
        pinion = types.SimpleNamespace(
            name="Pinion Gear:1",
            isGrounded=False,
            objectType="adsk::fusion::Occurrence",
            component=types.SimpleNamespace(name="Pinion Gear"),
        )
        boss_space = types.SimpleNamespace(name="Pin 1", objectType="adsk::fusion::ExtrudeFeature")
        boss_nodigit_gap = types.SimpleNamespace(name="Pin4", objectType="adsk::fusion::ExtrudeFeature")
        comp_named_pin = types.SimpleNamespace(
            name="Pin5:1",
            isGrounded=False,
            objectType="adsk::fusion::Occurrence",
            component=types.SimpleNamespace(name="Pin5"),
        )
        bottom_occ = types.SimpleNamespace(
            name="Bottom Housing:1",
            isGrounded=False,
            objectType="adsk::fusion::Occurrence",
            entityToken="tok_bottom",
        )
        frame_occ = types.SimpleNamespace(
            name="Frame:1",
            isGrounded=True,
            objectType="adsk::fusion::Occurrence",
            entityToken="tok_frame",
        )

        items.extend([
            _Item("Pin 3mm Dowel", dowel),
            _Item("Pinion Gear", pinion),
            _Item("Pin 1", boss_space),
            _Item("Pin4", boss_nodigit_gap),
            _Item("Pin5", comp_named_pin),
            _Item("Pin6", frame_occ),
            _Item("Pin7", bottom_occ),
            _Item("Unpin8", bottom_occ),
            _Item("Pin9", frame_occ),
        ])

        class _Tl:
            @property
            def count(self):
                return len(items)

            def item(self, i):
                return items[i]

        des = types.SimpleNamespace(timeline=_Tl())
        removed = cad_sdk.cleanup_transient_pin_items(des)
        self.assertEqual(set(removed), {"Pin6", "Pin7", "Unpin8"})
        self.assertEqual(
            [it.name for it in items],
            ["Pin 3mm Dowel", "Pinion Gear", "Pin 1", "Pin4", "Pin5", "Pin9"],
        )

        # _extend_tl_start_for_active_pins pulls genuine Pin9, stops before real component/feature items
        self.assertEqual(cc._extend_tl_start_for_active_pins(des, len(items)), len(items) - 1)
        items.pop()  # remove Pin9; last item is now real component "Pin5"
        self.assertEqual(cc._extend_tl_start_for_active_pins(des, len(items)), len(items))

class TestSteeringAddendumFixes(unittest.TestCase):
    def test_assign_material_density_calibration_and_list_fallback_base(self):
        # 1. Library material with >1% density mismatch (1.13 g/cm^3 = 1130 kg/m^3 vs requested 0.649 g/cm^3 = 649 kg/m^3)
        lib_pa6 = ff.FakeMaterial("PA6-CF Bambu 50% 6-wall", 1130.0)
        lib_abs = ff.FakeMaterial("ABS Plastic", 1040.0)
        lib_acetal = ff.FakeMaterial("Acetal Resin, White", 1410.0)
        doc_mats = ff.FakeDocumentMaterials()
        fake_adsk = ff.build_fake_adsk(libraries=[[lib_pa6, lib_abs, lib_acetal]])
        design = types.SimpleNamespace(materials=doc_mats)

        def _mk_comp(initial_mat=None):
            return types.SimpleNamespace(name="Part", parentDesign=design, material=initial_mat)

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # Must clone into doc.materials and calibrate structural_Density to 649.0 kg/m^3 (never mutating library copy!)
            c1 = _mk_comp()
            assigned = cad_sdk.assign_material(c1, "PA6-CF Bambu 50% 6-wall", density_g_cm3=0.649)
            self.assertEqual(assigned, "PA6-CF Bambu 50% 6-wall")
            self.assertIsNot(c1.material, lib_pa6)
            self.assertAlmostEqual(lib_pa6.materialProperties.itemById("structural_Density").value, 1130.0, places=6)
            self.assertAlmostEqual(c1.material.materialProperties.itemById("structural_Density").value, 649.0, places=6)
            self.assertEqual(len(doc_mats.copied), 1)

            # 2. Within <=1% tolerance (0.652 vs 0.649 -> 0.46% diff) via dict spec: reuses doc material without new clone
            c2 = _mk_comp()
            assigned2 = cad_sdk.assign_material(
                c2,
                {"name": "PA6-CF Bambu 50% 6-wall", "density_g_cm3": 0.652},
            )
            self.assertEqual(assigned2, "PA6-CF Bambu 50% 6-wall")
            self.assertIs(c2.material, c1.material)
            self.assertEqual(len(doc_mats.copied), 1)

            # 3. Component already assigned library material with mismatched density must NOT fast-return stale density
            c3 = _mk_comp(initial_mat=lib_pa6)
            assigned3 = cad_sdk.assign_material(c3, "PA6-CF Bambu 50% 6-wall", density_g_cm3=0.649)
            self.assertEqual(assigned3, "PA6-CF Bambu 50% 6-wall")
            self.assertAlmostEqual(c3.material.materialProperties.itemById("structural_Density").value, 649.0, places=6)

            # 4. Pre-existing doc-local material with >1% density mismatch calibrates to exact density
            stale_doc_mat = ff.FakeMaterial("DocCustom_Mat", 1130.0)
            doc_mats.append(stale_doc_mat)
            c4 = _mk_comp()
            assigned4 = cad_sdk.assign_material(c4, "DocCustom_Mat", density_g_cm3=0.649)
            self.assertEqual(assigned4, "DocCustom_Mat")
            self.assertAlmostEqual(c4.material.materialProperties.itemById("structural_Density").value, 649.0, places=6)

            # 5. Pre-existing doc-local material whose property setter raises (read-only) falls back to addByCopy clone
            class _ReadOnlyProp:
                def __init__(self, pid, val):
                    self.id = pid
                    self._val = val

                @property
                def value(self):
                    return self._val

                @value.setter
                def value(self, _v):
                    raise RuntimeError("read-only property")

            ro_doc_mat = types.SimpleNamespace(
                name="ReadOnlyDocMat",
                materialProperties=ff.FakeCollection([_ReadOnlyProp("structural_Density", 1130.0)]),
            )
            doc_mats.append(ro_doc_mat)
            c5 = _mk_comp()
            assigned5 = cad_sdk.assign_material(c5, "ReadOnlyDocMat", density_g_cm3=0.649)
            self.assertIsNotNone(assigned5)
            self.assertIsNot(c5.material, ro_doc_mat)
            self.assertAlmostEqual(c5.material.materialProperties.itemById("structural_Density").value, 649.0, places=6)

            # 6. fallback_base as list / nested tuple / comma-separated string / real comma material name must NOT crash
            c6 = _mk_comp()
            assigned6 = cad_sdk.assign_material(
                c6,
                "UnknownCustomFilament",
                fallback_base=["Missing_1", ("ABS Plastic", "Plastic - Matte")],
                density_g_cm3=0.72,
            )
            self.assertEqual(assigned6, "UnknownCustomFilament")
            self.assertAlmostEqual(c6.material.materialProperties.itemById("structural_Density").value, 720.0, places=6)

            c7 = _mk_comp()
            assigned7 = cad_sdk.assign_material(
                c7,
                "UnknownCommaFallback",
                fallback_base="MissingA, ABS Plastic",
                density_g_cm3=0.80,
            )
            self.assertEqual(assigned7, "UnknownCommaFallback")
            self.assertAlmostEqual(c7.material.materialProperties.itemById("structural_Density").value, 800.0, places=6)

            c8 = _mk_comp()
            assigned8 = cad_sdk.assign_material(
                c8,
                "UnknownAcetalAlias",
                fallback_base="Acetal Resin, White",
                density_g_cm3=1.41,
            )
            self.assertEqual(assigned8, "UnknownAcetalAlias")
            self.assertAlmostEqual(c8.material.materialProperties.itemById("structural_Density").value, 1410.0, places=6)

    def test_compile_part_loft_unwraps_object_collection_and_reuses_shared_offset_plane(self):
        fake_adsk = ff.build_fake_adsk()
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())

        added_sections = []

        class _StrictProfile:
            objectType = "adsk::fusion::Profile"

            def __init__(self, label):
                self.label = label

        class _StrictLoftSections:
            def add(self, entity):
                if isinstance(entity, (list, tuple, ff.FakeCollection)) or (
                    hasattr(entity, "count") and callable(getattr(entity, "item", None))
                ):
                    raise TypeError(f"loftSections.add rejected collection {type(entity).__name__}")
                added_sections.append(entity)
                return types.SimpleNamespace(entity=entity)

        class _LoftFeatures:
            def createInput(self, op):
                return types.SimpleNamespace(
                    operation=op,
                    isSolid=True,
                    loftSections=_StrictLoftSections(),
                    centerLineOrRails=types.SimpleNamespace(addRail=lambda r: None, addCenterLine=lambda c: None),
                )

            def add(self, loft_in):
                tl.push_item("Loft")
                return types.SimpleNamespace(name="Loft", healthState=0, isValid=True)

        xy = types.SimpleNamespace(name="XY", entityToken="tok_xy")
        xz = types.SimpleNamespace(name="XZ", entityToken="tok_xz")
        yz = types.SimpleNamespace(name="YZ", entityToken="tok_yz")
        comp = types.SimpleNamespace(
            name="Shroud",
            parentDesign=des,
            material=None,
            bRepBodies=ff.FakeCollection(),
            xYConstructionPlane=xy,
            xZConstructionPlane=xz,
            yZConstructionPlane=yz,
            features=types.SimpleNamespace(loftFeatures=_LoftFeatures()),
        )
        occ = types.SimpleNamespace(name="Shroud:1", component=comp, isLightBulbOn=True)
        root = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection([occ]))

        created_planes = []

        def _fake_offset_plane(c, base_pl, expr, name=None):
            pl = types.SimpleNamespace(name=name, base=base_pl, expr=expr, isValid=True, entityToken=f"pl_{len(created_planes)}")
            created_planes.append(pl)
            tl.push_item(name or "OffsetPlane")
            return pl

        sketch_planes = []

        def _fake_sketch_on_face(c, pl, name=None):
            sketch_planes.append(pl)
            tl.push_item(name or "SK")
            return types.SimpleNamespace(name=name or "SK", plane=pl)

        def _fake_compose(sk, shape, design=None):
            oc = fake_adsk.core.ObjectCollection.create()
            oc.add(_StrictProfile(f"{sk.name}:{shape}"))
            return oc

        spec = {
            "name": "Shroud",
            "ops": [
                {
                    "name": "Loft_Lower",
                    "op": "loft",
                    "start_offset_expr": "0 mm",
                    "sections": [
                        {"plane": "xz", "shape": "s0"},
                        {"plane": "xz", "offset_expr": "20 mm", "shape": "s1"},
                    ],
                },
                {
                    "name": "Loft_Upper",
                    "op": "loft",
                    "start_offset_expr": "20 mm",
                    "sections": [
                        {"plane": "xz", "shape": "s1_top"},
                        {"plane": "xz", "offset_expr": "45 mm", "shape": "s2"},
                    ],
                },
            ],
        }

        with (
            ff.patch_adsk([cad_sdk, cc], fake_adsk),
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "offset_plane", side_effect=_fake_offset_plane),
            mock.patch.object(cad_sdk, "sketch_on_face", side_effect=_fake_sketch_on_face),
            mock.patch.object(cad_sdk, "compose_sketch_profiles", side_effect=_fake_compose),
            mock.patch.object(cad_sdk, "safe_group_timeline", return_value=types.SimpleNamespace(name="Shroud")),
        ):
            res = cc.compile_part(root, spec, verify=False, isolate_viewport=False)

        self.assertEqual(res["verdict"], "PASS", f"Expected loft PASS, got: {res}")
        # Every section passed to loftSections.add was unwrapped to an individual _StrictProfile!
        self.assertEqual(len(added_sections), 4)
        self.assertTrue(all(isinstance(p, _StrictProfile) for p in added_sections))
        # Only 2 unique offset planes created ("20 mm" and "45 mm"), NOT 3!
        self.assertEqual([p.expr for p in created_planes], ["20 mm", "45 mm"])
        # Section 2 of Loft_Lower and Section 1 (start_offset_expr="20 mm") of Loft_Upper share the exact same ConstructionPlane!
        self.assertIs(sketch_planes[1], sketch_planes[2])
        self.assertIs(sketch_planes[0], xz)

        # Direct sdk.loft_profiles call with ObjectCollections also unwraps cleanly
        added_sections.clear()
        oc_a = fake_adsk.core.ObjectCollection.create()
        oc_a.add(_StrictProfile("direct_a"))
        oc_b = fake_adsk.core.ObjectCollection.create()
        oc_b.add(_StrictProfile("direct_b"))
        with ff.patch_adsk([cad_sdk], fake_adsk):
            cad_sdk.loft_profiles(comp, [oc_a, oc_b], name="DirectLoft")
        self.assertEqual([p.label for p in added_sections], ["direct_a", "direct_b"])

    def test_batch_set_light_bulb_on_in_compile_part_and_rehydrate_with_fallback(self):
        # 1. compile_part uses design.setLightBulbOn(list, bool)
        tl = ff.FakeTimeline()
        batch_calls = []

        class _BatchDesign:
            def __init__(self):
                self.timeline = tl
                self.materials = ff.FakeDocumentMaterials()
                self.parentDocument = types.SimpleNamespace(dataFile=object())

            def setLightBulbOn(self, entities, is_on):
                # Must receive a Python list (per adsk/fusion.py:58129), NOT an ObjectCollection!
                if not isinstance(entities, list):
                    raise TypeError(f"Expected list, got {type(entities).__name__}")
                batch_calls.append((list(entities), bool(is_on)))
                for e in entities:
                    e.isLightBulbOn = bool(is_on)
                return True

        des = _BatchDesign()
        occ_n = types.SimpleNamespace(name="Neighbor:1", entityToken="tok_n", isLightBulbOn=True, component=types.SimpleNamespace(name="Neighbor", parentDesign=des, bRepBodies=ff.FakeCollection()))
        occ_new = types.SimpleNamespace(name="NewPart:1", entityToken="tok_new", isLightBulbOn=True, component=types.SimpleNamespace(name="NewPart", parentDesign=des, bRepBodies=ff.FakeCollection()))
        root = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection([occ_n]))

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ_new),
            mock.patch.object(cad_sdk, "safe_group_timeline", return_value=types.SimpleNamespace(name="NewPart")),
            mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS"}),
        ):
            res = cc.compile_part(
                root,
                {"name": "NewPart", "ops": [{"name": "Op1", "fn": lambda c, x: tl.push_item("EX_1")}]},
                isolate_viewport=True,
                verify=True,
            )
        self.assertEqual(res["verdict"], "PASS")
        self.assertTrue(any(is_on is False and occ_n in ents for ents, is_on in batch_calls))
        self.assertTrue(any(is_on is True and occ_n in ents for ents, is_on in batch_calls))
        self.assertTrue(occ_n.isLightBulbOn)

        # 2. Fallback when setLightBulbOn returns False
        def _failing_batch(entities, is_on):
            return False

        des.setLightBulbOn = _failing_batch
        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ_new),
            mock.patch.object(cad_sdk, "safe_group_timeline", return_value=types.SimpleNamespace(name="NewPart")),
            mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS"}),
        ):
            seen_during_op = []
            res2 = cc.compile_part(
                root,
                {"name": "NewPart", "ops": [{"name": "Op1", "fn": lambda c, x: seen_during_op.append(occ_n.isLightBulbOn)}]},
                isolate_viewport=True,
                verify=True,
            )
        self.assertEqual(res2["verdict"], "PASS")
        self.assertEqual(seen_during_op, [False])
        self.assertTrue(occ_n.isLightBulbOn)

        # 3. rehydrate_cots_manifest uses design.setLightBulbOn(list, bool)
        rehyd_calls = []
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        des_r = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(dataFile=object()),
            setLightBulbOn=lambda ents, on: (
                rehyd_calls.append((isinstance(ents, list), len(ents), bool(on)))
                or [setattr(e, "isLightBulbOn", bool(on)) for e in ents]
                or True
            ),
        )
        ex_occ = types.SimpleNamespace(name="Existing:1", isLightBulbOn=True)

        class _Occs(ff.FakeCollection):
            def addByInsert(self, df, mat, linked):
                o = types.SimpleNamespace(
                    name=f"{df['name']}:1",
                    isLightBulbOn=True,
                    isReferencedComponent=True,
                    transform2=mat,
                    component=types.SimpleNamespace(name=df["name"]),
                    childOccurrences=ff.FakeCollection(),
                )
                self.append(o)
                return o

        occs = _Occs([ex_occ])
        pcomp = types.SimpleNamespace(parentDesign=des_r, occurrences=occs)
        fake_adsk = ff.build_fake_adsk()
        manifest = [
            {
                "occurrence": "Bolt:1",
                "component": "Bolt",
                "is_linked": True,
                "is_visible": True,
                "data_file": {"data_file_id": "urn:bolt", "name": "Bolt"},
                "transform2_cm": ident,
            }
        ]
        with ff.patch_adsk([cad_sdk], fake_adsk):
            rres = cad_sdk.rehydrate_cots_manifest(
                pcomp,
                manifest,
                resolve_data_file=lambda info: {"id": info["data_file_id"], "name": info["name"]},
                suppress_viewport=True,
            )
        self.assertEqual(rres["inserted_count"], 1)
        self.assertTrue(any(is_list and not on for is_list, _n, on in rehyd_calls))
        self.assertTrue(any(is_list and on for is_list, _n, on in rehyd_calls))
        self.assertTrue(ex_occ.isLightBulbOn)

    def test_cleanup_transient_pin_items_respects_is_deletable_and_delete_object_return(self):
        called = []
        occ_ungrounded = types.SimpleNamespace(name="Part:1", isGrounded=False, objectType="adsk::fusion::Occurrence")

        class _PinTlo:
            def __init__(self, name, *, is_deletable=True, delete_returns=True):
                self.name = name
                self.entity = occ_ungrounded
                self.isGroup = False
                self.parentGroup = None
                self.isDeletable = is_deletable
                self._ret = delete_returns

            def deleteObject(self):
                called.append(("deleteObject", self.name))
                return self._ret

            def deleteMe(self):
                called.append(("deleteMe", self.name))
                return True

        items = [
            _PinTlo("Pin1", is_deletable=False),
            _PinTlo("Pin2", is_deletable=True, delete_returns=False),
            _PinTlo("Unpin3", is_deletable=True, delete_returns=True),
        ]

        class _Tl:
            @property
            def count(self):
                return len(items)

            def item(self, i):
                return items[i]

        des = types.SimpleNamespace(timeline=_Tl())
        removed = cad_sdk.cleanup_transient_pin_items(des)
        self.assertEqual(removed, ["Unpin3"])
        # Pin1 (isDeletable=False) must NEVER have deleteObject or deleteMe called!
        self.assertNotIn(("deleteObject", "Pin1"), called)
        self.assertNotIn(("deleteMe", "Pin1"), called)
        # Pin2 (deleteObject returned False) must NOT fall through to deleteMe!
        self.assertIn(("deleteObject", "Pin2"), called)
        self.assertNotIn(("deleteMe", "Pin2"), called)
        # Never toggle isGrounded
        self.assertFalse(occ_ungrounded.isGrounded)

    def test_chamfer_create_input2_arg_order_and_hole_tip_angle_and_to_extent(self):
        fake_adsk = ff.build_fake_adsk()

        # 1. Chamfer: verify createInput2() and (isFlipped, isTangentChain) positional order from fusion.py:10024,10048
        chamfer_calls = []

        class _FakeChamferEdgeSets:
            def addTwoDistancesChamferEdgeSet(self, edges, d1, d2, isFlipped, isTangentChain):
                chamfer_calls.append(("two_dist", d1, d2, isFlipped, isTangentChain))
                return True

            def addDistanceAndAngleChamferEdgeSet(self, edges, dist, angle, isFlipped, isTangentChain):
                chamfer_calls.append(("dist_angle", dist, angle, isFlipped, isTangentChain))
                return True

            def addEqualDistanceChamferEdgeSet(self, edges, dist, isTangentChain):
                chamfer_calls.append(("equal", dist, isTangentChain))
                return True

        used_create_input2 = [False]

        class _FakeChamferFeatures:
            def createInput2(self):
                used_create_input2[0] = True
                return types.SimpleNamespace(chamferEdgeSets=_FakeChamferEdgeSets())

            def add(self, inp):
                return types.SimpleNamespace(name="CH", healthState=0, isValid=True)

        comp_ch = types.SimpleNamespace(
            features=types.SimpleNamespace(chamferFeatures=_FakeChamferFeatures()),
        )
        edge = types.SimpleNamespace(name="e1")
        with ff.patch_adsk([cad_sdk], fake_adsk):
            cad_sdk.apply_chamfer(
                comp_ch,
                edge_sets=[
                    {"edges": [edge], "dist": "1 mm", "dist2": "2 mm", "is_flipped": True, "tangent_chain": False},
                    {"edges": [edge], "dist": "1.5 mm", "angle": "30 deg", "is_flipped": True, "tangent_chain": False},
                ],
                name="CH_Multi",
            )
        self.assertTrue(used_create_input2[0])
        self.assertEqual(chamfer_calls[0], ("two_dist", "VAL(1 mm)", "VAL(2 mm)", True, False))
        self.assertEqual(chamfer_calls[1], ("dist_angle", "VAL(1.5 mm)", "VAL(30 deg)", True, False))

        # 2. HoleFeatureInput: tipAngle receives ValueInput, 180 deg falls back to 179.9 deg / warning, non-flat fails strictly, to_face calls setOneSideToExtent
        class _FakeHoleInput:
            def __init__(self, *, reject_180=False, reject_179_9=False):
                self._reject_180 = reject_180
                self._reject_179_9 = reject_179_9
                self._tip = None
                self.tip_history = []
                self.extent_calls = []

            @property
            def tipAngle(self):
                return self._tip

            @tipAngle.setter
            def tipAngle(self, val):
                self.tip_history.append(val)
                if not isinstance(val, str) or not val.startswith("VAL("):
                    raise TypeError("tipAngle must be ValueInput")
                if self._reject_180 and "180" in val:
                    raise RuntimeError("180 deg rejected by kernel")
                if self._reject_179_9 and "179.9" in val:
                    raise RuntimeError("179.9 deg rejected by kernel")
                if "invalid" in val:
                    raise ValueError("invalid expression")
                self._tip = val

            def setPositionBySketchPoints(self, pts):
                return True

            def setDistanceExtent(self, d):
                self.extent_calls.append(("distance", d))
                return True

            def setAllExtent(self, d):
                self.extent_calls.append(("all", d))
                return True

            def setOneSideToExtent(self, to_entity, match_shape, direction_hint=None):
                self.extent_calls.append(("one_side_to", to_entity, match_shape, direction_hint))
                return True

        created_inputs = []

        def _make_hole_comp(reject_180=False, reject_179_9=False):
            class _HF:
                def createSimpleInput(self, dia):
                    hi = _FakeHoleInput(reject_180=reject_180, reject_179_9=reject_179_9)
                    created_inputs.append(hi)
                    return hi

                def add(self, hi):
                    return types.SimpleNamespace(name="HL", healthState=0, isValid=True, faces=ff.FakeCollection())

            return types.SimpleNamespace(
                parentDesign=types.SimpleNamespace(),
                features=types.SimpleNamespace(holeFeatures=_HF()),
            )

        sk_pt = types.SimpleNamespace(parentSketch=types.SimpleNamespace(transform=ff.FakeMatrix3D()))
        target_face = types.SimpleNamespace(name="BackFace")

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 2a. 180 deg rejected -> cleanly falls back to ValueInput("179.9 deg"), and to_face calls setOneSideToExtent
            comp_h1 = _make_hole_comp(reject_180=True)
            cad_sdk.add_simple_holes(comp_h1, [sk_pt], "3.2 mm", to_face=target_face, match_shape=False, flat_bottom=True)
            hi1 = created_inputs[-1]
            self.assertEqual(hi1.tip_history, ["VAL(180 deg)", "VAL(179.9 deg)"])
            self.assertEqual(hi1.tipAngle, "VAL(179.9 deg)")
            self.assertEqual(hi1.extent_calls, [("one_side_to", target_face, False, None)])

            # 2b. Both 180 deg and 179.9 deg rejected -> warns instead of crashing
            comp_h2 = _make_hole_comp(reject_180=True, reject_179_9=True)
            with self.assertWarns(UserWarning):
                cad_sdk.add_simple_holes(comp_h2, [sk_pt], "3.2 mm", depth_expr="5 mm", flat_bottom=True)

            # 2c. Non-flat invalid tip_angle_expr still fails strictly
            comp_h3 = _make_hole_comp()
            with self.assertRaises(ValueError):
                cad_sdk.add_simple_holes(comp_h3, [sk_pt], "3.2 mm", depth_expr="5 mm", tip_angle_expr="invalid_deg")

    def test_rehydrate_cots_manifest_reports_cross_project_or_configured_add_by_insert_failure(self):
        fake_adsk = ff.build_fake_adsk()
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

        class _FailingOccs(ff.FakeCollection):
            def addByInsert(self, df, mat, linked):
                raise RuntimeError("External file is in a different project")

        des = types.SimpleNamespace(parentDocument=types.SimpleNamespace(dataFile=object()))
        pcomp = types.SimpleNamespace(parentDesign=des, occurrences=_FailingOccs())
        manifest = [
            {
                "occurrence": "CrossProjMotor:1",
                "component": "CrossProjMotor",
                "is_linked": True,
                "is_visible": True,
                "data_file": {"data_file_id": "urn:cross", "name": "CrossProjMotor"},
                "transform2_cm": ident,
            }
        ]
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError) as ctx:
                cad_sdk.rehydrate_cots_manifest(
                    pcomp,
                    manifest,
                    resolve_data_file=lambda info: {"id": info["data_file_id"], "name": info["name"]},
                )
        msg = str(ctx.exception)
        self.assertIn("destination project", msg)
        self.assertIn("Standard Components", msg)
        self.assertIn("addFromConfiguration", msg)

    def test_assign_material_unit_aware_density_calibration_across_units(self):
        """B1: assign_material() must inspect FloatProperty.units when checking mismatch and calibrating density."""
        cases = [
            # (units, initial_val_for_1.13_g_cm3, target_g_cm3, expected_val)
            ("kg/m^3", 1130.0, 0.649, 649.0),
            ("kg/m³", 1130.0, 0.649, 649.0),
            ("kg / m^3", 1130.0, 0.649, 649.0),
            ("kg/cm^3", 0.00113, 0.649, 0.000649),
            ("kg/mm^3", 1.13e-6, 0.649, 6.49e-7),
            ("g/cm^3", 1.13, 0.649, 0.649),
            ("g/mm^3", 0.00113, 0.649, 0.000649),
            ("lb/in^3", 1.13 / 27.67990471, 0.649, 0.649 / 27.67990471),
            ("", 1130.0, 0.649, 649.0),
        ]
        for units, init_val, target_g_cm3, expected_val in cases:
            with self.subTest(units=units):
                lib_mat = ff.FakeMaterial("PA6-CF Custom", init_val, units=units)
                doc_mats = ff.FakeDocumentMaterials()
                fake_adsk = ff.build_fake_adsk(libraries=[[lib_mat]])
                design = types.SimpleNamespace(materials=doc_mats)

                with ff.patch_adsk([cad_sdk], fake_adsk):
                    # 1. >1% mismatch (1.13 vs 0.649 g/cm^3) must clone into doc.materials and write target in property's units
                    c1 = types.SimpleNamespace(name="Part1", parentDesign=design, material=None)
                    assigned = cad_sdk.assign_material(c1, "PA6-CF Custom", density_g_cm3=target_g_cm3)
                    self.assertEqual(assigned, "PA6-CF Custom")
                    self.assertIsNot(c1.material, lib_mat)
                    prop_c1 = c1.material.materialProperties.itemById("structural_Density")
                    self.assertAlmostEqual(prop_c1.value, expected_val, delta=max(abs(expected_val) * 1e-6, 1e-12))
                    self.assertEqual(prop_c1.units, units)
                    # Library copy must NEVER be mutated
                    self.assertAlmostEqual(
                        lib_mat.materialProperties.itemById("structural_Density").value,
                        init_val,
                        delta=max(abs(init_val) * 1e-6, 1e-12),
                    )
                    self.assertEqual(len(doc_mats.copied), 1)

                    # 2. Within <=1% tolerance (0.652 vs 0.649 -> +0.46%) must reuse existing doc material without cloning
                    c2 = types.SimpleNamespace(name="Part2", parentDesign=design, material=None)
                    assigned2 = cad_sdk.assign_material(c2, "PA6-CF Custom", density_g_cm3=0.652)
                    self.assertEqual(assigned2, "PA6-CF Custom")
                    self.assertIs(c2.material, c1.material)
                    self.assertEqual(len(doc_mats.copied), 1)

                    # 3. Fast-return on comp already holding matching calibrated material in those units
                    c3 = types.SimpleNamespace(name="Part3", parentDesign=design, material=c1.material)
                    self.assertEqual(cad_sdk.assign_material(c3, "PA6-CF Custom", density_g_cm3=0.650), "PA6-CF Custom")
                    self.assertIs(c3.material, c1.material)

    def test_fakes_fusion_adsk_contracts(self):
        """Verify hardened fakes_fusion.py contracts align with adsk/core.py and adsk/fusion.py stubs."""
        # 1. FakeMaterial & FakeMaterialProperty units + FakeDocumentMaterials.addByCopy
        m_default = ff.FakeMaterial("DefaultMat")
        p_def = m_default.materialProperties.itemById("structural_Density")
        self.assertAlmostEqual(p_def.value, 1200.0, places=6)
        self.assertEqual(p_def.units, "kg/m^3")

        m_legacy = ff.FakeMaterial("LegacyMat", 2.7e-6)
        p_leg = m_legacy.materialProperties.itemById("structural_Density")
        self.assertAlmostEqual(p_leg.value, 2.7e-6, places=12)
        self.assertEqual(p_leg.units, "kg/mm^3")

        m_kw = ff.FakeMaterial("KwMat", density_kg_mm3=1.24e-6)
        p_kw = m_kw.materialProperties.itemById("structural_Density")
        self.assertAlmostEqual(p_kw.value, 1.24e-6, places=12)
        self.assertEqual(p_kw.units, "kg/mm^3")

        m_cm = ff.FakeMaterial("CmMat", 0.00113, units="kg/cm^3")
        doc_mats = ff.FakeDocumentMaterials()
        m_copy = doc_mats.addByCopy(m_cm, "CmMat Copy")
        p_copy = m_copy.materialProperties.itemById("structural_Density")
        self.assertAlmostEqual(p_copy.value, 0.00113, places=9)
        self.assertEqual(p_copy.units, "kg/cm^3")

        # 2. FakeTimeline, FakeTimelineItem (TimelineObject), and FakeTimelineGroup contracts
        it0 = ff.FakeTimelineItem("SK_0")
        it1 = ff.FakeTimelineItem("EX_1")
        it2 = ff.FakeTimelineItem("PIN_RO", is_deletable=False)
        it3 = ff.FakeTimelineItem("FIL_3")
        tl = ff.FakeTimeline([it0, it1, it2, it3])
        self.assertIs(it0.parentTimeline, tl)
        self.assertEqual(it0.index, 0)
        self.assertEqual(it2.index, 2)
        self.assertFalse(it2.isSuppressed)
        self.assertFalse(it2.isDeletable)
        self.assertFalse(it2.deleteObject())
        self.assertEqual(tl.count, 4)

        # rollTo & settable markerPosition + deleteAllAfterMarker
        self.assertEqual(tl.markerPosition, 4)
        self.assertTrue(it1.rollTo(rollBefore=False))
        self.assertEqual(tl.markerPosition, 2)
        self.assertTrue(it1.rollTo(rollBefore=True))
        self.assertEqual(tl.markerPosition, 1)
        tl.markerPosition = 3
        self.assertEqual(tl.markerPosition, 3)
        self.assertTrue(tl.deleteAllAfterMarker())
        self.assertEqual(tl.count, 3)
        self.assertEqual(tl.markerPosition, 3)

        # deletable item deleteObject removes from timeline
        self.assertTrue(it1.deleteObject())
        self.assertEqual(tl.count, 2)
        self.assertEqual(it2.index, 1)

        # FakeTimelineGroup deleteMe(False) ungroups & keeps members; deleteMe(True) deletes members
        tl2 = ff.FakeTimeline([ff.FakeTimelineItem("A"), ff.FakeTimelineItem("B"), ff.FakeTimelineItem("C")])
        grp = tl2.timelineGroups.add(0, 1)
        grp.name = "PartG"
        self.assertIs(grp.parentTimeline, tl2)
        self.assertIsNone(grp.parentGroup)
        self.assertIsNone(grp.entity)
        self.assertEqual(grp.healthState, 0)
        self.assertTrue(grp.isDeletable)
        self.assertFalse(grp.deleteObject())
        self.assertTrue(grp.deleteMe(False))
        self.assertEqual(tl2.count, 3)
        self.assertEqual(tl2.timelineGroups.count, 0)
        self.assertIsNone(tl2.item(0).parentGroup)
        self.assertIsNone(tl2.item(1).parentGroup)

        grp2 = tl2.timelineGroups.add(0, 1)
        self.assertTrue(grp2.deleteMe(True))
        self.assertEqual(tl2.count, 1)
        self.assertEqual(tl2.item(0).name, "C")

        # 3. ObjectCollection.create() returns FakeObjectCollection with full adsk.core.ObjectCollection API
        fake_adsk = ff.build_fake_adsk()
        oc = fake_adsk.core.ObjectCollection.create()
        self.assertIsInstance(oc, ff.FakeObjectCollection)
        self.assertTrue(oc.add("x"))
        self.assertTrue(oc.add("y"))
        self.assertEqual(oc.count, 2)
        self.assertEqual(oc.item(1), "y")
        self.assertTrue(oc.contains("x"))
        self.assertFalse(oc.contains("z"))
        self.assertEqual(oc.find("y"), 1)
        self.assertEqual(oc.find("y", 2), -1)
        self.assertEqual(oc.asArray(), ["x", "y"])
        self.assertTrue(oc.clear())
        self.assertEqual(oc.count, 0)

    def test_check_global_forwarded_through_compile_part_and_verify_part_gate(self):
        """Regression: check_global=False must propagate compile_part -> verify_part_gate -> verify_part_parity (and greenfield)."""
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl)

        class _Occ:
            def __init__(self, name):
                self.name = f"{name}:1"
                self.entityToken = f"tok_{name}"
                self.isLightBulbOn = True
                self.isValid = True
                self.component = types.SimpleNamespace(
                    name=name,
                    parentDesign=des,
                    bRepBodies=ff.FakeCollection(),
                    sketches=ff.FakeCollection(),
                    features=ff.FakeCollection(),
                    material=None,
                )

        occs = ff.FakeCollection()
        root = types.SimpleNamespace(parentDesign=des, occurrences=occs, allOccurrences=occs)
        des.rootComponent = root

        def _fake_create_component(r, name):
            o = _Occ(name)
            root.occurrences._items.append(o)
            tl.push_item(f"NewComp_{name}")
            return o

        gate_calls = []

        def _record_gate(d, part_name, **kw):
            gate_calls.append((part_name, kw.get("check_global", "<MISSING>")))
            return {"verdict": "PASS", "part": part_name}

        with (
            mock.patch.object(cad_sdk, "create_component", side_effect=_fake_create_component),
            mock.patch.object(cad_sdk, "safe_group_timeline", return_value=types.SimpleNamespace(name="Grp")),
            mock.patch.object(cad_sdk, "verify_part_gate", side_effect=_record_gate),
        ):
            # 1. compile_part(check_global=False) forwards False directly
            res_single = cc.compile_part(
                root,
                {"name": "SinglePart", "ops": [{"name": "S1", "fn": lambda c, x: (tl.push_item("EX_S"), "ok")[1]}]},
                verify=True,
                check_global=False,
                isolate_viewport=False,
            )
            # 2. Default check_global remains True
            res_default = cc.compile_part(
                root,
                {"name": "DefaultPart", "ops": [{"name": "D1", "fn": lambda c, x: (tl.push_item("EX_D"), "ok")[1]}]},
                verify=True,
                isolate_viewport=False,
            )

        self.assertEqual(res_single["verdict"], "PASS")
        self.assertEqual(res_default["verdict"], "PASS")
        self.assertEqual(
            gate_calls,
            [
                ("SinglePart", False),
                ("DefaultPart", True),
            ],
        )

        # 4. verify_part_gate forwards check_global=False to cad_parity.verify_part_parity in clean-sheet mode
        import cad_parity as cp_mod
        with mock.patch.object(cp_mod, "verify_part_parity", return_value={"verdict": "PASS", "check_global": False}) as m_vpp:
            out_clean = cad_sdk.verify_part_gate(des, "SinglePart", "pkt.json", check_global=False)
        self.assertEqual(out_clean["verdict"], "PASS")
        self.assertFalse(m_vpp.call_args.kwargs["check_global"])

        # 5. verify_part_gate honors check_global=False in greenfield mode (skips global neighbor/DFM/coaxial and passes check_global=False to hygiene)
        import audit_design as ad_mod
        with (
            ff.patch_adsk([cad_sdk], ff.build_fake_adsk()),
            mock.patch.object(cad_sdk, "load_brief", return_value={"process": "fdm", "parts": {}}),
            mock.patch.object(ad_mod, "check_interferences", side_effect=AssertionError("must skip neighbors when check_global=False")),
            mock.patch.object(ad_mod, "_static_dfm_scan", side_effect=AssertionError("must skip DFM when check_global=False")),
            mock.patch.object(ad_mod, "_collect_live_cylinders_for_coaxial", side_effect=AssertionError("must skip coaxial when check_global=False")),
            mock.patch.object(ad_mod, "audit_timeline_hygiene", return_value={"verdict": "PASS"}) as m_hyg,
        ):
            out_gf = cad_sdk.verify_part_gate(des, "SinglePart", check_global=False)
        self.assertEqual(out_gf["verdict"], "PASS")
        self.assertFalse(out_gf["check_global"])
        self.assertFalse(m_hyg.call_args.kwargs["check_global"])

    def test_batch_isolation_prunes_deleted_occurrences_on_replace_without_runtime_error(self):
        """Regression: replace=True + isolate_viewport=True must prune deleted/invalid occurrences before _set_light_bulb_batch."""
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl)

        class _LiveOrDeletedOcc:
            def __init__(self, name, tok, visible=True, *, raise_on_deleted=True):
                self._name = name
                self._tok = tok
                self._visible = visible
                self._deleted = False
                self._raise_on_deleted = raise_on_deleted
                self._comp = types.SimpleNamespace(
                    name=name.split(":", 1)[0],
                    parentDesign=des,
                    bRepBodies=ff.FakeCollection(),
                )

            def mark_deleted(self):
                self._deleted = True

            def _guard(self):
                if self._deleted and self._raise_on_deleted:
                    raise RuntimeError("4 : An API Object refers to a deleted Object")

            @property
            def isValid(self):
                self._guard()
                return not self._deleted

            @property
            def name(self):
                self._guard()
                return self._name

            @property
            def entityToken(self):
                self._guard()
                return self._tok

            @property
            def component(self):
                self._guard()
                return self._comp

            @property
            def isLightBulbOn(self):
                self._guard()
                return self._visible

            @isLightBulbOn.setter
            def isLightBulbOn(self, val):
                self._guard()
                self._visible = bool(val)

        # 1. Direct _set_light_bulb_batch boundary test: live + deleted-raising + invalid-False
        live_occ = _LiveOrDeletedOcc("Neighbor:1", "tok_nb", visible=False)
        dead_raising = _LiveOrDeletedOcc("DeadRaise:1", "tok_dr", visible=False, raise_on_deleted=True)
        dead_raising.mark_deleted()
        dead_false = _LiveOrDeletedOcc("DeadFalse:1", "tok_df", visible=False, raise_on_deleted=False)
        dead_false.mark_deleted()

        changed = cad_sdk._set_light_bulb_batch(des, [live_occ, dead_raising, dead_false, None], True)
        self.assertEqual(changed, [live_occ])
        self.assertTrue(live_occ.isLightBulbOn)

        # 2. Full compile_parts(replace=True, isolate_viewport=True) where purge_part deletes pre-existing occurrences
        neighbor = _LiveOrDeletedOcc("Neighbor:1", "tok_neighbor", visible=True)
        hidden_ref = _LiveOrDeletedOcc("HiddenRef:1", "tok_hidden", visible=False)
        old_a = _LiveOrDeletedOcc("PartA:1", "tok_old_a", visible=True, raise_on_deleted=True)
        old_b = _LiveOrDeletedOcc("PartB:1", "tok_old_b", visible=True, raise_on_deleted=False)
        root = types.SimpleNamespace(
            parentDesign=des,
            occurrences=ff.FakeCollection([neighbor, hidden_ref, old_a, old_b]),
        )

        new_occs = {}

        def _fake_purge_part(d, name, group_name=None):
            kept = []
            for o in list(root.occurrences._items):
                if o._name.split(":", 1)[0] == name:
                    o.mark_deleted()
                else:
                    kept.append(o)
            root.occurrences._items[:] = kept
            return {"purged": True, "part": name}

        def _fake_create_component(r, name):
            o = _LiveOrDeletedOcc(f"{name}:1", f"tok_new_{name}", visible=True)
            root.occurrences._items.append(o)
            new_occs[name] = o
            tl.push_item(f"NewComp_{name}")
            return o

        restore_batches = []
        orig_set_lb = cad_sdk._set_light_bulb_batch

        def _spy_set_lb(d, ents, is_on):
            for ent in ents:
                self.assertFalse(
                    getattr(ent, "_deleted", False),
                    f"Deleted occurrence {getattr(ent, '_name', ent)!r} leaked to _set_light_bulb_batch(is_on={is_on})",
                )
            if is_on:
                restore_batches.append(list(ents))
            return orig_set_lb(d, ents, is_on)

        with (
            mock.patch.object(cad_sdk, "purge_part", side_effect=_fake_purge_part),
            mock.patch.object(cad_sdk, "create_component", side_effect=_fake_create_component),
            mock.patch.object(cad_sdk, "safe_group_timeline", return_value=types.SimpleNamespace(name="Grp")),
            mock.patch.object(cad_sdk, "verify_part_gate", return_value={"verdict": "PASS"}),
            mock.patch.object(cad_sdk, "_set_light_bulb_batch", side_effect=_spy_set_lb),
        ):
            res_a = cc.compile_part(
                root,
                {"name": "PartA", "ops": [{"name": "OpA", "fn": lambda c, x: (tl.push_item("EX_A"), "ok")[1]}]},
                replace=True,
                isolate_viewport=True,
                verify=True,
            )
            res_b = cc.compile_part(
                root,
                {"name": "PartB", "ops": [{"name": "OpB", "fn": lambda c, x: (tl.push_item("EX_B"), "ok")[1]}]},
                replace=True,
                isolate_viewport=True,
                verify=True,
            )

        self.assertEqual(res_a["verdict"], "PASS")
        self.assertEqual(res_b["verdict"], "PASS")
        self.assertTrue(restore_batches)
        self.assertNotIn(old_a, restore_batches[0])
        self.assertNotIn(old_a, restore_batches[-1])
        self.assertNotIn(old_b, restore_batches[-1])
        self.assertTrue(neighbor.isLightBulbOn)
        self.assertFalse(hidden_ref.isLightBulbOn)
        self.assertTrue(new_occs["PartA"].isLightBulbOn)
        self.assertTrue(new_occs["PartB"].isLightBulbOn)

    def test_apply_chamfer_and_compile_part_expose_chamfer_corner_types(self):
        """Regression: apply_chamfer and compile_part op='chamfer' must expose ChamferCornerTypes (including real Fusion BlendCornertype)."""
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.ChamferCornerTypes = types.SimpleNamespace(
            ChamferCornerType=0,
            MiterCornerType=1,
            BlendCornertype=2,
        )

        created_inputs = []

        class _FakeChamferEdgeSets:
            def addEqualDistanceChamferEdgeSet(self, edges, dist, tc):
                return True

            def addTwoDistancesChamferEdgeSet(self, edges, d1, d2, flipped, tc):
                return True

            def addDistanceAndAngleChamferEdgeSet(self, edges, d1, ang, flipped, tc):
                return True

        class _FakeChamferInput:
            def __init__(self):
                self.chamferEdgeSets = _FakeChamferEdgeSets()
                self.corner_type_assigned = False
                self._corner_type = None

            @property
            def cornerType(self):
                return self._corner_type

            @cornerType.setter
            def cornerType(self, val):
                self.corner_type_assigned = True
                self._corner_type = val

        class _FakeChamferFeatures:
            def createInput2(self):
                inp = _FakeChamferInput()
                created_inputs.append(inp)
                return inp

            def add(self, inp):
                return types.SimpleNamespace(name="CH", healthState=0, isValid=True)

        comp = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=_FakeChamferFeatures()))
        edge = types.SimpleNamespace(name="e1")

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # Default corner_type=None must leave Fusion default untouched
            cad_sdk.apply_chamfer(comp, [edge], "1 mm", name="CH_Default")
            # Named aliases matching adsk.fusion.ChamferCornerTypes
            cad_sdk.apply_chamfer(comp, [edge], "1 mm", name="CH_Chamfer", corner_type="chamfer")
            cad_sdk.apply_chamfer(comp, [edge], "1 mm", name="CH_Miter", corner_type="miter")
            cad_sdk.apply_chamfer(comp, [edge], "1 mm", name="CH_Blend", corner_type="blend")
            # Direct enum pass-through
            cad_sdk.apply_chamfer(comp, [edge], "1 mm", name="CH_Enum", corner_type=fake_adsk.fusion.ChamferCornerTypes.MiterCornerType)
            # Invalid string must raise CADRuleError
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_chamfer(comp, [edge], "1 mm", name="CH_Bad", corner_type="not_a_corner")

        self.assertFalse(created_inputs[0].corner_type_assigned)
        self.assertTrue(created_inputs[1].corner_type_assigned)
        self.assertEqual(created_inputs[1].cornerType, 0)
        self.assertEqual(created_inputs[2].cornerType, 1)
        self.assertEqual(created_inputs[3].cornerType, 2)
        self.assertEqual(created_inputs[4].cornerType, 1)

        # compile_part op="chamfer" forwards corner_type for both single-set and edge_sets forms
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl)
        b1 = types.SimpleNamespace(name="Body1", isSolid=True, isVisible=True)
        comp_cp = types.SimpleNamespace(name="Plate", parentDesign=des, bRepBodies=ff.FakeCollection([b1]))
        occ_cp = types.SimpleNamespace(name="Plate:1", component=comp_cp, isLightBulbOn=True)
        root_cp = types.SimpleNamespace(parentDesign=des, occurrences=ff.FakeCollection([occ_cp]))

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ_cp),
            mock.patch.object(cad_sdk, "apply_chamfer", return_value="CH_OK") as m_ch,
        ):
            res = cc.compile_part(
                root_cp,
                {
                    "name": "Plate",
                    "ops": [
                        {"op": "chamfer", "name": "CH_Single", "edges": [edge], "dist": "1 mm", "corner_type": "miter"},
                        {
                            "op": "chamfer",
                            "name": "CH_Multi",
                            "corner_type": "chamfer",
                            "edge_sets": [{"edges": [edge], "dist": "0.5 mm"}],
                        },
                    ],
                },
                verify=False,
                isolate_viewport=False,
            )

        self.assertEqual(res["verdict"], "PASS", res.get("failed_op"))
        self.assertEqual(m_ch.call_count, 2)
        self.assertEqual(m_ch.call_args_list[0].kwargs.get("corner_type"), "miter")
        self.assertEqual(m_ch.call_args_list[1].kwargs.get("corner_type"), "chamfer")

    def test_camel_case_density_unit_tokens_and_save_new_clean_document_post_save_creation_id(self):
        """Regression: live Fusion KilogramPerCubic* density unit tokens + save_new_clean_document post-save creationId."""
        # 1. Camel-case live Fusion structural_Density unit tokens
        unit_scales = {
            "KilogramPerCubicMeter": 1e-3,
            "KilogramPerCubicCentimeter": 1e3,
            "KilogramPerCubicMillimeter": 1e6,
            "GramPerCubicCentimeter": 1.0,
            "GramPerCubicMillimeter": 1e3,
        }
        for token, expected_scale in unit_scales.items():
            with self.subTest(token=token):
                self.assertAlmostEqual(cad_sdk._density_unit_scale_g_cm3(token), expected_scale, places=12)
                # Verify full assign_material round-trip in live Fusion unit token
                init_val = 1.13 / expected_scale
                target_g_cm3 = 0.649
                expected_val = target_g_cm3 / expected_scale
                lib_mat = ff.FakeMaterial("PA6-CF", init_val, units=token)
                doc_mats = ff.FakeDocumentMaterials()
                fake_adsk = ff.build_fake_adsk(libraries=[[lib_mat]])
                design = types.SimpleNamespace(materials=doc_mats)
                comp = types.SimpleNamespace(name="Part1", parentDesign=design, material=None)
                with ff.patch_adsk([cad_sdk], fake_adsk):
                    cad_sdk.assign_material(comp, "PA6-CF", density_g_cm3=target_g_cm3)
                prop = comp.material.materialProperties.itemById("structural_Density")
                self.assertAlmostEqual(prop.value, expected_val, delta=max(abs(expected_val) * 1e-6, 1e-12))

        # 2. save_new_clean_document captures refreshed post-save creationId when Fusion mutates doc.creationId on saveAs()
        folder = types.SimpleNamespace(dataFiles=ff.FakeCollection([types.SimpleNamespace(name="Other")]))

        class _MutatingDoc:
            def __init__(self, pre_cid, post_cid):
                self.creationId = pre_cid
                self._post_cid = post_cid
                self.dataFile = None
                self.name = "Untitled"

            def saveAs(self, name, fld, desc, tag):
                self.name = name
                self.dataFile = object()
                self.creationId = self._post_cid
                return True

        doc_mut = _MutatingDoc("clean-unsaved-1", "clean-saved-42")
        res = cad_sdk.save_new_clean_document(doc_mut, "Cricket Clean", folder, "dirty-99")
        self.assertIsInstance(res, dict)
        self.assertTrue(res["saved"])
        self.assertEqual(res["previous_creation_id"], "clean-unsaved-1")
        self.assertEqual(res["creation_id"], "clean-saved-42")
        self.assertTrue(res["creation_id_changed"])
        self.assertIn("cleanup_stage", res.get("note", ""))

        # Unchanged creationId still reports creation_id cleanly with creation_id_changed=False
        doc_same = _MutatingDoc("clean-same-1", "clean-same-1")
        res_same = cad_sdk.save_new_clean_document(doc_same, "Cricket Clean 2", folder, "dirty-99")
        self.assertIsInstance(res_same, dict)
        self.assertTrue(res_same["saved"])
        self.assertEqual(res_same["creation_id"], "clean-same-1")
        self.assertFalse(res_same["creation_id_changed"])

    def test_loft_rejects_multi_profile_section_and_assign_material_clones_custom_3d_print_names(self):
        """Fix 1B & 2B: compile_part loft rejects multi-profile sections with CADRuleError; assign_material clones custom 3D-print names with calibrated density from standard library bases."""
        # 1. Multi-profile loft section (e.g. pinched loop splitting into 2 coplanar regions) raises CADRuleError before loft_profiles()
        fake_adsk = ff.build_fake_adsk()
        tl = ff.FakeTimeline()
        xy = types.SimpleNamespace(name="xy")
        comp = types.SimpleNamespace(
            name="PinchedLoftPart",
            xYConstructionPlane=xy,
            xZConstructionPlane=types.SimpleNamespace(name="xz"),
            yZConstructionPlane=types.SimpleNamespace(name="yz"),
            bRepBodies=ff.FakeCollection([]),
        )
        occ = types.SimpleNamespace(name="PinchedLoftPart:1", component=comp, isLightBulbOn=True)
        design = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())
        comp.parentDesign = design
        root = types.SimpleNamespace(parentDesign=design, occurrences=ff.FakeCollection([occ]))

        def _fake_compose(_sk, shape, design=None):
            oc = fake_adsk.core.ObjectCollection.create()
            oc.add(types.SimpleNamespace(label=f"{shape}_p1"))
            if shape == "pinched_sec":
                oc.add(types.SimpleNamespace(label=f"{shape}_p2"))
            return oc

        spec = {
            "name": "PinchedLoftPart",
            "ops": [{
                "name": "LOFT_Pinched",
                "op": "loft",
                "sections": [
                    {"plane": "xy", "shape": "clean_sec"},
                    {"plane": "xy", "offset_expr": "5 mm", "shape": "pinched_sec"},
                ],
            }],
        }
        with (
            ff.patch_adsk([cad_sdk, cc], fake_adsk),
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "offset_plane", return_value=types.SimpleNamespace(name="off5")),
            mock.patch.object(cad_sdk, "sketch_on_face", return_value=types.SimpleNamespace(name="sk")),
            mock.patch.object(cad_sdk, "compose_sketch_profiles", side_effect=_fake_compose),
            mock.patch.object(cad_sdk, "loft_profiles") as m_loft,
        ):
            res = cc.compile_part(root, spec, verify=False, isolate_viewport=False)
        self.assertEqual(res["verdict"], "FAIL")
        self.assertIsNotNone(res["failed_op"])
        self.assertIn("CADRuleError", res["failed_op"]["error"])
        self.assertIn("section 2", res["failed_op"]["error"])
        self.assertIn("2 profiles", res["failed_op"]["error"])
        m_loft.assert_not_called()

        # 2. Custom 3D-print names in a clean doc (empty doc.materials, standard library only) clone with exact name & calibrated density!
        lib_mats = [
            ff.FakeMaterial("Nylon 6/6", 1140.0),
            ff.FakeMaterial("ABS Plastic", 1040.0),
            ff.FakeMaterial("Aluminum 6061", 2700.0),
        ]
        doc_mats = ff.FakeDocumentMaterials()
        fake_adsk_mat = ff.build_fake_adsk(libraries=[lib_mats])
        des_mat = types.SimpleNamespace(materials=doc_mats)

        with ff.patch_adsk([cad_sdk], fake_adsk_mat):
            c_hb = types.SimpleNamespace(name="Handle Bar", parentDesign=des_mat, material=None)
            got_hb = cad_sdk.assign_material(c_hb, "Nylon CF PA12 - 50% Infill", density_g_cm3=0.55)
            self.assertEqual(got_hb, "Nylon CF PA12 - 50% Infill")
            self.assertEqual(c_hb.material.name, "Nylon CF PA12 - 50% Infill")
            self.assertAlmostEqual(c_hb.material.materialProperties.itemById("structural_Density").value, 550.0, places=6)

            c_pa6 = types.SimpleNamespace(name="Bottom (1)", parentDesign=des_mat, material=None)
            got_pa6 = cad_sdk.assign_material(c_pa6, "PA6-CF Bambu 50% 6-wall", density_g_cm3=0.649)
            self.assertEqual(got_pa6, "PA6-CF Bambu 50% 6-wall")
            self.assertEqual(c_pa6.material.name, "PA6-CF Bambu 50% 6-wall")
            self.assertAlmostEqual(c_pa6.material.materialProperties.itemById("structural_Density").value, 649.0, places=6)

            # Unknown material WITHOUT density or fallback_base still returns None / raises under strict=True
            c_unk = types.SimpleNamespace(name="Unknown", parentDesign=des_mat, material=None)
            self.assertIsNone(cad_sdk.assign_material(c_unk, "Unobtanium_9000", strict=False))
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.assign_material(c_unk, "Unobtanium_9000", strict=True)

    def test_compile_part_holes_prefers_largest_body_and_searches_all_visible_solids(self):
        """When a part has a tiny detached island Body1 plus main shell Body2, holes must find the matching face on Body2."""
        import cad_compiler as cc

        tl = ff.FakeTimeline([])
        small_island = types.SimpleNamespace(name="Body1", isSolid=True, isVisible=True, volume=0.12)
        main_shell = types.SimpleNamespace(name="Body2", isSolid=True, isVisible=True, volume=140.0)
        comp = types.SimpleNamespace(
            name="Top (1)",
            bRepBodies=ff.FakeCollection([small_island, main_shell]),
            xYConstructionPlane=types.SimpleNamespace(name="xy"),
            xZConstructionPlane=types.SimpleNamespace(name="xz"),
            yZConstructionPlane=types.SimpleNamespace(name="yz"),
        )
        occ = types.SimpleNamespace(name="Top (1):1", component=comp, isLightBulbOn=True)
        design = types.SimpleNamespace(timeline=tl, materials=ff.FakeDocumentMaterials())
        comp.parentDesign = design
        root = types.SimpleNamespace(parentDesign=design, occurrences=ff.FakeCollection([occ]))

        target_face = types.SimpleNamespace(name="TopFace57_5")
        seen_bodies = []

        def _fake_find_face(body, **kw):
            seen_bodies.append(body.name)
            if body is main_shell and kw.get("target_coord_mm") == 57.5:
                return target_face
            raise cad_sdk.CADRuleError(f"No planar face found on '{body.name}'")

        cb_calls = []

        def _fake_cb(c, pts, dia, cb_dia, cb_depth, **kw):
            cb_calls.append({"participant_bodies": kw.get("participant_bodies")})
            return types.SimpleNamespace(name="HOLE_Top_1_1")

        spec = {
            "name": "Top (1)",
            "ops": [
                {
                    "op": "counterbored_holes",
                    "name": "HOLE_Top_1_1",
                    "face_normal": [0, 1, 0],
                    "face_mode": "target",
                    "target_coord_mm": 57.5,
                    "points_3d_mm": [[0.0, 57.5, 0.0]],
                    "dia": "3.0 mm",
                    "cb_dia": "6.0 mm",
                    "cb_depth": "2.0 mm",
                    "depth": "10.0 mm",
                }
            ],
        }
        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "find_planar_face", side_effect=_fake_find_face),
            mock.patch.object(cad_sdk, "sketch_on_face", return_value=types.SimpleNamespace(name="SK")),
            mock.patch.object(cad_sdk, "add_hole_points_3d", return_value=["pt1"]),
            mock.patch.object(cad_sdk, "finish_sketch"),
            mock.patch.object(cad_sdk, "add_counterbored_holes", side_effect=_fake_cb),
        ):
            res = cc.compile_part(root, spec, verify=False, replace=False, isolate_viewport=False)

        self.assertEqual(res["verdict"], "PASS", res)
        self.assertEqual(seen_bodies[0], "Body2")
        self.assertEqual(cb_calls[0]["participant_bodies"], [main_shell])

        # Also verify fallback to secondary visible body when the target face lives on small_island, not main_shell
        seen_bodies.clear()
        cb_calls.clear()

        def _fake_find_face_small(body, **kw):
            seen_bodies.append(body.name)
            if body is small_island:
                return target_face
            raise cad_sdk.CADRuleError(f"No planar face found on '{body.name}'")

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "find_planar_face", side_effect=_fake_find_face_small),
            mock.patch.object(cad_sdk, "sketch_on_face", return_value=types.SimpleNamespace(name="SK")),
            mock.patch.object(cad_sdk, "add_hole_points_3d", return_value=["pt1"]),
            mock.patch.object(cad_sdk, "finish_sketch"),
            mock.patch.object(cad_sdk, "add_counterbored_holes", side_effect=_fake_cb),
        ):
            res2 = cc.compile_part(root, spec, verify=False, replace=False, isolate_viewport=False)

        self.assertEqual(res2["verdict"], "PASS", res2)
        self.assertEqual(seen_bodies, ["Body2", "Body1"])
        self.assertEqual(cb_calls[0]["participant_bodies"], [small_island])


class TestWorker1CHardening(unittest.TestCase):
    def test_r29_stress_test_params_batch_per_param_sensitivity_and_intent_checks(self):
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.CalculationAccuracy = types.SimpleNamespace(LowCalculationAccuracy=0)

        state = {"chassis_len": 100.0, "air_cut": 10.0, "rib_h": 5.0}

        class _LiveParam:
            def __init__(self, name, nominal_mm):
                self.name = name
                self.expression = f"{nominal_mm} mm"
                self.dependentParameters = ff.FakeCollection(["dep1"])

        class _LiveBody:
            def __init__(self, mode_ref):
                self.name = "ChassisBody"
                self.isSolid = True
                self.isVisible = True
                self._mode = mode_ref

            @property
            def volume(self):
                # chassis_len changes volume unless mode == "area_only"; air_cut never changes anything!
                if self._mode["kind"] == "area_only":
                    return 10.0
                return 10.0 * (state["chassis_len"] / 100.0) * (1.0 + 0.01 * (state["rib_h"] - 5.0))

            @property
            def area(self):
                if self._mode["kind"] == "area_only":
                    return 50.0 + (state["chassis_len"] - 100.0)
                return 50.0

            @property
            def boundingBox(self):
                if self._mode["kind"] == "shrink_z":
                    z_max_cm = (100.0 - (state["chassis_len"] - 100.0)) * 0.1
                elif self._mode["kind"] == "tiny_z":
                    z_max_cm = (100.0 + 0.05 * (state["chassis_len"] - 100.0)) * 0.1
                else:
                    z_max_cm = state["chassis_len"] * 0.1
                return ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (5.0, 5.0, z_max_cm))

            def getPhysicalProperties(self, acc=None):
                return types.SimpleNamespace(centerOfMass=ff.FakePoint3D(2.5, 2.5, 5.0))

        mode = {"kind": "normal"}
        body = _LiveBody(mode)
        p_len = _LiveParam("chassis_len", 100.0)
        p_air = _LiveParam("air_cut", 10.0)
        p_rib = _LiveParam("rib_h", 5.0)

        def _eval_expr_mm(expr_str: str) -> float:
            cleaned = str(expr_str).strip()
            if cleaned.startswith("VAL(") and cleaned.endswith(")"):
                cleaned = cleaned[4:-1].strip()
            cleaned = cleaned.replace("mm", "").strip()
            return float(eval(cleaned, {"__builtins__": {}}, {}))

        def _modify_params(plist, vlist):
            for p_obj, vi in zip(plist, vlist):
                expr_s = getattr(vi, "stringValue", str(vi))
                if expr_s.startswith("VAL(") and expr_s.endswith(")"):
                    expr_s = expr_s[4:-1].strip()
                p_obj.expression = expr_s
                state[p_obj.name] = _eval_expr_mm(expr_s)
            return True

        comp = types.SimpleNamespace(name="Chassis", attributes=ff.FakeAttributes(), bRepBodies=ff.FakeCollection([body]))
        occ = types.SimpleNamespace(
            name="Chassis:1", fullPathName="Chassis:1",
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
            userParameters=ff.FakeCollection([p_len, p_air, p_rib]),
            timeline=ff.FakeTimeline(),
            modifyParameters=_modify_params,
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 1. Default per_param_sensitivity=True catches air_cut even though chassis_len moved aggregate volume!
            with self.assertRaises(cad_sdk.CADRuleError) as ctx_dead:
                cad_sdk.stress_test_params_batch(des, {"chassis_len": "2 mm", "air_cut": "5 mm"})
            self.assertIn("air_cut", str(ctx_dead.exception))
            self.assertNotIn("chassis_len", str(ctx_dead.exception))
            # Both params restored to nominal after failure
            self.assertAlmostEqual(state["chassis_len"], 100.0, places=5)
            self.assertAlmostEqual(state["air_cut"], 10.0, places=5)

            # 2. per_param_sensitivity=False preserves aggregate-only mode
            cad_sdk.stress_test_params_batch(
                des,
                {"chassis_len": "2 mm", "air_cut": "5 mm"},
                per_param_sensitivity=False,
            )

            # 3. Valid multi-param batch with directional intent_checks PASSES
            cad_sdk.stress_test_params_batch(
                des,
                {"chassis_len": "2 mm", "rib_h": "1 mm"},
                intent_checks={"chassis_len": {"bbox_axis": "z", "expected_sign": 1, "min_delta_mm": 0.5}},
            )
            self.assertAlmostEqual(state["chassis_len"], 100.0, places=5)
            self.assertAlmostEqual(state["rib_h"], 5.0, places=5)

            # 4. Wrong direction (shrinks Z when +1 expected) FAILS intent_checks
            mode["kind"] = "shrink_z"
            with self.assertRaises(cad_sdk.CADRuleError) as ctx_sign:
                cad_sdk.stress_test_params_batch(
                    des,
                    {"chassis_len": "2 mm"},
                    intent_checks={"chassis_len": {"bbox_axis": "z", "expected_sign": 1, "min_delta_mm": 0.5}},
                )
            self.assertIn("chassis_len", str(ctx_sign.exception))
            self.assertAlmostEqual(state["chassis_len"], 100.0, places=5)

            # 5. Insufficient delta (< min_delta_mm) FAILS intent_checks
            mode["kind"] = "tiny_z"
            with self.assertRaises(cad_sdk.CADRuleError) as ctx_min:
                cad_sdk.stress_test_params_batch(
                    des,
                    {"chassis_len": "2 mm"},
                    intent_checks={"chassis_len": {"bbox_axis": "z", "expected_sign": 1, "min_delta_mm": 0.5}},
                )
            self.assertIn("chassis_len", str(ctx_min.exception))

            # 6. Area-only delta (|dArea| > 1e-4, vol & bbox unchanged) PASSES sensitivity
            mode["kind"] = "area_only"
            cad_sdk.stress_test_params_batch(des, {"chassis_len": "2 mm"})

    def test_r12_mirror_cots_occurrence_and_mirror_features_auto_tag_local_cots_fallback(self):
        fake_adsk = ff.build_fake_adsk()

        def _mk_occ_tree(name, *, is_ref=False, tagged=False, children=()):
            attrs = ff.FakeAttributes()
            if tagged:
                attrs.add(cad_sdk.ATTR_GROUP, "local_cots_fallback", "preexisting")
            comp = types.SimpleNamespace(name=name.split(":")[0], attributes=attrs)
            return types.SimpleNamespace(
                name=name,
                entityToken=f"tok_{name}_{id(comp)}",
                isReferencedComponent=is_ref,
                component=comp,
                assemblyContext=None,
                childOccurrences=ff.FakeCollection(children),
            )

        class _FakeMirrorFeatures:
            def __init__(self, parent_occs):
                self._parent_occs = parent_occs

            def createInput(self, col, plane):
                return types.SimpleNamespace(entities=[col.item(i) for i in range(col.count)], plane=plane)

            def add(self, m_in):
                spawned = []
                for ent in m_in.entities:
                    child_copy = _mk_occ_tree(f"{ent.component.name}_Sub_Mirror:1", is_ref=False)
                    root_copy = _mk_occ_tree(f"{ent.component.name}_Mirror:1", is_ref=False, children=[child_copy])
                    self._parent_occs.append(root_copy)
                    spawned.append(root_copy)
                return types.SimpleNamespace(name="Mirror1", healthState=0, isValid=True, resultOccurrences=spawned)

        custom_existing = _mk_occ_tree("Bracket:1", is_ref=False)
        linked_servo = _mk_occ_tree("Servo_L:1", is_ref=True)
        local_cots_motor = _mk_occ_tree("Motor_L:1", is_ref=False, tagged=True)
        parent_occs = ff.FakeCollection([custom_existing, linked_servo, local_cots_motor])
        parent_comp = types.SimpleNamespace(
            name="Root",
            occurrences=parent_occs,
            features=types.SimpleNamespace(mirrorFeatures=_FakeMirrorFeatures(parent_occs)),
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 1. Explicit helper mirror_cots_occurrence recursively tags parent + child mirrored components
            feat1 = cad_sdk.mirror_cots_occurrence(
                parent_comp, linked_servo, "PL_YZ", name="MIR_Servo", reason="Mirrored servo COTS"
            )
            self.assertEqual(feat1.name, "MIR_Servo")
            mir_servo = parent_occs.item(3)
            self.assertEqual(
                mir_servo.component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback").value,
                "Mirrored servo COTS",
            )
            self.assertEqual(
                mir_servo.childOccurrences.item(0).component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback").value,
                "Mirrored servo COTS",
            )
            # Pre-existing custom bracket was NOT touched
            self.assertIsNone(custom_existing.component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback"))

            # 2. mirror_features auto-tags mirrored copies of referenced COTS and local_cots_fallback occurrences
            cad_sdk.mirror_features(parent_comp, [linked_servo], "PL_YZ", name="MIR_AutoRef")
            mir_auto_ref = parent_occs.item(4)
            self.assertIsNotNone(mir_auto_ref.component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback"))
            self.assertIsNotNone(mir_auto_ref.childOccurrences.item(0).component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback"))

            cad_sdk.mirror_features(parent_comp, [local_cots_motor], "PL_YZ", name="MIR_AutoLocal")
            mir_auto_loc = parent_occs.item(5)
            self.assertIsNotNone(mir_auto_loc.component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback"))

            # 3. mirror_features on a non-COTS custom occurrence does NOT tag its mirror copy as COTS
            cad_sdk.mirror_features(parent_comp, [custom_existing], "PL_YZ", name="MIR_Custom")
            mir_custom = parent_occs.item(6)
            self.assertIsNone(mir_custom.component.attributes.itemByName(cad_sdk.ATTR_GROUP, "local_cots_fallback"))

    def test_r23_assign_material_appearance_cloning_and_preservation(self):
        src_ap = types.SimpleNamespace(name="Nylon Matte Black")
        cf_ap = types.SimpleNamespace(name="Carbon Fiber - Plain")
        anod_ap = types.SimpleNamespace(name="Aluminum - Anodized Blue")

        base_nylon = ff.FakeMaterial("Nylon 6/6", density=1140.0, units="kg/m^3")
        base_nylon.appearance = src_ap
        lib_al = ff.FakeMaterial("Aluminum 6061", density=2700.0, units="kg/m^3")
        lib_al.appearance = types.SimpleNamespace(name="Aluminum - Satin")

        fake_adsk = ff.build_fake_adsk(libraries=[[base_nylon, lib_al]])
        # Add Fusion Appearance Library onto app.materialLibraries
        ap_lib = types.SimpleNamespace(
            name="Fusion Appearance Library",
            materials=ff.FakeCollection([]),
            appearances=ff.FakeCollection([cf_ap, anod_ap]),
        )
        fake_adsk.core.Application.get().materialLibraries.append(ap_lib)

        doc_mats = ff.FakeDocumentMaterials()
        des = types.SimpleNamespace(materials=doc_mats)
        c1 = types.SimpleNamespace(name="Part1", parentDesign=des, material=None)
        c2 = types.SimpleNamespace(name="Part2", parentDesign=des, material=None)
        c3 = types.SimpleNamespace(name="Part3", parentDesign=des, material=None)
        c4 = types.SimpleNamespace(name="Part4", parentDesign=des, material=None)

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 1. Preserves source library material's .appearance on cloned custom material
            n1 = cad_sdk.assign_material(c1, "PA6-CF", fallback_base="Nylon 6/6", density_g_cm3=1.24)
            self.assertEqual(n1, "PA6-CF")
            self.assertIs(c1.material.appearance, src_ap)

            # 2. Explicit appearance_name attaches library appearance onto cloned custom material (also via dict spec)
            n2 = cad_sdk.assign_material(
                c2,
                {"name": "PA6-CF CFWeave", "fallback_base": "Nylon 6/6", "density_g_cm3": 1.24, "appearance_name": "Carbon Fiber - Plain"},
            )
            self.assertEqual(n2, "PA6-CF CFWeave")
            self.assertIs(c2.material.appearance, cf_ap)

            # 3. Exact library match + explicit appearance_name clones into doc.materials without mutating library asset
            n3 = cad_sdk.assign_material(c3, "Aluminum 6061", appearance_name="Aluminum - Anodized Blue")
            self.assertEqual(n3, "Aluminum 6061")
            self.assertIs(c3.material.appearance, anod_ap)
            self.assertNotEqual(lib_al.appearance, anod_ap)

            # 4. Missing appearance_name with strict=True raises CADRuleError
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.assign_material(
                    c4, "PA6-CF MissingAp", fallback_base="Nylon 6/6", density_g_cm3=1.24,
                    appearance_name="Nonexistent Appearance", strict=True,
                )

    def test_r8_anchor_rehydrated_cots_single_ground_and_subassembly_guard(self):
        tl = ff.FakeTimeline()

        class _FakeRigidGroups:
            def __init__(self):
                self._items = []

            @property
            def count(self):
                return len(self._items)

            def add(self, col, include_children):
                rg = types.SimpleNamespace(name="RigidGroup1", healthState=0, occurrences=col, isIncludeChildren=include_children)
                self._items.append(rg)
                tl.push_item("RigidGroup1")
                return rg

        def _mk_occ(name, bb_cm, *, is_ref=False, is_grounded=False, children=()):
            comp = types.SimpleNamespace(
                name=name.split(":")[0],
                attributes=ff.FakeAttributes(),
                joints=ff.FakeCollection(),
                asBuiltJoints=ff.FakeCollection(),
                rigidGroups=ff.FakeCollection(),
            )
            return types.SimpleNamespace(
                name=name,
                entityToken=f"tok_{name}",
                component=comp,
                isVisible=True,
                isLightBulbOn=True,
                isReferencedComponent=is_ref,
                isGrounded=is_grounded,
                assemblyContext=None,
                childOccurrences=ff.FakeCollection(children),
                boundingBox=ff.FakeBoundingBox3D(bb_cm[:3], bb_cm[3:]),
            )

        sub_child = _mk_occ("SubPart:1", (-1, -1, -1, 1, 1, 1), is_ref=False)
        chassis_sub = _mk_occ("Chassis:1", (-5, -5, -5, 5, 5, 5), is_ref=False, is_grounded=False, children=[sub_child])
        extra_grounded = _mk_occ("OtherBase:1", (10, 0, 0, 12, 2, 2), is_ref=False, is_grounded=True)
        screw = _mk_occ("M3x10:1", (0, 0, 0, 1, 1, 1), is_ref=True)

        des = types.SimpleNamespace(timeline=tl)
        root = types.SimpleNamespace(
            parentDesign=des,
            occurrences=ff.FakeCollection([chassis_sub, extra_grounded, screw]),
            rigidGroups=_FakeRigidGroups(),
        )

        with ff.patch_adsk([cad_sdk, cc], ff.build_fake_adsk()), \
             mock.patch.object(cad_sdk, "add_as_built_joint", return_value=types.SimpleNamespace(name="ABJ1", healthState=0)):
            # 1. Single-ground discipline: ground_base ungrounds any other grounded root occ so only 1 root occ is grounded
            with self.assertWarns(UserWarning):
                res_abj = cc.anchor_rehydrated_cots(
                    root,
                    [screw],
                    host_map={"M3x10:1": "Chassis:1"},
                    mode="as_built_rigid",
                    ground_base="Chassis:1",
                )
            self.assertTrue(chassis_sub.isGrounded)
            self.assertFalse(extra_grounded.isGrounded)
            self.assertEqual(res_abj.get("grounded_base"), "Chassis:1")

            # 2. mode='rigid_group' refuses collapsing a custom sub-assembly into a monolithic COTS RigidGroup by default
            with self.assertRaises((ValueError, cad_sdk.CADRuleError)):
                cc.anchor_rehydrated_cots(
                    root,
                    [screw],
                    host_map={"M3x10:1": "Chassis:1"},
                    mode="rigid_group",
                )

            # 3. Explicit allow_single_host_collapse=True permits it and emits a warning
            with self.assertWarns(UserWarning):
                res_rg = cc.anchor_rehydrated_cots(
                    root,
                    [screw],
                    host_map={"M3x10:1": "Chassis:1"},
                    mode="rigid_group",
                    allow_single_host_collapse=True,
                )
            self.assertEqual(res_rg["rigid_group_count"], 1)
            self.assertTrue(res_rg.get("warnings"))

    def test_r9_r14_r20_r26_r27_compile_part_hardening(self):
        tl = ff.FakeTimeline()
        p_w = types.SimpleNamespace(name="chassis_width", value=14.0, unit="mm", expression="140 mm", dependentParameters=ff.FakeCollection(["d1"]))
        master_deck = types.SimpleNamespace(name="Master_Deck_Z")
        e_left = types.SimpleNamespace(name="e_left", x_mm=-70.0)
        e_right = types.SimpleNamespace(name="e_right", x_mm=70.0)
        e_mid = types.SimpleNamespace(name="e_mid", x_mm=0.0)
        b1 = types.SimpleNamespace(name="Body1", isSolid=True, isVisible=True, volume=10.0, edges=ff.FakeCollection([e_left, e_right, e_mid]))

        des = types.SimpleNamespace(
            timeline=tl,
            userParameters=ff.FakeCollection([p_w]),
        )
        comp = types.SimpleNamespace(
            name="Plate",
            parentDesign=des,
            bRepBodies=ff.FakeCollection([b1]),
            xYConstructionPlane=types.SimpleNamespace(name="XY"),
            xZConstructionPlane=types.SimpleNamespace(name="XZ"),
            yZConstructionPlane=types.SimpleNamespace(name="YZ"),
        )
        occ = types.SimpleNamespace(name="Plate:1", component=comp, isLightBulbOn=True)
        root = types.SimpleNamespace(
            name="Root",
            parentDesign=des,
            occurrences=ff.FakeCollection([occ]),
            constructionPlanes=ff.FakeCollection([master_deck]),
        )
        des.rootComponent = root

        # R9: default corner_type is "chamfer"; corner_type="blend" with default/True tangent_chain fails with ValueError!
        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "apply_chamfer", return_value="CH_OK") as m_ch,
        ):
            res_def = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_Def", "edges": [e_left], "dist": "1 mm"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_def["verdict"], "PASS", res_def)
            self.assertEqual(m_ch.call_args.kwargs.get("corner_type"), "chamfer")

            res_blend_fail = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_Blend", "edges": [e_left], "dist": "1 mm", "corner_type": "blend"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_blend_fail["verdict"], "FAIL")
            self.assertIn("ASM", res_blend_fail["failed_op"]["error"])

            # Even with strict_hygiene=False, the runtime chamfer guard still raises ValueError on ASM hang risk
            res_blend_runtime = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_Blend", "edges": [e_left], "dist": "1 mm", "corner_type": "blend"}]},
                verify=False, strict_hygiene=False, isolate_viewport=False,
            )
            self.assertEqual(res_blend_runtime["verdict"], "FAIL")
            self.assertIn("ValueError", res_blend_runtime["failed_op"]["error"])
            self.assertIn("ASM", res_blend_runtime["failed_op"]["error"])

            # Allowed when tangent_chain=False or allow_blend_chamfer=True
            res_blend_ok1 = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_B1", "edges": [e_left], "dist": "1 mm", "corner_type": "blend", "tangent_chain": False}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_blend_ok1["verdict"], "PASS", res_blend_ok1)
            res_blend_ok2 = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_B2", "edges": [e_left], "dist": "1 mm", "corner_type": "blend", "tangent_chain": True, "allow_blend_chamfer": True}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_blend_ok2["verdict"], "PASS", res_blend_ok2)

        # R14: No bare KeyError: 0 / IndexError crashes on missing keys, empty selections, or dict edges
        with mock.patch.object(cad_sdk, "create_component", return_value=occ):
            r_dict_edges = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "fillet", "name": "FIL_Bad", "edges": {"a": e_left}, "radius": "2 mm"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(r_dict_edges["verdict"], "FAIL")
            self.assertIn("FIL_Bad", r_dict_edges["failed_op"]["error"])
            self.assertNotIn("KeyError: 0", r_dict_edges["failed_op"]["error"])

            r_empty_edges = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "fillet", "name": "FIL_Empty", "edges_fn": lambda b: [], "radius": "2 mm"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(r_empty_edges["verdict"], "FAIL")
            self.assertIn("FIL_Empty", r_empty_edges["failed_op"]["error"])

            r_missing_key = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "extrude", "name": "EX_NoDist", "plane": "xy", "shape": "SH"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(r_missing_key["verdict"], "FAIL")
            self.assertIn("EX_NoDist", r_missing_key["failed_op"]["error"])

        # R26: "plane": "root:<PlaneName>" binds to rootComponent.constructionPlanes and passes occurrence=occ
        sk_calls = []

        def _fake_sk_on_face(c, pl, n, **kw):
            sk_calls.append((c, pl, n, kw))
            return types.SimpleNamespace(name=n)

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "sketch_on_face", side_effect=_fake_sk_on_face),
            mock.patch.object(cad_sdk, "compose_sketch_profiles", return_value="PROF"),
            mock.patch.object(cad_sdk, "extrude_distance", return_value="EX_OK"),
        ):
            res_root_pl = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "extrude", "name": "EX_Deck", "plane": "root:Master_Deck_Z", "shape": "SH", "distance": "5 mm"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_root_pl["verdict"], "PASS", res_root_pl)
            self.assertIs(sk_calls[0][1], master_deck)
            self.assertIs(sk_calls[0][3].get("occurrence"), occ)

            res_missing_pl = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "extrude", "name": "EX_BadPl", "plane": "root:NoSuchPlane", "shape": "SH", "distance": "5 mm"}]},
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_missing_pl["verdict"], "FAIL")
            self.assertIn("NoSuchPlane", res_missing_pl["failed_op"]["error"])

        # R27: fx-aware 2-arg (body, params) and 1-arg (body,) selectors in fillet/chamfer
        captured_edges = []

        def _fake_fillet(c, edges, r, **kw):
            captured_edges.append(list(edges))
            return "FIL_OK"

        with (
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "apply_fillet", side_effect=_fake_fillet),
            mock.patch.object(cad_sdk, "apply_chamfer", side_effect=lambda c, edges=None, *a, **kw: captured_edges.append(list(edges or [])) or "CH_OK"),
        ):
            res_fx = cc.compile_part(
                root,
                {
                    "name": "Plate",
                    "ops": [
                        {
                            "op": "fillet",
                            "name": "FIL_2Arg",
                            "edges_fn": lambda b, params: [e for e in b.edges if abs(e.x_mm) == params["chassis_width"] / 2.0],
                            "radius": "2 mm",
                        },
                        {
                            "op": "chamfer",
                            "name": "CH_1Arg",
                            "edges_fn": lambda b: [e_mid],
                            "dist": "1 mm",
                        },
                        {
                            "op": "fillet",
                            "name": "FIL_EdgePred",
                            "edge_predicate": lambda e, params: e.x_mm == params["chassis_width"] / 2.0,
                            "radius": "1 mm",
                        },
                    ],
                },
                verify=False, isolate_viewport=False,
            )
            self.assertEqual(res_fx["verdict"], "PASS", res_fx)
            self.assertEqual([e.name for e in captured_edges[0]], ["e_left", "e_right"])
            self.assertEqual([e.name for e in captured_edges[1]], ["e_mid"])
            self.assertEqual([e.name for e in captured_edges[2]], ["e_right"])

        # R20: replace=True when Purchased Hardware / Assembly Joints exists emits structured timeline_order_warning
        tl_post = ff.FakeTimeline()
        grp_hw = ff.FakeTimelineGroup("Purchased Hardware", [], parent_timeline=tl_post, index=0)
        tl_post._items.append(grp_hw)
        tl_post._groups.append(grp_hw)
        des.timeline = tl_post

        with (
            mock.patch.object(cad_sdk, "purge_part", return_value={"deleted": 1}),
            mock.patch.object(cad_sdk, "create_component", return_value=occ),
            mock.patch.object(cad_sdk, "apply_chamfer", return_value="CH_OK"),
        ):
            with self.assertWarns(UserWarning):
                res_warn = cc.compile_part(
                    root,
                    {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_Post", "edges": [e_left], "dist": "1 mm"}]},
                    verify=False, replace=True, isolate_viewport=False,
                )
            self.assertEqual(res_warn["verdict"], "PASS")
            self.assertIn("timeline_order_warning", res_warn)
            self.assertEqual(res_warn["timeline_order_warning"]["code"], "POST_COTS_RECOMPILE")
            self.assertIn("Purchased Hardware", res_warn["timeline_order_warning"]["existing_groups"])

            res_ack = cc.compile_part(
                root,
                {"name": "Plate", "ops": [{"op": "chamfer", "name": "CH_Post2", "edges": [e_left], "dist": "1 mm"}]},
                verify=False, replace=True, isolate_viewport=False, allow_post_cots_recompile=True,
            )
            self.assertNotIn("timeline_order_warning", res_ack)

    def test_r11_compile_part_sub_assembly_routing(self):
        tl = ff.FakeTimeline()
        des = types.SimpleNamespace(timeline=tl)
        created_calls = []

        def _make_comp(name):
            return types.SimpleNamespace(
                name=name,
                parentDesign=des,
                occurrences=ff.FakeCollection([]),
                bRepBodies=ff.FakeCollection([]),
                xYConstructionPlane=types.SimpleNamespace(name="XY"),
            )

        root = _make_comp("Root")
        des.rootComponent = root
        handle_comp = _make_comp("Carry Handle")
        handle_occ = types.SimpleNamespace(name="Carry Handle:1", component=handle_comp, isLightBulbOn=True)
        root.occurrences.append(handle_occ)

        def _fake_create_comp(parent_comp, cname, grounded=False):
            c = _make_comp(cname)
            o = types.SimpleNamespace(name=f"{cname}:1", component=c, isLightBulbOn=True)
            parent_comp.occurrences.append(o)
            created_calls.append((parent_comp.name, cname))
            return o

        with mock.patch.object(cad_sdk, "create_component", side_effect=_fake_create_comp):
            r0 = cc.compile_part(root, {"name": "FrameRail", "sub_assembly": "Chassis", "ops": []}, verify=False, isolate_viewport=False)
            r1 = cc.compile_part(root, {"name": "CrossBrace", "sub_assembly": "Chassis", "ops": []}, verify=False, isolate_viewport=False)
            r2 = cc.compile_part(root, {"name": "GripBar", "ops": []}, parent_comp=handle_occ, verify=False, isolate_viewport=False)
            r3 = cc.compile_part(root, {"name": "CellTray", "sub_assembly": "Battery Bay", "ops": []}, verify=False, isolate_viewport=False)

        self.assertEqual((r0["verdict"], r1["verdict"], r2["verdict"], r3["verdict"]), ("PASS", "PASS", "PASS", "PASS"))
        self.assertEqual(
            created_calls,
            [
                ("Root", "Chassis"),
                ("Chassis", "FrameRail"),
                ("Chassis", "CrossBrace"),
                ("Carry Handle", "GripBar"),
                ("Root", "Battery Bay"),
                ("Battery Bay", "CellTray"),
            ],
        )
        self.assertEqual(r0.get("sub_assembly"), "Chassis")
        self.assertEqual(r2.get("sub_assembly"), "Carry Handle")
        self.assertEqual(r3.get("sub_assembly"), "Battery Bay")

    def test_apply_chamfer_conflict_return_check_defaults_and_ref_face_normal_partition(self):
        """Regression: apply_chamfer enforces dist2/angle mutual exclusivity, checks bool return, inherits defaults, and partitions edges by ref_face_normal."""
        calls = []
        fail_next = [False]

        class _FakeChamferEdgeSets:
            def addEqualDistanceChamferEdgeSet(self, col, d, tc):
                calls.append(("equal", col.count, d, tc))
                return not fail_next[0]

            def addTwoDistancesChamferEdgeSet(self, col, d1, d2, flipped, tc):
                calls.append(("two_dist", col.count, d1, d2, flipped, tc))
                return not fail_next[0]

            def addDistanceAndAngleChamferEdgeSet(self, col, d, ang, flipped, tc):
                calls.append(("dist_ang", col.count, d, ang, flipped, tc))
                return not fail_next[0]

        class _FakeChamferFeats:
            def createInput2(self):
                return types.SimpleNamespace(chamferEdgeSets=_FakeChamferEdgeSets())

            def add(self, inp):
                return types.SimpleNamespace(name="CH", healthState=0)

        comp = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=_FakeChamferFeats()))

        def _make_edge(n_fwd, n_rev):
            def _mk_face(nxyz):
                ev = types.SimpleNamespace(
                    getNormalAtPoint=lambda _pt: (True, types.SimpleNamespace(x=nxyz[0], y=nxyz[1], z=nxyz[2]))
                )
                return types.SimpleNamespace(evaluator=ev, pointOnFace=(0.0, 0.0, 0.0))

            co0 = types.SimpleNamespace(loop=types.SimpleNamespace(face=_mk_face(n_fwd)), isParamReversed=False)
            co1 = types.SimpleNamespace(loop=types.SimpleNamespace(face=_mk_face(n_rev)), isParamReversed=True)
            return types.SimpleNamespace(
                coEdges=types.SimpleNamespace(count=2, item=lambda i: (co0, co1)[i]),
                evaluator=types.SimpleNamespace(
                    getParameterExtents=lambda: (True, 0.0, 1.0),
                    getPointAtParameter=lambda _t: (True, (0.0, 0.0, 0.0)),
                ),
            )

        e_fwd = _make_edge((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))  # Y+ already forward -> needs flip=False
        e_rev = _make_edge((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))   # Y+ is reversed -> needs flip=True

        class _FakeObjCol:
            def __init__(self):
                self._items = []

            @classmethod
            def create(cls):
                return cls()

            @property
            def count(self):
                return len(self._items)

            def add(self, item):
                self._items.append(item)

            def item(self, idx):
                return self._items[idx]

        fake_adsk_local = types.SimpleNamespace(
            core=types.SimpleNamespace(
                ObjectCollection=_FakeObjCol,
                ValueInput=types.SimpleNamespace(createByString=lambda s: f"VAL({s})"),
            ),
            fusion=types.SimpleNamespace(
                ChamferCornerTypes=types.SimpleNamespace(
                    ChamferCornerType=0, MiterCornerType=1, BlendCornertype=2
                )
            ),
        )
        with (
            mock.patch.object(cad_sdk, "adsk", fake_adsk_local),
            mock.patch.object(cad_sdk, "assert_healthy", side_effect=lambda f, n=None: f),
        ):
            # 1. Mutual exclusivity of dist2 and angle
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_chamfer(comp, [e_fwd], "1 mm", dist2_expr="2 mm", angle_expr="30 deg")
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_chamfer(comp, edge_sets=[{"edges": [e_fwd], "dist": "1 mm", "dist2": "2 mm", "angle": "30 deg"}])

            # 2. Empty string expressions rejected instead of silently falling through
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_chamfer(comp, [e_fwd], "1 mm", dist2_expr="   ")
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_chamfer(comp, [e_fwd], "1 mm", angle_expr="")

            # 3. ref_face_normal partitions mixed-coedge edges into unflipped + flipped sub-edge-sets in ONE feature
            calls.clear()
            cad_sdk.apply_chamfer(comp, [e_fwd, e_rev], "2 mm", dist2_expr="6 mm", ref_face_normal=(0.0, 1.0, 0.0))
            self.assertEqual(
                calls,
                [
                    ("two_dist", 1, "VAL(2 mm)", "VAL(6 mm)", False, False),
                    ("two_dist", 1, "VAL(2 mm)", "VAL(6 mm)", True, False),
                ],
            )

            # 4. edge_sets inherits top-level angle_expr unless set overrides with dist2
            calls.clear()
            cad_sdk.apply_chamfer(
                comp,
                edge_sets=[
                    {"edges": [e_fwd], "dist": "1.5 mm"},
                    {"edges": [e_rev], "dist": "2 mm", "dist2": "4 mm"},
                ],
                angle_expr="30 deg",
            )
            self.assertEqual(
                calls,
                [
                    ("dist_ang", 1, "VAL(1.5 mm)", "VAL(30 deg)", False, False),
                    ("two_dist", 1, "VAL(2 mm)", "VAL(4 mm)", False, False),
                ],
            )

            # 5. Rejected add*ChamferEdgeSet returning False raises CADRuleError
            fail_next[0] = True
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_chamfer(comp, [e_fwd], "1 mm")


class TestAssemblyProxyAndBlendDiagnosis(unittest.TestCase):
    def test_add_rigid_group_handles_nested_proxy_entity_token_crash_and_is_idempotent(self):
        fake_adsk = ff.build_fake_adsk()
        parent_occ = ff.FakeOccurrence("SubAsm:1", entity_token="TOK_SUB")
        # Two separate wrappers of the same nested occurrence whose .entityToken raises RuntimeError
        child_a1 = ff.FakeOccurrence(
            "Bolt:1",
            assembly_context=parent_occ,
            raise_on_entity_token=True,
            full_path_name="SubAsm:1+Bolt:1",
        )
        child_a2 = ff.FakeOccurrence(
            "Bolt:1",
            assembly_context=parent_occ,
            raise_on_entity_token=True,
            full_path_name="SubAsm:1+Bolt:1",
        )
        child_b = ff.FakeOccurrence(
            "Nut:1",
            assembly_context=parent_occ,
            raise_on_entity_token=True,
            full_path_name="SubAsm:1+Nut:1",
        )
        child_c = ff.FakeOccurrence(
            "Washer:1",
            assembly_context=parent_occ,
            raise_on_entity_token=True,
            full_path_name="SubAsm:1+Washer:1",
        )
        root = types.SimpleNamespace(rigidGroups=ff.FakeRigidGroups())

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # Duplicate wrapper of child_a collapses cleanly instead of crashing on entityToken
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.add_rigid_group(root, [child_a1, child_a2], name="RG_Single")

            rg1 = cad_sdk.add_rigid_group(root, [child_a1, child_a2, child_b], name="RG_AB")
            self.assertEqual(root.rigidGroups.count, 1)
            self.assertEqual(rg1.occurrences.count, 2)

            # Reversed order & fresh wrapper -> idempotent reuse, no duplicate created
            rg1_again = cad_sdk.add_rigid_group(root, [child_b, child_a2], name="RG_AB_Dup")
            self.assertIs(rg1_again, rg1)
            self.assertEqual(root.rigidGroups.count, 1)

            # Distinct occurrence set creates a new RigidGroup
            rg2 = cad_sdk.add_rigid_group(root, [child_a1, child_c], name="RG_AC")
            self.assertIsNot(rg2, rg1)
            self.assertEqual(root.rigidGroups.count, 2)

    def test_ensure_proxy_and_set_grounded(self):
        comp_a = types.SimpleNamespace(name="PartA")
        comp_b = types.SimpleNamespace(name="PartB")
        root = types.SimpleNamespace(name="Root")
        des = types.SimpleNamespace(rootComponent=root)
        root.parentDesign = des
        comp_a.parentDesign = des

        occ_top = ff.FakeOccurrence("PartA:1", component=comp_a, source_component=root, entity_token="TOK_A1")
        occ_other = ff.FakeOccurrence("PartB:1", component=comp_b, source_component=root, entity_token="TOK_B1")
        occ_nested_ctx = ff.FakeOccurrence(
            "SubPart:1",
            component=comp_a,
            assembly_context=occ_top,
            raise_on_entity_token=True,
        )
        occ_nested_src = ff.FakeOccurrence(
            "NativeChild:1",
            component=comp_b,
            source_component=comp_a,
            assembly_context=None,
        )

        body_a = ff.FakeBRepBody("BodyA", parent_component=comp_a)
        native_edge = ff.FakeBRepEdge("E1", body=body_a, entity_token="EDGE_1")

        # 1. ensure_proxy(ent, None) returns ent unchanged
        self.assertIs(cad_sdk.ensure_proxy(native_edge, None), native_edge)

        # 2. ensure_proxy wraps native entity into occ's context
        proxy_a = cad_sdk.ensure_proxy(native_edge, occ_top)
        self.assertIsNot(proxy_a, native_edge)
        self.assertIs(proxy_a.assemblyContext, occ_top)

        # 3. ensure_proxy returns already-matching proxy unchanged (even with raising entityToken)
        self.assertIs(cad_sdk.ensure_proxy(proxy_a, occ_top), proxy_a)
        proxy_nested = cad_sdk.ensure_proxy(native_edge, occ_nested_ctx)
        self.assertIs(proxy_nested.assemblyContext, occ_nested_ctx)
        self.assertIs(cad_sdk.ensure_proxy(proxy_nested, occ_nested_ctx), proxy_nested)

        # 4. ensure_proxy raises clear error on different context or non-proxiable object
        with self.assertRaises(cad_sdk.CADRuleError) as cm_ctx:
            cad_sdk.ensure_proxy(proxy_a, occ_other)
        self.assertIn("assemblyContext", str(cm_ctx.exception))
        self.assertIn("PartA:1", str(cm_ctx.exception))
        self.assertIn("PartB:1", str(cm_ctx.exception))

        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.ensure_proxy(types.SimpleNamespace(name="NoProxy"), occ_top)

        # 5. set_grounded uses isGrounded for top-level and isGroundToParent for nested
        self.assertEqual(cad_sdk.set_grounded(occ_top, True), "isGrounded")
        self.assertTrue(occ_top.isGrounded)
        self.assertFalse(occ_top.isGroundToParent)
        self.assertEqual(cad_sdk.set_grounded(occ_top, False), "isGrounded")
        self.assertFalse(occ_top.isGrounded)

        self.assertEqual(cad_sdk.set_grounded(occ_nested_ctx, True), "isGroundToParent")
        self.assertTrue(occ_nested_ctx.isGroundToParent)
        self.assertFalse(occ_nested_ctx.isGrounded)

        self.assertEqual(cad_sdk.set_grounded(occ_nested_src, True), "isGroundToParent")
        self.assertTrue(occ_nested_src.isGroundToParent)
        self.assertFalse(occ_nested_src.isGrounded)

    def test_joint_helpers_normalize_proxies_and_prevent_duplicates(self):
        fake_adsk = ff.build_fake_adsk()
        comp1 = types.SimpleNamespace(name="Housing")
        comp2 = types.SimpleNamespace(name="Arm")
        comp3 = types.SimpleNamespace(name="Other")
        occ1 = ff.FakeOccurrence("Housing:1", component=comp1, entity_token="TOK_H1")
        occ2 = ff.FakeOccurrence("Arm:1", component=comp2, entity_token="TOK_A1")
        occ3 = ff.FakeOccurrence("Other:1", component=comp3, entity_token="TOK_O1")

        body1 = ff.FakeBRepBody("HousingBody", parent_component=comp1)
        body2 = ff.FakeBRepBody("ArmBody", parent_component=comp2)
        body3 = ff.FakeBRepBody("OtherBody", parent_component=comp3)
        edge1 = ff.FakeBRepEdge("BoreH", body=body1, entity_token="E_H")
        edge2 = ff.FakeBRepEdge("BoreA", body=body2, entity_token="E_A")
        edge3_proxy = ff.FakeBRepEdge("BoreO", body=body3, entity_token="E_O").createForAssemblyContext(occ3)

        root = types.SimpleNamespace(
            joints=ff.FakeJoints(),
            asBuiltJoints=ff.FakeAsBuiltJoints(),
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 1. add_as_built_joint proxies native pivot_edge and is idempotent across swapped occs
            ab1 = cad_sdk.add_as_built_joint(root, occ1, occ2, "revolute", "J_Hinge", pivot_edge=edge1)
            self.assertEqual(root.asBuiltJoints.count, 1)
            self.assertIs(ab1.geometry.entityOne.assemblyContext, occ1)

            ab1_dup = cad_sdk.add_as_built_joint(root, occ2, occ1, "revolute", "J_Hinge_Dup", pivot_edge=edge1)
            self.assertIs(ab1_dup, ab1)
            self.assertEqual(root.asBuiltJoints.count, 1)

            # Different motion creates a distinct joint; repeating rigid is idempotent
            ab_rig = cad_sdk.add_as_built_joint(root, occ1, occ3, "rigid", "J_Rig")
            self.assertEqual(root.asBuiltJoints.count, 2)
            self.assertIs(cad_sdk.add_as_built_joint(root, occ3, occ1, "rigid", "J_Rig2"), ab_rig)
            self.assertEqual(root.asBuiltJoints.count, 2)

            # Pivot edge from unrelated assembly context raises clear error
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.add_as_built_joint(root, occ1, occ2, "revolute", "J_BadCtx", pivot_edge=edge3_proxy)

            # 2. mate_coaxial_rigid proxies moving/target edges and is idempotent
            j1 = cad_sdk.mate_coaxial_rigid(
                root,
                occ2,
                edge2,
                edge1,
                "J_Mate1",
                axis_vec=(0, 0, 1),
                target_occ=occ1,
            )
            self.assertEqual(root.joints.count, 1)
            self.assertIs(j1.geometryOrOriginOne.entityOne.assemblyContext, occ2)
            self.assertIs(j1.geometryOrOriginTwo.entityOne.assemblyContext, occ1)

            j1_dup = cad_sdk.mate_coaxial_rigid(
                root,
                occ2,
                edge2,
                edge1,
                "J_Mate1_Dup",
                axis_vec=(0, 0, 1),
                target_occ=occ1,
            )
            self.assertIs(j1_dup, j1)
            self.assertEqual(root.joints.count, 1)

            # Wrong moving_edge context raises CADRuleError
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.mate_coaxial_rigid(root, occ2, edge3_proxy, edge1, "J_Bad", axis_vec=(0, 0, 1), target_occ=occ1)

    def test_apply_fillet_diagnosis_identifies_failing_edge_max_size_and_leaves_design_unchanged(self):
        fake_adsk = ff.build_fake_adsk()
        tl = ff.FakeTimeline([ff.FakeTimelineItem("Extrude1"), ff.FakeTimelineItem("Extrude2")])
        body = ff.FakeBRepBody("Housing", face_count=6)
        edges = [
            ff.FakeBRepEdge(f"E{i}", length_mm=10.0 + i * 2.5, face_surface_types=(0, 1 if i == 4 else 0), body=body)
            for i in range(6)
        ]
        # Edge 4 fails above 1.2 mm; all others tolerate up to 10 mm
        fillet_feats = ff.FakeFilletFeatures(timeline=tl, edge_max_mm={edges[4]: 1.2})
        comp = types.SimpleNamespace(
            name="Housing",
            parentDesign=types.SimpleNamespace(attributes=ff.FakeAttributes()),
            features=types.SimpleNamespace(filletFeatures=fillet_feats),
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm:
                cad_sdk.apply_fillet(comp, edges, "3 mm", allow_override=True)

        msg = str(cm.exception)
        self.assertIs(type(cm.exception), RuntimeError)
        self.assertIn("Fillet failed at R=3.00 mm", msg)
        self.assertIn("failing_edges=[4]", msg)
        self.assertIn("len=20.00mm", msg)
        self.assertIn("faces=[Plane, Cylinder]", msg)
        m_sz = re.search(r"max_working_size=([0-9.]+)mm", msg)
        self.assertIsNotNone(m_sz, f"Missing max_working_size in: {msg}")
        reported_mm = float(m_sz.group(1))
        self.assertGreaterEqual(reported_mm, 1.0)
        self.assertLessEqual(reported_mm, 1.21)
        # Design left completely unchanged (every successful trial deleted immediately)
        self.assertEqual(tl.count, 2)
        self.assertEqual(body.faces.count, 6)
        # Bounded trials: 1 initial + <= 16 diagnosis trials
        self.assertLessEqual(len(fillet_feats.add_calls), 1 + 16)

        # Opt-out via diagnose=False does zero extra trials
        fillet_feats.add_calls.clear()
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_off:
                cad_sdk.apply_fillet(comp, edges, "3 mm", allow_override=True, diagnose=False)
        self.assertEqual(len(fillet_feats.add_calls), 1)
        self.assertNotIn("diagnosis", str(cm_off.exception))

        # Unhealthy return preserves CADRuleError and leaves design clean
        fillet_unhealthy = ff.FakeFilletFeatures(timeline=tl, edge_max_mm={edges[4]: 1.2}, unhealthy_on_fail=True)
        comp_u = types.SimpleNamespace(
            name="Housing",
            parentDesign=types.SimpleNamespace(attributes=ff.FakeAttributes()),
            features=types.SimpleNamespace(filletFeatures=fillet_unhealthy),
        )
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError) as cm_u:
                cad_sdk.apply_fillet(comp_u, edges, "3 mm", allow_override=True)
        self.assertIn("failing_edges=[4]", str(cm_u.exception))
        self.assertEqual(tl.count, 2)
        self.assertEqual(body.faces.count, 6)

    def test_apply_chamfer_diagnosis_bisection_floor_interactions_bounds_and_never_masks(self):
        fake_adsk = ff.build_fake_adsk()
        tl = ff.FakeTimeline([ff.FakeTimelineItem("BaseExtrude")])
        body = ff.FakeBRepBody("Plate", face_count=6)
        edges = [
            ff.FakeBRepEdge(f"C{i}", length_mm=8.0 + i, face_surface_types=(0, 0), body=body)
            for i in range(5)
        ]

        # 1. Single failing edge (index 2) with max working size 0.8 mm
        ch_feats = ff.FakeChamferFeatures(timeline=tl, edge_max_mm={edges[2]: 0.8})
        comp = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=ch_feats))
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm:
                cad_sdk.apply_chamfer(comp, edges, "2 mm")

        msg = str(cm.exception)
        self.assertIs(type(cm.exception), RuntimeError)
        self.assertIn("Chamfer failed at dist=2.00 mm", msg)
        self.assertIn("failing_edges=[2]", msg)
        self.assertIn("len=10.00mm", msg)
        self.assertIn("faces=[Plane, Plane]", msg)
        m_sz = re.search(r"max_working_size=([0-9.]+)mm", msg)
        self.assertIsNotNone(m_sz, f"Missing max_working_size in: {msg}")
        self.assertGreaterEqual(float(m_sz.group(1)), 0.65)
        self.assertLessEqual(float(m_sz.group(1)), 0.81)
        self.assertEqual(tl.count, 1)
        self.assertEqual(body.faces.count, 6)
        self.assertLessEqual(len(ch_feats.add_calls), 1 + 16)

        # 2. Edge failing even at floor (< 0.05 mm)
        ch_floor = ff.FakeChamferFeatures(timeline=tl, edge_max_mm={edges[0]: 0.0})
        comp_floor = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=ch_floor))
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_fl:
                cad_sdk.apply_chamfer(comp_floor, [edges[0]], "2 mm")
        self.assertIn("max_working_size=<0.05mm", str(cm_fl.exception))
        # Single edge needs 0 bisection trials + 1 floor probe
        self.assertEqual(len(ch_floor.add_calls), 2)
        self.assertEqual(tl.count, 1)
        self.assertEqual(body.faces.count, 6)

        # 3. Pairwise interaction failure (each edge works alone, pair fails)
        ch_pair = ff.FakeChamferFeatures(timeline=tl, failing_pairs=[(edges[0], edges[1])])
        comp_pair = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=ch_pair))
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_pr:
                cad_sdk.apply_chamfer(comp_pair, [edges[0], edges[1]], "1.5 mm")
        self.assertIn("failing_interactions=[[0, 1]]", str(cm_pr.exception))
        self.assertEqual(tl.count, 1)
        self.assertEqual(body.faces.count, 6)

        # 4. Hard trial bound on large all-failing edge set (32 edges)
        many_edges = [ff.FakeBRepEdge(f"M{i}", length_mm=5.0, body=body) for i in range(32)]
        ch_many = ff.FakeChamferFeatures(timeline=tl, edge_max_mm={e: 0.2 for e in many_edges})
        comp_many = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=ch_many))
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_many:
                cad_sdk.apply_chamfer(comp_many, many_edges, "3 mm")
        self.assertLessEqual(len(ch_many.add_calls), 1 + 16)
        self.assertIn("trials=16/16", str(cm_many.exception))
        self.assertEqual(tl.count, 1)
        self.assertEqual(body.faces.count, 6)

        # 5. Opt-out via diagnose=False
        ch_feats.add_calls.clear()
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_opt:
                cad_sdk.apply_chamfer(comp, edges, "2 mm", diagnose=False)
        self.assertEqual(len(ch_feats.add_calls), 1)
        self.assertNotIn("diagnosis", str(cm_opt.exception))

        # 6. Diagnosis internal error never masks original error
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with mock.patch.object(cad_sdk, "_diagnose_blend_failure", side_effect=ZeroDivisionError("diag-boom")):
                with self.assertRaises(RuntimeError) as cm_mask:
                    cad_sdk.apply_chamfer(comp, edges, "2 mm")
        self.assertIs(type(cm_mask.exception), RuntimeError)
        self.assertIn("Chamfer failed at dist=2.00 mm", str(cm_mask.exception))
        self.assertIn("diagnosis failed: ZeroDivisionError: diag-boom", str(cm_mask.exception))

        # 7. Wall-time budget hard-stops trials cleanly
        ticks = iter([0.0, 0.0, 9.0, 9.0, 9.0, 9.0])
        ch_time = ff.FakeChamferFeatures(timeline=tl, edge_max_mm={e: 0.2 for e in edges})
        comp_time = types.SimpleNamespace(features=types.SimpleNamespace(chamferFeatures=ch_time))
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with mock.patch.object(cad_sdk.time, "monotonic", side_effect=lambda: next(ticks, 9.0)):
                with self.assertRaises(RuntimeError) as cm_t:
                    cad_sdk.apply_chamfer(comp_time, edges, "2 mm")
        self.assertEqual(len(ch_time.add_calls), 1)
        self.assertIn("trials=0/16", str(cm_t.exception))

    def test_idempotent_joint_prechecks_fail_closed_and_apply_limits(self):
        fake_adsk = ff.build_fake_adsk()
        comp1 = types.SimpleNamespace(name="Housing")
        comp2 = types.SimpleNamespace(name="Arm")
        occ1 = ff.FakeOccurrence("Housing:1", component=comp1, entity_token="TOK_H1")
        occ2 = ff.FakeOccurrence("Arm:1", component=comp2, entity_token="TOK_A1")
        body1 = ff.FakeBRepBody("HousingBody", parent_component=comp1)
        body2 = ff.FakeBRepBody("ArmBody", parent_component=comp2)
        edge1 = ff.FakeBRepEdge("BoreH", body=body1, entity_token="E_H")
        edge2 = ff.FakeBRepEdge("BoreA", body=body2, entity_token="E_A")
        edge1_proxy = edge1.createForAssemblyContext(occ1)
        edge2_proxy = edge2.createForAssemblyContext(occ2)

        # (1) JointOrigin with geometry=None must NOT falsely match mate_coaxial_rigid
        unrelated_origin_joint = types.SimpleNamespace(
            name="J_OriginNone",
            healthState=0,
            isSuppressed=False,
            isValid=True,
            occurrenceOne=occ2,
            occurrenceTwo=occ1,
            geometryOrOriginOne=types.SimpleNamespace(geometry=None),
            geometryOrOriginTwo=types.SimpleNamespace(geometry=None),
            jointMotion=types.SimpleNamespace(objectType="adsk::fusion::RigidJointMotion"),
        )
        root = types.SimpleNamespace(
            joints=ff.FakeJoints([unrelated_origin_joint]),
            asBuiltJoints=ff.FakeAsBuiltJoints(),
            rigidGroups=ff.FakeRigidGroups(),
        )
        with ff.patch_adsk([cad_sdk], fake_adsk):
            j_new = cad_sdk.mate_coaxial_rigid(
                root, occ2, edge2, edge1, "J_Coax", axis_vec=(0, 0, 1), target_occ=occ1
            )
            self.assertIsNot(j_new, unrelated_origin_joint)
            self.assertEqual(root.joints.count, 2)

            # JointOrigin.geometry -> JointGeometry.entityOne DOES resolve and match cleanly
            origin_wrapped_joint = types.SimpleNamespace(
                name="J_OriginWrapped",
                healthState=0,
                isSuppressed=False,
                isValid=True,
                occurrenceOne=occ2,
                occurrenceTwo=occ1,
                geometryOrOriginOne=types.SimpleNamespace(geometry=types.SimpleNamespace(entityOne=edge2_proxy)),
                geometryOrOriginTwo=types.SimpleNamespace(geometry=types.SimpleNamespace(entityOne=edge1_proxy)),
                jointMotion=types.SimpleNamespace(objectType="adsk::fusion::RigidJointMotion"),
            )
            root_origin = types.SimpleNamespace(joints=ff.FakeJoints([origin_wrapped_joint]))
            j_reused = cad_sdk.mate_coaxial_rigid(
                root_origin, occ2, edge2, edge1, "J_CoaxDup", axis_vec=(0, 0, 1), target_occ=occ1
            )
            self.assertIs(j_reused, origin_wrapped_joint)
            self.assertEqual(root_origin.joints.count, 1)

            # (2) _joint_motion_matches is fail-closed on missing/empty/unreadable jointMotion
            class _BadMotionJoint:
                @property
                def jointMotion(self):
                    raise RuntimeError("unreadable")

            self.assertFalse(cad_sdk._joint_motion_matches(types.SimpleNamespace(jointMotion=None), "rigid"))
            self.assertFalse(
                cad_sdk._joint_motion_matches(
                    types.SimpleNamespace(jointMotion=types.SimpleNamespace(objectType="")), "rigid"
                )
            )
            self.assertFalse(cad_sdk._joint_motion_matches(_BadMotionJoint(), "rigid"))
            self.assertFalse(
                cad_sdk._joint_motion_matches(
                    types.SimpleNamespace(jointMotion=types.SimpleNamespace(objectType="adsk::fusion::RigidJointMotion")),
                    "unknown_motion",
                )
            )

            # (3) _find_existing_as_built_joint with pivot_edge requires resolved matching entity (never matches geom=None)
            ab_no_geom = types.SimpleNamespace(
                name="AB_NoGeom",
                timelineObject=ff.FakeTimelineItem("AB_NoGeom", health_state=0),
                isSuppressed=False,
                isValid=True,
                occurrenceOne=occ1,
                occurrenceTwo=occ2,
                geometry=None,
                jointMotion=types.SimpleNamespace(objectType="adsk::fusion::RevoluteJointMotion"),
            )
            root.asBuiltJoints.append(ab_no_geom)
            ab_real = cad_sdk.add_as_built_joint(root, occ1, occ2, "revolute", "J_Hinge", pivot_edge=edge1)
            self.assertIsNot(ab_real, ab_no_geom)
            self.assertEqual(root.asBuiltJoints.count, 2)
            # Realism check: FakeAsBuiltJoints exposes health via timelineObject, NOT direct healthState
            self.assertFalse(hasattr(ab_real, "healthState"))
            self.assertEqual(ab_real.timelineObject.healthState, 0)

            # (4) Reusing an existing AsBuiltJoint applies & verifies requested min_deg / max_deg limits
            ab_reused = cad_sdk.add_as_built_joint(
                root, occ1, occ2, "revolute", "J_Hinge_WithLimits", pivot_edge=edge1, min_deg=-30.0, max_deg=60.0
            )
            self.assertIs(ab_reused, ab_real)
            self.assertEqual(root.asBuiltJoints.count, 2)
            rl = ab_reused.jointMotion.rotationLimits
            self.assertTrue(rl.isMinimumValueEnabled)
            self.assertAlmostEqual(rl.minimumValue, math.radians(-30.0), places=6)
            self.assertTrue(rl.isMaximumValueEnabled)
            self.assertAlmostEqual(rl.maximumValue, math.radians(60.0), places=6)

            # Unhealthy timelineObject on RigidGroup prevents reuse; no includeChildren attribute
            rg = cad_sdk.add_rigid_group(root, [occ1, occ2], name="RG_1")
            self.assertFalse(hasattr(rg, "healthState"))
            self.assertFalse(hasattr(rg, "includeChildren"))
            rg.timelineObject.healthState = 2
            rg2 = cad_sdk.add_rigid_group(root, [occ1, occ2], name="RG_2")
            self.assertIsNot(rg2, rg)
            self.assertEqual(root.rigidGroups.count, 2)

    def test_blend_diagnosis_rollback_verification_marker_restore_direct_mode_and_fillet_input_validation(self):
        fake_adsk = ff.build_fake_adsk()

        def _make_setup(
            *,
            fail_delete_mode=None,
            design_type=1,
            reject_edge_set=False,
            shift_marker_on_add=False,
            is_valid_expr=None,
        ):
            tl = ff.FakeTimeline([
                ff.FakeTimelineItem("Extrude1"),
                ff.FakeTimelineItem("Extrude2"),
                ff.FakeTimelineItem("Extrude3"),
            ])
            body = ff.FakeBRepBody("Plate", face_count=6)
            edges = [
                ff.FakeBRepEdge(f"E{i}", length_mm=10.0, face_surface_types=(0, 0), body=body)
                for i in range(4)
            ]
            um = types.SimpleNamespace(defaultLengthUnits="mm")
            if is_valid_expr is not None:
                um.isValidExpression = is_valid_expr
            des = types.SimpleNamespace(
                timeline=tl,
                designType=design_type,
                attributes=ff.FakeAttributes(),
                unitsManager=um,
            )
            fl = ff.FakeFilletFeatures(
                timeline=tl,
                edge_max_mm={edges[3]: 1.0},
                fail_delete_mode=fail_delete_mode,
                reject_edge_set=reject_edge_set,
                shift_marker_on_add=shift_marker_on_add,
            )
            ch = ff.FakeChamferFeatures(
                timeline=tl,
                edge_max_mm={edges[3]: 1.0},
                fail_delete_mode=fail_delete_mode,
                shift_marker_on_add=shift_marker_on_add,
            )
            comp = types.SimpleNamespace(
                name="Plate",
                parentDesign=des,
                features=types.SimpleNamespace(filletFeatures=fl, chamferFeatures=ch),
            )
            return tl, body, edges, des, fl, ch, comp

        # 1. Rollback failure (deleteMe returns False, raises, or silent no-op leaving timeline.count elevated)
        for mode in ("return_false", "raise", "silent_noop"):
            with self.subTest(fail_delete_mode=mode):
                tl, _body, edges, _des, fl, _ch, comp = _make_setup(fail_delete_mode=mode)
                with ff.patch_adsk([cad_sdk], fake_adsk):
                    with self.assertRaises(RuntimeError) as cm:
                        cad_sdk.apply_fillet(comp, edges, "3 mm", allow_override=True)
                msg = str(cm.exception)
                self.assertIn("DIAGNOSIS ROLLBACK FAILED: trial feature Fillet may remain in the timeline", msg)
                # Aborts immediately after the first succeeding trial fails to roll back (1 initial + 1 trial)
                self.assertEqual(len(fl.add_calls), 2)

        # 2. timeline.markerPosition snapshot & restore in finally (both normal and rollback-failure paths)
        tl, _body, edges, _des, fl, _ch, comp = _make_setup(shift_marker_on_add=True)
        tl.markerPosition = 1
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError):
                cad_sdk.apply_fillet(comp, edges, "3 mm", allow_override=True)
        self.assertEqual(tl.markerPosition, 1)
        self.assertEqual(tl.count, 3)

        tl_rb, _b, edges_rb, _d, _fl_rb, _ch_rb, comp_rb = _make_setup(
            fail_delete_mode="return_false", shift_marker_on_add=True
        )
        tl_rb.markerPosition = 1
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_rb:
                cad_sdk.apply_fillet(comp_rb, edges_rb, "3 mm", allow_override=True)
        self.assertIn("DIAGNOSIS ROLLBACK FAILED", str(cm_rb.exception))
        self.assertEqual(tl_rb.markerPosition, 1)

        # 3. Direct modeling (designType == DirectDesignType == 0) skips diagnosis completely
        _tl_d, _b_d, edges_d, _des_d, fl_d, ch_d, comp_d = _make_setup(design_type=0)
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm_fd:
                cad_sdk.apply_fillet(comp_d, edges_d, "3 mm", allow_override=True)
            with self.assertRaises(RuntimeError) as cm_cd:
                cad_sdk.apply_chamfer(comp_d, edges_d, "3 mm")
        self.assertEqual(len(fl_d.add_calls), 1)
        self.assertNotIn("diagnosis", str(cm_fd.exception))
        self.assertEqual(len(ch_d.add_calls), 1)
        self.assertNotIn("diagnosis", str(cm_cd.exception))

        # 4. apply_fillet non-geometric input errors fail BEFORE add() with 0 diagnosis trials
        _tl_v, _b_v, edges_v, _des_v, fl_v, _ch_v, comp_v = _make_setup(
            is_valid_expr=lambda expr, _u: expr != "missing_param"
        )
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_fillet(comp_v, edges_v, "missing_param", allow_override=True)
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_fillet(comp_v, edges_v, "   ", allow_override=True)
        self.assertEqual(len(fl_v.add_calls), 0)

        _tl_r, _b_r, edges_r, _des_r, fl_r, _ch_r, comp_r = _make_setup(reject_edge_set=True)
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError):
                cad_sdk.apply_fillet(comp_r, edges_r, "2 mm", allow_override=True)
        self.assertEqual(len(fl_r.add_calls), 0)

    def test_enriched_exception_two_arg_class_no_self_cause_cycle(self):
        import traceback

        class _TwoArgError(RuntimeError):
            def __init__(self, code, msg):
                self.code = code
                super().__init__(code, msg)

        fake_adsk = ff.build_fake_adsk()
        body = ff.FakeBRepBody("Plate", face_count=6)
        edges = [ff.FakeBRepEdge("E0", length_mm=10.0, body=body)]

        class _TwoArgFailFillet(ff.FakeFilletFeatures):
            def add(self, inp):
                raise _TwoArgError(3, "kernel-fail")

        class _TwoArgFailChamfer(ff.FakeChamferFeatures):
            def add(self, inp):
                raise _TwoArgError(4, "chamfer-fail")

        comp = types.SimpleNamespace(
            name="Plate",
            parentDesign=types.SimpleNamespace(attributes=ff.FakeAttributes()),
            features=types.SimpleNamespace(
                filletFeatures=_TwoArgFailFillet(),
                chamferFeatures=_TwoArgFailChamfer(),
            ),
        )
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(_TwoArgError) as cm_f:
                cad_sdk.apply_fillet(comp, edges, "2 mm", allow_override=True)
            with self.assertRaises(_TwoArgError) as cm_c:
                cad_sdk.apply_chamfer(comp, edges, "2 mm")

        for exc in (cm_f.exception, cm_c.exception):
            self.assertIsNot(exc.__cause__, exc)
            self.assertIn("diagnosis", str(exc))
            formatted = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__))
            self.assertIn("diagnosis", formatted)

    def test_eval_size_expr_mm_respects_document_default_length_units(self):
        fake_adsk = ff.build_fake_adsk()
        comp_mm = types.SimpleNamespace(
            parentDesign=types.SimpleNamespace(unitsManager=types.SimpleNamespace(defaultLengthUnits="mm"))
        )
        comp_in = types.SimpleNamespace(
            parentDesign=types.SimpleNamespace(unitsManager=types.SimpleNamespace(defaultLengthUnits="in"))
        )

        # Unitless numeric strings honor defaultLengthUnits; explicit units override
        self.assertAlmostEqual(cad_sdk._eval_size_expr_mm(comp_mm, "2"), 2.0, places=6)
        self.assertAlmostEqual(cad_sdk._eval_size_expr_mm(comp_mm, "0.5 in"), 12.7, places=6)
        self.assertAlmostEqual(cad_sdk._eval_size_expr_mm(comp_in, "2"), 50.8, places=6)
        self.assertAlmostEqual(cad_sdk._eval_size_expr_mm(comp_in, "0.25"), 6.35, places=6)
        self.assertAlmostEqual(cad_sdk._eval_size_expr_mm(comp_in, "2 mm"), 2.0, places=6)

        # End-to-end apply_fillet in an inch document diagnoses unitless '0.25' as 6.35 mm
        tl = ff.FakeTimeline([ff.FakeTimelineItem("Base")])
        body = ff.FakeBRepBody("InchBlock", face_count=6)
        edges = [ff.FakeBRepEdge("E0", length_mm=25.4, body=body)]
        fl_in = ff.FakeFilletFeatures(timeline=tl, edge_max_mm={edges[0]: 3.0}, default_length_unit="in")
        comp_inch = types.SimpleNamespace(
            name="InchBlock",
            parentDesign=types.SimpleNamespace(
                timeline=tl,
                designType=1,
                attributes=ff.FakeAttributes(),
                unitsManager=types.SimpleNamespace(defaultLengthUnits="in"),
            ),
            features=types.SimpleNamespace(filletFeatures=fl_in),
        )
        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(RuntimeError) as cm:
                cad_sdk.apply_fillet(comp_inch, edges, "0.25", allow_override=True)
        msg = str(cm.exception)
        self.assertIn("requested=6.35mm", msg)
        m_sz = re.search(r"max_working_size=([0-9.]+)mm", msg)
        self.assertIsNotNone(m_sz, msg)
        self.assertGreaterEqual(float(m_sz.group(1)), 2.5)
        self.assertLessEqual(float(m_sz.group(1)), 3.01)

    def test_unit2_compile_part_diagnostics_param_mm_dup_joints_and_roll_before(self):
        import math
        import cad_compiler as cc
        import cad_edit
        import cad_sdk

        # 1. sdk.param_mm safely returns default on text parameters raising RuntimeError
        class _TextParam:
            unit = ""
            expression = "'M3x10'"
            @property
            def value(self):
                raise RuntimeError("Parameter is not numeric type")

        self.assertIsNone(cad_sdk.param_mm(_TextParam()))
        self.assertEqual(cad_sdk.param_mm(_TextParam(), default=-1.0), -1.0)
        self.assertAlmostEqual(cad_sdk.param_mm(types.SimpleNamespace(unit="mm", expression="12 mm", value=1.2)), 12.0)
        self.assertAlmostEqual(cad_sdk.param_mm(types.SimpleNamespace(unit="deg", expression="45 deg", value=math.pi / 4)), 45.0)

        # 2. compile_part pre-rollback diagnostics on chamfer failure and 0-edge selector
        tl = ff.FakeTimeline([])
        edge_short = types.SimpleNamespace(
            length=0.08,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.5), (0.08, 0.0, 0.5)),
        )
        body = types.SimpleNamespace(
            name="Bracket", isSolid=True, isVisible=True, volume=2.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 1.0, 0.5)),
            faces=ff.FakeCollection([types.SimpleNamespace()] * 6),
            edges=ff.FakeCollection([edge_short]),
        )
        comp = types.SimpleNamespace(
            name="Bracket",
            bRepBodies=ff.FakeCollection([body]),
            xYConstructionPlane=types.SimpleNamespace(name="XY"),
        )
        occ = types.SimpleNamespace(name="Bracket:1", component=comp, isValid=True, isLightBulbOn=True)
        design = types.SimpleNamespace(timeline=tl, userParameters=ff.FakeCollection([]), designType=1)
        root = types.SimpleNamespace(name="Root", parentDesign=design, occurrences=ff.FakeCollection([occ]))

        with mock.patch.object(cad_sdk, "apply_chamfer", side_effect=RuntimeError("Chamfer1: ASM_BL_UNFIN")):
            res_ch = cc.compile_part(
                root,
                {
                    "name": "Bracket",
                    "existing_occ": occ,
                    "strict_hygiene": False,
                    "ops": [{"name": "CHM_Top", "op": "chamfer", "edges_fn": lambda b: [edge_short], "dist": "2 mm"}],
                },
                verify=False,
                isolate_viewport=False,
            )
        self.assertEqual(res_ch["verdict"], "FAIL")
        fop = res_ch["failed_op"]
        self.assertIn("diagnostics", fop)
        self.assertEqual(fop["diagnostics"]["selection"]["selected_count"], 1)
        self.assertEqual(fop["diagnostics"]["selection"]["selected_len_mm"], [0.8, 0.8])
        self.assertEqual(fop["diagnostics"]["selection"]["dist"], "2 mm")
        self.assertIn("op_diag=", fop["error"])

        res_zero = cc.compile_part(
            root,
            {
                "name": "Bracket",
                "existing_occ": occ,
                "strict_hygiene": False,
                "ops": [{"name": "CHM_Empty", "op": "chamfer", "edges_fn": lambda b: [], "dist": "1 mm"}],
            },
            verify=False,
            isolate_viewport=False,
        )
        self.assertEqual(res_zero["verdict"], "FAIL")
        self.assertIn("body_diag=", res_zero["failed_op"]["error"])
        self.assertIn("planar_edge_z_mm", res_zero["failed_op"]["error"])

        # 3. rig_joints_from_packet deduplicates repeated occurrence pairs within the same packet
        occ_a = types.SimpleNamespace(name="A:1", fullPathName="A:1", component=types.SimpleNamespace(name="A"), bRepBodies=ff.FakeCollection([]), isValid=True)
        occ_b = types.SimpleNamespace(name="B:1", fullPathName="B:1", component=types.SimpleNamespace(name="B"), bRepBodies=ff.FakeCollection([]), isValid=True)
        tl_j = ff.FakeTimeline([])
        des_j = types.SimpleNamespace(timeline=tl_j)
        root_j = types.SimpleNamespace(
            parentDesign=des_j,
            allOccurrences=ff.FakeCollection([occ_a, occ_b]),
            occurrences=ff.FakeCollection([occ_a, occ_b]),
            asBuiltJoints=ff.FakeCollection([]),
            joints=ff.FakeCollection([]),
        )
        pkt = {"kinematic_joints": [
            {"name": "J1", "motion": "rigid", "occ_one": "A:1", "occ_two": "B:1"},
            {"name": "J2_dup", "motion": "rigid", "occ_one": "B:1", "occ_two": "A:1"},
        ]}
        calls = []
        with mock.patch.object(cad_sdk, "add_as_built_joint", side_effect=lambda r, o1, o2, m, n, **kw: calls.append(n) or types.SimpleNamespace(name=n)):
            jres = cc.rig_joints_from_packet(root_j, pkt, group_name=None)
        self.assertEqual(len(calls), 1)
        self.assertEqual(len(jres["created"]), 1)
        self.assertEqual(len(jres["already_present"]), 1)

        # 4. edit_at_timeline_node honors roll_before=True and restores marker in finally
        rolled = []
        class _Node:
            index = 2
            parentGroup = None
            def rollTo(self, before):
                rolled.append(before)
        tl_e = types.SimpleNamespace(count=5, markerPosition=5, moved=False)
        tl_e.moveToEnd = lambda: setattr(tl_e, "moved", True)
        des_e = types.SimpleNamespace(timeline=tl_e)
        with cad_edit.edit_at_timeline_node(des_e, _Node(), roll_before=True):
            pass
        self.assertEqual(rolled, [True])
        self.assertTrue(tl_e.moved)

    def test_unit5_signoff_parity_checkpoint_and_incremental_cots_rehydration(self):
        """Unit 5: full_signoff_bundle persists/reuses parity cache across downstream failures & invalidates on fingerprint change; rehydrate_cots_manifest supports subassembly_filter, max_insertions, and pose-based resume."""
        import tempfile
        import audit_design as ad_mod
        import cad_parity as cp_mod

        # 1. full_signoff_bundle parity checkpoint reuse & fingerprint invalidation
        with tempfile.TemporaryDirectory() as td:
            pkt_path = os.path.join(td, "packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump({"schema": "test"}, fh)
            json_path = os.path.join(td, "signoff.json")
            sheet_path = os.path.join(td, "sheet.jpg")
            trip_path = os.path.join(td, "triptych.jpg")

            cur_fp = ["fp_v1"]
            parity_calls = [0]
            sheet_calls = [0]

            def _fake_audit(d, **kw):
                return {
                    "response_format": "concise",
                    "clean_fingerprint": cur_fp[0],
                    "fail_reasons": [],
                    "counts": {},
                    "timeline_hygiene": {"verdict": "PASS"},
                }

            def _fake_parity(d, ppath, **kw):
                parity_calls[0] += 1
                with open(trip_path, "wb") as tf:
                    tf.write(b"fake_jpg")
                return {
                    "verdict": "PASS",
                    "clean_fingerprint": cur_fp[0],
                    "failed_layers": [],
                    "layers": {"1_brep_xor_hausdorff": {"status": "PASS"}},
                    "triptych_path": trip_path,
                }

            def _fake_sheet(d, out_p, **kw):
                sheet_calls[0] += 1
                if sheet_calls[0] == 1:
                    raise RuntimeError("simulated_sheet_timeout")
                with open(out_p, "wb") as sf:
                    sf.write(b"fake_sheet")
                return out_p

            des = types.SimpleNamespace(
                rootComponent=types.SimpleNamespace(bRepBodies=ff.FakeCollection([]), allOccurrences=ff.FakeCollection([])),
                timeline=ff.FakeTimeline([]),
            )
            with (
                mock.patch.object(cad_sdk, "load_brief", return_value=None),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"ok": True}),
                mock.patch.object(cad_sdk, "_precollect_signoff_solids", return_value={"body_records": []}),
                mock.patch.object(cad_sdk, "auto_section_plane", return_value=None),
                mock.patch.object(ad_mod, "audit", side_effect=_fake_audit),
                mock.patch.object(cp_mod, "verify_cad_parity", side_effect=_fake_parity),
                mock.patch.object(cad_sdk, "capture_composite_sheet", side_effect=_fake_sheet),
            ):
                # Attempt 1: parity finishes & checkpoints, then sheet capture fails
                with self.assertRaisesRegex(RuntimeError, "simulated_sheet_timeout"):
                    cad_sdk.full_signoff_bundle(
                        des, sheet_path=sheet_path, json_path=json_path,
                        parity_packet_path=pkt_path, triptych_path=trip_path, auto_sweep=False,
                    )
                self.assertEqual(parity_calls[0], 1)

                # Attempt 2: same clean_fingerprint -> reuses cached parity without re-running XOR!
                res2 = cad_sdk.full_signoff_bundle(
                    des, sheet_path=sheet_path, json_path=json_path,
                    parity_packet_path=pkt_path, triptych_path=trip_path, auto_sweep=False,
                )
                self.assertEqual(res2["verdict"], "PASS")
                self.assertEqual(parity_calls[0], 1)
                self.assertTrue(res2["parity_summary"]["parity_reused_from_cache"])

                # Attempt 3: clean_fingerprint changed -> invalidates cache and runs fresh parity!
                cur_fp[0] = "fp_v2"
                res3 = cad_sdk.full_signoff_bundle(
                    des, sheet_path=sheet_path, json_path=json_path,
                    parity_packet_path=pkt_path, triptych_path=trip_path, auto_sweep=False,
                )
                self.assertEqual(parity_calls[0], 2)
                self.assertFalse(res3["parity_summary"]["parity_reused_from_cache"])

        # 2. rehydrate_cots_manifest incremental batching (subassembly_filter + max_insertions + resume)
        fake_adsk = ff.build_fake_adsk()

        class _Mat:
            def __init__(self, arr=None):
                self._arr = list(arr or [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])

            def setWithArray(self, arr):
                self._arr = [float(x) for x in arr]

            def asArray(self):
                return list(self._arr)

        fake_adsk.core.Matrix3D = types.SimpleNamespace(create=lambda: _Mat())

        class _FakeOcc:
            def __init__(self, name, comp, mat):
                self.name = name
                self.component = comp
                self.transform2 = mat
                self.isReferencedComponent = True
                self.isLightBulbOn = True

        class _FakeOccs(ff.FakeCollection):
            def __init__(self):
                super().__init__([])
                self.insert_calls = 0
                self.instance_calls = 0

            def addByInsert(self, df, mat, linked):
                self.insert_calls += 1
                comp = types.SimpleNamespace(name=df.name, parentDocument=types.SimpleNamespace(dataFile=df))
                occ = _FakeOcc(f"{df.name}:{self.insert_calls}", comp, mat)
                self._items.append(occ)
                return occ

            def addExistingComponent(self, comp, mat):
                self.instance_calls += 1
                occ = _FakeOcc(f"{comp.name}:{self.insert_calls + self.instance_calls}", comp, mat)
                self._items.append(occ)
                return occ

        df_bolt = types.SimpleNamespace(id="df-m3", name="M3_SHCS")
        df_nut = types.SimpleNamespace(id="df-nut", name="M3_Nut")
        occs = _FakeOccs()
        doc = types.SimpleNamespace(isSaved=True, dataFile=types.SimpleNamespace(id="clean-doc-df"))
        des_c = types.SimpleNamespace(parentDocument=doc)
        root_c = types.SimpleNamespace(parentDesign=des_c, occurrences=occs)

        manifest = [
            {"occurrence": "M3_SHCS:1", "full_path": "Drive/M3_SHCS:1", "component": "M3_SHCS", "is_linked": True, "data_file": {"data_file_id": "df-m3", "name": "M3_SHCS"}, "transform2_cm": [1, 0, 0, 1.0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
            {"occurrence": "M3_SHCS:2", "full_path": "Drive/M3_SHCS:2", "component": "M3_SHCS", "is_linked": True, "data_file": {"data_file_id": "df-m3", "name": "M3_SHCS"}, "transform2_cm": [1, 0, 0, 2.0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
            {"occurrence": "M3_Nut:1", "full_path": "Lid/M3_Nut:1", "component": "M3_Nut", "is_linked": True, "data_file": {"data_file_id": "df-nut", "name": "M3_Nut"}, "transform2_cm": [1, 0, 0, 3.0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
        ]
        df_map = {"df-m3": df_bolt, "df-nut": df_nut}

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # Batch 1: filter to "Drive", cap to 1 insertion -> 1 inserted, 1 remaining
            b1 = cad_sdk.rehydrate_cots_manifest(
                root_c, manifest,
                resolve_data_file=lambda info: df_map.get(info.get("data_file_id")),
                subassembly_filter=["Drive"], max_insertions=1, resume=True, suppress_viewport=False,
            )
            self.assertEqual(b1["inserted_count"], 1)
            self.assertEqual(b1["remaining_count"], 1)
            self.assertFalse(b1["completed"])
            self.assertEqual(occs.insert_calls, 1)

            # Batch 2: resume same filter -> skips M3_SHCS:1, instances M3_SHCS:2 from existing cloud insert, completes!
            b2 = cad_sdk.rehydrate_cots_manifest(
                root_c, manifest,
                resolve_data_file=lambda info: df_map.get(info.get("data_file_id")),
                subassembly_filter=["Drive"], max_insertions=1, resume=True, suppress_viewport=False,
            )
            self.assertEqual(b2["already_present_count"], 1)
            self.assertEqual(b2["inserted_count"], 1)
            self.assertEqual(b2["instanced_count"], 1)
            self.assertEqual(b2["remaining_count"], 0)
            self.assertTrue(b2["completed"])
            self.assertEqual(occs.insert_calls, 1)
            self.assertEqual(occs.instance_calls, 1)

    def test_w0_4_validate_part_spec_digest_frame_and_blueprint_cache_invalidation(self):
        import cad_blueprint as cb
        import cad_compiler as cc
        import cad_parity as cp

        # 1. validate_part_spec catches micro-fillets, blend chamfers, invalid op kinds, material mismatch, cut missing stock, and param collision
        vres_bad = cb.validate_part_spec(
            {
                "name": "Plate",
                "material": "ABS",
                "params": {"shared_t": "4 mm"},
                "ops": [
                    {"name": "EX_Stock", "op": "extrude", "plane": "xy", "operation": "new_body", "z_range": [0.0, 10.0]},
                    {"name": "EX_CutMiss", "op": "extrude", "plane": "xy", "operation": "cut", "z_range": [25.0, 30.0]},
                    {"name": "FL_Micro", "op": "fillet", "radius": "0.1 mm"},
                    {"name": "CH_Blend", "op": "chamfer", "dist": "8 mm"},
                    {"name": "OP_Bogus", "op": "bogus_op"},
                ],
            },
            user_params=["shared_t"],
            expected_material="Aluminum 6061",
            strict_hygiene=True,
        )
        self.assertFalse(vres_bad["ok"])
        err_codes = {e["code"] for e in vres_bad["errors"]}
        hyg_codes = {e["code"] for e in vres_bad["hygiene_errors"]}
        self.assertIn("SPEC_MATERIAL_MISMATCH", err_codes)
        self.assertIn("OP_CUT_MISSES_STOCK", err_codes)
        self.assertIn("HYGIENE_PARAM_COLLISION", hyg_codes)
        self.assertIn("HYGIENE_MICRO_FILLET", hyg_codes)
        self.assertIn("HYGIENE_BLEND_CHAMFER", hyg_codes)
        self.assertIn("HYGIENE_INVALID_OP_KIND", hyg_codes)

        # compile_part with strict_hygiene=True fails at strict_hygiene_preflight without swallowing ImportError
        tl = ff.FakeTimeline([])
        des = types.SimpleNamespace(timeline=tl, userParameters=ff.FakeCollection([]), designType=1)
        root = types.SimpleNamespace(name="Root", parentDesign=des, occurrences=ff.FakeCollection([]))
        res_pref = cc.compile_part(
            root,
            {"name": "Plate", "ops": [{"name": "FL_Micro", "op": "fillet", "radius": "0.1 mm"}]},
            verify=False,
            strict_hygiene=True,
            isolate_viewport=False,
        )
        self.assertEqual(res_pref["verdict"], "FAIL")
        self.assertEqual(res_pref["failed_op"]["name"], "strict_hygiene_preflight")

        # 2. spec_from_digest reads u1/u2/u3 and origin_mm from digest.json frame (XZ plane where u3=(0,1,0))
        digest = {
            "component": "SideWall",
            "material": "Aluminum 6061",
            "frame": {
                "origin_mm": [10.0, 5.0, 20.0],
                "u1": [1.0, 0.0, 0.0],
                "u2": [0.0, 0.0, -1.0],
                "u3": [0.0, 1.0, 0.0],
            },
            "bbox_mm": [10.0, 5.0, 0.0, 50.0, 9.0, 20.0],
            "slices": [
                {
                    "z_mm": 0.0,
                    "faces": [
                        {
                            "area_mm2": 800.0,
                            "loops": [
                                {
                                    "outer": True,
                                    "loops_2d": [[
                                        ["L", 0.0, 0.0, 40.0, 0.0],
                                        ["L", 40.0, 0.0, 40.0, 20.0],
                                        ["L", 40.0, 20.0, 0.0, 20.0],
                                        ["L", 0.0, 20.0, 0.0, 0.0],
                                    ]],
                                }
                            ],
                        }
                    ],
                }
            ],
            "hole_ops": [],
        }
        spec_d = cb.spec_from_digest(digest)
        self.assertTrue(spec_d["ops"])
        self.assertEqual(spec_d["ops"][0]["plane"], "xz")
        # origin_mm=(10, 5, 20) projects to xz sketch (sx=(1,0,0), sy=(0,0,-1)) as (10, -20)!
        segs0 = spec_d["ops"][0]["shape"].segments
        self.assertEqual(segs0[0][:3], ["L", 10.0, -20.0])

        # 3. extract_part_blueprints invalidates cached blueprint.json when smt_mtime_ns / smt_size / creation_id differs
        with tempfile.TemporaryDirectory() as td:
            smt_p = os.path.join(td, "baseline.smt")
            with open(smt_p, "wb") as fh:
                fh.write(b"SMT-MODEL-B-PAYLOAD")
            pdir = os.path.join(td, "parts", "bracket")
            os.makedirs(pdir, exist_ok=True)
            stale_bp = os.path.join(pdir, "blueprint.json")
            with open(stale_bp, "w", encoding="utf-8") as fh:
                json.dump({"schema_version": "1.2", "creation_id": "old-model-cid", "smt_mtime_ns": 1, "smt_size": 1, "component": "Bracket"}, fh)
            pkt = {
                "meta": {"creation_id": "new-model-cid"},
                "smt_path": smt_p,
                "custom_bodies": [{"smt_index": 0, "component": "Bracket", "part_id": "bracket", "part_dir": pdir, "key": "Bracket"}],
            }
            fake_bp = {"schema_version": "1.2", "component": "Bracket", "slices": [], "hole_stacks": []}
            fake_adsk_bp = ff.build_fake_adsk()
            fake_adsk_bp.fusion.TemporaryBRepManager = types.SimpleNamespace(get=lambda: object())
            with (
                mock.patch.object(cp, "_load_smt_bodies_cached", return_value=[object()]),
                mock.patch.object(cp, "extract_part_blueprint", return_value=dict(fake_bp)) as m_ext,
                ff.patch_adsk([cp], fake_adsk_bp),
            ):
                res1 = cp.inspect_part_blueprints(pkt, compact=False)
                self.assertEqual(m_ext.call_count, 1)
                self.assertEqual(res1["parts"]["Bracket"]["creation_id"], "new-model-cid")
                # Second call with matching smt_mtime_ns/smt_size/creation_id hits cache!
                res2 = cp.inspect_part_blueprints(pkt, compact=False)
                self.assertEqual(m_ext.call_count, 1)
                self.assertTrue(res2["parts"]["Bracket"].get("cache_hit"))

            # _PACKET_CACHE invalidates when st_size changes even if mtime_ns were identical
            sp = os.path.join(td, "spec_packet.json")
            with open(sp, "w", encoding="utf-8") as fh:
                json.dump({"v": 1}, fh)
            d1 = cp._load_packet(sp)
            self.assertEqual(d1["v"], 1)
            st1 = os.stat(sp)
            with open(sp, "w", encoding="utf-8") as fh:
                json.dump({"v": 2, "extra": "longer-size"}, fh)
            os.utime(sp, ns=(st1.st_atime_ns, st1.st_mtime_ns))
            d2 = cp._load_packet(sp)
            self.assertEqual(d2["v"], 2)

    def test_w2_purge_part_respects_subassembly_allOccurrences_and_pid_tmp_session_state(self):
        # 1. purge_part must NOT strip features of a shared component still instanced in a sub-assembly!
        shared_comp = types.SimpleNamespace(name="SharedPin", entityToken="tok_shared_comp")
        root_occ = types.SimpleNamespace(
            name="SharedPin:1", entityToken="tok_occ_root", component=shared_comp,
            isReferencedComponent=False, deleteMe=mock.Mock(return_value=True),
        )
        sub_occ = types.SimpleNamespace(
            name="SharedPin:2", entityToken="tok_occ_sub", component=shared_comp,
            isReferencedComponent=False,
        )
        deleted_items = []
        feat_item = types.SimpleNamespace(
            isGroup=False,
            healthState=0,
            entity=types.SimpleNamespace(entityToken="tok_feat_1", parentComponent=shared_comp),
            deleteMe=lambda: deleted_items.append("feat") or True,
        )
        occ_item = types.SimpleNamespace(
            isGroup=False,
            healthState=0,
            entity=root_occ,
            deleteMe=lambda: deleted_items.append("occ") or True,
        )

        class _Col:
            def __init__(self, items):
                self._items = list(items)
            @property
            def count(self):
                return len(self._items)
            def item(self, i):
                return self._items[i]

        root = types.SimpleNamespace(
            occurrences=_Col([root_occ]),
            allOccurrences=_Col([root_occ, sub_occ]),
        )
        design = types.SimpleNamespace(
            rootComponent=root,
            timeline=_Col([occ_item, feat_item]),
        )
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            res = cad_sdk.purge_part(design, "SharedPin")
        self.assertEqual(deleted_items, [])
        self.assertTrue(root_occ.deleteMe.called)
        self.assertEqual(res["deleted_orphans"], [])

        # 2. save_session_state writes via PID-scoped temp file
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "state.json")
            seen_tmps = []
            real_replace = os.replace
            def _spy_replace(src, dst):
                seen_tmps.append(src)
                return real_replace(src, dst)
            with mock.patch.object(cad_sdk, "_session_state_path", return_value=p), mock.patch("os.replace", side_effect=_spy_replace):
                cad_sdk.save_session_state("cid-pid-test", params={"k": 1})
            self.assertEqual(len(seen_tmps), 1)
            self.assertIn(f".{os.getpid()}.tmp", seen_tmps[0])

        # 3. purge_part(..., parent_comp=sub_comp) deletes occurrence inside sub-assembly without touching root
        sub_part_comp = types.SimpleNamespace(name="Gear", entityToken="tok_gear_comp")
        sub_gear_occ = types.SimpleNamespace(
            name="Gear:1", entityToken="tok_gear_occ", component=sub_part_comp,
            isReferencedComponent=False, deleteMe=mock.Mock(return_value=True),
        )
        root_other_occ = types.SimpleNamespace(
            name="Frame:1", entityToken="tok_frame_occ",
            component=types.SimpleNamespace(name="Frame", entityToken="tok_frame_comp"),
            isReferencedComponent=False, deleteMe=mock.Mock(return_value=True),
        )
        drive_comp = types.SimpleNamespace(name="Drive", occurrences=_Col([sub_gear_occ]))
        root2 = types.SimpleNamespace(
            occurrences=_Col([root_other_occ]),
            allOccurrences=_Col([root_other_occ, sub_gear_occ]),
        )
        des2 = types.SimpleNamespace(rootComponent=root2, timeline=_Col([]))
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            res_sub = cad_sdk.purge_part(des2, "Gear", parent_comp=drive_comp)
        self.assertTrue(sub_gear_occ.deleteMe.called)
        self.assertFalse(root_other_occ.deleteMe.called)
        self.assertEqual(res_sub["deleted_occs"], ["Gear:1"])

    def test_patch_c_signoff_single_part_flag_and_hygiene_consistency(self):
        fp = {"doc": "SinglePart", "custom_body_count": 1}
        des = types.SimpleNamespace(rootComponent=types.SimpleNamespace())

        def _run_signoff(audit_payload, *, sweep_res=None, parity_res=None):
            import cad_parity as cp_mod
            with tempfile.TemporaryDirectory() as td:
                sheet_p = os.path.join(td, "sheet.jpg")
                json_p = os.path.join(td, "signoff.json")
                pkt_p = None
                if parity_res is not None:
                    pkt_p = os.path.join(td, "spec_packet.json")
                    with open(pkt_p, "w", encoding="utf-8") as fh:
                        json.dump({}, fh)
                sw = sweep_res if sweep_res is not None else {"status": "SKIPPED", "poses": []}
                with (
                    mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}),
                    mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}),
                    mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value=sw),
                    mock.patch.object(audit_design, "audit", return_value=audit_payload),
                    mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=sheet_p),
                    mock.patch.object(cp_mod, "verify_cad_parity", return_value=parity_res),
                ):
                    inline = cad_sdk.full_signoff_bundle(
                        des, sheet_path=sheet_p, json_path=json_p,
                        parity_packet_path=pkt_p, section_plane=False,
                    )
                with open(json_p, "r", encoding="utf-8") as fh:
                    full_json = json.load(fh)
                return inline, full_json

        base_single = {
            "response_format": "concise",
            "verdict": "PASS", "fail_reasons": [], "failures": [], "clean_fingerprint": fp,
            "counts": {}, "clearance_checks": [], "dfm_findings": [],
            "verified_hardware_fits_count": 0, "suspicious_fit_candidates": [],
            "brief_material_mismatches": [], "coaxial_alignment": {}, "custom_materials_mass": [],
            "top_level_occurrences": [{"name": "Bracket:1", "linked": False, "grounded": True}],
            "component_count": 2,
            "timeline_hygiene": {"verdict": "PASS"},
        }
        in1, js1 = _run_signoff(dict(base_single))
        self.assertTrue(in1["is_single_custom_part"])
        self.assertTrue(js1["is_single_custom_part"])
        self.assertEqual(in1["verdict"], "PASS")

        # COTS occurrence -> False
        with_cots = dict(base_single, cots_occurrences=["M3_Screw:1"])
        in2, js2 = _run_signoff(with_cots)
        self.assertFalse(in2["is_single_custom_part"])
        self.assertFalse(js2["is_single_custom_part"])

        # Linked top-level occurrence -> False
        with_linked = dict(base_single, top_level_occurrences=[{"name": "Motor:1", "linked": True, "grounded": True}])
        in2b, js2b = _run_signoff(with_linked)
        self.assertFalse(in2b["is_single_custom_part"])
        self.assertFalse(js2b["is_single_custom_part"])

        # With parity report -> False
        in3, js3 = _run_signoff(dict(base_single), parity_res={"verdict": "PASS", "layers": {}})
        self.assertFalse(in3["is_single_custom_part"])
        self.assertFalse(js3["is_single_custom_part"])

        # With active sweep -> False
        in4, js4 = _run_signoff(
            dict(base_single),
            sweep_res={"status": "PASS", "joint": "Rev1", "poses_deg": [0.0, 45.0], "worst_clearance_mm": 2.0},
        )
        self.assertFalse(in4["is_single_custom_part"])
        self.assertFalse(js4["is_single_custom_part"])

        # Failing timeline_hygiene verdict propagates to FAIL verdict even if audit_report omitted fail_reasons
        bad_hyg = dict(base_single, timeline_hygiene={"verdict": "FAIL"})
        in5, js5 = _run_signoff(bad_hyg)
        self.assertEqual(in5["verdict"], "FAIL")
        self.assertEqual(in5["timeline_hygiene_verdict"], "FAIL")
        self.assertEqual(js5["timeline_hygiene_verdict"], "FAIL")

        # spec_from_digest lazily resolves via cad_blueprint and is removed from _sdk_signoff
        import cad_blueprint as cb
        import _sdk_signoff
        self.assertIs(cad_sdk.spec_from_digest, cb.spec_from_digest)
        self.assertFalse(hasattr(_sdk_signoff, "spec_from_digest"))

    def test_patch_c_run_kinematic_sweep_discovers_subassembly_revolute_joint(self):
        fake_adsk = ff.build_fake_adsk()

        class _RevMotion:
            objectType = "adsk::fusion::RevoluteJointMotion"
            def __init__(self):
                self.rotationValue = 0.0
                self.rotationLimits = types.SimpleNamespace(
                    isMinimumValueEnabled=True,
                    isMaximumValueEnabled=True,
                    minimumValue=0.0,
                    maximumValue=math.radians(80.0),
                )

        fake_adsk.fusion.RevoluteJointMotion = types.SimpleNamespace(
            cast=lambda m: m if isinstance(m, _RevMotion) else None
        )
        rev_motion = _RevMotion()
        stator_occ = types.SimpleNamespace(name="Stator:1", assemblyContext=None, component=None, childOccurrences=ff.FakeCollection([]))
        rotor_occ = types.SimpleNamespace(name="Rotor:1", assemblyContext=None, component=None, childOccurrences=ff.FakeCollection([]))
        sub_joint = types.SimpleNamespace(
            name="SubRev", entityToken="tok_sub_rev", isSuppressed=False,
            jointMotion=rev_motion, occurrenceOne=stator_occ, occurrenceTwo=rotor_occ,
        )
        drive_comp = types.SimpleNamespace(
            name="DriveSubAsm", entityToken="tok_drive_comp",
            occurrences=ff.FakeCollection([stator_occ, rotor_occ]),
            joints=ff.FakeCollection([sub_joint]),
            asBuiltJoints=ff.FakeCollection([]),
        )
        drive_occ = types.SimpleNamespace(
            name="DriveSubAsm:1", isGrounded=True, component=drive_comp,
            childOccurrences=ff.FakeCollection([stator_occ, rotor_occ]),
        )
        root = types.SimpleNamespace(
            entityToken="tok_root_comp",
            occurrences=ff.FakeCollection([drive_occ]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
        )
        des = types.SimpleNamespace(
            rootComponent=root,
            allComponents=ff.FakeCollection([root, drive_comp]),
        )
        seen_angles = []
        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "load_brief", return_value=None), \
             mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]), \
             mock.patch.object(audit_design, "check_interferences", side_effect=lambda *a, **kw: (seen_angles.append(round(math.degrees(rev_motion.rotationValue), 2)) or {"checked_bodies": 2, "interferences": [], "fastener_crash_interferences": []})):
            sw = cad_sdk.run_kinematic_sweep(des)
        self.assertEqual(sw["status"], "PASS")
        self.assertEqual(sw["joint"], "SubRev")
        self.assertEqual(len(sw["poses"]), 5)
        self.assertEqual(seen_angles, [0.0, 20.0, 40.0, 60.0, 80.0])
        self.assertAlmostEqual(rev_motion.rotationValue, 0.0, places=9)

    def test_patch_c_purge_part_deletes_subassembly_joints(self):
        gear_comp = types.SimpleNamespace(name="Gear", entityToken="tok_gear_c")
        gear_occ = types.SimpleNamespace(
            name="Gear:1", entityToken="tok_gear_o", component=gear_comp,
            isReferencedComponent=False, deleteMe=mock.Mock(return_value=True),
        )
        shaft_occ = types.SimpleNamespace(
            name="Shaft:1", entityToken="tok_shaft_o",
            component=types.SimpleNamespace(name="Shaft", entityToken="tok_shaft_c"),
            isReferencedComponent=False, deleteMe=mock.Mock(return_value=True),
        )
        sub_joint = types.SimpleNamespace(
            name="J_Gear_Shaft", entityToken="tok_j_sub",
            occurrenceOne=gear_occ, occurrenceTwo=shaft_occ,
            deleteMe=mock.Mock(return_value=True),
        )
        sub_abj = types.SimpleNamespace(
            name="ABJ_Gear_Housing", entityToken="tok_abj_sub",
            occurrenceOne=shaft_occ, occurrenceTwo=gear_occ,
            deleteMe=mock.Mock(return_value=True),
        )
        unrelated_joint = types.SimpleNamespace(
            name="J_Shaft_Frame", entityToken="tok_j_other",
            occurrenceOne=shaft_occ, occurrenceTwo=None,
            deleteMe=mock.Mock(return_value=True),
        )
        drive_comp = types.SimpleNamespace(
            name="Drive", entityToken="tok_drive",
            occurrences=ff.FakeCollection([gear_occ, shaft_occ]),
            joints=ff.FakeCollection([sub_joint, unrelated_joint]),
            asBuiltJoints=ff.FakeCollection([sub_abj]),
        )
        root = types.SimpleNamespace(
            entityToken="tok_root",
            occurrences=ff.FakeCollection([]),
            allOccurrences=ff.FakeCollection([gear_occ, shaft_occ]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
        )
        des = types.SimpleNamespace(
            rootComponent=root,
            allComponents=ff.FakeCollection([root, drive_comp]),
            timeline=ff.FakeCollection([]),
        )
        with ff.patch_adsk([cad_sdk], ff.build_fake_adsk()):
            res = cad_sdk.purge_part(des, "Gear", parent_comp=drive_comp)
        self.assertTrue(res["purged"])
        self.assertEqual(sorted(res["deleted_joints"]), ["ABJ_Gear_Housing", "J_Gear_Shaft"])
        self.assertTrue(sub_joint.deleteMe.called)
        self.assertTrue(sub_abj.deleteMe.called)
        self.assertFalse(unrelated_joint.deleteMe.called)
        self.assertEqual(res["deleted_occs"], ["Gear:1"])

    def test_patch_c_compile_part_purge_failure_and_malformed_packet_json(self):
        fake_adsk = ff.build_fake_adsk()

        def _make_root():
            tl = ff.FakeTimeline([])
            des = types.SimpleNamespace(
                timeline=tl,
                userParameters=ff.FakeCollection([]),
                rootComponent=None,
            )
            root = types.SimpleNamespace(
                parentDesign=des,
                occurrences=ff.FakeCollection([]),
            )
            des.rootComponent = root
            return root, des

        def _fake_create_comp(parent, name):
            comp = types.SimpleNamespace(
                name=name,
                bRepBodies=ff.FakeCollection([]),
                sketches=ff.FakeCollection([]),
                features=ff.FakeCollection([]),
                xYConstructionPlane=types.SimpleNamespace(name="XY"),
            )
            return types.SimpleNamespace(name=f"{name}:1", component=comp, isLightBulbOn=True)

        # 1. purge_part returning purged=False fails compile_part cleanly without creating a duplicate occurrence
        root1, _ = _make_root()
        with ff.patch_adsk([cad_sdk, cc], fake_adsk), \
             mock.patch.object(cad_sdk, "purge_part", return_value={"purged": False, "errors": ["occ:Bracket:1: locked"]}), \
             mock.patch.object(cad_sdk, "create_component", side_effect=AssertionError("must not create component when purge fails")):
            res_fail = cc.compile_part(
                root1, {"name": "Bracket", "ops": [{"name": "A", "fn": lambda c, x: "ok"}]},
                verify=False, replace=True, isolate_viewport=False, strict_hygiene=False,
            )
        self.assertEqual(res_fail["verdict"], "FAIL")
        self.assertIn("PURGE_FAILED", res_fail["failed_op"]["error"])
        self.assertIn("locked", res_fail["failed_op"]["error"])

        # 2. First-time replace=True where old part didn't exist (purged=True or reason='not_found') still passes
        for purge_ret in (
            {"purged": True, "deleted_occs": [], "errors": []},
            {"purged": False, "reason": "not_found"},
        ):
            root_ok, _ = _make_root()
            with ff.patch_adsk([cad_sdk, cc], fake_adsk), \
                 mock.patch.object(cad_sdk, "purge_part", return_value=purge_ret), \
                 mock.patch.object(cad_sdk, "create_component", side_effect=_fake_create_comp), \
                 mock.patch.object(cad_sdk, "safe_group_timeline", return_value=None):
                res_ok = cc.compile_part(
                    root_ok, {"name": "Bracket", "ops": [{"name": "A", "fn": lambda c, x: "ok"}]},
                    verify=False, replace=True, isolate_viewport=False, strict_hygiene=False,
                )
            self.assertEqual(res_ok["verdict"], "PASS")

        # 3. Malformed/truncated packet.json fails cleanly with PACKET_READ_ERROR (not silently swallowed)
        with tempfile.TemporaryDirectory() as td:
            bad_pkt = os.path.join(td, "packet.json")
            with open(bad_pkt, "w", encoding="utf-8") as fh:
                fh.write('{"custom_bodies": [{"component": "Bracket"')  # truncated JSON
            root_pkt, _ = _make_root()
            with ff.patch_adsk([cad_sdk, cc], fake_adsk):
                res_pkt = cc.compile_part(
                    root_pkt, {"name": "Bracket", "ops": []},
                    packet_path=bad_pkt, verify=False, replace=False, isolate_viewport=False, strict_hygiene=True,
                )
            self.assertEqual(res_pkt["verdict"], "FAIL")
            self.assertIn("PACKET_READ_ERROR", res_pkt["failed_op"]["error"])

            # Missing packet path still handled cleanly
            root_miss, _ = _make_root()
            with ff.patch_adsk([cad_sdk, cc], fake_adsk), \
                 mock.patch.object(cad_sdk, "create_component", side_effect=_fake_create_comp), \
                 mock.patch.object(cad_sdk, "safe_group_timeline", return_value=None):
                res_miss = cc.compile_part(
                    root_miss, {"name": "Bracket", "ops": [{"name": "A", "fn": lambda c, x: "ok"}]},
                    packet_path=os.path.join(td, "nonexistent.json"),
                    verify=False, replace=False, isolate_viewport=False, strict_hygiene=False,
                )
            self.assertEqual(res_miss["verdict"], "PASS")

    def test_standard_fasteners_discovery_insertion_fallback_thread_guard_and_compile_tag(self):
        fake_adsk = ff.build_fake_adsk()

        def _mk_df(fid, name, version=1):
            return types.SimpleNamespace(id=fid, name=name, versionNumber=version)

        df_m3x6 = _mk_df("urn:std:m3x6", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 6 Steel 4.6 Plain", 2)
        df_m3x6_fine = _mk_df("urn:std:m3x6f", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.35 x 6 Steel 4.6 Plain", 1)
        df_m3x20 = _mk_df("urn:std:m3x20", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 20 Steel 4.6 Plain", 1)
        df_m4_nut = _mk_df("urn:std:m4nut", "Hexagon Nut ISO 4032 - M4 x 0.7 Steel Plain", 1)
        df_m3_wash = _mk_df("urn:std:m3w", "Plain Washer ISO 7089 - 3 - 200 HV", 1)
        df_asme = _mk_df("urn:std:asme", "Socket Head Cap Screw ASME B18.3 - 1/4-20 x 1.00 Steel", 1)

        sub_metric = types.SimpleNamespace(
            name="Metric",
            dataFiles=ff.FakeCollection([df_m3x6, df_m3x6_fine, df_m3x20, df_m4_nut, df_m3_wash]),
            dataFolders=ff.FakeCollection([]),
        )
        sub_imp = types.SimpleNamespace(
            name="Imperial",
            dataFiles=ff.FakeCollection([df_asme]),
            dataFolders=ff.FakeCollection([]),
        )
        std_root = types.SimpleNamespace(
            name="Standard Components",
            dataFiles=ff.FakeCollection([]),
            dataFolders=ff.FakeCollection([sub_metric, sub_imp]),
        )
        std_proj = types.SimpleNamespace(id="proj-std", name="standard components", rootFolder=std_root)
        active_proj = types.SimpleNamespace(
            id="proj-work", name="Robot Arm",
            rootFolder=types.SimpleNamespace(name="Root", dataFiles=ff.FakeCollection([]), dataFolders=ff.FakeCollection([])),
        )
        by_id = {d.id: d for d in (df_m3x6, df_m3x6_fine, df_m3x20, df_m4_nut, df_m3_wash, df_asme)}
        app = fake_adsk.core.Application.get()
        app.activeDocument = None  # Verify read-only discovery works even on unsaved / no active doc!
        app.data = types.SimpleNamespace(
            dataProjects=ff.FakeCollection([active_proj, std_proj]),
            activeProject=active_proj,
            findFileById=lambda fid: by_id.get(fid),
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            # 1. find_standard_fasteners(): JSON-serializable, filters by standard, size, length_mm, kind, query
            all_res = cad_sdk.find_standard_fasteners()
            self.assertEqual(len(all_res), 6)
            self.assertEqual(json.loads(json.dumps(all_res)), all_res)
            self.assertEqual(set(all_res[0].keys()), {"name", "data_file_id", "folder", "version"})

            m3x6_hits = cad_sdk.find_standard_fasteners(standard="DIN912", size="M3", length_mm=6, kind="shcs")
            self.assertEqual({r["data_file_id"] for r in m3x6_hits}, {"urn:std:m3x6", "urn:std:m3x6f"})

            # Pitch-aware query distinguishes M3 x 0.5 x 6 from M3 x 0.35 x 6
            pitch_hits = cad_sdk.find_standard_fasteners("DIN 912 M3 x 0.5 x 6")
            self.assertEqual([r["data_file_id"] for r in pitch_hits], ["urn:std:m3x6"])

            # Nut length_mm rejection (0.7 pitch must not match length_mm=10) + washer M3 size match + imperial space-safe size
            self.assertEqual(cad_sdk.find_standard_fasteners(standard="ISO 4032", size="M4", length_mm=10), [])
            self.assertEqual([r["data_file_id"] for r in cad_sdk.find_standard_fasteners(standard="ISO 4032", size="M4", kind="hex nut")], ["urn:std:m4nut"])
            self.assertEqual([r["data_file_id"] for r in cad_sdk.find_standard_fasteners(size="M3", kind="washer")], ["urn:std:m3w"])
            self.assertEqual([r["data_file_id"] for r in cad_sdk.find_standard_fasteners(standard="ASME B18.3", size="1/4-20")], ["urn:std:asme"])

            # Stale proxy eviction in _STD_COMP_CACHE
            df_m3x20.id = ""
            refreshed = cad_sdk.find_standard_fasteners(size="M3", length_mm=20)
            self.assertEqual(len(refreshed), 1)
            df_m3x20.id = "urn:std:m3x20"

            # 2. insert_standard_fastener(): fails fast on unsaved doc
            unsaved_doc = types.SimpleNamespace(dataFile=None)
            unsaved_comp = types.SimpleNamespace(parentDesign=types.SimpleNamespace(parentDocument=unsaved_doc))
            with self.assertRaises(cad_sdk.SequenceViolationError):
                cad_sdk.insert_standard_fastener(unsaved_comp, standard="DIN 912", size="M3", length_mm=6)

            # 3. insert_standard_fastener(): strictly calls addByInsert(..., True), NEVER addExistingComponent
            insert_calls = []
            class _StrictOccs(ff.FakeCollection):
                def addByInsert(self, df, mat, linked):
                    insert_calls.append((df, list(mat.asArray()), linked))
                    occ = types.SimpleNamespace(name=f"{df.name}:1", transform2=mat, isReferencedComponent=bool(linked))
                    self._items.append(occ)
                    return occ
                def addExistingComponent(self, *args, **kwargs):
                    raise AssertionError("insert_standard_fastener must NEVER call addExistingComponent")

            saved_doc = types.SimpleNamespace(dataFile=types.SimpleNamespace(parentProject=active_proj))
            saved_des = types.SimpleNamespace(parentDocument=saved_doc)
            parent_comp = types.SimpleNamespace(parentDesign=saved_des, occurrences=_StrictOccs())
            t_mat = [1, 0, 0, 1.5, 0, 1, 0, 2.0, 0, 0, 1, 0.0, 0, 0, 0, 1]

            occ1 = cad_sdk.insert_standard_fastener(parent_comp, {"standard": "DIN 912", "size": "M3", "length_mm": 20}, transform=t_mat)
            self.assertTrue(occ1.isReferencedComponent)
            self.assertEqual(len(insert_calls), 1)
            self.assertIs(insert_calls[0][0], df_m3x20)
            self.assertIs(insert_calls[0][2], True)
            self.assertAlmostEqual(insert_calls[0][1][3], 1.5)

            occ2 = cad_sdk.insert_standard_fastener(parent_comp, data_file_id="urn:std:m4nut")
            self.assertIs(insert_calls[1][0], df_m4_nut)
            self.assertIs(insert_calls[1][2], True)

            # Auto-refresh on miss: simulate user caching M3 x 12 via Fusion's Insert Fastener button
            df_m3x12 = _mk_df("urn:std:m3x12", "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 12 Steel 4.6 Plain", 1)
            sub_metric.dataFiles._items.append(df_m3x12)
            by_id[df_m3x12.id] = df_m3x12
            occ3 = cad_sdk.insert_standard_fastener(parent_comp, standard="DIN 912", size="M3", length_mm=12)
            self.assertIs(insert_calls[2][0], df_m3x12)

            # 4. Cache miss raises MissingStandardFastenerError with closest matches & user escalation options
            with self.assertRaises(cad_sdk.MissingStandardFastenerError) as cm_miss:
                cad_sdk.insert_standard_fastener(parent_comp, standard="DIN 912", size="M3", length_mm=45)
            self.assertIsInstance(cm_miss.exception, cad_sdk.CADRuleError)
            miss_msg = str(cm_miss.exception)
            self.assertIn("Closest cached matches", miss_msg)
            self.assertIn("Insert Fastener", miss_msg)
            self.assertIn("custom_fastener", miss_msg)

            # 5. rehydrate_cots_manifest() falls back to Standard Components project when absent from active project
            ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
            rehyd_occs = _StrictOccs()
            rehyd_parent = types.SimpleNamespace(parentDesign=saved_des, occurrences=rehyd_occs)
            rehyd_res = cad_sdk.rehydrate_cots_manifest(
                rehyd_parent,
                [{
                    "occurrence": "M3_Screw:1",
                    "component": df_m3x6.name,
                    "is_linked": True,
                    "is_visible": True,
                    "data_file": {"data_file_id": "urn:std:m3x6", "name": df_m3x6.name},
                    "transform2_cm": ident,
                }],
                deduplicate=False,
            )
            self.assertEqual(rehyd_res["inserted_count"], 1)
            self.assertEqual(len(rehyd_res["inserted"]), 1)
            self.assertTrue(rehyd_res["completed"])

            # 6. add_thread() external metric <= M12 guard + exemptions (>M12, internal, custom_fastener tag)
            def _mk_thread_comp(cname):
                added = []
                def _create_info(is_int, t_type, desig, t_cls):
                    return types.SimpleNamespace(isInternal=is_int, threadType=t_type, threadDesignation=desig, threadClass=t_cls)
                def _create_inp(faces, info):
                    return types.SimpleNamespace(faces=faces, threadInfo=info, isFullLength=False, isModeled=False)
                def _add(inp):
                    feat = types.SimpleNamespace(name="TH", healthState=0, timelineObject=types.SimpleNamespace(healthState=0), threadInfo=inp.threadInfo)
                    added.append(feat)
                    return feat
                tf = types.SimpleNamespace(
                    threadDataQuery=types.SimpleNamespace(defaultMetricThreadType="ISO Metric profile"),
                    createThreadInfo=_create_info, createInput=_create_inp, add=_add,
                )
                return types.SimpleNamespace(
                    name=cname,
                    attributes=ff.FakeAttributes(),
                    features=types.SimpleNamespace(threadFeatures=tf),
                ), added

            c_untagged, added_u = _mk_thread_comp("Pin_A")
            cyl = types.SimpleNamespace(name="CylFace")
            for bad_d in ("M1.6x0.35", "M3", "M6x1.0", "M12x1.75"):
                with self.subTest(blocked_thread=bad_d):
                    with self.assertRaises(cad_sdk.CADRuleError) as cm_th:
                        cad_sdk.add_thread(c_untagged, [cyl], bad_d, is_internal=False)
                    self.assertIn("insert_standard_fastener", str(cm_th.exception))
                    self.assertIn("custom_fastener", str(cm_th.exception))
            self.assertEqual(len(added_u), 0)

            # Internal <= M12 and external > M12 are allowed untouched
            cad_sdk.add_thread(c_untagged, [cyl], "M3x0.5", is_internal=True)
            cad_sdk.add_thread(c_untagged, [cyl], "M14x2.0", is_internal=False)
            self.assertEqual(len(added_u), 2)

            # Tagged with custom_fastener allows external <= M12
            cad_sdk.tag_component(c_untagged, "custom_fastener", "Custom titanium captive stud")
            cad_sdk.add_thread(c_untagged, [cyl], "M4x0.7", is_internal=False)
            self.assertEqual(len(added_u), 3)

        # 7. compile_part() auto-tags component with custom_fastener when allow_custom_fastener is non-empty
        tl = ff.FakeTimeline([])
        des_cp = types.SimpleNamespace(timeline=tl, userParameters=ff.FakeCollection([]), rootComponent=None)
        root_cp = types.SimpleNamespace(parentDesign=des_cp, occurrences=ff.FakeCollection([]))
        des_cp.rootComponent = root_cp
        created_comp = types.SimpleNamespace(
            name="M3_SHCS_Custom",
            attributes=ff.FakeAttributes(),
            bRepBodies=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=ff.FakeCollection([]),
            xYConstructionPlane=types.SimpleNamespace(name="XY"),
        )
        saw_tag_during_op = []
        with ff.patch_adsk([cad_sdk, cc], fake_adsk), \
             mock.patch.object(cad_sdk, "create_component", return_value=types.SimpleNamespace(name="M3_SHCS_Custom:1", component=created_comp, isLightBulbOn=True)), \
             mock.patch.object(cad_sdk, "safe_group_timeline", return_value=None):
            res_cf = cc.compile_part(
                root_cp,
                {
                    "name": "M3_SHCS_Custom",
                    "allow_custom_fastener": "Custom left-hand shoulder screw",
                    "ops": [{"name": "CheckTag", "fn": lambda c, x: saw_tag_during_op.append(cad_sdk._has_comp_tag(c, "custom_fastener"))}],
                },
                verify=False, replace=False, isolate_viewport=False, strict_hygiene=True,
            )
        self.assertEqual(res_cf["verdict"], "PASS", res_cf)
        self.assertEqual(saw_tag_during_op, [True])
        self.assertEqual(
            created_comp.attributes.itemByName("senior_cad", "custom_fastener").value,
            "Custom left-hand shoulder screw",
        )


if __name__ == "__main__":
    unittest.main()

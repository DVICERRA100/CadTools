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


if __name__ == "__main__":
    unittest.main()

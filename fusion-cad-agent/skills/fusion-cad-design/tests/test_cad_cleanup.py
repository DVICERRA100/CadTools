"""Unit tests for the fast (<5 min) in-place native `cad_cleanup.py` engine."""

from __future__ import annotations

import json
import os
import sys
import tempfile
import types
import unittest
from unittest import mock

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.realpath(os.path.join(TESTS_DIR, "..", "scripts"))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import cad_cleanup  # noqa: E402


class _Pt:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _BBox:
    def __init__(self, mn, mx):
        self.minPoint = _Pt(*mn)
        self.maxPoint = _Pt(*mx)


class _PhysProps:
    def __init__(self, vol, com):
        self.volume = float(vol)
        self.centerOfMass = _Pt(*com)


class _Coll(list):
    @property
    def count(self):
        return len(self)

    def item(self, idx):
        return self[idx]


class _Material:
    def __init__(self, name):
        self.name = name


class _Body:
    def __init__(self, name, vol=10.0, bb=((0, 0, 0), (1, 1, 1)), com=(0.5, 0.5, 0.5), visible=True, solid=True, material="Steel"):
        self.name = name
        self.volume = vol
        self.boundingBox = _BBox(bb[0], bb[1])
        self.physicalProperties = _PhysProps(vol, com)
        self.isVisible = visible
        self.isSolid = solid
        self.material = _Material(material)


class _Component:
    def __init__(self, name, bodies=None, material="Steel"):
        self.name = name
        self.bRepBodies = _Coll(bodies or [])
        self.material = _Material(material)
        self.occurrences = _Coll()
        self.allOccurrences = _Coll()
        self.joints = _Coll()
        self.asBuiltJoints = _Coll()
        self.rigidGroups = _Coll()
        self.allAssemblyConstraints = _Coll()


class _Occurrence:
    def __init__(self, name, comp, *, grounded=False, visible=True, referenced=False):
        self.name = name
        self.fullPathName = name
        self.component = comp
        self.bRepBodies = comp.bRepBodies
        self.isGrounded = grounded
        self.isLightBulbOn = visible
        self.isVisible = visible
        self.isReferencedComponent = referenced
        self.entityToken = f"tok::{name}"
        self.deleted = False

    def deleteMe(self):
        self.deleted = True


class _Param:
    def __init__(self, name, expression, value, *, unit="mm", created_by="Fillet1", is_user=False, fail_on_set=False, drift_on_set=0.0):
        self.name = name
        self._expression = expression
        self.value = float(value)
        self.unit = unit
        self.createdBy = types.SimpleNamespace(name=created_by)
        self.objectType = "adsk::fusion::UserParameter" if is_user else "adsk::fusion::ModelParameter"
        self._fail_on_set = fail_on_set
        self._drift_on_set = drift_on_set

    @property
    def expression(self):
        return self._expression

    @expression.setter
    def expression(self, val):
        if self._fail_on_set and val != self._expression and not val.endswith(" mm"):
            raise RuntimeError("Invalid expression")
        self._expression = val
        if self._drift_on_set and not val.endswith(" mm"):
            self.value += self._drift_on_set


class _TimelineItem:
    def __init__(self, name, comp_name="", *, is_group=False, parent_group=None, health=0, entity_type="ExtrudeFeature"):
        self.name = name
        self.isGroup = is_group
        self.parentGroup = parent_group
        self.healthState = health
        self.errorOrWarningMessage = "" if health == 0 else "Compute error"
        self.entity = types.SimpleNamespace(
            name=name,
            parentComponent=types.SimpleNamespace(name=comp_name),
            objectType=f"adsk::fusion::{entity_type}",
        )


class _Timeline(_Coll):
    @property
    def markerPosition(self):
        return len(self)


def _make_fake_design():
    root = _Component("Root")
    top_comp = _Component("TopShell", [_Body("Body1", vol=25.0, bb=((0, 0, 0), (5, 4, 2)), com=(2.5, 2.0, 1.0))], material="Steel")
    bot_comp = _Component("BottomShell", [_Body("Body1", vol=40.0, bb=((0, 0, -2), (5, 4, 0)), com=(2.5, 2.0, -1.0))], material="ABS Plastic")
    screw_comp = _Component("M3_SHCS", [_Body("ScrewBody", vol=0.5, bb=((1, 1, 0), (1.3, 1.3, 1)), com=(1.15, 1.15, 0.5))], material="Steel")
    keepout_comp = _Component("SCOUT_PCB_KEEP_OUT", [_Body("KeepOut", vol=8.0, bb=((1, 1, -1), (3, 3, 0)), com=(2.0, 2.0, -0.5))], material="Steel")
    orphan_comp = _Component("UnusedProtoBracket", [_Body("Orphan", vol=1.0)], material="Steel")

    top_occ = _Occurrence("TopShell:1", top_comp, grounded=False, visible=True)
    bot_occ = _Occurrence("BottomShell:1", bot_comp, grounded=False, visible=True)
    screw_occ = _Occurrence("M3_SHCS:1", screw_comp, grounded=False, visible=False, referenced=True)
    ko_occ = _Occurrence("SCOUT_PCB_KEEP_OUT:1", keepout_comp, grounded=False, visible=False)
    orphan_occ = _Occurrence("UnusedProtoBracket:1", orphan_comp, grounded=False, visible=False)

    root.occurrences = _Coll([top_occ, bot_occ, screw_occ, ko_occ, orphan_occ])
    root.allOccurrences = _Coll([top_occ, bot_occ, screw_occ, ko_occ, orphan_occ])

    tl = _Timeline([
        _TimelineItem("Sketch1", "BottomShell"),
        _TimelineItem("Extrude1", "BottomShell"),
        _TimelineItem("Fillet1", "BottomShell"),
        _TimelineItem("Sketch2", "TopShell"),
        _TimelineItem("Extrude2", "TopShell"),
        _TimelineItem("BaseFeat1", "TopShell", entity_type="BaseFeature"),
    ])

    all_params = _Coll([
        _Param("d1", "1.5 mm", 0.15, created_by="Fillet1"),
        _Param("d2", "1.5 mm", 0.15, created_by="Fillet2"),
        _Param("d3", "1.5 mm", 0.15, created_by="Fillet3", drift_on_set=0.05),
        _Param("d4", "3.0 mm", 0.30, created_by="Hole1"),
        _Param("d5", "3.0 mm", 0.30, created_by="Hole2"),
    ])

    design = types.SimpleNamespace(
        rootComponent=root,
        allComponents=_Coll([root, top_comp, bot_comp, screw_comp, keepout_comp, orphan_comp]),
        timeline=tl,
        userParameters=_Coll(),
        allParameters=all_params,
        parentDocument=types.SimpleNamespace(name="Proto_V4"),
    )
    return design


class TestCadCleanup(unittest.TestCase):
    def test_inspect_for_cleanup_collects_hygiene_and_writes_before_json(self):
        design = _make_fake_design()
        fake_audit_report = {
            "solid_interferences": [{"a": "TopShell:1", "b": "BottomShell:1", "vol_mm3": 0.2}],
            "fastener_crashes": [],
            "keepout_violations": [],
            "coaxial_misalignments": [],
        }
        with tempfile.TemporaryDirectory() as tmpdir:
            with mock.patch("audit_design.audit", return_value=fake_audit_report):
                pkt = cad_cleanup.inspect_for_cleanup(design, out_dir=tmpdir, include_screenshot=False)

            self.assertEqual(pkt["schema_version"], 2)
            self.assertEqual(pkt["document_name"], "Proto_V4")
            self.assertEqual(pkt["summary"]["ungrouped_root_items"], 6)
            self.assertEqual(pkt["summary"]["base_feature_count"], 1)
            self.assertEqual(pkt["summary"]["hidden_cots_fasteners"], 1)
            self.assertEqual(pkt["summary"]["hidden_keepouts_refs"], 1)
            self.assertEqual(pkt["summary"]["hidden_custom_orphans"], 1)
            self.assertEqual(pkt["summary"]["floating_occurrences"], 4)  # keepout excluded
            self.assertEqual(pkt["assembly"]["suggested_ground_base"], "BottomShell:1")
            self.assertIn("TopShell", pkt["assembly"]["default_material_custom_components"])
            self.assertGreaterEqual(pkt["summary"]["param_promotion_groups"], 2)
            self.assertTrue(os.path.isfile(os.path.join(tmpdir, "audit_before.json")))

    def test_clone_document_refuses_overwrite_without_flag(self):
        saved_calls = []

        class _FakeDoc:
            name = "Proto_V4"
            dataFile = types.SimpleNamespace(parentFolder="ROOT_FOLDER")

            def saveAs(self, new_name, folder, desc, tag):
                saved_calls.append((new_name, folder))
                self.name = new_name
                return True

        app = types.SimpleNamespace(activeDocument=_FakeDoc())
        with self.assertRaises(ValueError):
            cad_cleanup.clone_document_for_cleanup(app, target_name="Proto_V4")

        res = cad_cleanup.clone_document_for_cleanup(app)
        self.assertTrue(res["cloned"])
        self.assertEqual(res["original_name"], "Proto_V4")
        self.assertEqual(res["new_name"], "Proto_V4 Clean")
        self.assertEqual(saved_calls, [("Proto_V4 Clean", "ROOT_FOLDER")])

    def test_apply_in_place_cleanup_runs_passes_and_rolls_back_drifting_param(self):
        design = _make_fake_design()
        added_joints = []
        created_groups = []
        created_ups = {}
        assigned_mats = []

        def fake_add_joint(root, occ1, occ2, motion, name):
            added_joints.append((occ1.name, occ2.name, motion, name))
            j = types.SimpleNamespace(occurrenceOne=occ1, occurrenceTwo=occ2, name=name)
            root.asBuiltJoints.append(j)
            design.timeline.append(_TimelineItem(name, "Root"))
            return j

        def fake_group(d, start_idx, end_idx, name, collapse=True):
            grp = _TimelineItem(name, "Root", is_group=True)
            for idx in range(start_idx, end_idx + 1):
                if idx < len(d.timeline):
                    d.timeline[idx].parentGroup = grp
            created_groups.append((name, start_idx, end_idx))
            return grp

        def fake_ensure_ups(d, specs):
            for k, v in specs.items():
                created_ups[k] = v
                d.userParameters.append(_Param(k, v[0], 0.15, is_user=True))
            return created_ups

        def fake_assign_mat(comp, mat_name, **_kw):
            comp.material = _Material(mat_name)
            assigned_mats.append((comp.name, mat_name))
            return mat_name

        with (
            mock.patch("cad_sdk.add_as_built_joint", side_effect=fake_add_joint),
            mock.patch("cad_sdk.safe_group_timeline", side_effect=fake_group),
            mock.patch("cad_sdk.ensure_user_params", side_effect=fake_ensure_ups),
            mock.patch("cad_sdk.assign_material", side_effect=fake_assign_mat),
        ):
            receipt = cad_cleanup.apply_in_place_cleanup(
                design,
                {
                    "unhide_cots_fasteners": True,
                    "delete_orphan_names": ["UnusedProtoBracket:1"],
                    "fix_grounding_and_joints": True,
                    "promote_parameters": True,
                    "assign_materials": {"TopShell": "ABS Plastic"},
                    "group_timeline": True,
                },
            )

        # Screw was unhidden, keepout stayed hidden, orphan was deleted
        self.assertIn("M3_SHCS:1", receipt["unhidden_items"])
        self.assertIn("UnusedProtoBracket:1", receipt["deleted_orphans"])
        self.assertEqual(receipt["grounded_base"], "BottomShell:1")
        self.assertTrue(any(j[0] == "TopShell:1" for j in added_joints))
        self.assertEqual(assigned_mats, [("TopShell", "ABS Plastic")])
        # d3 drifted on set so it MUST be rolled back cleanly to "1.5 mm"!
        d3 = [p for p in design.allParameters if p.name == "d3"][0]
        self.assertEqual(d3.expression, "1.5 mm")
        self.assertEqual(len(receipt["params_rolled_back"]), 1)
        self.assertEqual(receipt["params_rolled_back"][0]["param"], "d3")
        # d1 and d2 succeeded
        self.assertGreaterEqual(len(receipt["params_promoted"]), 2)
        self.assertTrue(len(created_groups) >= 1)
        # Pass E renamed default features semantically (Sketch1 -> SK_BottomShell_01, etc.)
        self.assertGreaterEqual(receipt["features_renamed"], 5)
        self.assertEqual(design.timeline[0].entity.name, "SK_BottomShell_01")
        self.assertEqual(design.timeline[1].entity.name, "EXT_BottomShell_01")
        self.assertEqual(design.timeline[2].entity.name, "FIL_BottomShell_01")

    def test_verify_cleanup_delta_passes_on_invariant_and_fails_on_drift_or_regression(self):
        design = _make_fake_design()
        base_audit = {
            "solid_interferences": [],
            "fastener_crashes": [],
            "keepout_violations": [],
            "coaxial_misalignments": [],
        }
        with tempfile.TemporaryDirectory() as tmpdir:
            with mock.patch("audit_design.audit", return_value=base_audit):
                before = cad_cleanup.inspect_for_cleanup(design, out_dir=tmpdir, include_screenshot=False)

                # Identical geometry -> PASS
                rep_pass = cad_cleanup.verify_cleanup_delta(
                    design,
                    before["artifacts"]["before_json_path"],
                    report_path=os.path.join(tmpdir, "cleanup_report.json"),
                    include_sheet=False,
                )
                self.assertEqual(rep_pass["verdict"], "PASS")
                self.assertEqual(rep_pass["geometry_invariance"]["status"], "PASS")
                self.assertIn("In-Place Cleanup Verdict: **PASS**", rep_pass["markdown_summary"])
                # Verify audit_before.json was NOT overwritten by verify_cleanup_delta!
                self.assertTrue(os.path.isfile(os.path.join(tmpdir, "audit_after.json")))

                # Mutate untouched body volume by +5% -> MUST FAIL invariance!
                design.rootComponent.occurrences[0].component.bRepBodies[0].physicalProperties.volume *= 1.05
                rep_drift = cad_cleanup.verify_cleanup_delta(
                    design,
                    before["artifacts"]["before_json_path"],
                    report_path=os.path.join(tmpdir, "cleanup_report_drift.json"),
                    include_sheet=False,
                )
                self.assertEqual(rep_drift["verdict"], "FAIL")
                self.assertEqual(rep_drift["geometry_invariance"]["status"], "FAIL")

                # Unless that component is explicitly listed in edited_components (e.g. fusion-cad-edit repair)
                rep_edited = cad_cleanup.verify_cleanup_delta(
                    design,
                    before["artifacts"]["before_json_path"],
                    edited_components=["TopShell"],
                    report_path=os.path.join(tmpdir, "cleanup_report_edited.json"),
                    include_sheet=False,
                )
                self.assertEqual(rep_edited["verdict"], "PASS")

    def test_opus_audit_regressions_real_keys_direct_model_collapsed_health_and_unitless(self):
        design = _make_fake_design()
        # Add a collapsed TimelineGroup containing an Error item (2) and an Unknown item (5)
        grp_items = _Coll([
            _TimelineItem("BadFeat", health=2),
            _TimelineItem("OccSnapshot", health=5),
        ])
        grp = types.SimpleNamespace(
            name="CollapsedGrp",
            isGroup=True,
            parentGroup=None,
            count=grp_items.count,
            item=grp_items.item,
        )
        design.timeline.append(grp)
        # Add unitless pattern count parameters (must NOT be promoted as mm!)
        design.allParameters.extend([
            _Param("d90", "6", 6.0, unit="", created_by="Pattern1"),
            _Param("d91", "6", 6.0, unit="", created_by="Pattern2"),
        ])

        real_audit_payload = {
            "interferences": [{"a": "X", "b": "Y"}],
            "fastener_crash_interferences": [{"a": "Screw", "b": "Housing"}],
            "keepout_violations": [],
            "coaxial_alignment": {"misaligned_pairs": [{"part_a": "A", "part_b": "B"}]},
            "cleanup_triage": {"recommendation": "in_place_cleanup"},
        }
        with tempfile.TemporaryDirectory() as tmpdir:
            with mock.patch("audit_design.audit", return_value=real_audit_payload):
                pkt = cad_cleanup.inspect_for_cleanup(
                    design, out_dir=tmpdir, include_screenshot=False, up_axis="z"
                )
        # Real audit_design keys counted accurately!
        self.assertEqual(pkt["summary"]["solid_interferences"], 1)
        self.assertEqual(pkt["summary"]["fastener_crashes"], 1)
        self.assertEqual(pkt["summary"]["coaxial_misalignments"], 1)
        # Only health=2 (Error) counted; health=5 (Unknown) ignored; collapsed group traversed!
        self.assertEqual(pkt["summary"]["unhealthy_features"], 1)
        # Unitless pattern counts NOT suggested as mm UserParameters!
        cand_names = [c["user_param_name"] for c in pkt["parameter_promotion_candidates"]]
        self.assertFalse(any("6_0mm" in n for n in cand_names))
        self.assertEqual(pkt["triage"]["recommendation"], "in_place_cleanup")

        # Direct-modeling design (designType=0, timeline raises RuntimeError) must NOT crash
        class _DirectDesign:
            designType = 0
            parentDocument = types.SimpleNamespace(name="ImportedStep", creationId="cid-step-1")
            rootComponent = types.SimpleNamespace(
                name="Root", bRepBodies=_Coll([]), occurrences=_Coll([]), allOccurrences=_Coll([])
            )
            allParameters = _Coll([])
            userParameters = _Coll([])

            @property
            def timeline(self):
                raise RuntimeError("Direct modeling design has no timeline")

        with tempfile.TemporaryDirectory() as tmpdir:
            with mock.patch("audit_design.audit", return_value={}):
                dpkt = cad_cleanup.inspect_for_cleanup(_DirectDesign(), out_dir=tmpdir, include_screenshot=False)
        self.assertFalse(dpkt["is_parametric"])
        self.assertEqual(dpkt["creation_id"], "cid-step-1")

        # clone_document_for_cleanup refuses folder collision and returns post-save creation_id
        existing_files = _Coll([types.SimpleNamespace(name="Proto Clean")])
        folder = types.SimpleNamespace(name="RootFolder", dataFiles=existing_files)
        doc = types.SimpleNamespace(
            name="Proto",
            creationId="cid-dirty",
            isModified=True,
            dataFile=types.SimpleNamespace(parentFolder=folder, id="df-orig"),
            saveAs=lambda n, f, d, t: True,
        )
        app = types.SimpleNamespace(activeDocument=doc, data=types.SimpleNamespace(activeProject=None))
        with self.assertRaises(ValueError):
            cad_cleanup.clone_document_for_cleanup(app)
        res_clone = cad_cleanup.clone_document_for_cleanup(app, target_name="Proto Clean v2")
        self.assertTrue(res_clone["cloned"])
        self.assertEqual(res_clone["previous_creation_id"], "cid-dirty")
        self.assertTrue(res_clone["source_was_modified"])
        self.assertTrue(res_clone["warnings"])

    def test_hausdorff_outlier_cap_floor_prevents_false_pass_and_up_axis_normalizes(self):
        import cad_parity as cp
        import cad_sdk as sdk

        # Verify up_axis string normalization works cleanly without ValueError
        self.assertEqual(cad_cleanup._normalize_up_axis("z"), (0.0, 0.0, 1.0))
        self.assertEqual(cad_cleanup._normalize_up_axis("-y"), (0.0, -1.0, 0.0))

        # 60 outliers above tol=0.05 mm: top 48 are capped, 49th sets non-zero floor_mm!
        pts_src = [(float(i), 0.0, 0.0) for i in range(60)]
        pts_dst = [(0.0, 0.0, 100.0)]
        top_out, floor_mm = cp._collect_hausdorff_outliers_mm(pts_src, pts_dst, tol_mm=0.05, max_outliers=48)
        self.assertEqual(len(top_out), 48)
        self.assertGreater(floor_mm, 99.0)

    def test_out_of_date_xrefs_scan_and_remove_instance_workaround_and_nested_docs(self):
        """scan_out_of_date_references & update_out_of_date_references handle direct, RemoveInstance-hidden, and nested X-Refs."""
        design = _make_fake_design()

        # Add a RemoveInstance item hiding a stale direct ref ("OldActuator")
        rm_item = _TimelineItem(
            "RemoveInstance-OldActuator:2", "Root", entity_type="RemoveFeature"
        )
        rm_item.isSuppressed = False
        design.timeline.append(rm_item)

        class _FakeDocRef:
            def __init__(self, ref_name, parent_name, version, latest_ver, *, out_of_date=True, requires_unsuppressed_rm=None, df_id="df-1"):
                self.referencedDocument = types.SimpleNamespace(name=ref_name)
                self.parentDocument = types.SimpleNamespace(name=parent_name)
                self.version = version
                self.dataFile = types.SimpleNamespace(name=ref_name, id=df_id, latestVersionNumber=latest_ver)
                self.isOutOfDate = out_of_date
                self._req_rm = requires_unsuppressed_rm
                self._latest_ver = latest_ver

            def getLatestVersion(self):
                if self._req_rm is not None and not self._req_rm.isSuppressed:
                    raise RuntimeError("InternalValidationError: removed occurrence cannot getLatestVersion")
                self.version = self._latest_ver
                self.isOutOfDate = False
                return True

        # Nested child doc ("TE37") that holds its own RemoveInstance-hidden stale ref ("MJ5208")
        child_rm = _TimelineItem("RemoveInstance-MJ5208:2", "TE37", entity_type="RemoveFeature")
        child_rm.isSuppressed = False
        child_mj_ref = _FakeDocRef("MJ5208", "TE37", 6, 7, out_of_date=True, requires_unsuppressed_rm=child_rm, df_id="df-mj")
        child_doc = types.SimpleNamespace(
            name="TE37",
            documentReferences=_Coll([child_mj_ref]),
            allDocumentReferences=_Coll([child_mj_ref]),
            saved_descriptions=[],
            activated_count=0,
        )
        child_design = types.SimpleNamespace(
            designType=1,
            parentDocument=child_doc,
            timeline=_Timeline([child_rm]),
            rootComponent=_Component("TE37"),
        )
        child_doc.products = types.SimpleNamespace(itemByProductType=lambda _t: child_design)

        def _child_save(desc):
            child_doc.saved_descriptions.append(desc)
            # Saving TE37 bumps TE37 latest version so parent ref becomes stale until pulled
            te37_parent_ref._latest_ver = 41
            te37_parent_ref.dataFile.latestVersionNumber = 41
            te37_parent_ref.isOutOfDate = True
            return True

        child_doc.save = _child_save
        child_doc.activate = lambda: setattr(child_doc, "activated_count", child_doc.activated_count + 1)

        parent_doc = design.parentDocument
        direct_ref = _FakeDocRef("OldActuator", parent_doc.name, 13, 16, out_of_date=True, requires_unsuppressed_rm=rm_item, df_id="df-act")
        te37_parent_ref = _FakeDocRef("TE37", parent_doc.name, 40, 40, out_of_date=False, df_id="df-te37")

        # Parent doc exposes direct refs + nested child_mj_ref via allDocumentReferences
        parent_doc.documentReferences = _Coll([direct_ref, te37_parent_ref])
        parent_doc.allDocumentReferences = _Coll([direct_ref, te37_parent_ref, child_mj_ref])
        parent_doc.activated_count = 0
        parent_doc.activate = lambda: setattr(parent_doc, "activated_count", parent_doc.activated_count + 1)

        # 1. Scan detects both direct (RemoveInstance-hidden) and nested stale refs
        scan = cad_cleanup.scan_out_of_date_references(design)
        self.assertEqual(scan["out_of_date_count"], 2)
        self.assertEqual(len(scan["direct_out_of_date"]), 1)
        self.assertTrue(scan["direct_out_of_date"][0]["hidden_by_remove_feature"])
        self.assertEqual(len(scan["nested_out_of_date"]), 1)
        self.assertEqual(scan["nested_out_of_date"][0]["parent_document"], "TE37")

        # 2. Default update fixes direct RemoveInstance-hidden ref, restores RemoveInstance, and leaves nested untouched
        res1 = cad_cleanup.update_out_of_date_references(design)
        self.assertEqual(res1["out_of_date_before"], 2)
        self.assertEqual(res1["out_of_date_after"], 1)
        self.assertEqual(len(res1["updated_direct"]), 1)
        self.assertTrue(res1["updated_direct"][0]["via_remove_suppress"])
        self.assertEqual(direct_ref.version, 16)
        self.assertFalse(rm_item.isSuppressed)  # Unconditionally restored!
        self.assertEqual(len(res1["nested_pending"]), 1)
        self.assertEqual(child_doc.saved_descriptions, [])  # Never silently saves child doc!

        # 3. With explicit opt-in (update_nested_docs=True, save_nested_docs=True), updates + saves TE37,
        #    restores TE37 RemoveInstance, reactivates parent, and pulls TE37 v41!
        fake_app = types.SimpleNamespace(
            documents=types.SimpleNamespace(
                count=0,
                item=lambda i: None,
                open=lambda df, vis: child_doc if df.id == "df-te37" else None,
            ),
            userInterface=None,
        )
        res2 = cad_cleanup.update_out_of_date_references(
            design, update_nested_docs=True, save_nested_docs=True, app=fake_app
        )
        self.assertEqual(res2["out_of_date_after"], 0)
        self.assertEqual(child_mj_ref.version, 7)
        self.assertFalse(child_rm.isSuppressed)
        self.assertEqual(len(child_doc.saved_descriptions), 1)
        self.assertEqual(te37_parent_ref.version, 41)
        self.assertGreaterEqual(parent_doc.activated_count, 1)

    def test_apply_in_place_cleanup_is_strictly_idempotent_on_second_run(self):
        """Unit 4: Running apply_in_place_cleanup twice converges with zero duplicate joints, groups, renames, or bindings."""
        import cad_sdk

        design = _make_fake_design()
        root = design.rootComponent
        tl = design.timeline

        created_joints = []
        created_groups = []

        def _fake_add_abj(r, occ1, occ2, jtype, name):
            j = types.SimpleNamespace(name=name, occurrenceOne=occ1, occurrenceTwo=occ2, isSuppressed=False, jointMotion=types.SimpleNamespace(jointType=0))
            r.asBuiltJoints.append(j)
            tl.append(_TimelineItem(name, "Root", entity_type="AsBuiltJoint"))
            created_joints.append(name)
            return j

        def _fake_group_tl(d, s_idx, e_idx, name, collapse=True):
            grp = _TimelineItem(name, "Root", is_group=True, entity_type="TimelineGroup")
            for k in range(s_idx, min(e_idx + 1, len(tl))):
                tl[k].parentGroup = grp
            tl.append(grp)
            created_groups.append(name)
            return grp

        def _fake_ensure_ups(d, spec_map):
            for k, val in spec_map.items():
                if not any(up.name == k for up in d.userParameters):
                    d.userParameters.append(_Param(k, val[0], 0.15, is_user=True))

        def _fake_assign_mat(comp, mat_name):
            comp.material = _Material(mat_name)

        plan = {
            "update_out_of_date_refs": False,
            "unhide_cots_fasteners": True,
            "unhide_custom_names": ["TopShell:1"],
            "fix_grounding_and_joints": True,
            "promote_parameters": [{"user_param_name": "fillet_r_1_5", "expression": "1.5 mm", "targets": ["d1", "d2"]}],
            "assign_materials": {"TopShell": "Aluminum 6061"},
            "rename_default_features": True,
            "group_timeline": True,
        }

        with (
            mock.patch.object(cad_sdk, "add_as_built_joint", side_effect=_fake_add_abj),
            mock.patch.object(cad_sdk, "safe_group_timeline", side_effect=_fake_group_tl),
            mock.patch.object(cad_sdk, "ensure_user_params", side_effect=_fake_ensure_ups),
            mock.patch.object(cad_sdk, "assign_material", side_effect=_fake_assign_mat),
        ):
            r1 = cad_cleanup.apply_in_place_cleanup(design, plan)
            r2 = cad_cleanup.apply_in_place_cleanup(design, plan)

        # First pass mutates cleanly and reports structured pass_deltas
        self.assertIn("pass_deltas", r1)
        self.assertGreaterEqual(r1["pass_deltas"]["visibility_and_orphans"]["unhidden"], 1)
        self.assertTrue(r1["pass_deltas"]["fix_grounding_and_joints"]["grounded_changed"])
        self.assertGreaterEqual(r1["pass_deltas"]["fix_grounding_and_joints"]["joints_added"], 1)
        self.assertEqual(r1["pass_deltas"]["promote_parameters"]["params_bound"], 2)
        self.assertEqual(r1["pass_deltas"]["assign_materials"]["materials_assigned"], 1)
        self.assertGreaterEqual(r1["pass_deltas"]["rename_default_features"]["features_renamed"], 1)
        self.assertGreaterEqual(r1["pass_deltas"]["group_timeline"]["groups_created"], 1)

        # Second pass is a strict no-op across every single pass!
        self.assertEqual(r2["unhidden_items"], [])
        self.assertEqual(r2["joints_added"], [])
        self.assertEqual(r2["params_promoted"], [])
        self.assertEqual(r2["materials_assigned"], [])
        self.assertEqual(r2["features_renamed"], 0)
        self.assertEqual(r2["timeline_groups_created"], [])
        self.assertFalse(r2["pass_deltas"]["fix_grounding_and_joints"]["grounded_changed"])
        self.assertEqual(r2["pass_deltas"]["fix_grounding_and_joints"]["joints_added"], 0)
        self.assertEqual(r2["pass_deltas"]["promote_parameters"]["params_bound"], 0)
        self.assertEqual(r2["pass_deltas"]["assign_materials"]["materials_assigned"], 0)
        self.assertEqual(r2["pass_deltas"]["rename_default_features"]["features_renamed"], 0)
        self.assertEqual(r2["pass_deltas"]["group_timeline"]["groups_created"], 0)
        self.assertEqual(len(created_joints), len(set(created_joints)))
        self.assertEqual(len(created_groups), len(set(created_groups)))

    def test_w2_exact_edited_component_match_deleted_orphans_and_seeded_pass_e(self):
        # 1. Exact edited_components match: "Arm" must NOT exempt "AlarmMount"
        before_fp = {
            "bodies": {
                "AlarmMount:1::Body1": {
                    "component": "AlarmMount", "occ_path": "AlarmMount:1",
                    "is_solid": True, "effective_visible": True,
                    "volume_cm3": 10.0, "bbox_mm": [0, 0, 0, 10, 10, 10], "com_mm": [5, 5, 5],
                },
                "Arm:1::Body1": {
                    "component": "Arm", "occ_path": "Arm:1",
                    "is_solid": True, "effective_visible": True,
                    "volume_cm3": 20.0, "bbox_mm": [0, 0, 0, 20, 10, 10], "com_mm": [10, 5, 5],
                },
                "OldOrphan:1::Body1": {
                    "component": "OldOrphan", "occ_path": "OldOrphan:1",
                    "is_solid": True, "effective_visible": True,
                    "volume_cm3": 5.0, "bbox_mm": [0, 0, 0, 5, 5, 5], "com_mm": [2.5, 2.5, 2.5],
                },
            }
        }
        after_fp = {
            "bodies": {
                "AlarmMount:1::Body1": {
                    "component": "AlarmMount", "occ_path": "AlarmMount:1",
                    "is_solid": True, "effective_visible": True,
                    "volume_cm3": 15.0, "bbox_mm": [0, 0, 0, 15, 10, 10], "com_mm": [7.5, 5, 5],
                },
                "Arm:1::Body1": {
                    "component": "Arm", "occ_path": "Arm:1",
                    "is_solid": True, "effective_visible": True,
                    "volume_cm3": 25.0, "bbox_mm": [0, 0, 0, 25, 10, 10], "com_mm": [12.5, 5, 5],
                },
            }
        }
        res_drift = cad_cleanup._compare_fingerprints(
            before_fp, after_fp, edited_components=["Arm"], deleted_orphans=["OldOrphan"]
        )
        self.assertEqual(res_drift["status"], "FAIL")
        self.assertEqual(len(res_drift["drifted_bodies"]), 1)
        self.assertEqual(res_drift["drifted_bodies"][0]["body"], "AlarmMount:1::Body1")
        self.assertEqual(res_drift["missing_visible_bodies"], [])
        self.assertEqual(res_drift["deleted_orphans_accounted"], ["OldOrphan:1::Body1"])

        # 2. Pass E seeds counters from already-renamed features inside collapsed groups
        pcomp = types.SimpleNamespace(name="Plate")
        existing_ent = types.SimpleNamespace(name="EXT_Plate_02", parentComponent=pcomp)
        new_ent = types.SimpleNamespace(name="Extrude1", parentComponent=pcomp)
        grp_item = types.SimpleNamespace(
            isGroup=True, isCollapsed=True, count=1,
            item=lambda i: types.SimpleNamespace(isGroup=False, entity=existing_ent),
        )
        leaf_item = types.SimpleNamespace(isGroup=False, entity=new_ent)
        tl = types.SimpleNamespace(count=2, item=lambda i: (grp_item, leaf_item)[i])
        rec = {"features_renamed": 0}
        out = cad_cleanup._pass_rename_default_features(tl, rec)
        self.assertEqual(out["features_renamed"], 1)
        self.assertEqual(new_ent.name, "EXT_Plate_03")

    def test_p0_6_p0_7_uncapped_delta_check_errors_clean_fingerprint_and_receipt_fail(self):
        """P0-6 & P0-7: Uncapped 20->40 interference delta, after check_errors hard-fail, clean_fingerprint, receipt FAIL."""
        import audit_design

        design = _make_fake_design()
        capped_15 = [{"body1": f"A{i}", "body2": f"B{i}", "volume_mm3": 1.0} for i in range(15)]

        before_concise = {
            "response_format": "concise",
            "verdict": "FAIL",
            "clean_fingerprint": "fp_before_abc123",
            "interferences": list(capped_15),
            "interferences_total_count": 20,
            "fastener_crash_interferences": list(capped_15),
            "fastener_crash_interferences_total_count": 18,
            "keepout_violations": list(capped_15),
            "keepout_violations_total_count": 19,
            "unhealthy_features": list(capped_15),
            "unhealthy_features_total_count": 21,
            "ungrouped_timeline_items": list(capped_15),
            "ungrouped_timeline_items_total_count": 30,
            "failures": list(capped_15),
            "failures_total_count": 24,
            "dfm_findings": list(capped_15),
            "dfm_findings_total_count": 26,
            "check_errors": [],
            "cleanup_triage": {"verdict": "SURGICAL_REWRITE"},
        }
        after_concise_worse = dict(
            before_concise,
            clean_fingerprint="fp_after_xyz789",
            interferences=list(capped_15),  # STILL capped at 15!
            interferences_total_count=40,   # Doubled 20 -> 40!
        )

        with tempfile.TemporaryDirectory() as tmpdir:
            with mock.patch.object(audit_design, "audit", return_value=before_concise):
                before_pkt = cad_cleanup.inspect_for_cleanup(design, out_dir=tmpdir, include_screenshot=False)

            # Uncapped counts MUST be preserved (never 15!)
            self.assertEqual(before_pkt["summary"]["solid_interferences"], 20)
            self.assertEqual(before_pkt["summary"]["fastener_crashes"], 18)
            self.assertEqual(before_pkt["summary"]["keepout_violations"], 19)
            self.assertEqual(before_pkt["summary"]["unhealthy_features"], 21)
            self.assertEqual(before_pkt["summary"]["ungrouped_timeline_items"], 30)
            self.assertEqual(before_pkt["summary"]["failures"], 24)
            self.assertEqual(before_pkt["summary"]["dfm_findings"], 26)
            self.assertEqual(before_pkt["clean_fingerprint"], "fp_before_abc123")

            # 1. Capped 20 -> 40 interference regression MUST FAIL verify_cleanup_delta()!
            rep_path = os.path.join(tmpdir, "cleanup_report.json")
            with mock.patch.object(audit_design, "audit", return_value=after_concise_worse):
                rep_worse = cad_cleanup.verify_cleanup_delta(
                    design, before_pkt, report_path=rep_path, include_sheet=False
                )
            self.assertEqual(rep_worse["verdict"], "FAIL")
            self.assertEqual(rep_worse["delta"]["solid_interferences"]["before"], 20)
            self.assertEqual(rep_worse["delta"]["solid_interferences"]["after"], 40)
            self.assertTrue(any("20 -> 40" in r for r in rep_worse["fail_reasons"]))
            self.assertEqual(rep_worse["clean_fingerprint"], "fp_after_xyz789")
            with open(rep_path, "r", encoding="utf-8") as fh:
                written = json.load(fh)
            self.assertEqual(written["clean_fingerprint"], "fp_after_xyz789")

            # 2. After-audit check_errors MUST HARD-FAIL verify_cleanup_delta() even with 0 regressions!
            after_crashed = dict(
                before_concise,
                clean_fingerprint="fp_after_err",
                check_errors=[{"check": "interference_analysis", "error": "COM crash"}],
            )
            with mock.patch.object(audit_design, "audit", return_value=after_crashed):
                rep_err = cad_cleanup.verify_cleanup_delta(
                    design, before_pkt, report_path=rep_path, include_sheet=False
                )
            self.assertEqual(rep_err["verdict"], "FAIL")
            self.assertTrue(any("audit_check_errors" in r for r in rep_err["fail_reasons"]))

            # 3. cleanup_receipt verdict == FAIL or unresolved nested_xrefs_pending MUST FAIL verify_cleanup_delta()!
            after_clean = dict(before_concise, clean_fingerprint="fp_after_clean")
            with mock.patch.object(audit_design, "audit", return_value=after_clean):
                rep_rcpt_fail = cad_cleanup.verify_cleanup_delta(
                    design,
                    before_pkt,
                    cleanup_receipt={"verdict": "FAIL", "warnings": ["material failed"], "deleted_orphans": []},
                    report_path=rep_path,
                    include_sheet=False,
                )
                rep_xref_pending = cad_cleanup.verify_cleanup_delta(
                    design,
                    before_pkt,
                    cleanup_receipt={"verdict": "PASS", "nested_xrefs_pending": [{"referenced_document": "ChildXRef"}], "deleted_orphans": []},
                    report_path=rep_path,
                    include_sheet=False,
                )
            self.assertEqual(rep_rcpt_fail["verdict"], "FAIL")
            self.assertTrue(any("cleanup_receipt FAIL" in r for r in rep_rcpt_fail["fail_reasons"]))
            self.assertEqual(rep_xref_pending["verdict"], "FAIL")
            self.assertTrue(any("nested_xrefs_pending" in r for r in rep_xref_pending["fail_reasons"]))

    def test_p1_12_plus_path_orphans_root_body_orphan_pass_a_b_c_idempotency_and_role_reuse(self):
        """P1-12: '+'-separated nested orphans, root body orphan, Pass A absent-idempotent, Pass B _root_occ_key & 40-char hash, Pass C role-keyed reuse."""
        import audit_design
        import cad_sdk

        # 1. '+'-separated nested sub-assembly orphan & root body orphan matching in _compare_fingerprints()
        root_orphan = _Body("OrphanRootBody", vol=3.0)
        sub_body = _Body("SubPartBody", vol=4.0)
        keep_body = _Body("KeepBody", vol=10.0)
        sub_occ = _Occurrence("SubAssy:1", _Component("SubAssy", [sub_body]), grounded=False)
        sub_occ.fullPathName = "TopAssy:1+MidSub:1+SubAssy:1"
        keep_occ = _Occurrence("KeepPart:1", _Component("KeepPart", [keep_body]), grounded=True)
        root_b = types.SimpleNamespace(
            name="Root",
            bRepBodies=_Coll([root_orphan]),
            occurrences=_Coll([keep_occ]),
            allOccurrences=_Coll([keep_occ, sub_occ]),
        )
        root_a = types.SimpleNamespace(
            name="Root",
            bRepBodies=_Coll([]),
            occurrences=_Coll([keep_occ]),
            allOccurrences=_Coll([keep_occ]),
        )
        fp_before = cad_cleanup._collect_body_fingerprint(types.SimpleNamespace(rootComponent=root_b))
        fp_after = cad_cleanup._collect_body_fingerprint(types.SimpleNamespace(rootComponent=root_a))
        inv = cad_cleanup._compare_fingerprints(
            fp_before, fp_after, deleted_orphans=["SubAssy:1", "OrphanRootBody"]
        )
        self.assertEqual(inv["status"], "PASS")
        self.assertEqual(inv["missing_visible_bodies"], [])
        self.assertEqual(len(inv["deleted_orphans_accounted"]), 2)
        # Also test matching via intermediate "+" segment "MidSub"
        inv_mid = cad_cleanup._compare_fingerprints(
            fp_before, fp_after, deleted_orphans=["MidSub", "OrphanRootBody"]
        )
        self.assertEqual(inv_mid["status"], "PASS")

        # 2. Pass A idempotent on second run when delete_orphan_names target is already absent
        orphan_occ = _Occurrence("DeadProto:1", _Component("DeadProto", [_Body("B1", 1.0)]), visible=False)
        base_occ = _Occurrence("BaseFrame:1", _Component("BaseFrame", [_Body("B0", 50.0)]), grounded=True)
        base_occ.entityToken = "tok_base"
        occ_list = [base_occ, orphan_occ]

        # 3. Pass B: pre-existing custom-named joint deduplicated via _root_occ_key AND 40-char long names hashed distinctly
        joined_occ = _Occurrence("PreJoinedBracket:1", _Component("PreJoinedBracket", [_Body("BJ", 5.0)]), grounded=False)
        joined_occ.entityToken = "tok_prejoined"
        long_prefix = "Very_Long_Assembly_Submodule_Bracket_Mounting_Plate_"
        long_occ_l = _Occurrence(f"{long_prefix}Left:1", _Component(f"{long_prefix}Left", [_Body("BL", 5.0)]), grounded=False)
        long_occ_l.entityToken = "tok_long_l"
        long_occ_r = _Occurrence(f"{long_prefix}Right:1", _Component(f"{long_prefix}Right", [_Body("BR", 5.0)]), grounded=False)
        long_occ_r.entityToken = "tok_long_r"
        occ_list.extend([joined_occ, long_occ_l, long_occ_r])

        pre_joint = types.SimpleNamespace(
            name="Custom_Existing_Weld",
            occurrenceOne=base_occ,
            occurrenceTwo=joined_occ,
            isSuppressed=False,
            jointMotion=types.SimpleNamespace(jointType=0),
        )
        abjs = _Coll([pre_joint])

        # 4. Pass C: pre-existing clean_fillet_r_3_0mm (3.0 mm) must NOT capture a 3.0 mm hole_d candidate!
        up_fillet = _Param("clean_fillet_r_3_0mm", "3.0 mm", 0.3, is_user=True)
        hole_p1 = _Param("d10", "3 mm", 0.3, created_by="Hole1")
        hole_p2 = _Param("d11", "3 mm", 0.3, created_by="Hole2")
        fillet_p1 = _Param("d20", "3 mm", 0.3, created_by="Fillet1")
        fillet_p2 = _Param("d21", "3 mm", 0.3, created_by="Fillet2")
        ups = _Coll([up_fillet])
        all_ps = _Coll([up_fillet, hole_p1, hole_p2, fillet_p1, fillet_p2])

        root_occs_coll = _Coll(occ_list)
        all_occs_coll = _Coll(occ_list)

        def _del_orphan():
            if orphan_occ in root_occs_coll:
                root_occs_coll.remove(orphan_occ)
            if orphan_occ in all_occs_coll:
                all_occs_coll.remove(orphan_occ)

        orphan_occ.deleteMe = _del_orphan

        root = types.SimpleNamespace(
            name="Root",
            bRepBodies=_Coll([]),
            occurrences=root_occs_coll,
            allOccurrences=all_occs_coll,
            joints=_Coll([]),
            asBuiltJoints=abjs,
            rigidGroups=_Coll([]),
        )
        tl = _Timeline([])
        design = types.SimpleNamespace(
            designType=1,
            parentDocument=types.SimpleNamespace(name="P112Doc", creationId="cid-112"),
            rootComponent=root,
            timeline=tl,
            userParameters=ups,
            allParameters=all_ps,
            allComponents=_Coll([]),
        )

        def _fake_add_abj(r, o1, o2, jtype, name):
            j = types.SimpleNamespace(
                name=name, occurrenceOne=o1, occurrenceTwo=o2,
                isSuppressed=False, jointMotion=types.SimpleNamespace(jointType=0),
            )
            r.asBuiltJoints.append(j)
            return j

        def _fake_ensure_ups(d, spec_map):
            for k, val in spec_map.items():
                if not any(up.name == k for up in d.userParameters):
                    new_u = _Param(k, val[0], 0.3, is_user=True)
                    d.userParameters.append(new_u)
                    d.allParameters.append(new_u)

        plan = {
            "update_out_of_date_refs": False,
            "unhide_cots_fasteners": False,
            "delete_orphan_names": ["DeadProto:1"],
            "fix_grounding_and_joints": True,
            "promote_parameters": True,
            "rename_default_features": False,
            "group_timeline": False,
        }
        with (
            mock.patch.object(cad_sdk, "add_as_built_joint", side_effect=_fake_add_abj),
            mock.patch.object(cad_sdk, "ensure_user_params", side_effect=_fake_ensure_ups),
        ):
            r1 = cad_cleanup.apply_in_place_cleanup(design, plan)
            r2 = cad_cleanup.apply_in_place_cleanup(design, plan)

        # Pass A: Run 1 deletes DeadProto:1; Run 2 sees it already absent with PASS verdict and 0 warnings!
        self.assertEqual(r1["deleted_orphans"], ["DeadProto:1"])
        self.assertEqual(r1["verdict"], "PASS")
        self.assertEqual(r2["deleted_orphans"], [])
        self.assertEqual(r2["already_absent_orphans"], ["DeadProto:1"])
        self.assertEqual(r2["warnings"], [])
        self.assertEqual(r2["verdict"], "PASS")

        # Pass B: PreJoinedBracket was NOT duplicated; BOTH >40-char Left & Right occurrences got distinct hashed joints!
        self.assertEqual(len(r1["joints_added"]), 2)
        self.assertEqual(len(set(r1["joints_added"])), 2)
        self.assertFalse(any("PreJoinedBracket" in jn for jn in r1["joints_added"]))
        self.assertEqual(r2["joints_added"], [])

        # Pass C: Hole params bound to clean_hole_d_3_0mm (NOT clean_fillet_r_3_0mm!); Fillet params reused clean_fillet_r_3_0mm!
        self.assertEqual(hole_p1.expression, "clean_hole_d_3_0mm")
        self.assertEqual(hole_p2.expression, "clean_hole_d_3_0mm")
        self.assertEqual(fillet_p1.expression, "clean_fillet_r_3_0mm")
        self.assertEqual(fillet_p2.expression, "clean_fillet_r_3_0mm")
        self.assertEqual(r2["params_promoted"], [])


if __name__ == "__main__":
    unittest.main()

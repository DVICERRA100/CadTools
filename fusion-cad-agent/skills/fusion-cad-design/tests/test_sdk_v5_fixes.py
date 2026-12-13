"""Behavioral unit tests for Cricket Prototype V5 SDK and signoff root-cause fixes."""

from __future__ import annotations

import json
import os
import tempfile
import types
import unittest
from unittest import mock

import _helpers  # noqa: F401
import fakes_fusion as ff

import audit_design
import cad_parity
import cad_sdk


def _base_brief() -> dict:
    return {
        "design_name": "Cricket V5 Spine",
        "up_axis": [0, 0, 1],
        "architecture": "pattern_b_skeleton",
        "parts": {
            "Spine Chassis": {"process": "fdm", "material": "PA6-CF", "primary_axis": [0, 0, 1]},
            "Top Cover": {"process": "fdm", "material": "PETG", "primary_axis": [0, 0, 1]},
        },
        "clearances": [{"a": "Spine Chassis", "b": "Gearbox_L", "min_mm": 0.4}],
    }


class _ShiftableOccurrence(ff.FakeOccurrence):
    """Behavioral occurrence whose `.transform` setter shifts its bbox and optionally its children."""

    def __init__(
        self,
        name: str,
        bbox_mm,
        *,
        transform_arr=None,
        child_occurrences=(),
        component=None,
        propagate_to_children=None,
        drift_override_mm=None,
    ):
        mn_cm = tuple(v * 0.1 for v in bbox_mm[:3])
        mx_cm = tuple(v * 0.1 for v in bbox_mm[3:])
        super().__init__(
            name,
            component=component,
            child_occurrences=child_occurrences,
            bounding_box=ff.FakeBoundingBox3D(mn_cm, mx_cm),
        )
        self._transform = ff.FakeMatrix3D(transform_arr)
        self._propagate_to_children = propagate_to_children  # callable(child) -> bool
        self._drift_override_mm = drift_override_mm  # dict[child_name, (dx, dy, dz)]
        self.isLightBulbOn = True

    @property
    def transform(self):
        return self._transform

    @transform.setter
    def transform(self, new_mat):
        old_arr = self._transform.asArray()
        new_arr = new_mat.asArray()
        dx_cm = new_arr[3] - old_arr[3]
        dy_cm = new_arr[7] - old_arr[7]
        dz_cm = new_arr[11] - old_arr[11]
        self._transform = new_mat
        self._shift_self_bbox_cm(dx_cm, dy_cm, dz_cm)
        self._propagate_shift_cm(dx_cm, dy_cm, dz_cm)

    def _shift_self_bbox_cm(self, dx_cm: float, dy_cm: float, dz_cm: float):
        bb = self.boundingBox
        if bb is not None:
            self.boundingBox = ff.FakeBoundingBox3D(
                (bb.minPoint.x + dx_cm, bb.minPoint.y + dy_cm, bb.minPoint.z + dz_cm),
                (bb.maxPoint.x + dx_cm, bb.maxPoint.y + dy_cm, bb.maxPoint.z + dz_cm),
            )

    def _propagate_shift_cm(self, dx_cm: float, dy_cm: float, dz_cm: float):
        for child in self.childOccurrences:
            if self._propagate_to_children is not None and not self._propagate_to_children(child):
                continue
            override = (self._drift_override_mm or {}).get(child.name)
            if override is not None:
                cdx, cdy, cdz = (override[0] * 0.1, override[1] * 0.1, override[2] * 0.1)
            else:
                cdx, cdy, cdz = dx_cm, dy_cm, dz_cm
            child._shift_self_bbox_cm(cdx, cdy, cdz)
            child._propagate_shift_cm(cdx, cdy, cdz)


class TestBriefSchemaExtensions(unittest.TestCase):
    def test_existing_brief_remains_valid_and_extract_baseline_defaults(self):
        brief = _base_brief()
        validated = cad_sdk.validate_brief(brief)
        self.assertIs(validated, brief)
        self.assertEqual(
            cad_sdk.extract_brief_baseline(brief),
            {"baseline_tl_end": 0, "baseline_occurrences": ()},
        )
        self.assertEqual(
            cad_sdk.extract_brief_baseline(None),
            {"baseline_tl_end": 0, "baseline_occurrences": ()},
        )

    def test_full_v5_brief_passes_and_extracts_typed_baseline(self):
        for role in ("spine", "cover", "integrated"):
            brief = _base_brief()
            brief.update(
                {
                    "enclosure_role": role,
                    "baseline_tl_end": 18,
                    "baseline_occurrences": ["Gearbox_L:1", "Gearbox_R:1", "PCB_Main:1"],
                    "mechatronics_topology": {
                        "pcb_connectors": [
                            {
                                "occ": "PCB_Main:1",
                                "connector": "JST_GH_4P",
                                "face": "rear",
                                "access_vector": "-Z",
                                "keepout_mm": 6.5,
                            },
                            {
                                "occ": "PCB_Main:1",
                                "connector": "USB_C",
                                "face": "side",
                                "access_vector": [0.0, 1.0, 0.0],
                            },
                        ],
                        "harness_runs": [
                            {
                                "from": "PCB_Main:1/JST_GH_4P",
                                "to": "Gearbox_L:1/Motor",
                                "corridor": "left_spine_channel",
                            },
                        ],
                    },
                    "bom_hardware": [
                        {"name": "M3x8 SHCS", "qty": 4, "spec": "DIN 912", "reason": "spine mount"},
                        {"name": "M2x6 BHCS", "qty": 2},
                    ],
                }
            )
            with self.subTest(role=role):
                cad_sdk.validate_brief(brief)
                base = cad_sdk.extract_brief_baseline(brief)
                self.assertEqual(base["baseline_tl_end"], 18)
                self.assertEqual(base["baseline_occurrences"], ("Gearbox_L:1", "Gearbox_R:1", "PCB_Main:1"))
                self.assertIsInstance(base["baseline_occurrences"], tuple)

    def test_invalid_v5_brief_fields_raise_cad_rule_error(self):
        cases = [
            ("bad_enclosure_role", lambda b: b.update({"enclosure_role": "clamshell"})),
            ("non_str_enclosure_role", lambda b: b.update({"enclosure_role": 1})),
            ("negative_baseline_tl_end", lambda b: b.update({"baseline_tl_end": -1})),
            ("bool_baseline_tl_end", lambda b: b.update({"baseline_tl_end": True})),
            ("float_baseline_tl_end", lambda b: b.update({"baseline_tl_end": 3.0})),
            ("str_baseline_occurrences", lambda b: b.update({"baseline_occurrences": "Gearbox_L:1"})),
            ("blank_baseline_occurrence", lambda b: b.update({"baseline_occurrences": ["Gearbox_L:1", "  "]})),
            ("non_dict_mechatronics", lambda b: b.update({"mechatronics_topology": []})),
            ("non_list_pcb_connectors", lambda b: b.update({"mechatronics_topology": {"pcb_connectors": {}}})),
            (
                "missing_connector_face",
                lambda b: b.update(
                    {
                        "mechatronics_topology": {
                            "pcb_connectors": [{"occ": "PCB:1", "connector": "J1", "access_vector": "+Y"}]
                        }
                    }
                ),
            ),
            (
                "invalid_access_axis_label",
                lambda b: b.update(
                    {
                        "mechatronics_topology": {
                            "pcb_connectors": [
                                {"occ": "PCB:1", "connector": "J1", "face": "top", "access_vector": "diag"}
                            ]
                        }
                    }
                ),
            ),
            (
                "zero_access_vector",
                lambda b: b.update(
                    {
                        "mechatronics_topology": {
                            "pcb_connectors": [
                                {"occ": "PCB:1", "connector": "J1", "face": "top", "access_vector": [0, 0, 0]}
                            ]
                        }
                    }
                ),
            ),
            (
                "short_access_vector",
                lambda b: b.update(
                    {
                        "mechatronics_topology": {
                            "pcb_connectors": [
                                {"occ": "PCB:1", "connector": "J1", "face": "top", "access_vector": [1, 0]}
                            ]
                        }
                    }
                ),
            ),
            (
                "negative_keepout_mm",
                lambda b: b.update(
                    {
                        "mechatronics_topology": {
                            "pcb_connectors": [
                                {
                                    "occ": "PCB:1",
                                    "connector": "J1",
                                    "face": "top",
                                    "access_vector": "-Z",
                                    "keepout_mm": -0.5,
                                }
                            ]
                        }
                    }
                ),
            ),
            (
                "missing_harness_corridor",
                lambda b: b.update(
                    {"mechatronics_topology": {"harness_runs": [{"from": "PCB:1", "to": "Motor:1"}]}}
                ),
            ),
            ("non_list_bom", lambda b: b.update({"bom_hardware": {"name": "M3", "qty": 2}})),
            ("bom_zero_qty", lambda b: b.update({"bom_hardware": [{"name": "M3x8", "qty": 0}]})),
            ("bom_bool_qty", lambda b: b.update({"bom_hardware": [{"name": "M3x8", "qty": True}]})),
            ("bom_empty_name", lambda b: b.update({"bom_hardware": [{"name": "", "qty": 2}]})),
            ("bom_bad_spec_type", lambda b: b.update({"bom_hardware": [{"name": "M3x8", "qty": 2, "spec": 912}]})),
        ]
        for label, mutate in cases:
            with self.subTest(case=label):
                brief = _base_brief()
                mutate(brief)
                with self.assertRaises(cad_sdk.CADRuleError):
                    cad_sdk.validate_brief(brief)

        with self.assertRaises(cad_sdk.CADRuleError):
            cad_sdk.extract_brief_baseline({"baseline_tl_end": -2})


class TestShiftCotsAssembly(unittest.TestCase):
    def _make_root_and_design(self):
        compute_calls = []
        design = types.SimpleNamespace(computeAll=lambda: compute_calls.append(True))
        rigid_groups = ff.FakeRigidGroups()
        root = types.SimpleNamespace(
            name="Root",
            parentDesign=design,
            rigidGroups=rigid_groups,
        )
        return root, design, rigid_groups, compute_calls

    def test_shift_locks_descendants_preserves_rotation_and_checks_mirror_symmetry(self):
        fake_adsk = ff.build_fake_adsk()
        root, _design, rigid_groups, compute_calls = self._make_root_and_design()

        # Non-identity 90-degree Z rotation with initial translation (20, 10, 5) mm = (2.0, 1.0, 0.5) cm
        rot_90z = [0, -1, 0, 2.0, 1, 0, 0, 1.0, 0, 0, 1, 0.5, 0, 0, 0, 1]
        pinion = _ShiftableOccurrence("Pinion:1", (18, 8, 4, 22, 12, 8))
        linkage = _ShiftableOccurrence("Linkage:1", (15, 6, 3, 25, 14, 10), child_occurrences=[pinion])
        gearbox_r = _ShiftableOccurrence(
            "Gearbox_R:1",
            (10, 5, 0, 30, 25, 15),
            transform_arr=rot_90z,
            child_occurrences=[linkage],
        )
        # After shifting Gearbox_R by (+10, 0, 0) mm -> X in [20, 40], Y in [5, 25], Z in [0, 15].
        # Exact X-mirror partner sits at X in [-40, -20], Y in [5, 25], Z in [0, 15].
        gearbox_l = _ShiftableOccurrence("Gearbox_L:1", (-40, 5, 0, -20, 25, 15))

        with ff.patch_adsk([cad_sdk], fake_adsk):
            receipt = cad_sdk.shift_cots_assembly(
                root,
                gearbox_r,
                (10.0, 0.0, 0.0),
                rigid_lock=True,
                mirror_pair=gearbox_l,
                mirror_axis="x",
                tol_mm=0.05,
            )

        self.assertEqual(receipt["occurrence"], "Gearbox_R:1")
        self.assertEqual(receipt["offset_xyz_mm"], (10.0, 0.0, 0.0))
        self.assertEqual(receipt["descendants_checked"], 3)
        self.assertLessEqual(receipt["max_drift_mm"], 1e-6)
        self.assertTrue(receipt["mirror_checked"])
        self.assertLessEqual(receipt["max_mirror_err_mm"], 1e-6)
        self.assertEqual(receipt["lock_mode"], "rigid_group")
        self.assertEqual(rigid_groups.count, 1)
        self.assertEqual(rigid_groups.item(0).occurrences.count, 3)
        self.assertEqual(len(compute_calls), 1)

        # Verify rotation block was preserved and translation shifted by (+1.0, 0, 0) cm
        after_arr = gearbox_r.transform.asArray()
        self.assertEqual(after_arr[:3], [0.0, -1.0, 0.0])
        self.assertEqual(after_arr[4:7], [1.0, 0.0, 0.0])
        self.assertEqual(after_arr[8:11], [0.0, 0.0, 1.0])
        self.assertAlmostEqual(after_arr[3], 3.0, places=6)
        self.assertAlmostEqual(after_arr[7], 1.0, places=6)
        self.assertAlmostEqual(after_arr[11], 0.5, places=6)

    def test_shift_fails_closed_when_child_linkage_stays_behind(self):
        fake_adsk = ff.build_fake_adsk()
        root, _design, _rgs, _calls = self._make_root_and_design()

        # Simulate Cricket V5 tear-apart bug: parent gearbox moves, sub-linkage stays behind!
        stayed_linkage = _ShiftableOccurrence("SubLinkage:1", (15, 5, 0, 25, 15, 10))
        moved_casing = _ShiftableOccurrence("Casing:1", (10, 5, 0, 30, 25, 15))
        gearbox = _ShiftableOccurrence(
            "Gearbox_L:1",
            (10, 5, 0, 30, 25, 15),
            child_occurrences=[moved_casing, stayed_linkage],
            propagate_to_children=lambda ch: ch.name != "SubLinkage:1",
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError) as ctx:
                cad_sdk.shift_cots_assembly(root, gearbox, (8.0, 0.0, -4.0), rigid_lock=False, tol_mm=0.05)

        msg = str(ctx.exception)
        self.assertIn("SubLinkage:1", msg)
        self.assertIn("8.000 mm", msg)

    def test_shift_skips_rigid_lock_cleanly_when_subassembly_has_internal_joints(self):
        fake_adsk = ff.build_fake_adsk()
        root, _design, rigid_groups, _calls = self._make_root_and_design()

        sub_comp = types.SimpleNamespace(
            name="ServoSubAsm",
            joints=ff.FakeCollection([types.SimpleNamespace(name="Rev_Horn")]),
            asBuiltJoints=ff.FakeCollection(),
            rigidGroups=ff.FakeCollection(),
        )
        horn = _ShiftableOccurrence("ServoHorn:1", (0, 0, 10, 10, 4, 12))
        servo = _ShiftableOccurrence(
            "Servo_L:1",
            (-10, -5, 0, 10, 5, 12),
            component=sub_comp,
            child_occurrences=[horn],
        )

        with ff.patch_adsk([cad_sdk], fake_adsk):
            receipt = cad_sdk.shift_cots_assembly(root, servo, (0.0, 12.5, 0.0), rigid_lock=True)

        self.assertEqual(receipt["lock_mode"], "skipped_internal_joints")
        self.assertEqual(rigid_groups.count, 0)
        self.assertEqual(receipt["descendants_checked"], 2)
        self.assertLessEqual(receipt["max_drift_mm"], 1e-6)

    def test_shift_fails_closed_on_mirror_asymmetry(self):
        fake_adsk = ff.build_fake_adsk()
        root, _design, _rgs, _calls = self._make_root_and_design()

        occ_r = _ShiftableOccurrence("Drive_R:1", (10, 0, 0, 20, 10, 10))
        # Shifted Drive_R will land at X=[15, 25]; Drive_L at X=[-24, -14] is off by 1.0 mm!
        occ_l = _ShiftableOccurrence("Drive_L:1", (-24, 0, 0, -14, 10, 10))

        with ff.patch_adsk([cad_sdk], fake_adsk):
            with self.assertRaises(cad_sdk.CADRuleError) as ctx:
                cad_sdk.shift_cots_assembly(
                    root,
                    occ_r,
                    (5.0, 0.0, 0.0),
                    mirror_pair=occ_l,
                    mirror_axis="x",
                    tol_mm=0.05,
                )
        self.assertIn("COTS_MIRROR_ASYMMETRY", str(ctx.exception))


class TestListCachedFasteners(unittest.TestCase):
    def _build_adsk_with_fasteners(self, names):
        fake_adsk = ff.build_fake_adsk()
        files = [
            types.SimpleNamespace(id=f"urn:std:{i}", name=nm, versionNumber=1)
            for i, nm in enumerate(names)
        ]
        root_folder = types.SimpleNamespace(
            dataFiles=ff.FakeCollection(files),
            dataFolders=ff.FakeCollection([]),
        )
        std_proj = types.SimpleNamespace(id="proj-std", name="Standard Components", rootFolder=root_folder)
        app = fake_adsk.core.Application.get()
        app.data = types.SimpleNamespace(dataProjects=ff.FakeCollection([std_proj]))
        return fake_adsk

    def test_groups_by_size_and_kind_and_supports_filters(self):
        names = [
            "Socket Head Cap Screw DIN 912 - M1.6 x 0.35 x 5 Steel",
            "Button Head Cap Screw ISO 7380 - M2 x 0.4 x 6 Steel",
            "Socket Head Cap Screw DIN 912 - M2.5 x 0.45 x 8 Steel",
            "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 10 Steel",
            "Countersunk Flat Head Screw DIN 7991 - M3 x 0.5 x 8 Steel",
            "Hexagon Nut ISO 4032 - M4 x 0.7 Steel Plain",
            "Prevailing Torque Lock Nut DIN 985 - M3 x 0.5 Steel",
            "Plain Washer ISO 7089 - 3 - 200 HV",
            "Plain Washer DIN 125 - A 2.5 Steel",
        ]
        fake_adsk = self._build_adsk_with_fasteners(names)

        with ff.patch_adsk([cad_sdk], fake_adsk):
            inv = cad_sdk.list_cached_fasteners(refresh=True)
            self.assertEqual(inv["total"], len(names))
            self.assertEqual(list(inv["by_size"].keys()), ["M1.6", "M2", "M2.5", "M3", "M4"])
            self.assertEqual(len(inv["by_size"]["M3"]), 4)
            self.assertEqual(len(inv["by_size"]["M2.5"]), 2)
            self.assertEqual(set(inv["by_kind"].keys()), {"bhcs", "fhcs", "nut", "nyloc", "shcs", "washer"})
            self.assertEqual(len(inv["by_kind"]["washer"]), 2)
            self.assertEqual(len(inv["by_kind"]["shcs"]), 3)
            self.assertEqual(len(inv["entries"]), len(names))

            # Filtered queries
            m3_only = cad_sdk.list_cached_fasteners(size="M3")
            self.assertEqual(m3_only["total"], 4)
            self.assertEqual(list(m3_only["by_size"].keys()), ["M3"])

            washers_only = cad_sdk.list_cached_fasteners(kind="washer")
            self.assertEqual(washers_only["total"], 2)
            self.assertEqual(list(washers_only["by_kind"].keys()), ["washer"])

            din912 = cad_sdk.list_cached_fasteners(standard="DIN 912")
            self.assertEqual(din912["total"], 3)

    def test_empty_cache_returns_zero_inventory(self):
        fake_adsk = self._build_adsk_with_fasteners([])
        with ff.patch_adsk([cad_sdk], fake_adsk):
            inv = cad_sdk.list_cached_fasteners(refresh=True)
        self.assertEqual(inv, {"total": 0, "by_size": {}, "by_kind": {}, "entries": []})


class TestVerifyPartGateNormalization(unittest.TestCase):
    def _build_clean_design(self):
        fake_adsk = ff.build_fake_adsk()
        sk = types.SimpleNamespace(
            name="SK_Base",
            isFullyConstrained=True,
            sketchCurves=types.SimpleNamespace(sketchFittedSplines=ff.FakeCollection()),
            sketchTexts=ff.FakeCollection(),
        )
        ft = types.SimpleNamespace(name="EX_Base", healthState=0, errorOrWarningMessage="")
        comp = types.SimpleNamespace(
            name="Spine Chassis",
            material=types.SimpleNamespace(name="PA6-CF"),
            sketches=ff.FakeCollection([sk]),
            features=ff.FakeCollection([ft]),
        )
        occ = types.SimpleNamespace(
            name="Spine Chassis:1",
            component=comp,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 1)),
        )
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ]),
            allOccurrences=ff.FakeCollection([occ]),
        )
        design = types.SimpleNamespace(rootComponent=root)
        return fake_adsk, design, comp, occ

    def test_accepts_component_occurrence_sequence_and_strict_hygiene_greenfield(self):
        fake_adsk, design, comp, occ = self._build_clean_design()
        brief = _base_brief()
        hygiene_calls = []

        def _fake_hyg(des, **kw):
            hygiene_calls.append(kw)
            return {"verdict": "PASS"}

        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_sdk, "load_brief", return_value=brief), \
             mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}), \
             mock.patch.object(audit_design, "_static_dfm_scan", return_value=[]), \
             mock.patch.object(audit_design, "_collect_live_cylinders_for_coaxial", return_value=([], [])), \
             mock.patch.object(audit_design, "audit_timeline_hygiene", side_effect=_fake_hyg):
            # Component input
            r_comp = cad_sdk.verify_part_gate(design, comp)
            self.assertEqual(r_comp["verdict"], "PASS")
            self.assertEqual(r_comp["part_names"], ["Spine Chassis"])
            self.assertEqual(len(hygiene_calls), 1)

            # Occurrence input with strict_hygiene=False disables hygiene check
            r_occ = cad_sdk.verify_part_gate(design, occ, strict_hygiene=False)
            self.assertEqual(r_occ["verdict"], "PASS")
            self.assertEqual(r_occ["part_names"], ["Spine Chassis"])
            self.assertIsNone(r_occ["timeline_hygiene"])
            self.assertEqual(len(hygiene_calls), 1)

            # Occurrence without .component falls back to .name, and strict_hygiene=True overrides check_hygiene=False
            occ_bare = types.SimpleNamespace(name="Spine Chassis:1")
            r_bare = cad_sdk.verify_part_gate(design, [occ_bare], check_hygiene=False, strict_hygiene=True)
            self.assertEqual(r_bare["verdict"], "PASS")
            self.assertEqual(r_bare["part_names"], ["Spine Chassis:1"])
            self.assertEqual(len(hygiene_calls), 2)

            # Invalid part_names type raises TypeError
            with self.assertRaises(TypeError):
                cad_sdk.verify_part_gate(design, 12345)

    def test_normalizes_inputs_and_strict_hygiene_for_parity_mode(self):
        fake_adsk, design, comp, occ = self._build_clean_design()
        captured = {}

        def _fake_parity_part(des, part_names, packet, **kw):
            captured["part_names"] = part_names
            captured["check_hygiene"] = kw["check_hygiene"]
            return {"verdict": "PASS", "part_names": part_names}

        with ff.patch_adsk([cad_sdk], fake_adsk), \
             mock.patch.object(cad_parity, "verify_part_parity", side_effect=_fake_parity_part):
            res = cad_sdk.verify_part_gate(
                design,
                [comp, occ],
                "/tmp/fake_packet.json",
                strict_hygiene=False,
            )
        self.assertEqual(res["verdict"], "PASS")
        self.assertEqual(captured["part_names"], ["Spine Chassis", "Spine Chassis"])
        self.assertFalse(captured["check_hygiene"])


class TestSplitSignoffAndHideOccsNormalization(unittest.TestCase):
    def _fake_audit_report(self, fp):
        return {
            "response_format": "concise",
            "verdict": "PASS",
            "fail_reasons": [],
            "failures": [],
            "clean_fingerprint": fp,
            "counts": {"interferences": 0},
            "clearance_checks": [],
            "dfm_findings": [],
            "verified_hardware_fits_count": 2,
            "suspicious_fit_candidates": [],
            "brief_material_mismatches": [],
            "coaxial_alignment": {"aligned_count": 2, "misaligned_count": 0},
            "custom_materials_mass": [],
            "timeline_hygiene": {"verdict": "PASS"},
        }

    def test_verify_assembly_signoff_runs_no_viewport_renders_and_writes_json(self):
        fp = {"doc": "CricketV5", "custom_body_count": 2}
        des = types.SimpleNamespace(rootComponent=types.SimpleNamespace())
        parity_kwargs = {}

        def _fake_parity(d, pkt, **kw):
            parity_kwargs.update(kw)
            return {
                "verdict": "PASS",
                "clean_fingerprint": fp,
                "failed_layers": [],
                "layers": {"1_brep_xor_hausdorff": {"status": "PASS"}},
            }

        with tempfile.TemporaryDirectory() as td:
            json_p = os.path.join(td, "signoff_verify.json")
            pkt_p = os.path.join(td, "packet.json")
            with open(pkt_p, "w", encoding="utf-8") as fh:
                json.dump({"meta": {}}, fh)

            with mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}), \
                 mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}), \
                 mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}), \
                 mock.patch.object(audit_design, "audit", return_value=self._fake_audit_report(fp)), \
                 mock.patch.object(cad_parity, "verify_cad_parity", side_effect=_fake_parity), \
                 mock.patch.object(cad_sdk, "capture_composite_sheet", side_effect=AssertionError("must not render")), \
                 mock.patch.object(cad_sdk, "auto_section_plane", side_effect=AssertionError("must not pick section")):
                res = cad_sdk.verify_assembly_signoff(
                    des,
                    json_path=json_p,
                    parity_packet_path=pkt_p,
                )

            self.assertEqual(res["verdict"], "PASS")
            self.assertIsNone(res["artifacts"]["composite_sheet_path"])
            self.assertIsNone(res["artifacts"]["triptych_path"])
            self.assertEqual(res["artifacts"]["full_json_path"], json_p)
            self.assertIsNone(parity_kwargs["build_triptych_path"])
            self.assertTrue(os.path.exists(json_p))
            with open(json_p, encoding="utf-8") as fh:
                written = json.load(fh)
            self.assertEqual(written["verdict"], "PASS")
            self.assertIsNone(written["artifacts"]["composite_sheet_path"])

    def test_render_signoff_sheets_normalizes_string_hide_occs_and_renders_triptych(self):
        occ_cover = types.SimpleNamespace(
            name="Top Cover:1",
            component=types.SimpleNamespace(name="Top Cover"),
            isLightBulbOn=True,
        )
        occ_lid = types.SimpleNamespace(
            name="Battery Lid:1",
            component=types.SimpleNamespace(name="Battery Lid"),
            isLightBulbOn=True,
        )
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_cover, occ_lid]),
            allOccurrences=ff.FakeCollection([occ_cover, occ_lid]),
            xZConstructionPlane="XZ_PLANE",
            yZConstructionPlane="YZ_PLANE",
        )
        des = types.SimpleNamespace(rootComponent=root)

        captured_sheet_kwargs = {}

        def _fake_capture_sheet(d, out_p, **kw):
            captured_sheet_kwargs.update(kw)
            # Confirm every passed hide_occ is a live object with isLightBulbOn (not a str!)
            for o in (kw.get("hide_occs") or []):
                self.assertFalse(isinstance(o, str))
                self.assertTrue(hasattr(o, "isLightBulbOn"))
            return out_p

        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "clean_sheet.jpg")
            trip_p = os.path.join(td, "triptych.jpg")
            dirty_tile = os.path.join(td, "dirty_iso.png")
            with open(dirty_tile, "wb") as fh:
                fh.write(b"png")
            pkt_p = os.path.join(td, "packet.json")
            with open(pkt_p, "w", encoding="utf-8") as fh:
                json.dump(
                    {
                        "meta": {"up_axis": [0, 0, 1]},
                        "dirty_tiles": [dirty_tile],
                        "shared_bbox_cm": [0, 0, 0, 10, 10, 10],
                        "locked_views": ["iso"],
                    },
                    fh,
                )

            def _fake_compose(dirty_t, clean_t, out_path, **kw):
                with open(out_path, "wb") as fh:
                    fh.write(b"jpg")
                return {"triptych_path": out_path}

            with mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}), \
                 mock.patch.object(cad_sdk, "capture_composite_sheet", side_effect=_fake_capture_sheet), \
                 mock.patch.object(cad_parity, "capture_locked_ortho_views", return_value=[dirty_tile]), \
                 mock.patch.object(cad_parity, "compose_parity_triptych", side_effect=_fake_compose):
                res = cad_sdk.render_signoff_sheets(
                    des,
                    sheet_path=sheet_p,
                    triptych_path=trip_p,
                    parity_packet_path=pkt_p,
                    hide_occs=["Top Cover", occ_lid, "NonExistentPart"],
                    tile_size=320,
                )

            self.assertEqual(res["sheet_path"], sheet_p)
            self.assertEqual(res["triptych_path"], trip_p)
            self.assertEqual(res["layout"], "1x2")
            self.assertEqual(res["hidden_occurrences"], ["Top Cover:1", "Battery Lid:1"])
            self.assertEqual(res["unresolved_hide_occs"], ["NonExistentPart"])
            self.assertEqual(captured_sheet_kwargs["hide_occs"], [occ_cover, occ_lid])
            self.assertEqual(captured_sheet_kwargs["section_plane"], "XZ_PLANE")

    def test_capture_composite_sheet_handles_string_hide_occs_without_attribute_error(self):
        fake_adsk = ff.build_fake_adsk()
        # Add camera/viewport/save options needed by capture_composite_sheet
        class _Vec(ff.FakeVector3D):
            def crossProduct(self, other):
                return _Vec(
                    self.y * other.z - self.z * other.y,
                    self.z * other.x - self.x * other.z,
                    self.x * other.y - self.y * other.x,
                )

            def dotProduct(self, other):
                return self.x * other.x + self.y * other.y + self.z * other.z

        fake_adsk.core.Vector3D = _Vec
        fake_adsk.core.SaveImageFileOptions = types.SimpleNamespace(
            create=lambda p: types.SimpleNamespace(filename=p, width=0, height=0, isAntiAliased=True)
        )
        saved_paths = []
        bulb_during_internal = []
        occ_cover = types.SimpleNamespace(
            name="Top Cover:1",
            component=types.SimpleNamespace(name="Top Cover"),
            isLightBulbOn=True,
        )

        def _save_img(opts):
            saved_paths.append(opts.filename)
            if opts.filename.endswith("_2_internal.jpg"):
                bulb_during_internal.append(occ_cover.isLightBulbOn)
            return True

        vp = types.SimpleNamespace(
            camera=types.SimpleNamespace(isSmoothTransition=True, isFitView=False),
            saveAsImageFileWithOptions=_save_img,
        )
        fake_adsk.core.Application.get().activeViewport = vp
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_cover]),
            allOccurrences=ff.FakeCollection([occ_cover]),
        )
        des = types.SimpleNamespace(rootComponent=root, activeComponent=root)

        with tempfile.TemporaryDirectory() as td:
            out_p = os.path.join(td, "comp.jpg")
            with ff.patch_adsk([cad_sdk], fake_adsk), \
                 mock.patch.object(cad_sdk, "_stitch_tiles", return_value=out_p):
                got = cad_sdk.capture_composite_sheet(
                    des,
                    out_p,
                    hide_occs=["Top Cover"],
                    hide_ui_glyphs=False,
                )

        self.assertEqual(got, out_p)
        self.assertEqual(bulb_during_internal, [False])
        self.assertTrue(occ_cover.isLightBulbOn)  # Restored after capture

    def test_full_signoff_bundle_backward_compatible_with_string_hide_occs(self):
        fp = {"doc": "CompatDoc", "custom_body_count": 1}
        occ_cover = types.SimpleNamespace(
            name="Top Cover:1",
            component=types.SimpleNamespace(name="Top Cover"),
            isLightBulbOn=True,
        )
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([occ_cover]),
            allOccurrences=ff.FakeCollection([occ_cover]),
        )
        des = types.SimpleNamespace(rootComponent=root)
        seen_hide = []

        with tempfile.TemporaryDirectory() as td:
            sheet_p = os.path.join(td, "sheet.jpg")
            json_p = os.path.join(td, "signoff.json")
            with mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 1, 0]}), \
                 mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={"glyph_free": True}), \
                 mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED", "poses": []}), \
                 mock.patch.object(audit_design, "audit", return_value=self._fake_audit_report(fp)), \
                 mock.patch.object(
                     cad_sdk,
                     "capture_composite_sheet",
                     side_effect=lambda *a, **kw: (seen_hide.append(kw.get("hide_occs")) or sheet_p),
                 ):
                res = cad_sdk.full_signoff_bundle(
                    des,
                    sheet_path=sheet_p,
                    json_path=json_p,
                    section_plane=False,
                    hide_occs=["Top Cover"],
                )

            self.assertEqual(res["verdict"], "PASS")
            self.assertEqual(res["artifacts"]["composite_sheet_path"], sheet_p)
            self.assertEqual(res["artifacts"]["full_json_path"], json_p)
            self.assertEqual(seen_hide, [[occ_cover]])
            self.assertTrue(os.path.exists(json_p))


if __name__ == "__main__":
    unittest.main()

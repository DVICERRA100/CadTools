"""Unit & randomized invariant tests for `_geom_math.py`."""

from __future__ import annotations

import math
import random
import types
import unittest

import _helpers
import fakes_fusion as ff

import _geom_math as gm
import cad_sdk


def _det3(m) -> float:
    return (
        m[0] * (m[5] * m[10] - m[6] * m[9])
        - m[1] * (m[4] * m[10] - m[6] * m[8])
        + m[2] * (m[4] * m[9] - m[5] * m[8])
    )


class TestGeomMath(unittest.TestCase):
    def test_orthonormalize_preserves_orthogonality_across_random_perturbed_rotations(self):
        rng = random.Random(42)
        for trial in range(25):
            # Random axis-angle rotation + realistic JSON rounding noise
            ax, ay, az = rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-1, 1)
            n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
            ux, uy, uz = ax / n, ay / n, az / n
            ang = rng.uniform(-math.pi, math.pi)
            c, s = math.cos(ang), math.sin(ang)
            t = 1.0 - c
            R = [
                t * ux * ux + c,      t * ux * uy - s * uz, t * ux * uz + s * uy, rng.uniform(-10, 10),
                t * ux * uy + s * uz, t * uy * uy + c,      t * uy * uz - s * ux, rng.uniform(-10, 10),
                t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c,      rng.uniform(-10, 10),
                0.0, 0.0, 0.0, 1.0,
            ]
            noisy = [round(v + (rng.uniform(-5e-4, 5e-4) if i % 4 != 3 and i < 12 else 0.0), 4) for i, v in enumerate(R)]
            ortho = gm.orthonormalize_rigid_4x4(noisy)
            cols = [(ortho[k], ortho[4 + k], ortho[8 + k]) for k in range(3)]
            with self.subTest(trial=trial):
                for col in cols:
                    self.assertAlmostEqual(sum(v * v for v in col), 1.0, places=9)
                self.assertAlmostEqual(sum(a * b for a, b in zip(cols[0], cols[1])), 0.0, places=9)
                self.assertAlmostEqual(sum(a * b for a, b in zip(cols[0], cols[2])), 0.0, places=9)
                self.assertAlmostEqual(sum(a * b for a, b in zip(cols[1], cols[2])), 0.0, places=9)
                self.assertAlmostEqual(_det3(ortho), 1.0, places=9)
                self.assertAlmostEqual(ortho[3], noisy[3], places=9)
                self.assertAlmostEqual(ortho[7], noisy[7], places=9)
                self.assertAlmostEqual(ortho[11], noisy[11], places=9)

    def test_orthonormalize_handles_degenerate_parallel_columns_and_zero_column(self):
        degen_parallel = [
            1.0, 1.0, 0.0, 0.5,
            0.0, 0.0, 0.0, 0.5,
            0.0, 0.0, 1.0, 0.5,
            0.0, 0.0, 0.0, 1.0,
        ]
        od = gm.orthonormalize_rigid_4x4(degen_parallel)
        self.assertAlmostEqual(_det3(od), 1.0, places=9)

        zero_c0 = [
            0.0, 0.0, 0.0, 1.2,
            0.0, 0.0, 0.0, 3.4,
            0.0, 0.0, 0.0, 5.6,
            0.0, 0.0, 0.0, 1.0,
        ]
        oz = gm.orthonormalize_rigid_4x4(zero_c0)
        self.assertEqual(oz[:3], [1.0, 0.0, 0.0])
        self.assertAlmostEqual(oz[3], 1.2, places=9)

    def test_orthonormalize_preserves_reflection_and_rejects_bad_length(self):
        refl = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1]
        self.assertAlmostEqual(_det3(gm.orthonormalize_rigid_4x4(refl)), -1.0, places=9)
        with self.assertRaises(ValueError):
            gm.orthonormalize_rigid_4x4([1, 0, 0])

    def test_matrix_pose_delta_exact_translation_and_rotation(self):
        c, s = math.cos(math.radians(2.0)), math.sin(math.radians(2.0))
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        moved = [c, -s, 0, 0.05, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        t_mm, r_deg = gm.matrix_pose_delta(ident, moved)
        self.assertAlmostEqual(t_mm, 0.5, places=4)
        self.assertAlmostEqual(r_deg, 2.0, places=4)

    def test_bboxes_overlap_boundaries(self):
        self.assertTrue(gm.bboxes_overlap((0, 0, 0, 1, 1, 1), (0.5, 0.5, 0.5, 2, 2, 2)))
        self.assertFalse(gm.bboxes_overlap((0, 0, 0, 1, 1, 1), (1.05, 0, 0, 2, 1, 1), pad=0.01))
        self.assertTrue(gm.bboxes_overlap((0, 0, 0, 1, 1, 1), (1.05, 0, 0, 2, 1, 1), pad=0.1))

    def test_is_cots_occ_walks_nested_assembly_ancestors(self):
        cots_parent = types.SimpleNamespace(
            isReferencedComponent=True,
            assemblyContext=None,
            component=types.SimpleNamespace(attributes=ff.FakeAttributes()),
        )
        nested_child = types.SimpleNamespace(
            isReferencedComponent=False,
            assemblyContext=cots_parent,
            component=types.SimpleNamespace(attributes=ff.FakeAttributes()),
        )
        local_fallback = types.SimpleNamespace(
            isReferencedComponent=False,
            assemblyContext=None,
            component=types.SimpleNamespace(attributes=ff.FakeAttributes({("senior_cad", "component_role"): "local_cots_fallback"})),
        )
        local_fallback_flag = types.SimpleNamespace(
            isReferencedComponent=False,
            assemblyContext=None,
            component=types.SimpleNamespace(attributes=ff.FakeAttributes({("senior_cad", "local_cots_fallback"): "1"})),
        )
        custom = types.SimpleNamespace(
            isReferencedComponent=False,
            assemblyContext=None,
            component=types.SimpleNamespace(attributes=ff.FakeAttributes()),
        )
        self.assertTrue(gm.is_cots_occ(cots_parent))
        self.assertTrue(gm.is_cots_occ(nested_child))
        self.assertTrue(gm.is_cots_occ(local_fallback))
        self.assertTrue(gm.is_cots_occ(local_fallback_flag))
        self.assertFalse(gm.is_cots_occ(custom))

    def test_suppress_and_restore_ui_glyphs_roundtrip(self):
        def _comp(cid, name, construction_on=False):
            return types.SimpleNamespace(
                id=cid,
                name=name,
                isJointsFolderLightBulbOn=True,
                isOriginFolderLightBulbOn=True,
                isConstructionFolderLightBulbOn=construction_on,
                isSketchFolderLightBulbOn=True,
            )

        root = _comp("c0", "Root", construction_on=False)
        sub = _comp("c1", "Upper Link", construction_on=False)
        des = types.SimpleNamespace(rootComponent=root, allComponents=ff.FakeCollection([root, sub]))

        saved = gm.suppress_ui_glyphs(des)
        self.assertFalse(root.isJointsFolderLightBulbOn)
        self.assertFalse(sub.isSketchFolderLightBulbOn)
        gm.restore_ui_glyphs(saved)
        self.assertTrue(root.isJointsFolderLightBulbOn)
        self.assertFalse(root.isConstructionFolderLightBulbOn)
        self.assertTrue(sub.isSketchFolderLightBulbOn)

        res = cad_sdk.set_clean_viewport_state(des)
        self.assertTrue(res["glyph_free"])
        self.assertEqual(res["hidden_count"], 6)

    def test_unified_clean_fingerprint_ignores_cots_and_hidden_ref_bodies(self):
        # Verify BOTH cad_parity record shape (`name`/`volume_mm3`) and audit_design record shape (`path`/`vol_mm3`)
        recs = [
            {"is_cots": False, "is_visible": True, "name": "Housing", "volume_mm3": 12000.0},
            {"is_cots": False, "is_visible": False, "name": "REF_Seed", "volume_mm3": 12000.0},
            {"is_cots": False, "is_visible": True, "path": "Motor Mount/KEEP_OUT_Zone", "vol_mm3": 5000.0},
            {"is_cots": False, "is_visible": True, "path": "Motor Mount/SRF_Patch", "vol_mm3": 200.0},
            {"is_cots": True, "is_visible": True, "name": "M3_Screw", "volume_mm3": 70.0},
        ]
        fp_full = gm.compute_clean_fingerprint_from_records("CleanDoc", "cid-1", 42, recs)
        fp_only_custom = gm.compute_clean_fingerprint_from_records("CleanDoc", "cid-1", 42, [recs[0]])
        self.assertEqual(fp_full, fp_only_custom)
        self.assertEqual(fp_full["custom_body_count"], 1)
        self.assertAlmostEqual(fp_full["custom_total_vol_mm3"], 12000.0, places=3)

    def test_is_standard_fastener_name_classifies_catalog_fasteners_and_excludes_hosts_and_non_fastener_cots(self):
        positives = [
            "Hexagon Socket Head Cap Screw DIN 912 - M3 x 0.5 x 6 Steel 4.6 Plain",
            "Hexagon Nut ISO 4032 - M4 x 0.7 Steel Plain",
            "Plain Washer ISO 7089 - 3 - 200 HV",
            "DIN 985 M5 Lock Nut",
            "DIN916 M3 Set Screw",
            "ISO 14581 M3 Flat Head",
            "ASME B18.3 1/4-20 SHCS",
            "M3_SHCS_12mm",
            "M4_BHCS",
            "M2.5_FHCS",
            "M3 Flange Nut",
            "M3_Flange_Bolt",
            "M4_Nyloc",
            "M3_Grub_Screw",
            "M4_Spring_Washer",
            "M5_Fender_Washer",
            "M3_Flat_Washer",
            "M3_Cap_Screw",
            "M3_Machine_Screw",
            "M6_Hex_Bolt",
            "Bolt1",
            "Screw2",
            "Nut1",
            "Washer3",
            "M3_SHCS1",
        ]
        for name in positives:
            with self.subTest(positive=name):
                self.assertTrue(gm.is_standard_fastener_name(name), f"Expected True for {name!r}")

        structural_exclusions = [
            "Bolt_Boss",
            "Motor_Flange",
            "Mounting_Flanges",
            "Captive_Nut_Trap",
            "M3_Nut_Pocket",
            "Washer_Seat",
            "Screw_Hole",
            "Bolt_Bore",
            "Motor_Bracket",
            "Bolt_Mount",
            "Screw_Plate",
            "Fastener_Housing",
            "Bolt_Cover",
            "Screw_Frame",
            "Bolt_Clamp",
            "Bolt_Spacer",
            "Screw_Collar",
            "Bolt_Shaft",
            "Z_Leadscrew",
            "Z_Lead_Screw",
            "Ball_Screw",
            "Thumbscrew",
            "Thumb_Screw",
            "Screw_Spindle",
            "Bolt_Adapter",
            "Screw_Knob",
            "Nozzle_Nut",
            "Barrel_Nut",
        ]
        for name in structural_exclusions:
            with self.subTest(structural=name):
                self.assertFalse(gm.is_standard_fastener_name(name), f"Expected False for structural {name!r}")

        non_fastener_cots_and_other = [
            "M3_Heat_Set_Insert",
            "Heat-Set Insert",
            "Brass_Insert",
            "608_Bearing",
            "Flanged_Bushing",
            "Dowel_Pin_3x12",
            "DIN_471_Retaining_Ring",
            "M3_Hex_Standoff",
            "N52_Magnet",
            "BLDC_Motor",
            "Chassis_Body",
            "Walnut",
            "Screwdriver",
            "M3x10",
            "",
            "   ",
        ]
        for name in non_fastener_cots_and_other:
            with self.subTest(non_fastener=name):
                self.assertFalse(gm.is_standard_fastener_name(name), f"Expected False for {name!r}")


if __name__ == "__main__":
    unittest.main()

"""Unit & golden-packet tests for `cad_blueprint.py`."""

from __future__ import annotations

import unittest

import _helpers
import fakes_fusion as ff

import cad_blueprint as cb


class TestCadBlueprint(unittest.TestCase):
    _XY_FRAME = {
        "origin_mm": [0.0, 0.0, 0.0],
        "u1": [1.0, 0.0, 0.0],
        "u2": [0.0, 1.0, 0.0],
        "primary_axis": [0.0, 0.0, 1.0],
    }

    def test_chain_edges_reorders_reversed_lines_arcs_and_circles(self):
        # D-shape (3 lines + 1 reversed semicircular arc) + 1 standalone full circle
        edges_3d = [
            {"t": "L", "s": [0.0, 10.0, 0.0], "e": [0.0, 0.0, 0.0]},
            # Reversed arc from (10,10) -> (10,0) around center (10,5)
            {"t": "A", "s": [10.0, 10.0, 0.0], "m": [15.0, 5.0, 0.0], "e": [10.0, 0.0, 0.0], "c": [10.0, 5.0, 0.0], "r": 5.0},
            {"t": "L", "s": [0.0, 0.0, 0.0], "e": [10.0, 0.0, 0.0]},
            {"t": "L", "s": [0.0, 10.0, 0.0], "e": [10.0, 10.0, 0.0]},  # reversed!
            {"t": "C", "c": [5.0, 5.0, 0.0], "r": 2.0},
        ]
        loops = cb.chain_edges_to_2d_loops(edges_3d, self._XY_FRAME)
        self.assertEqual(len(loops), 2)
        seg_counts = sorted(len(lp) for lp in loops)
        self.assertEqual(seg_counts, [1, 4])

    def test_chain_edges_handles_open_gap_without_infinite_loop(self):
        edges_with_gap = [
            {"t": "L", "s": [0.0, 0.0, 0.0], "e": [10.0, 0.0, 0.0]},
            {"t": "L", "s": [10.0, 0.0, 0.0], "e": [10.0, 10.0, 0.0]},
            # 2 mm gap breaks loop cleanly
            {"t": "L", "s": [12.0, 10.0, 0.0], "e": [0.0, 10.0, 0.0]},
        ]
        loops = cb.chain_edges_to_2d_loops(edges_with_gap, self._XY_FRAME, tol_mm=0.08)
        self.assertEqual(len(loops), 2)

    def test_group_coaxial_hole_stacks_joins_counterbore_thread_and_cots(self):
        cyls = [
            {"origin_mm": [30.0, 0.0, 30.0], "axis": [0, 1, 0], "dia_mm": 3.4, "depth_mm": 12.0},
            {"origin_mm": [30.02, 8.0, 29.99], "axis": [0, 1, 0], "dia_mm": 6.0, "depth_mm": 3.5},
        ]
        packet = ff.golden_forensic_packet()
        stacks = cb.group_coaxial_hole_stacks(
            cyls,
            frame={"origin_mm": [0, 0, 0], "u1": [1, 0, 0], "u2": [0, 0, 1], "primary_axis": [0, 1, 0]},
            threads=packet["threads"],
            cots_manifest=packet["cots_manifest"],
        )
        self.assertEqual(len(stacks), 1)
        st = stacks[0]
        self.assertAlmostEqual(st["thru_d_mm"], 3.4, places=2)
        self.assertAlmostEqual(st["cb_d_mm"], 6.0, places=2)
        self.assertEqual(st["thread"]["designation"], "M3x0.5")
        self.assertIn("M3x12_SHCS:1", st["mating_cots"])

    def test_join_part_interfaces_from_golden_packet(self):
        packet = ff.golden_forensic_packet()
        part_rec = packet["custom_bodies"][0]
        iface = cb.join_part_interfaces(part_rec, packet)
        self.assertEqual(len(iface["neighbor_clearances"]), 2)
        self.assertTrue(any(c["b"] == "MJ5208_Motor:1" for c in iface["neighbor_clearances"]))
        # Bottom Housing joins the Revolute joint (`occ_one`/`occ_two`) and M3 thread, NOT Motor Mount's interference
        iface_bh = cb.join_part_interfaces(packet["custom_bodies"][1], packet)
        self.assertEqual(len(iface_bh["kinematic_joints"]), 1)
        self.assertEqual(len(iface_bh["threads"]), 1)
        self.assertEqual(iface_bh["bucket1_hard_bugs"], [])
        # Motor Mount joins its bucket1_hard_bugs dict entry & coaxial stack without bleeding into Bottom Housing
        self.assertEqual(len(iface["bucket1_hard_bugs"]), 1)
        self.assertEqual(len(iface["coaxial_stacks"]), 1)
        # Unrelated part with empty component string must NOT falsely match every interface!
        iface_empty = cb.join_part_interfaces({"component": "", "full_path": "", "key": "Ghost/Body"}, packet)
        self.assertEqual(iface_empty["neighbor_clearances"], [])
        self.assertEqual(iface_empty["kinematic_joints"], [])

    def test_group_coaxial_hole_stacks_real_blueprint_keys_and_axial_gap_separation(self):
        # Uses exact `extract_part_blueprint()` keys (`o_mm`, `ax`, `d_mm`, `span`)!
        cyls = [
            {"o_mm": [10.0, 0.0, 20.0], "ax": [0.0, 1.0, 0.0], "d_mm": 3.4, "span": [0.0, 8.0]},
            {"o_mm": [10.0, 0.0, 20.0], "ax": [0.0, 1.0, 0.0], "d_mm": 6.0, "span": [8.0, 12.0]},
            # Coaxial along same line, but 40 mm away axially -> must form a SEPARATE stack!
            {"o_mm": [10.0, 0.0, 20.0], "ax": [0.0, 1.0, 0.0], "d_mm": 3.4, "span": [52.0, 60.0]},
        ]
        stacks = cb.group_coaxial_hole_stacks(cyls)
        self.assertEqual(len(stacks), 2)
        cb_stack = next(s for s in stacks if s["cb_d_mm"] is not None)
        self.assertAlmostEqual(cb_stack["thru_d_mm"], 3.4, places=2)
        self.assertAlmostEqual(cb_stack["cb_d_mm"], 6.0, places=2)
        self.assertEqual(cb_stack["axial_span_mm"], [0.0, 12.0])

    def test_attribute_xor_defects_to_blueprint_and_compact_digest(self):
        bp = {
            "part_name": "Motor Mount",
            "frame": self._XY_FRAME,
            "hole_stacks": [
                {"id": "H1", "origin_mm": [10.0, 5.0, 0.0], "axis": [0.0, 0.0, 1.0], "thru_d_mm": 3.4, "cb_d_mm": 6.0, "thread": {"designation": "M3x0.5"}},
            ],
            "planar_levels": [
                {"coord_mm": 0.0, "loops": [[["C", 10.0, 5.0, 1.7]]]},
                {"coord_mm": 12.0, "loops": [[["C", 10.0, 5.0, 3.0]]]},
            ],
        }
        # Defect displaced 10 mm along hole axis Z still attributes to H1 via perpendicular axis distance!
        enriched = cb.attribute_xor_defects_to_blueprint(
            [{"kind": "MISSING", "volume_mm3": 14.2, "center_mm": [10.1, 5.0, 10.0]}], bp
        )
        self.assertIn("blueprint_hint", enriched[0])
        self.assertIn("H1", enriched[0]["blueprint_hint"])
        self.assertIn("CB Ø6.0", enriched[0]["blueprint_hint"])

        digest = cb.build_compact_blueprint_digest(bp)
        self.assertEqual(len(digest["planar_levels"]), 2)
        self.assertEqual(len(digest["hole_stacks"]), 1)


if __name__ == "__main__":
    unittest.main()

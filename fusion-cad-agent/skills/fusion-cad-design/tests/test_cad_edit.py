"""Unit tests for `cad_edit.py` (causal stack-up graph, parameter planner, hole risks, timeline rollback, atomic edit)."""

from __future__ import annotations

import os
import types
import unittest
from unittest import mock

import _helpers
import fakes_fusion as ff

import audit_design
import cad_edit as ce
import cad_sdk


class TestCadEditPureEngines(unittest.TestCase):
    def test_parse_expression_user_params_skips_units_and_preserves_order(self):
        known = {"hs_t", "wall_t", "clr_slip"}
        self.assertEqual(ce.parse_expression_user_params("hs_t + wall_t * 2 + 1.5 mm", known), ["hs_t", "wall_t"])
        self.assertEqual(ce.parse_expression_user_params("-clr_slip", known), ["clr_slip"])
        self.assertEqual(ce.parse_expression_user_params("10 mm + 5 mm", known), [])

    def test_classify_neighbor_stack_relation_distinguishes_propagation_modes(self):
        target = [-30.0, -3.4, -30.0, 30.0, -0.6, 30.0]  # thickness along Y: [-3.4, -0.6]
        axis_y = (0.0, 1.0, 0.0)

        # +Y contacting neighbor anchored by AsBuiltJoint -> requires stack propagation!
        housing_plus = [-40.0, -0.6, -40.0, 40.0, 20.0, 40.0]
        r_ab = ce.classify_neighbor_stack_relation(
            target, housing_plus, axis_y, neighbor_name="Motor Mount:1", joint_kind="as_built"
        )
        self.assertEqual(r_ab["side"], "+axis")
        self.assertEqual(r_ab["contact_kind"], "contact")
        self.assertEqual(r_ab["propagation"], "as_built_joint_or_origin")
        self.assertTrue(r_ab["requires_stack_propagation"])

        # -Y contacting neighbor driven by same UserParameter -> auto-follows!
        plate_minus = [-30.0, -6.4, -30.0, 30.0, -3.4, 30.0]
        r_param = ce.classify_neighbor_stack_relation(
            target, plate_minus, axis_y, neighbor_name="Bottom Cover:1", shared_user_params=["hs_t"]
        )
        self.assertEqual(r_param["side"], "-axis")
        self.assertEqual(r_param["propagation"], "driven_by_same_param")
        self.assertTrue(r_param["auto_follows"])
        self.assertFalse(r_param["requires_stack_propagation"])

        # Neighbor driven by PL_DAT_* datum plane -> actionable co-edit target!
        r_dat = ce.classify_neighbor_stack_relation(
            target, plate_minus, axis_y, neighbor_name="Bottom Cover:1", neighbor_datum_params=["PL_DAT_Cover(d12=-3.4 mm)"]
        )
        self.assertEqual(r_dat["propagation"], "driven_by_datum_plane")
        self.assertTrue(r_dat["requires_stack_propagation"])

        # Grounded frame on +Y -> immovable wall!
        r_gnd = ce.classify_neighbor_stack_relation(
            target, housing_plus, axis_y, neighbor_name="Base Frame:1", neighbor_is_grounded=True
        )
        self.assertEqual(r_gnd["propagation"], "grounded_frame")
        self.assertTrue(r_gnd["requires_stack_propagation"])

        # Far neighbor (10 mm away) or laterally disjoint -> None
        self.assertIsNone(ce.classify_neighbor_stack_relation(target, [-30, 10, -30, 30, 20, 30], axis_y))
        self.assertIsNone(ce.classify_neighbor_stack_relation(target, [100, -3.4, 100, 120, -0.6, 120], axis_y))

    def test_detect_fixed_depth_hole_risks_thickening_and_thinning(self):
        holes = [
            {"feature_name": "H_Thru_Good", "extent_type": "ThroughAll", "depth_mm": None},
            {"feature_name": "H_Fixed_Thru", "extent_type": "DistanceExtentDefinition", "depth_mm": 3.0},
            {"feature_name": "H_Blind_Tap", "extent_type": "DistanceExtentDefinition", "depth_mm": 2.0},
        ]
        # Thickening 2.8 -> 4.0 mm turns H_Fixed_Thru blind!
        r_thick = ce.detect_fixed_depth_hole_risks(holes, 2.8, 4.0)
        self.assertEqual(len(r_thick), 1)
        self.assertEqual(r_thick[0]["feature"], "H_Fixed_Thru")
        self.assertEqual(r_thick[0]["kind"], "through_hole_becomes_blind")
        self.assertEqual(r_thick[0]["severity"], "FAIL")

        # Thinning 4.0 -> 2.1 mm breaks through H_Fixed_Thru (3.0 mm) AND leaves 0.1 mm floor under H_Blind_Tap (2.0 mm)!
        r_thin = ce.detect_fixed_depth_hole_risks(holes, 4.0, 2.1)
        self.assertEqual({r["feature"] for r in r_thin}, {"H_Fixed_Thru", "H_Blind_Tap"})
        self.assertTrue(all(r["kind"] == "blind_hole_breakthrough_risk" for r in r_thin))

    def test_plan_parameter_edit_preserves_fx_intent_and_guards_shared_params(self):
        # 1. Exclusive UserParameter -> update UserParameter directly
        p_excl = {"model_param": "d42", "expression": "hs_t", "value_mm": 2.8, "upstream_user_params": ["hs_t"], "other_dependents": []}
        plan1 = ce.plan_parameter_edit(p_excl, delta_mm=1.0, target_components=["Heat Spreader"])
        self.assertEqual(plan1["strategy"], "update_user_parameter")
        self.assertEqual(plan1["param_name"], "hs_t")
        self.assertEqual(plan1["new_expr"], "3.8 mm")

        # 2. Shared UserParameter driving unrelated component -> BLOCKED unless decouple_shared=True
        p_shared = {
            "model_param": "d42", "expression": "wall_t", "value_mm": 3.0,
            "upstream_user_params": ["wall_t"], "other_dependents": ["Top Housing"],
        }
        plan_blk = ce.plan_parameter_edit(p_shared, new_value_mm=4.0, target_components=["Heat Spreader"])
        self.assertEqual(plan_blk["strategy"], "BLOCKED_SHARED_USER_PARAM")
        self.assertEqual(plan_blk["other_dependents"], ["Top Housing"])

        plan_dec = ce.plan_parameter_edit(p_shared, new_value_mm=4.0, target_components=["Heat Spreader"], decouple_shared=True)
        self.assertEqual(plan_dec["strategy"], "decouple_model_parameter")
        self.assertEqual(plan_dec["param_name"], "d42")

        # 3. Compound formula -> warns instead of silently nuking symbolic expression
        p_form = {"model_param": "d43", "expression": "wall_t + 1.0 mm", "value_mm": 4.0, "upstream_user_params": ["wall_t"], "other_dependents": []}
        self.assertEqual(ce.plan_parameter_edit(p_form, new_value_mm=5.0)["strategy"], "COMPOUND_FORMULA_CONFIRM")

        # 4. Non-positive thickness -> rejected
        self.assertEqual(ce.plan_parameter_edit(p_excl, delta_mm=-5.0)["strategy"], "REJECTED_NON_POSITIVE")


class TestCadEditRuntimeVerbs(unittest.TestCase):
    def test_edit_at_timeline_node_expands_collapsed_group_and_restores_on_exception(self):
        sub0 = types.SimpleNamespace(name="SK_HS", index=2)
        sub1 = types.SimpleNamespace(name="EX_HS", index=3)
        grp = ff.FakeTimelineGroup("Heat Spreader", [sub0, sub1])
        grp.isCollapsed = True
        sub1.parentGroup = grp

        class _MarkerTimeline(ff.FakeTimeline):
            def __init__(self, items):
                super().__init__(items)
                self._marker = len(items)
                self.moved_to_end = False

            @property
            def markerPosition(self):
                return self._marker

            @markerPosition.setter
            def markerPosition(self, val):
                self._marker = int(val)

            def moveToEnd(self):
                self._marker = self.count
                self.moved_to_end = True

        tl = _MarkerTimeline([ff.FakeTimelineItem("Init"), grp])
        des = types.SimpleNamespace(timeline=tl)

        observed_inside = {}
        with self.assertRaises(RuntimeError):
            with ce.edit_at_timeline_node(des, sub1) as node:
                observed_inside["collapsed"] = grp.isCollapsed
                observed_inside["node"] = node.name
                raise RuntimeError("boom inside Tier-2 edit")

        self.assertFalse(observed_inside["collapsed"])
        self.assertEqual(observed_inside["node"], "EX_HS")
        self.assertTrue(tl.moved_to_end)
        self.assertTrue(grp.isCollapsed)  # restored even on exception!

    def test_apply_timeline_edit_tier1_bbox_delta_bloat_guard_and_atomic_rollback(self):
        # Set up fake UserParameter `hs_t` that dynamically changes HeatSpreader's bbox Y-min!
        hs_param = types.SimpleNamespace(name="hs_t", expression="2.8 mm", value=0.28)
        tl = ff.FakeTimeline([ff.FakeTimelineItem("SK_HS"), ff.FakeTimelineItem("EX_HS")])

        class _DynOcc:
            name = "Heat Spreader:1"
            isVisible = True
            isLightBulbOn = True
            component = types.SimpleNamespace(name="Heat Spreader")

            @property
            def boundingBox(self):
                # Anchored at Y = -0.6 mm (-0.06 cm); free face moves along -Y by hs_t!
                return ff.FakeBoundingBox3D((-3.0, -0.06 - hs_param.value, -3.0), (3.0, -0.06, 3.0))

        occ = _DynOcc()
        root = types.SimpleNamespace(occurrences=ff.FakeCollection([occ]), bRepBodies=ff.FakeCollection())

        def _modify_params(params, vals):
            for p, v in zip(params, vals):
                s = str(v).replace("VAL(", "").rstrip(")")
                p.expression = s
                p.value = float(s.split()[0]) / 10.0
            return True

        des = types.SimpleNamespace(
            rootComponent=root,
            timeline=tl,
            userParameters=ff.FakeCollection([hs_param]),
            allParameters=ff.FakeCollection([hs_param]),
            modifyParameters=_modify_params,
        )

        # 1. Happy path Tier-1 edit: 2.8 mm -> 3.8 mm, 0 timeline bloat, exact -1.0 mm on min Y & 0.0 mm on anchored max Y!
        with (
            ff.patch_adsk([ce, cad_sdk], ff.build_fake_adsk()),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=[]),
            mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}),
            mock.patch.object(audit_design, "find_unseated_hardware", return_value=[]),
        ):
            res = ce.apply_timeline_edit(
                des,
                param_updates={"hs_t": "3.8 mm"},
                target_components=["Heat Spreader"],
                expected_delta_timeline=0,
            )
        self.assertEqual(res["verdict"], "PASS")
        self.assertEqual(res["delta_timeline_count"], 0)
        self.assertAlmostEqual(res["param_changes"][0]["delta_mm"], 1.0, places=3)
        delta_hs = res["bbox_deltas_mm"]["Heat Spreader:1"]
        self.assertEqual(delta_hs["max_delta_mm"], [0.0, 0.0, 0.0])   # seated face anchored!
        self.assertEqual(delta_hs["min_delta_mm"], [0.0, -1.0, 0.0])  # free face grew by 1.0 mm!
        self.assertEqual(delta_hs["size_delta_mm"], [0.0, 1.0, 0.0])
        self.assertNotIn("before_mm", delta_hs)
        self.assertNotIn("after_mm", delta_hs)
        self.assertEqual(res["unchanged_occurrences_count"], 0)

        # 1b. Unchanged occurrences are omitted from bbox_deltas_mm & counted; include_before_after=True adds before/after
        static_occ1 = types.SimpleNamespace(
            name="Static Frame:1", isVisible=True, isLightBulbOn=True,
            component=types.SimpleNamespace(name="Static Frame"),
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 5)),
        )
        static_occ2 = types.SimpleNamespace(
            name="Static Cover:1", isVisible=True, isLightBulbOn=True,
            component=types.SimpleNamespace(name="Static Cover"),
            boundingBox=ff.FakeBoundingBox3D((5, 0, 0), (10, 5, 5)),
        )
        root.occurrences = ff.FakeCollection([occ, static_occ1, static_occ2])
        with (
            ff.patch_adsk([ce, cad_sdk], ff.build_fake_adsk()),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=[]),
            mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}),
            mock.patch.object(audit_design, "find_unseated_hardware", return_value=[]),
        ):
            res_delta = ce.apply_timeline_edit(
                des,
                param_updates={"hs_t": "4.2 mm"},
                expected_delta_timeline=0,
            )
            res_ba = ce.apply_timeline_edit(
                des,
                param_updates={"hs_t": "3.8 mm"},
                expected_delta_timeline=0,
                include_before_after=True,
            )
        self.assertEqual(list(res_delta["bbox_deltas_mm"].keys()), ["Heat Spreader:1"])
        self.assertEqual(res_delta["unchanged_occurrences_count"], 2)
        self.assertNotIn("before_mm", res_delta["bbox_deltas_mm"]["Heat Spreader:1"])
        self.assertIn("before_mm", res_ba["bbox_deltas_mm"]["Heat Spreader:1"])
        self.assertIn("after_mm", res_ba["bbox_deltas_mm"]["Heat Spreader:1"])
        self.assertEqual(res_ba["unchanged_occurrences_count"], 2)
        root.occurrences = ff.FakeCollection([occ])

        # 2. Atomic rollback when a Tier-1 edit breaks a downstream timeline feature!
        with (
            ff.patch_adsk([ce, cad_sdk], ff.build_fake_adsk()),
            mock.patch.object(
                cad_sdk, "unhealthy_timeline_items",
                side_effect=[[], [{"name": "FL_BadFillet", "msg": "Fillet failed"}]],
            ),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=[]),
            mock.patch.object(audit_design, "find_unseated_hardware", return_value=[]),
        ):
            res_rb = ce.apply_timeline_edit(
                des,
                param_updates={"hs_t": "25.0 mm"},
                target_components=["Heat Spreader"],
                atomic=True,
            )
        self.assertEqual(res_rb["verdict"], "FAIL")
        self.assertTrue(res_rb["rolled_back"])
        self.assertEqual(hs_param.expression, "3.8 mm")  # automatically restored!

        # 3. Timeline bloat guard trips if edit_fn secretly appends a feature when expected_delta_timeline=0!
        with (
            ff.patch_adsk([ce, cad_sdk], ff.build_fake_adsk()),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=[]),
            mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}),
            mock.patch.object(audit_design, "find_unseated_hardware", return_value=[]),
        ):
            res_bloat = ce.apply_timeline_edit(
                des,
                edit_fn=lambda d: tl.push_item("LazyPatchExtrude"),
                target_components=["Heat Spreader"],
                expected_delta_timeline=0,
            )
        self.assertEqual(res_bloat["verdict"], "FAIL")
        self.assertEqual(res_bloat["delta_timeline_count"], 1)
        self.assertTrue(any("TIMELINE_BLOAT_VIOLATION" in r for r in res_bloat["reasons"]))

    def test_inspect_edit_target_caps_verbose_lists_with_total_counts(self):
        # Build a component with 12 fillets, 8 fixed-depth holes, and 10 root datum planes; cap at max_items=5
        fillets = [
            types.SimpleNamespace(name=f"FL_{i}", isSuppressed=False, entityToken=f"tok-fl-{i}")
            for i in range(12)
        ]
        holes = [
            types.SimpleNamespace(
                name=f"H_{i}", isSuppressed=False, entityToken=f"tok-h-{i}",
                extentDefinition=types.SimpleNamespace(
                    objectType="adsk::fusion::DistanceExtentDefinition",
                    distance=types.SimpleNamespace(name=f"d_h_{i}", expression="5 mm", value=0.5),
                ),
                holeDiameter=types.SimpleNamespace(name=f"d_dia_{i}", expression="3.2 mm", value=0.32),
            )
            for i in range(8)
        ]
        feats = types.SimpleNamespace(
            baseFeatures=ff.FakeCollection(),
            extrudeFeatures=ff.FakeCollection(),
            holeFeatures=ff.FakeCollection(holes),
            filletFeatures=ff.FakeCollection(fillets),
            chamferFeatures=ff.FakeCollection(),
        )
        comp = types.SimpleNamespace(
            id="comp-hs", name="Heat Spreader", features=feats,
            bRepBodies=ff.FakeCollection(), sketches=ff.FakeCollection(),
            constructionPlanes=ff.FakeCollection(), attributes=ff.FakeAttributes(),
        )
        occ = types.SimpleNamespace(
            name="Heat Spreader:1", entityToken="occ-hs", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, component=comp, transform2=None,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (3, 0.3, 3)),
            bRepBodies=ff.FakeCollection(), childOccurrences=ff.FakeCollection(),
        )
        root_planes = [
            types.SimpleNamespace(
                name=f"PL_DAT_{i}",
                definition=types.SimpleNamespace(offset=types.SimpleNamespace(name=f"d_pl_{i}", expression=f"{i} mm")),
            )
            for i in range(10)
        ]
        root = types.SimpleNamespace(
            id="comp-root", name="Root",
            occurrences=ff.FakeCollection([occ]), allOccurrences=ff.FakeCollection([occ]),
            bRepBodies=ff.FakeCollection(), sketches=ff.FakeCollection(),
            constructionPlanes=ff.FakeCollection(root_planes),
            asBuiltJoints=ff.FakeCollection(), joints=ff.FakeCollection(),
        )
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="TestDoc", creationId="cid-edit"),
            designType=1,
            rootComponent=root,
            allComponents=ff.FakeCollection([root, comp]),
            userParameters=ff.FakeCollection(),
            allParameters=ff.FakeCollection(),
            timeline=ff.FakeTimeline(),
        )
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=1)
        fake_adsk.core.Application.get = lambda: types.SimpleNamespace(measureManager=None)
        with ff.patch_adsk([ce], fake_adsk):
            info = ce.inspect_edit_target(des, "Heat Spreader", max_items=5)
        self.assertTrue(info["truncated"])
        self.assertEqual(len(info["features"]), 5)
        self.assertEqual(info["features_total_count"], 28)  # 8*2 hole params + 12 fillets
        self.assertEqual(len(info["fixed_depth_holes"]), 5)
        self.assertEqual(info["fixed_depth_holes_total_count"], 8)
        self.assertEqual(len(info["root_datum_planes"]), 5)
        self.assertEqual(info["root_datum_planes_total_count"], 10)

    def test_collapsed_group_internal_validation_error_on_index_is_handled_safely(self):
        """Regression from live Fusion test: collapsed TimelineGroup children throw RuntimeError on `.index`."""
        import _geom_math as gm

        class _CollapsedChild:
            name = "EX_InsideCollapsed"
            entity = types.SimpleNamespace(entityToken="tok-sub-1")
            healthState = 0

            @property
            def index(self):
                raise RuntimeError("2 : InternalValidationError : res >= 0")

        grp = ff.FakeTimelineGroup("Leg Link", [_CollapsedChild()])
        grp.isCollapsed = True
        tl = ff.FakeTimeline([grp])

        leaves = gm.iter_timeline_leaves(tl)
        self.assertEqual(len(leaves), 1)
        self.assertIs(leaves[0][1], grp)

        sdk_leaves = list(cad_sdk.iter_timeline_leaves(tl))
        self.assertEqual(len(sdk_leaves), 1)
        self.assertIsInstance(sdk_leaves[0][0], str)
        self.assertEqual(sdk_leaves[0][1].name, "EX_InsideCollapsed")
        self.assertIsNone(ce._safe_tl_index(leaves[0][0]))

    def test_four_skills_have_mutually_exclusive_routing_descriptions(self):
        skills_root = os.path.abspath(os.path.join(_helpers.SKILL_DIR, ".."))
        expected = {
            "fusion-cad-design": ("Do NOT use", "fusion-cad-edit"),
            "fusion-cad-edit": ("Do NOT use", "fusion-cad-design"),
            "fusion-cad-cleanup": ("Do NOT use", "fusion-cad-edit"),
            "fusion-cad-review": ("Do NOT use", "fusion-cad-edit"),
        }
        for sname, must_contain in expected.items():
            spath = os.path.join(skills_root, sname, "SKILL.md")
            self.assertTrue(os.path.exists(spath), f"Missing skill file: {spath}")
            with open(spath, encoding="utf-8") as fh:
                head = fh.read(900)
            for tok in must_contain:
                self.assertIn(tok, head, f"{sname}/SKILL.md frontmatter missing routing boundary token {tok!r}")

    def test_inspect_edit_target_ot_timeline_map_single_comp_pass_and_lateral_aabb_pruning(self):
        """Item 11: O(T) timeline token map, merged allComponents walk, lateral AABB pre-prune & early contact break."""
        class _CountingColl(ff.FakeCollection):
            def __init__(self, items):
                super().__init__(items)
                self.item_reads = 0

            def item(self, i):
                self.item_reads += 1
                return super().item(i)

        class _CountingTimeline(ff.FakeTimeline):
            def __init__(self, items):
                super().__init__(items)
                self.item_reads = 0

            def item(self, i):
                self.item_reads += 1
                return super().item(i)

        fillets = [
            types.SimpleNamespace(name=f"FL_{i}", isSuppressed=False, entityToken=f"tok-fl-{i}")
            for i in range(6)
        ]
        tl_items = [
            ff.FakeTimelineItem(f"FL_{i}", entity=types.SimpleNamespace(entityToken=f"tok-fl-{i}"))
            for i in range(6)
        ] + [ff.FakeTimelineItem(f"Other_{k}", entity=types.SimpleNamespace(entityToken=f"tok-o-{k}")) for k in range(4)]
        tl = _CountingTimeline(tl_items)

        feats = types.SimpleNamespace(
            baseFeatures=ff.FakeCollection(),
            extrudeFeatures=ff.FakeCollection(),
            holeFeatures=ff.FakeCollection(),
            filletFeatures=ff.FakeCollection(fillets),
            chamferFeatures=ff.FakeCollection(),
        )
        t_body = types.SimpleNamespace(
            name="TB", isSolid=True, isVisible=True,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (4, 0.3, 4)),
        )
        comp_t = types.SimpleNamespace(
            id="comp-t", name="Plate", features=feats,
            bRepBodies=ff.FakeCollection([t_body]), sketches=ff.FakeCollection(),
            constructionPlanes=ff.FakeCollection(), attributes=ff.FakeAttributes(),
        )
        occ_t = types.SimpleNamespace(
            name="Plate:1", entityToken="occ-t", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, component=comp_t, transform2=None,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (4, 0.3, 4)),
            bRepBodies=ff.FakeCollection([t_body]), childOccurrences=ff.FakeCollection(),
        )

        # Neighbor 1: laterally disjoint along X (x in [4.1, 6.0], within 3D pad 0.25 cm = 2.5 mm, but >0.5 mm lateral pad!)
        nb1_body = types.SimpleNamespace(
            name="NB1_B", isSolid=True, isVisible=True,
            boundingBox=ff.FakeBoundingBox3D((4.1, 0.0, 0.0), (6.0, 0.3, 4.0)),
        )
        comp_nb1 = types.SimpleNamespace(
            id="comp-nb1", name="SideWall", sketches=ff.FakeCollection(),
            constructionPlanes=ff.FakeCollection(), attributes=ff.FakeAttributes(),
        )
        occ_nb1 = types.SimpleNamespace(
            name="SideWall:1", entityToken="occ-nb1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, isGrounded=False, component=comp_nb1,
            boundingBox=ff.FakeBoundingBox3D((4.1, 0.0, 0.0), (6.0, 0.3, 4.0)),
            bRepBodies=ff.FakeCollection([nb1_body]), childOccurrences=ff.FakeCollection(),
        )

        # Neighbor 2: laterally overlapping on +Y with 2 bodies — first confirms contact (<= 0.001 cm), second must be skipped!
        nb2_b1 = types.SimpleNamespace(
            name="NB2_B1", isSolid=True, isVisible=True,
            boundingBox=ff.FakeBoundingBox3D((0.5, 0.3, 0.5), (3.5, 1.0, 3.5)),
        )
        nb2_b2 = types.SimpleNamespace(
            name="NB2_B2", isSolid=True, isVisible=True,
            boundingBox=ff.FakeBoundingBox3D((0.5, 0.3, 0.5), (3.5, 1.0, 3.5)),
        )
        comp_nb2 = types.SimpleNamespace(
            id="comp-nb2", name="TopCap", sketches=ff.FakeCollection(),
            constructionPlanes=ff.FakeCollection(), attributes=ff.FakeAttributes(),
        )
        occ_nb2 = types.SimpleNamespace(
            name="TopCap:1", entityToken="occ-nb2", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False, isGrounded=False, component=comp_nb2,
            boundingBox=ff.FakeBoundingBox3D((0.5, 0.3, 0.5), (3.5, 1.0, 3.5)),
            bRepBodies=ff.FakeCollection([nb2_b1, nb2_b2]), childOccurrences=ff.FakeCollection(),
        )

        root = types.SimpleNamespace(
            id="comp-root", name="Root",
            occurrences=ff.FakeCollection([occ_t, occ_nb1, occ_nb2]),
            allOccurrences=ff.FakeCollection([occ_t, occ_nb1, occ_nb2]),
            bRepBodies=ff.FakeCollection(), sketches=ff.FakeCollection(),
            constructionPlanes=ff.FakeCollection(),
            asBuiltJoints=ff.FakeCollection(), joints=ff.FakeCollection(),
        )
        all_comps = _CountingColl([root, comp_t, comp_nb1, comp_nb2])
        des = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="TestDoc", creationId="cid-fast"),
            designType=1,
            rootComponent=root,
            allComponents=all_comps,
            userParameters=ff.FakeCollection(),
            allParameters=ff.FakeCollection(),
            timeline=tl,
        )

        measured_pairs = []

        def _measure_min(tb, ob):
            measured_pairs.append((tb.name, ob.name))
            return types.SimpleNamespace(value=0.0)  # exact contact

        fake_adsk = ff.build_fake_adsk()
        fake_adsk.fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=1)
        fake_adsk.core.Application.get = lambda: types.SimpleNamespace(
            measureManager=types.SimpleNamespace(measureMinimumDistance=_measure_min)
        )
        with ff.patch_adsk([ce], fake_adsk):
            info = ce.inspect_edit_target(des, "Plate", axis=(0, 1, 0), contact_pad_mm=2.0)

        # Strictly O(T) timeline scan (10 reads, NOT 6*10 = 60!)
        self.assertEqual(tl.item_reads, tl.count)
        # Merged single `allComponents` pass (4 reads, NOT 8!)
        self.assertEqual(all_comps.item_reads, all_comps.count)
        # SideWall pruned by lateral AABB BEFORE measureMinimumDistance; TopCap breaks on first contacting body!
        self.assertEqual(measured_pairs, [("TB", "NB2_B1")])
        self.assertEqual(len(info["stack_analysis"][0]["+axis"]), 1)
        self.assertEqual(info["stack_analysis"][0]["+axis"][0]["neighbor"], "TopCap:1")

    def test_apply_timeline_edit_zero_hw_short_circuit_refresh_ui_default_and_capture_sheet(self):
        """Items 8, 9, 17: zero-hardware short-circuit, `refresh_ui=False` default, and `capture_sheet_path` on PASS."""
        hs_param = types.SimpleNamespace(name="hs_t", expression="2.0 mm", value=0.20)
        tl = ff.FakeTimeline([ff.FakeTimelineItem("SK_HS"), ff.FakeTimelineItem("EX_HS")])

        class _Body:
            name = "HS_Body"
            isSolid = True
            isVisible = True

            @property
            def boundingBox(self):
                return ff.FakeBoundingBox3D((-2.0, -hs_param.value, -2.0), (2.0, 0.0, 2.0))

        body = _Body()
        occ = types.SimpleNamespace(
            name="Heat Spreader:1", isVisible=True, isLightBulbOn=True,
            isReferencedComponent=False,
            component=types.SimpleNamespace(name="Heat Spreader", attributes=ff.FakeAttributes()),
            bRepBodies=ff.FakeCollection([body]),
            childOccurrences=ff.FakeCollection(),
            boundingBox=ff.FakeBoundingBox3D((-2.0, -0.2, -2.0), (2.0, 0.0, 2.0)),
        )
        root = types.SimpleNamespace(
            name="Root",
            occurrences=ff.FakeCollection([occ]),
            bRepBodies=ff.FakeCollection(),
        )

        def _modify_params(params, vals):
            for p, v in zip(params, vals):
                s = str(v).replace("VAL(", "").rstrip(")")
                p.expression = s
                p.value = float(s.split()[0]) / 10.0
            return True

        des = types.SimpleNamespace(
            rootComponent=root,
            timeline=tl,
            userParameters=ff.FakeCollection([hs_param]),
            allParameters=ff.FakeCollection([hs_param]),
            modifyParameters=_modify_params,
        )

        do_events_count = [0]
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.doEvents = lambda: do_events_count.__setitem__(0, do_events_count[0] + 1)

        custom_only_recs = [
            {
                "body": body, "top": "Heat Spreader:1", "comp": "Heat Spreader",
                "path": "Heat Spreader:1/HS_Body",
                "bbox": (-2.0, -0.3, -2.0, 2.0, 0.0, 2.0),
                "vol_mm3": 4800.0, "is_hw_leaf": False, "is_custom": True,
            }
        ]

        # 1. Default `refresh_ui=False`, zero-hardware short-circuit, and `capture_contact_sheet` on PASS
        with (
            ff.patch_adsk([ce, cad_sdk], fake_adsk),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=custom_only_recs),
            mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}),
            mock.patch.object(audit_design, "find_unseated_hardware") as mock_unseated,
            mock.patch.object(cad_sdk, "capture_contact_sheet", return_value="/tmp/edit_sheet.jpg") as mock_contact,
            mock.patch.object(cad_sdk, "capture_composite_sheet", return_value="/tmp/edit_comp.jpg") as mock_comp,
        ):
            res = ce.apply_timeline_edit(
                des,
                param_updates={"hs_t": "3.0 mm"},
                target_components=["Heat Spreader"],
                capture_sheet_path="/tmp/edit_sheet.jpg",
            )
            self.assertEqual(res["verdict"], "PASS")
            self.assertEqual(do_events_count[0], 0)  # default refresh_ui=False!
            self.assertEqual(mock_unseated.call_count, 0)  # zero-hardware short-circuit!
            mock_contact.assert_called_once_with("/tmp/edit_sheet.jpg", up_axis=(0.0, 1.0, 0.0))
            mock_comp.assert_not_called()
            self.assertEqual(res["sheet_path"], "/tmp/edit_sheet.jpg")

        # 2. `refresh_ui=True` calls `doEvents()` at most ONCE even with param_updates + edit_fn,
        #    and `section_plane` triggers `capture_composite_sheet`
        do_events_count[0] = 0
        sec_plane = object()
        with (
            ff.patch_adsk([ce, cad_sdk], fake_adsk),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=custom_only_recs),
            mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}),
            mock.patch.object(cad_sdk, "capture_composite_sheet", return_value="/tmp/edit_comp.jpg") as mock_comp,
        ):
            res2 = ce.apply_timeline_edit(
                des,
                param_updates={"hs_t": "3.5 mm"},
                edit_fn=lambda d: "ok",
                target_components=["Heat Spreader"],
                refresh_ui=True,
                capture_sheet_path="/tmp/edit_comp.jpg",
                section_plane=sec_plane,
                up_axis=(0.0, 0.0, 1.0),
            )
            self.assertEqual(res2["verdict"], "PASS")
            self.assertEqual(do_events_count[0], 1)  # at most ONE doEvents at end!
            mock_comp.assert_called_once_with(
                des, "/tmp/edit_comp.jpg", up_axis=(0.0, 0.0, 1.0), section_plane=sec_plane
            )
            self.assertEqual(res2["sheet_path"], "/tmp/edit_comp.jpg")

        # 3. On FAIL (timeline bloat), `capture_sheet_path` is NOT invoked!
        with (
            ff.patch_adsk([ce, cad_sdk], fake_adsk),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=custom_only_recs),
            mock.patch.object(audit_design, "check_interferences", return_value={"interferences": [], "fastener_crash_interferences": []}),
            mock.patch.object(cad_sdk, "capture_contact_sheet") as mock_contact_fail,
        ):
            res_fail = ce.apply_timeline_edit(
                des,
                edit_fn=lambda d: tl.push_item("Bloat"),
                target_components=["Heat Spreader"],
                expected_delta_timeline=0,
                capture_sheet_path="/tmp/should_not_capture.jpg",
            )
            self.assertEqual(res_fail["verdict"], "FAIL")
            mock_contact_fail.assert_not_called()
            self.assertNotIn("sheet_path", res_fail)

    def test_edit_timeline_nodes_sorts_ascending_single_rollback_and_single_move_to_end_on_error(self):
        """Item 18: `edit_timeline_nodes` sorts ascending, rolls back ONCE, advances forward, and calls `moveToEnd()` once even on error."""
        marker_moves = []
        move_to_end_calls = [0]

        class _Node:
            def __init__(self, name, idx):
                self.name = name
                self.index = idx

            def rollTo(self, before):
                marker_moves.append(("rollTo", self.index))
                tl._marker = self.index + 1

        n0 = _Node("N0", 0)
        n1 = _Node("N1_InGroup", 1)
        n2 = _Node("N2", 2)
        n3 = _Node("N3", 3)
        n4 = _Node("N4", 4)
        n5 = _Node("N5", 5)

        grp = ff.FakeTimelineGroup("PartGroup", [n1])
        grp.isCollapsed = True

        class _TrackedTimeline(ff.FakeTimeline):
            def __init__(self, items):
                super().__init__(items)
                self._marker = 6

            @property
            def count(self):
                return 6

            @property
            def markerPosition(self):
                return self._marker

            @markerPosition.setter
            def markerPosition(self, val):
                marker_moves.append(("set_marker", int(val)))
                self._marker = int(val)

            def moveToEnd(self):
                move_to_end_calls[0] += 1
                self._marker = self.count

        tl = _TrackedTimeline([n0, grp, n2, n3, n4, n5])
        des = types.SimpleNamespace(timeline=tl)

        seen_calls = []

        def _fn5(d):
            seen_calls.append((5, grp.isCollapsed))
            return "five"

        def _fn1(d, node):
            seen_calls.append((1, grp.isCollapsed, node.name))
            return "one"

        def _fn3(d):
            seen_calls.append((3, grp.isCollapsed))
            raise ValueError("node 3 edit failed")

        # Unsorted input: 5, 1, 3 (mixed tuples & dict)
        out = ce.edit_timeline_nodes(
            des,
            [
                (5, _fn5),
                (1, _fn1),
                {"index": 3, "fn": _fn3, "label": "mid_node"},
            ],
        )

        # Executed strictly in ascending timeline order [1, 3, 5]
        self.assertEqual(out["order"], [1, 3, 5])
        self.assertEqual([c[0] for c in seen_calls], [1, 3, 5])
        self.assertEqual(seen_calls[0], (1, False, "N1_InGroup"))  # collapsed group expanded during edit!
        # Single rollback to 1, then strictly ascending forward steps (1 -> 3 -> 5)
        self.assertEqual(marker_moves, [("rollTo", 1), ("rollTo", 3), ("rollTo", 5)])
        # Exactly ONE moveToEnd() at the end even though node 3 raised ValueError!
        self.assertEqual(move_to_end_calls[0], 1)
        self.assertEqual(tl.markerPosition, 6)
        self.assertTrue(grp.isCollapsed)  # re-collapsed in finally!
        self.assertFalse(out["ok"])
        self.assertEqual(len(out["errors"]), 1)
        self.assertEqual(out["errors"][0]["index"], 3)
        self.assertEqual(out["errors"][0]["label"], "mid_node")
        self.assertEqual(out["results"][0]["result"], "one")
        self.assertEqual(out["results"][2]["result"], "five")

    def test_apply_timeline_edit_delta_hygiene_ignores_preexisting_and_rolls_back_regression(self):
        """Wave-2 C5: surgical edit on legacy dirty doc passes when no new hygiene regression; fails & rolls back on new regression."""
        tl = ff.FakeTimeline()
        tl.push_item("Base")
        root = types.SimpleNamespace(occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([]))
        des = types.SimpleNamespace(rootComponent=root, timeline=tl, userParameters=ff.FakeCollection([]))

        dirty_before = {
            "verdict": "FAIL",
            "expanded_groups": [{"name": "LegacyGrp"}],
            "global_unhealthy": [], "ungrouped_items": [], "coplanar_duplicate_cuts": [],
            "extruded_fastener_holes": [], "duplicate_construction_planes": [],
            "high_plane_ratio_components": [], "mirror_duplicate_features": [],
            "aux_cutter_combines": [], "feature_budget_exceeded": [],
            "reasons": ["1 expanded TimelineGroup"],
        }
        # 1. No new hygiene regression -> PASS
        with mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]), \
             mock.patch.object(audit_design, "audit_timeline_hygiene", side_effect=[dirty_before, dirty_before]):
            res_ok = ce.apply_timeline_edit(
                des,
                edit_fn=lambda d: tl.push_item("GoodFillet"),
                expected_delta_timeline=1,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_ok["verdict"], "PASS", res_ok.get("reasons"))

        # 2. New extruded fastener hole introduced -> FAIL + atomic rollback
        dirty_after = dict(dirty_before, extruded_fastener_holes=[{"component": "P", "feature": "CUT_M3"}])
        tl_count_pre = tl.count
        with mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]), \
             mock.patch.object(audit_design, "audit_timeline_hygiene", side_effect=[dirty_before, dirty_after]):
            res_bad = ce.apply_timeline_edit(
                des,
                edit_fn=lambda d: tl.push_item("CUT_M3"),
                expected_delta_timeline=1,
                atomic=True,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_bad["verdict"], "FAIL")
        self.assertTrue(res_bad["rolled_back"])
        self.assertEqual(tl.count, tl_count_pre)

    def test_w0_3_tier1_rollback_on_interference_tier2_honest_and_tier3_mid_timeline_rollback(self):
        # 1. Tier-1 parameter edit fails on new interference -> MUST roll back parameter!
        p_t = types.SimpleNamespace(name="wall_t", expression="3 mm", value=0.3, unit="mm")
        p_cnt = types.SimpleNamespace(name="tooth_n", expression="12", value=12.0, unit="")
        tl = ff.FakeTimeline([ff.FakeTimelineItem("Base")])
        root = types.SimpleNamespace(occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([]))

        def _mod(params, vals):
            for p, v in zip(params, vals):
                s = str(v).replace("VAL(", "").rstrip(")")
                p.expression = s
                num = float(s.split()[0])
                p.value = num / 10.0 if p.unit == "mm" else num
            return True

        des = types.SimpleNamespace(
            rootComponent=root,
            timeline=tl,
            userParameters=ff.FakeCollection([p_t, p_cnt]),
            allParameters=ff.FakeCollection([p_t, p_cnt]),
            modifyParameters=_mod,
        )
        with (
            ff.patch_adsk([ce, cad_sdk], ff.build_fake_adsk()),
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "_collect_all_solids", return_value=[{"top": "A:1", "comp": "A", "bbox": [0, 0, 0, 1, 1, 1], "is_custom": True}]),
            mock.patch.object(
                audit_design, "check_interferences",
                side_effect=[
                    {"interferences": [], "fastener_crash_interferences": []},
                    {"interferences": [{"body1": "A", "body2": "B", "volume_mm3": 12.0}], "fastener_crash_interferences": []},
                ],
            ),
        ):
            res_t1 = ce.apply_timeline_edit(
                des,
                param_updates={"wall_t": "8 mm", "tooth_n": "16"},
                atomic=True,
                check_unseated_hardware=False,
            )
        self.assertEqual(res_t1["verdict"], "FAIL")
        self.assertTrue(res_t1["rolled_back"])
        self.assertEqual(p_t.expression, "3 mm")
        self.assertEqual(p_cnt.expression, "12")
        # Also verify unitless param_mm didn't scale 12 -> 120
        cnt_chg = next(c for c in res_t1["param_changes"] if c["name"] == "tooth_n")
        self.assertAlmostEqual(cnt_chg["old_mm"], 12.0, places=3)
        self.assertAlmostEqual(cnt_chg["new_mm"], 16.0, places=3)

        # 2. Tier-2 in-place edit_fn with delta_tl=0 that fails -> rolled_back MUST be False (honest!)
        with (
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(cad_sdk, "load_brief", return_value=None),
            mock.patch.object(audit_design, "audit_timeline_hygiene", side_effect=[
                {"verdict": "PASS", "unused_master_datums": []},
                {"verdict": "FAIL", "unused_master_datums": [{"name": "PL_Orphan"}]},
            ]),
        ):
            res_t2 = ce.apply_timeline_edit(
                des,
                edit_fn=lambda d: "mutated_in_place",
                expected_delta_timeline=0,
                atomic=True,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_t2["verdict"], "FAIL")
        self.assertFalse(res_t2["rolled_back"])
        self.assertTrue(any("unused_master_datums" in r for r in res_t2["reasons"]))

        # 3. Tier-3 mid-timeline insertion rollback removes the inserted mid-item by entityToken!
        deleted_tokens = []

        class _TokItem:
            def __init__(self, name, tok, parent_list):
                self.name = name
                self.entity = types.SimpleNamespace(
                    entityToken=tok,
                    deleteMe=lambda: (deleted_tokens.append(tok), parent_list.remove(self)),
                )

        items = []
        items.append(_TokItem("Init", "tok-0", items))
        items.append(_TokItem("End", "tok-2", items))
        tl_mid = ff.FakeTimeline(items)
        des_mid = types.SimpleNamespace(rootComponent=root, timeline=tl_mid, userParameters=ff.FakeCollection([]))

        def _insert_mid(d):
            d.timeline._items.insert(1, _TokItem("MidInsert", "tok-mid", d.timeline._items))

        with (
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(audit_design, "audit_timeline_hygiene", return_value={"verdict": "PASS"}),
        ):
            res_t3 = ce.apply_timeline_edit(
                des_mid,
                edit_fn=_insert_mid,
                expected_delta_timeline=0,
                atomic=True,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_t3["verdict"], "FAIL")
        self.assertTrue(res_t3["rolled_back"])
        self.assertEqual(deleted_tokens, ["tok-mid"])
        self.assertEqual([it.name for it in tl_mid._items], ["Init", "End"])

    def test_w0_3_collapsed_group_token_rollback_and_unresolved_raises_value_error(self):
        class _CollapsedSub:
            def __init__(self, name, tok, grp_ref, idx_val):
                self.name = name
                self.entity = types.SimpleNamespace(entityToken=tok)
                self._grp = grp_ref
                self._idx = idx_val
                self.rolled = []

            @property
            def index(self):
                if self._grp.isCollapsed:
                    raise RuntimeError("2 : InternalValidationError : res >= 0")
                return self._idx

            def rollTo(self, before):
                self.rolled.append(bool(before))

        grp = ff.FakeTimelineGroup("Part A", [])
        grp.isCollapsed = True
        sub = _CollapsedSub("EX_Inside", "tok-inside-1", grp, 4)
        grp._items.append(sub)
        tl = ff.FakeTimeline([ff.FakeTimelineItem("Init"), grp])
        tl.markerPosition = 2
        des = types.SimpleNamespace(timeline=tl)

        # Rollback by entityToken works even when group is collapsed & restores collapse state
        with ce.edit_at_timeline_node(des, "tok-inside-1", roll_before=True) as node:
            self.assertIs(node, sub)
            self.assertFalse(grp.isCollapsed)
        self.assertEqual(sub.rolled, [True])
        self.assertTrue(grp.isCollapsed)

        # Unresolved index or token raises ValueError instead of silently mutating at wrong marker
        with self.assertRaises(ValueError):
            with ce.edit_at_timeline_node(des, 999):
                pass
        with self.assertRaises(ValueError):
            with ce.edit_at_timeline_node(des, "tok-does-not-exist"):
                pass
        with self.assertRaises(ValueError):
            ce.edit_timeline_nodes(des, [(999, lambda d: None, "missing")])

    def test_p0_5_mid_timeline_rollback_never_tail_trims_uses_delete_object_and_reports_honestly(self):
        """P0-5: Mid-timeline rollback checks deleteMe() return, falls back to leaf.deleteObject(), never tail-truncates pre-existing features."""
        root = types.SimpleNamespace(occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([]))

        # 1. Untokened mid-timeline insert where ent.deleteMe() returns False -> leaf.deleteObject() deletes it, tail preserved!
        deleted_via = []

        class _MidLeafDeleteObject:
            def __init__(self, name, parent_list, *, ent_returns_false=True, allow_leaf_delete=True):
                self.name = name
                self._parent = parent_list
                self._allow_leaf = allow_leaf_delete
                self.entity = types.SimpleNamespace(
                    deleteMe=(lambda: False) if ent_returns_false else (lambda: (deleted_via.append(("ent", name)), parent_list.remove(self), True)[-1]),
                )

            def deleteObject(self):
                if not self._allow_leaf:
                    return False
                deleted_via.append(("deleteObject", self.name))
                self._parent.remove(self)
                return True

        items_1 = []
        items_1.append(ff.FakeTimelineItem("Init"))
        items_1.append(ff.FakeTimelineItem("Tail_PreExisting"))
        tl_1 = ff.FakeTimeline(items_1)
        des_1 = types.SimpleNamespace(rootComponent=root, timeline=tl_1, userParameters=ff.FakeCollection([]))

        with (
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(audit_design, "audit_timeline_hygiene", return_value={"verdict": "PASS"}),
        ):
            res_1 = ce.apply_timeline_edit(
                des_1,
                edit_fn=lambda d: d.timeline._items.insert(1, _MidLeafDeleteObject("UntokMid", d.timeline._items, ent_returns_false=True, allow_leaf_delete=True)),
                expected_delta_timeline=0,
                atomic=True,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_1["verdict"], "FAIL")
        self.assertTrue(res_1["rolled_back"])
        self.assertEqual(deleted_via, [("deleteObject", "UntokMid")])
        self.assertEqual([it.name for it in tl_1._items], ["Init", "Tail_PreExisting"])

        # 2. Undeletable mid-timeline insert -> MUST NOT tail-truncate Tail_PreExisting; reports rolled_back=False honestly!
        items_2 = []
        items_2.append(ff.FakeTimelineItem("Init"))
        items_2.append(ff.FakeTimelineItem("Tail_PreExisting"))
        tl_2 = ff.FakeTimeline(items_2)
        des_2 = types.SimpleNamespace(rootComponent=root, timeline=tl_2, userParameters=ff.FakeCollection([]))

        with (
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(audit_design, "audit_timeline_hygiene", return_value={"verdict": "PASS"}),
        ):
            res_2 = ce.apply_timeline_edit(
                des_2,
                edit_fn=lambda d: d.timeline._items.insert(1, _MidLeafDeleteObject("StuckMid", d.timeline._items, ent_returns_false=True, allow_leaf_delete=False)),
                expected_delta_timeline=0,
                atomic=True,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_2["verdict"], "FAIL")
        self.assertFalse(res_2["rolled_back"])
        # Pre-existing tail item MUST NOT have been deleted by tail truncation!
        self.assertIn("Tail_PreExisting", [it.name for it in tl_2._items])
        self.assertEqual([it.name for it in tl_2._items], ["Init", "StuckMid", "Tail_PreExisting"])

    def test_p1_13_collapsed_group_delta_marker_restore_order_and_depth2_aunt_neighbors(self):
        """P1-13: Collapsed-group leaf delta, re-collapse before mid-marker restore, and depth>=2 aunt neighbor discovery."""
        root = types.SimpleNamespace(occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([]))

        # 1. Tier-3 edit inserting a leaf inside a collapsed TimelineGroup sees real delta_timeline_count=1 & rolls back!
        class _GrpLeaf:
            def __init__(self, name, tok, grp_items):
                self.name = name
                self.entity = types.SimpleNamespace(
                    entityToken=tok,
                    deleteMe=lambda: (grp_items.remove(self), True)[-1],
                )

        grp = ff.FakeTimelineGroup("PartGrp", [])
        grp.isCollapsed = True
        grp._items.append(_GrpLeaf("OrigFeat", "tok_orig_in_grp", grp._items))
        tl_grp = ff.FakeTimeline([ff.FakeTimelineItem("Init"), grp])
        des_grp = types.SimpleNamespace(rootComponent=root, timeline=tl_grp, userParameters=ff.FakeCollection([]))

        def _insert_inside_collapsed_group(d):
            # Top-level tl.count stays 2, but total leaves increases 2 -> 3!
            grp._items.append(_GrpLeaf("AddedInCollapsedGrp", "tok_added_in_grp", grp._items))

        with (
            mock.patch.object(cad_sdk, "unhealthy_timeline_items", return_value=[]),
            mock.patch.object(audit_design, "audit_timeline_hygiene", return_value={"verdict": "PASS"}),
        ):
            res_grp = ce.apply_timeline_edit(
                des_grp,
                edit_fn=_insert_inside_collapsed_group,
                expected_delta_timeline=0,
                atomic=True,
                check_interferences=False,
                check_unseated_hardware=False,
                check_brief_clearances=False,
            )
        self.assertEqual(res_grp["verdict"], "FAIL")
        self.assertEqual(res_grp["delta_timeline_count"], 1)
        self.assertTrue(res_grp["rolled_back"])
        self.assertEqual([it.name for it in grp._items], ["OrigFeat"])

        # 2. _restore_timeline_marker with was_at_end=False re-collapses expanded groups BEFORE restoring orig_marker!
        events = []

        class _TrackedGroup:
            def __init__(self):
                self._collapsed = False

            @property
            def isCollapsed(self):
                return self._collapsed

            @isCollapsed.setter
            def isCollapsed(self, val):
                self._collapsed = bool(val)
                events.append(("collapse", self._collapsed))

        grp_t = _TrackedGroup()

        class _TrackedTL:
            def __init__(self):
                self._marker = 5

            @property
            def count(self):
                # Expanded count = 10; collapsed count = 4
                return 4 if grp_t.isCollapsed else 10

            @property
            def markerPosition(self):
                return self._marker

            @markerPosition.setter
            def markerPosition(self, val):
                events.append(("marker", val, "collapsed" if grp_t.isCollapsed else "expanded"))
                self._marker = val

        tl_ord = _TrackedTL()
        ce._restore_timeline_marker(tl_ord, orig_marker=3, was_at_end=False, expanded_groups=[grp_t])
        self.assertEqual(events, [("collapse", True), ("marker", 3, "collapsed")])
        self.assertTrue(grp_t.isCollapsed)
        self.assertEqual(tl_ord.markerPosition, 3)

        # 3. inspect_edit_target() discovers depth>=2 aunt/uncle neighbors in stack_analysis!
        def _mk_comp(cid, name):
            return types.SimpleNamespace(
                id=cid, name=name, sketches=ff.FakeCollection([]),
                constructionPlanes=ff.FakeCollection([]),
                features=types.SimpleNamespace(count=0, extrudeFeatures=ff.FakeCollection([])),
                bRepBodies=ff.FakeCollection([]),
            )

        c_top = _mk_comp("c_top", "TopAssy")
        c_mid = _mk_comp("c_mid", "MidSub")
        c_tgt = _mk_comp("c_tgt", "TargetPart")
        c_sib = _mk_comp("c_sib", "SibPart")
        c_aunt = _mk_comp("c_aunt", "AuntPart")

        occ_top = types.SimpleNamespace(
            name="TopAssy:1", entityToken="tok_top", component=c_top, transform2=ff.FakeMatrix3D(),
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=True,
            assemblyContext=None, boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (10, 10, 10)),
            bRepBodies=ff.FakeCollection([]),
        )
        occ_mid = types.SimpleNamespace(
            name="MidSub:1", entityToken="tok_mid", component=c_mid, transform2=ff.FakeMatrix3D(),
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=occ_top, boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 6)),
            bRepBodies=ff.FakeCollection([]),
        )
        occ_tgt = types.SimpleNamespace(
            name="TargetPart:1", entityToken="tok_tgt", component=c_tgt, transform2=ff.FakeMatrix3D(),
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=occ_mid, boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 2)),
            bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([]),
        )
        occ_sib = types.SimpleNamespace(
            name="SibPart:1", entityToken="tok_sib", component=c_sib, transform2=ff.FakeMatrix3D(),
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=occ_mid, boundingBox=ff.FakeBoundingBox3D((0, 0, 2), (5, 5, 4)),
            bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([]),
        )
        occ_aunt = types.SimpleNamespace(
            name="AuntPart:1", entityToken="tok_aunt", component=c_aunt, transform2=ff.FakeMatrix3D(),
            isVisible=True, isLightBulbOn=True, isReferencedComponent=False, isGrounded=False,
            assemblyContext=occ_top, boundingBox=ff.FakeBoundingBox3D((0, 0, -2), (5, 5, 0)),
            bRepBodies=ff.FakeCollection([]), childOccurrences=ff.FakeCollection([]),
        )
        occ_mid.childOccurrences = ff.FakeCollection([occ_tgt, occ_sib])
        occ_top.childOccurrences = ff.FakeCollection([occ_mid, occ_aunt])

        root_deep = types.SimpleNamespace(
            id="c_root", name="Root",
            occurrences=ff.FakeCollection([occ_top]),
            allOccurrences=ff.FakeCollection([occ_top, occ_mid, occ_tgt, occ_sib, occ_aunt]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            bRepBodies=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            constructionPlanes=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, extrudeFeatures=ff.FakeCollection([])),
        )
        des_deep = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="DeepDoc", creationId="cid-deep"),
            rootComponent=root_deep,
            allComponents=ff.FakeCollection([root_deep, c_top, c_mid, c_tgt, c_sib, c_aunt]),
            timeline=ff.FakeTimeline([]),
            userParameters=ff.FakeCollection([]),
            allParameters=ff.FakeCollection([]),
        )
        info = ce.inspect_edit_target(des_deep, "TargetPart", axis="Z", contact_pad_mm=2.0)
        stack = info["stack_analysis"][0]
        seen_neighbors = {
            rel["neighbor"]
            for side in ("+axis", "-axis", "overlapping")
            for rel in stack.get(side, ())
        }
        self.assertIn("SibPart:1", seen_neighbors)
        self.assertIn("AuntPart:1", seen_neighbors)
        self.assertNotIn("MidSub:1", seen_neighbors)
        self.assertNotIn("TopAssy:1", seen_neighbors)


if __name__ == "__main__":
    unittest.main()

"""Unit & golden-packet tests for `cad_blueprint.py`."""

from __future__ import annotations

import types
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

    def test_summarize_part_blueprint_enforces_max_json_bytes_and_preserves_full_path(self):
        import json
        import os
        import tempfile
        import cad_parity as cp

        # Build an oversized synthetic blueprint (> 25 KB compact JSON)
        huge_edges = [
            {"t": "L", "s": [float(i), 0.0, 0.0], "e": [float(i + 1), float(i % 5), 0.0]}
            for i in range(80)
        ]
        huge_bp = {
            "component": "Complex Manifold",
            "key": "Complex Manifold:1/Body1",
            "smt_index": 3,
            "material": "Aluminum 6061",
            "material_density_g_cm3": 2.7,
            "volume_mm3": 42500.0,
            "bbox_mm": [0.0, 0.0, 0.0, 120.0, 80.0, 45.0],
            "primary_axis": "Z",
            "secondary_axis": "X",
            "frame": self._XY_FRAME,
            "process_hints": [f"hint_{i}" for i in range(12)],
            "planar_levels": [{"coord_mm": float(i * 2.0), "area_mm2": 500.0} for i in range(30)],
            "hole_stacks": [
                {"id": f"H{i}", "origin_mm": [float(i * 4), 10.0, 0.0], "axis": [0, 0, 1], "thru_d_mm": 3.4, "cb_d_mm": 6.0}
                for i in range(30)
            ],
            "primary_cylinders": [{"o_mm": [float(i), 0, 0], "d_mm": 3.2} for i in range(24)],
            "non_primary_cylinders": [{"o_mm": [0, float(i), 0], "d_mm": 4.5} for i in range(24)],
            "sloped_planes": {
                "draft_wall": [{"angle_deg": 2.0, "area_mm2": 40.0}] * 10,
                "chamfer_or_ramp_45": [{"angle_deg": 45.0, "area_mm2": 20.0}] * 10,
                "angled_plane": [{"angle_deg": 22.5, "area_mm2": 30.0}] * 10,
            },
            "slices": [
                {
                    "coord_mm": float(s * 5.0),
                    "gap_mm": 5.0,
                    "faces": [
                        {
                            "area_mm2": 2400.0,
                            "loops": [
                                {"outer": True, "edges": huge_edges},
                                {"outer": False, "edges": huge_edges[:30]},
                            ],
                        }
                    ],
                }
                for s in range(8)
            ],
        }
        raw_digest = cb.build_compact_blueprint_digest(huge_bp)
        raw_bytes = len(json.dumps(raw_digest, separators=(",", ":")).encode("utf-8"))
        self.assertGreater(raw_bytes, 15000)

        # 1. Default 7800 byte cap strictly enforced, writes full blueprint to disk & marks truncated=True
        with tempfile.TemporaryDirectory() as td:
            bp_file = os.path.join(td, "03_complex_manifold.json")
            with open(bp_file, "w", encoding="utf-8") as fh:
                json.dump(huge_bp, fh)

            capped = cp.summarize_part_blueprint(bp_file, max_json_bytes=7800)
            capped_bytes = len(json.dumps(capped, separators=(",", ":")).encode("utf-8"))
            self.assertLessEqual(capped_bytes, 7800)
            self.assertTrue(capped["truncated"])
            self.assertEqual(capped["blueprint_path"], bp_file)
            self.assertEqual(capped["component"], "Complex Manifold")
            self.assertEqual(capped["bbox_mm"], [0.0, 0.0, 0.0, 120.0, 80.0, 45.0])

            # 2. Tight 1200 byte budget also strictly enforced while retaining critical summary
            tight = cp.summarize_part_blueprint(bp_file, max_json_bytes=1200)
            tight_bytes = len(json.dumps(tight, separators=(",", ":")).encode("utf-8"))
            self.assertLessEqual(tight_bytes, 1200)
            self.assertTrue(tight["truncated"])
            self.assertEqual(tight["blueprint_path"], bp_file)
            self.assertEqual(tight["component"], "Complex Manifold")

        # 3. Dict-only input without blueprint_path persists full JSON to disk when truncated
        capped_dict = cp.summarize_part_blueprint(huge_bp, max_json_bytes=7800)
        self.assertLessEqual(len(json.dumps(capped_dict, separators=(",", ":")).encode("utf-8")), 7800)
        self.assertTrue(capped_dict["truncated"])
        self.assertTrue(capped_dict.get("blueprint_path") and os.path.isfile(capped_dict["blueprint_path"]))
        try:
            os.unlink(capped_dict["blueprint_path"])
        except OSError:
            pass

        # 4. Small blueprint under budget is NOT marked truncated
        small_bp = {
            "component": "Small Bracket",
            "key": "Small Bracket:1/Body1",
            "smt_index": 0,
            "frame": self._XY_FRAME,
            "hole_stacks": [],
            "planar_levels": [{"coord_mm": 0.0, "area_mm2": 100.0}],
        }
        small = cp.summarize_part_blueprint(small_bp, max_json_bytes=7800)
        self.assertFalse(small.get("truncated", False))


class _CountingFakeFaces(ff.FakeCollection):
    def __init__(self, items):
        super().__init__(items)
        self.item_reads = 0

    def item(self, index: int):
        self.item_reads += 1
        return super().item(index)


def _make_fake_box_tb(
    name: str = "Body1",
    min_cm=(0.0, 0.0, 0.0),
    max_cm=(2.0, 2.0, 1.0),
    vol_cm3: float = 4.0,
    area_cm2: float = 16.0,
    material_name: str = "Aluminum 6061",
):
    """Lightweight offline transient/live B-Rep box fake with planar faces, vertices, and edges."""
    bb = ff.FakeBoundingBox3D(min_cm, max_cm)
    f_bot = types.SimpleNamespace(
        area=4.0,
        boundingBox=ff.FakeBoundingBox3D(min_cm, (max_cm[0], max_cm[1], min_cm[2])),
        loops=ff.FakeCollection([types.SimpleNamespace(isOuter=True, edges=ff.FakeCollection([]))]),
        centroid=ff.FakePoint3D(1.0, 1.0, min_cm[2]),
        geometry=types.SimpleNamespace(
            surfaceType=0,
            normal=ff.FakeVector3D(0.0, 0.0, -1.0),
            origin=ff.FakePoint3D(0.0, 0.0, min_cm[2]),
        ),
    )
    f_top = types.SimpleNamespace(
        area=4.0,
        boundingBox=ff.FakeBoundingBox3D((min_cm[0], min_cm[1], max_cm[2]), max_cm),
        loops=ff.FakeCollection([types.SimpleNamespace(isOuter=True, edges=ff.FakeCollection([]))]),
        centroid=ff.FakePoint3D(1.0, 1.0, max_cm[2]),
        geometry=types.SimpleNamespace(
            surfaceType=0,
            normal=ff.FakeVector3D(0.0, 0.0, 1.0),
            origin=ff.FakePoint3D(0.0, 0.0, max_cm[2]),
        ),
    )
    faces = _CountingFakeFaces([f_bot, f_top])
    v0 = types.SimpleNamespace(geometry=ff.FakePoint3D(*min_cm))
    v1 = types.SimpleNamespace(geometry=ff.FakePoint3D(*max_cm))
    body = types.SimpleNamespace(
        name=name,
        isSolid=True,
        isVisible=True,
        isValid=True,
        volume=vol_cm3,
        area=area_cm2,
        boundingBox=bb,
        preciseBoundingBox=bb,
        faces=faces,
        edges=ff.FakeCollection([]),
        vertices=ff.FakeCollection([v0, v1]),
        lumps=ff.FakeCollection([]),
        material=types.SimpleNamespace(name=material_name),
        parentComponent=None,
        transformed_matrices=[],
    )
    return body


def _make_parity_fake_adsk(smt_bodies_factory):
    """Build a fake `adsk` with TemporaryBRepManager, SurfaceTypes, BooleanTypes, and CalculationAccuracy."""
    base = ff.build_fake_adsk()

    class _FakeTBM:
        def __init__(self):
            self.create_from_file_calls = 0
            self.copy_calls = 0
            self.transform_calls = 0
            self.boolean_calls = []

        def createFromFile(self, path: str):
            self.create_from_file_calls += 1
            return ff.FakeCollection(smt_bodies_factory(path))

        def exportToFile(self, bodies, path: str) -> bool:
            with open(path, "wb") as fh:
                fh.write(f"FAKE_SMT:{len(bodies)}".encode("utf-8"))
            return True

        def copy(self, body):
            self.copy_calls += 1
            bb = body.boundingBox
            cloned = types.SimpleNamespace(
                name=body.name,
                isSolid=True,
                isVisible=body.isVisible,
                isValid=getattr(body, "isValid", True),
                volume=body.volume,
                area=body.area,
                boundingBox=ff.FakeBoundingBox3D(
                    (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z),
                    (bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z),
                ),
                preciseBoundingBox=ff.FakeBoundingBox3D(
                    (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z),
                    (bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z),
                ),
                faces=body.faces,
                edges=body.edges,
                vertices=body.vertices,
                lumps=ff.FakeCollection([]),
                material=body.material,
                parentComponent=body.parentComponent,
                transformed_matrices=list(getattr(body, "transformed_matrices", [])),
                _source_id=id(body),
            )
            return cloned

        def transform(self, body, mat) -> bool:
            self.transform_calls += 1
            arr = mat.asArray()
            body.transformed_matrices.append(arr)
            # Translate bbox by matrix translation (cm)
            bb = body.boundingBox
            tx, ty, tz = arr[3], arr[7], arr[11]
            new_bb = ff.FakeBoundingBox3D(
                (bb.minPoint.x + tx, bb.minPoint.y + ty, bb.minPoint.z + tz),
                (bb.maxPoint.x + tx, bb.maxPoint.y + ty, bb.maxPoint.z + tz),
            )
            body.boundingBox = new_bb
            body.preciseBoundingBox = new_bb
            return True

        def createBox(self, obb):
            return _make_fake_box_tb("SliceBox", vol_cm3=0.1, area_cm2=1.0)

        def booleanOperation(self, target, tool, op) -> bool:
            self.boolean_calls.append((op, id(target), id(tool)))
            if op == 2:  # DifferenceBooleanType -> zero residual for exact match
                target.lumps = ff.FakeCollection([])
                target.volume = 0.0
            elif op == 1:  # IntersectionBooleanType (slicing)
                target.faces = ff.FakeCollection([])
            return True

    tbm = _FakeTBM()
    base.core.SurfaceTypes = types.SimpleNamespace(
        PlaneSurfaceType=0,
        CylinderSurfaceType=1,
        ConeSurfaceType=2,
        SphereSurfaceType=3,
        TorusSurfaceType=4,
    )
    base.core.OrientedBoundingBox3D = types.SimpleNamespace(create=lambda *args: args)
    base.fusion.TemporaryBRepManager = types.SimpleNamespace(get=lambda: tbm)
    base.fusion.BooleanTypes = types.SimpleNamespace(
        UnionBooleanType=0,
        IntersectionBooleanType=1,
        DifferenceBooleanType=2,
    )
    base.fusion.CalculationAccuracy = types.SimpleNamespace(
        LowCalculationAccuracy=0,
        MediumCalculationAccuracy=1,
        HighCalculationAccuracy=2,
        VeryHighCalculationAccuracy=3,
    )
    return base, tbm


class TestCadParityOptimizations(unittest.TestCase):
    def setUp(self):
        import cad_parity as cp

        cp._SMT_CACHE.clear()

    def tearDown(self):
        import cad_parity as cp

        cp._SMT_CACHE.clear()

    def test_walk_custom_occs_prunes_cots_subtrees_without_descending(self):
        import _geom_math as gm

        class _BoomChildren:
            @property
            def count(self):
                raise AssertionError("walk_custom_occs must NEVER descend into COTS childOccurrences!")

            def item(self, i):
                raise AssertionError("walk_custom_occs must NEVER descend into COTS childOccurrences!")

        nested_custom = types.SimpleNamespace(
            name="BracketSub:1",
            isReferencedComponent=False,
            assemblyContext=None,
            component=types.SimpleNamespace(name="BracketSub", attributes=ff.FakeAttributes()),
            childOccurrences=ff.FakeCollection([]),
        )
        top_custom = types.SimpleNamespace(
            name="Housing:1",
            isReferencedComponent=False,
            assemblyContext=None,
            component=types.SimpleNamespace(name="Housing", attributes=ff.FakeAttributes()),
            childOccurrences=ff.FakeCollection([nested_custom]),
        )
        nested_custom.assemblyContext = top_custom

        linked_cots = types.SimpleNamespace(
            name="MJ5208_Motor:1",
            isReferencedComponent=True,
            assemblyContext=None,
            component=types.SimpleNamespace(name="MJ5208_Motor", attributes=ff.FakeAttributes()),
            childOccurrences=_BoomChildren(),
        )
        local_cots = types.SimpleNamespace(
            name="M3_SHCS:1",
            isReferencedComponent=False,
            assemblyContext=None,
            component=types.SimpleNamespace(
                name="M3_SHCS",
                attributes=ff.FakeAttributes({("senior_cad", "local_cots_fallback"): "1"}),
            ),
            childOccurrences=_BoomChildren(),
        )
        root = types.SimpleNamespace(
            occurrences=ff.FakeCollection([top_custom, linked_cots, local_cots])
        )

        walked = list(gm.walk_custom_occs(root))
        self.assertEqual([o.name for o in walked], ["Housing:1", "BracketSub:1"])

        # Custom is_cots_fn predicate also stops recursion before descending
        custom_pruned = list(
            gm.walk_custom_occs(root, is_cots_fn=lambda o: gm.is_cots_occ(o) or o.name.startswith("Housing"))
        )
        self.assertEqual(custom_pruned, [])

    def test_extract_forensic_packet_defaults_lazy_blueprints_and_writes_digest_on_remaster(self):
        import inspect
        import json
        import os
        import tempfile
        from unittest import mock

        import audit_design
        import cad_parity as cp
        import cad_sdk

        # Verify default parameter contracts
        self.assertNotIn("include_part_blueprints", inspect.signature(cp.extract_forensic_packet).parameters)
        self.assertEqual(inspect.signature(cp.extract_forensic_packet).parameters["tile_size"].default, 320)
        self.assertEqual(inspect.signature(cp.capture_locked_ortho_views).parameters["tile_size"].default, 320)
        self.assertEqual(inspect.signature(cp.verify_cad_parity).parameters["tile_size"].default, 320)
        self.assertIs(inspect.signature(cp.verify_cad_parity).parameters["hide_ui_glyphs"].default, True)

        body = _make_fake_box_tb("MountBody")
        comp = types.SimpleNamespace(
            id="comp-mount",
            name="Motor Mount",
            entityToken="tok-mount",
            attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=0,
                item=lambda i: None,
                threadFeatures=ff.FakeCollection([]),
                holeFeatures=ff.FakeCollection([]),
            ),
            meshBodies=ff.FakeCollection([]),
            bRepBodies=ff.FakeCollection([body]),
        )
        body.parentComponent = comp
        occ = types.SimpleNamespace(
            name="Motor Mount:1",
            fullPathName="Motor Mount:1",
            isReferencedComponent=False,
            isVisible=True,
            isLightBulbOn=True,
            assemblyContext=None,
            transform2=ff.FakeMatrix3D(),
            component=comp,
            bRepBodies=ff.FakeCollection([body]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            id="comp-root",
            name="Root",
            bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ]),
            allOccurrences=ff.FakeCollection([occ]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=0,
                item=lambda i: None,
                threadFeatures=ff.FakeCollection([]),
                holeFeatures=ff.FakeCollection([]),
            ),
            meshBodies=ff.FakeCollection([]),
        )
        doc = types.SimpleNamespace(name="DirtyDoc", creationId="dirty-1", dataFile=None, documentReferences=ff.FakeCollection([]))
        design = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=doc,
            allComponents=ff.FakeCollection([root, comp]),
            timeline=ff.FakeTimeline([]),
        )

        fake_adsk, _ = _make_parity_fake_adsk(lambda _p: [_make_fake_box_tb("MountBody")])
        with ff.patch_adsk([cp, audit_design, cad_sdk], fake_adsk), tempfile.TemporaryDirectory() as td:
            # 1. Default extract_forensic_packet skips eager slicing and omits removed keys
            body.faces.item_reads = 0
            with mock.patch.object(
                audit_design, "audit", return_value={"cleanup_triage": {"verdict": "CLEAN_SHEET_REMASTER"}}
            ), mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res_default = cp.extract_forensic_packet(design, out_dir=os.path.join(td, "d1"), include_locked_pngs=False)
            self.assertNotIn("part_blueprints", res_default["counts"])
            self.assertNotIn("feature_recipes", res_default["counts"])
            with open(res_default["spec_packet_path"], "r", encoding="utf-8") as fh:
                pkt = json.load(fh)
            self.assertNotIn("part_blueprints", pkt)
            self.assertNotIn("feature_recipes", pkt)
            self.assertEqual(pkt["part_feature_counts"], {})
            self.assertEqual(body.faces.item_reads, 2)  # Only live Tier-1 walk, no eager slicing

            # 2. Verify extract_part_blueprint walks tb.faces in a SINGLE pass (2 faces read once, not twice!)
            tb_single = _make_fake_box_tb("SinglePass")
            bp_single = cp.extract_part_blueprint(fake_adsk.fusion.TemporaryBRepManager.get(), tb_single, {"smt_index": 0})
            self.assertEqual(tb_single.faces.item_reads, 2)
            self.assertNotIn("svg_path", bp_single)

    def test_smt_cache_hit_invalidation_lru_and_copy_before_transform(self):
        import os
        import tempfile
        import cad_parity as cp

        fake_adsk, tbm = _make_parity_fake_adsk(lambda p: [_make_fake_box_tb(os.path.basename(p))])
        with ff.patch_adsk([cp], fake_adsk), tempfile.TemporaryDirectory() as td:
            paths = []
            for i in range(5):
                p = os.path.join(td, f"b{i}.smt")
                with open(p, "wb") as fh:
                    fh.write(f"SMT_{i}".encode("utf-8"))
                paths.append(p)

            # 1. Cache hit avoids duplicate createFromFile
            b0_first = cp._load_smt_bodies_cached(tbm, paths[0])
            b0_second = cp._load_smt_bodies_cached(tbm, paths[0])
            self.assertIs(b0_first, b0_second)
            self.assertEqual(tbm.create_from_file_calls, 1)

            # 2. Invalidation when cached body becomes invalid (isValid=False)
            b0_first[0].isValid = False
            b0_reloaded = cp._load_smt_bodies_cached(tbm, paths[0])
            self.assertIsNot(b0_reloaded, b0_first)
            self.assertEqual(tbm.create_from_file_calls, 2)

            # 3. Invalidation when file size/mtime changes
            with open(paths[0], "wb") as fh:
                fh.write(b"SMT_0_MODIFIED_LONGER")
            b0_mod = cp._load_smt_bodies_cached(tbm, paths[0])
            self.assertIsNot(b0_mod, b0_reloaded)
            self.assertEqual(tbm.create_from_file_calls, 3)

            # 4. LRU eviction keeps cache strictly <= 4 files
            for p in paths[1:]:
                cp._load_smt_bodies_cached(tbm, p)
            self.assertLessEqual(len(cp._SMT_CACHE), 4)
            self.assertEqual(len(cp._SMT_CACHE), 4)

    def test_inspect_part_blueprints_batches_with_single_smt_load(self):
        import json
        import os
        import tempfile
        import cad_parity as cp

        tb0 = _make_fake_box_tb("MountBody", max_cm=(4.0, 4.0, 1.0))
        tb1 = _make_fake_box_tb("HousingBody", min_cm=(0.0, 0.0, 1.0), max_cm=(4.0, 4.0, 3.0))
        fake_adsk, tbm = _make_parity_fake_adsk(lambda _p: [tb0, tb1])

        with ff.patch_adsk([cp], fake_adsk), tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"FAKE_SMT_2")
            pkt = ff.golden_forensic_packet()
            pkt["smt_path"] = smt_path
            pkt_path = os.path.join(td, "spec_packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump(pkt, fh)

            res = cp.inspect_part_blueprints(pkt_path)
            self.assertEqual(tbm.create_from_file_calls, 1)
            self.assertEqual(res["count"], 2)
            self.assertIn("Motor Mount", res["parts"])
            self.assertIn("Bottom Housing", res["parts"])
            for part_name, summary in res["parts"].items():
                self.assertTrue(os.path.isfile(summary["blueprint_path"]), f"Missing .json for {part_name}")
                self.assertTrue(os.path.isfile(summary["digest_path"]), f"Missing .digest.json for {part_name}")
                self.assertTrue(summary["digest_path"].endswith(".digest.json"))

            # Repeat call hits disk cache with ZERO additional createFromFile calls
            res_cached = cp.inspect_part_blueprints(pkt_path, selectors=["Motor Mount"])
            self.assertEqual(tbm.create_from_file_calls, 1)
            self.assertEqual(res_cached["count"], 1)
            self.assertTrue(res_cached["parts"]["Motor Mount"]["cache_hit"])

    def test_verify_part_parity_thread_transform_with_16_float_t_global_and_immutability(self):
        import json
        import os
        import tempfile
        from unittest import mock

        import audit_design
        import cad_parity as cp

        # Baseline body at [0..20, 0..20, 0..10] mm with thread at [10, 10, 5] mm
        # Apply t_global translating by (+5.0 cm, -2.0 cm, +1.0 cm) = (+50, -20, +10) mm
        t_global = [
            1.0, 0.0, 0.0, 5.0,
            0.0, 1.0, 0.0, -2.0,
            0.0, 0.0, 1.0, 1.0,
            0.0, 0.0, 0.0, 1.0,
        ]
        cached_tb = _make_fake_box_tb("Bracket", min_cm=(0.0, 0.0, 0.0), max_cm=(2.0, 2.0, 1.0), vol_cm3=4.0)
        clean_body = _make_fake_box_tb("Bracket", min_cm=(5.0, -2.0, 1.0), max_cm=(7.0, 0.0, 2.0), vol_cm3=4.0)

        # Thread on Clean component at transformed location [60.0, -10.0, 15.0] mm = (6.0, -1.0, 1.5) cm
        class _CopyPt(ff.FakePoint3D):
            def copy(self):
                return _CopyPt(self.x, self.y, self.z)

            def transformBy(self, mat):
                arr = mat.asArray()
                nx = arr[0] * self.x + arr[1] * self.y + arr[2] * self.z + arr[3]
                ny = arr[4] * self.x + arr[5] * self.y + arr[6] * self.z + arr[7]
                nz = arr[8] * self.x + arr[9] * self.y + arr[10] * self.z + arr[11]
                self.x, self.y, self.z = nx, ny, nz

        clean_tf = types.SimpleNamespace(
            name="Thread1",
            isSuppressed=False,
            isModeled=False,
            threadInfo=types.SimpleNamespace(threadDesignation="M3x0.5", threadClass="6H", isInternal=True),
            faces=ff.FakeCollection([types.SimpleNamespace(centroid=_CopyPt(6.0, -1.0, 1.5))]),
        )
        other_comp_scanned = {"called": False}

        class _ExplodingThreads:
            @property
            def count(self):
                other_comp_scanned["called"] = True
                return 0

        comp_clean = types.SimpleNamespace(
            id="comp-bracket",
            name="Bracket",
            attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=0,
                item=lambda i: None,
                threadFeatures=ff.FakeCollection([clean_tf]),
                holeFeatures=ff.FakeCollection([]),
            ),
        )
        clean_body.parentComponent = comp_clean
        comp_other = types.SimpleNamespace(
            id="comp-other",
            name="OtherPart",
            attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(
                count=0,
                item=lambda i: None,
                threadFeatures=_ExplodingThreads(),
                holeFeatures=ff.FakeCollection([]),
            ),
        )
        occ_clean = types.SimpleNamespace(
            name="Bracket:1",
            fullPathName="Bracket:1",
            isReferencedComponent=False,
            isVisible=True,
            isLightBulbOn=True,
            assemblyContext=None,
            transform2=ff.FakeMatrix3D(),
            component=comp_clean,
            bRepBodies=ff.FakeCollection([clean_body]),
            childOccurrences=ff.FakeCollection([]),
        )
        occ_other = types.SimpleNamespace(
            name="OtherPart:1",
            fullPathName="OtherPart:1",
            isReferencedComponent=False,
            isVisible=True,
            isLightBulbOn=True,
            assemblyContext=None,
            transform2=ff.FakeMatrix3D(),
            component=comp_other,
            bRepBodies=ff.FakeCollection([]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            id="comp-root",
            name="Root",
            bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ_clean, occ_other]),
            features=types.SimpleNamespace(threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        clean_design = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=types.SimpleNamespace(name="CleanDoc", creationId="clean-999"),
        )

        fake_adsk, tbm = _make_parity_fake_adsk(lambda _p: [cached_tb])
        with ff.patch_adsk([cp, audit_design], fake_adsk), tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"FAKE_SMT_1")
            packet = {
                "meta": {"document_name": "DirtyDoc", "creation_id": "dirty-001"},
                "smt_path": smt_path,
                "custom_bodies": [{
                    "key": "Bracket:1/Bracket",
                    "component": "Bracket",
                    "body_name": "Bracket",
                    "smt_index": 0,
                    "is_visible": True,
                    "is_ref": False,
                    "material": "Aluminum 6061",
                    "volume_mm3": 4000.0,
                    "area_mm2": 1600.0,
                    "bbox_mm": [0.0, 0.0, 0.0, 20.0, 20.0, 10.0],
                    "com_mm": [10.0, 10.0, 5.0],
                }],
                "threads": [{
                    "component": "Bracket",
                    "designation": "M3x0.5",
                    "thread_class": "6H",
                    "is_internal": True,
                    "is_modeled": False,
                    "location_mm": [10.0, 10.0, 5.0],
                }],
            }
            pkt_path = os.path.join(td, "spec_packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump(packet, fh)

            res = cp.verify_part_parity(
                clean_design,
                "Bracket",
                pkt_path,
                t_global=t_global,
                check_neighbors=False,
                check_dfm=False,
                check_coaxial=False,
            )
            self.assertEqual(res["verdict"], "PASS", f"Unexpected failure reasons: {res.get('reasons')}")
            self.assertEqual(res["missing_threads"], [])
            # Scoped thread walk must NOT scan unrelated component OtherPart
            self.assertFalse(other_comp_scanned["called"])
            # Cached baseline body in _SMT_CACHE must NEVER be mutated in place by t_global!
            self.assertEqual(cached_tb.transformed_matrices, [])
            self.assertAlmostEqual(cached_tb.boundingBox.minPoint.x, 0.0, places=6)
            self.assertGreaterEqual(tbm.transform_calls, 1)

            # Repeat with a missing thread to confirm transformed location_mm is reported accurately
            comp_clean.features.threadFeatures = ff.FakeCollection([])
            res_miss = cp.verify_part_parity(
                clean_design,
                "Bracket",
                pkt_path,
                t_global=t_global,
                check_neighbors=False,
                check_dfm=False,
                check_coaxial=False,
            )
            self.assertEqual(res_miss["verdict"], "FAIL")
            self.assertEqual(len(res_miss["missing_threads"]), 1)
            self.assertEqual(res_miss["missing_threads"][0]["location_mm"], [60.0, -10.0, 15.0])
            # Second call reused _SMT_CACHE (createFromFile called only once!) and still never mutated cached_tb
            self.assertEqual(tbm.create_from_file_calls, 1)
            self.assertEqual(cached_tb.transformed_matrices, [])

    def test_cg_render_heatmap_fast_path_pixel_parity_and_zero_copy_out_buf(self):
        import ctypes
        import random
        import _cg_render as cgr

        def _reference_scan(raw_bytes: bytes, tile_w: int, tile_h: int, diff_threshold: int = 24, gain: float = 8.0):
            bg_row = bytes((20, 22, 26, 255)) * tile_w
            out = bytearray(bg_row * tile_h)
            exceeds = bytearray(tile_w * tile_h)
            max_ch = 0
            raw_px = 0
            for y in range(tile_h):
                for x in range(tile_w):
                    off = (y * tile_w + x) * 4
                    dr, dg, db = raw_bytes[off], raw_bytes[off + 1], raw_bytes[off + 2]
                    m = max(dr, dg, db)
                    if m > max_ch:
                        max_ch = m
                    if m >= diff_threshold:
                        exceeds[y * tile_w + x] = 1
                        raw_px += 1
                        amp = min(255, int(m * gain))
                        out[off] = 255
                        out[off + 1] = max(40, 255 - amp // 2)
                        out[off + 2] = amp
                        out[off + 3] = 255
                    elif m > 0:
                        out[off] = 20 + (dr >> 2)
                        out[off + 1] = 22 + (dg >> 2)
                        out[off + 2] = 26 + (db >> 2)
                        out[off + 3] = 255
            cluster_px = 0
            for y in range(1, tile_h - 1):
                for x in range(1, tile_w - 1):
                    if exceeds[y * tile_w + x]:
                        nb = sum(
                            exceeds[(y + dy) * tile_w + (x + dx)]
                            for dy in (-1, 0, 1) for dx in (-1, 0, 1)
                            if (dx != 0 or dy != 0)
                        )
                        if nb >= 3:
                            cluster_px += 1
                            off = (y * tile_w + x) * 4
                            out[off] = 255
                            out[off + 1] = 35
                            out[off + 2] = 140
                            out[off + 3] = 255
            return bytes(out), raw_px, cluster_px, max_ch

        rng = random.Random(1234)
        # Test BOTH multiple-of-16 width (64x32) AND non-multiple-of-16 width (53x29)
        for w, h in ((64, 32), (53, 29)):
            buf = bytearray(b"\x00\x00\x00\xff" * (w * h))
            # Clear-alpha identical row
            for x in range(w):
                buf[(2 * w + x) * 4 + 3] = 0
            # Sub-threshold faint noise in middle of a dirty row (surrounded by identical 16px chunks)
            for x in (1, 17, 18, w - 2):
                off = (5 * w + x) * 4
                buf[off] = 10
                buf[off + 1] = 15
                buf[off + 2] = 5
            # 4x4 clustered patch spanning a 16-pixel chunk boundary (x=14..18)
            for y in range(10, 14):
                for x in range(14, 18):
                    off = (y * w + x) * 4
                    buf[off] = rng.randint(25, 180)
                    buf[off + 1] = rng.randint(0, 90)
                    buf[off + 2] = rng.randint(0, 90)
            # Isolated border pixels (y=0, y=h-1, x=0, x=w-1)
            for y, x in ((0, 3), (h - 1, w - 1), (15, 0), (15, w - 1)):
                buf[(y * w + x) * 4] = 90

            raw = bytes(buf)
            ref_bytes, ref_raw, ref_clus, ref_max = _reference_scan(raw, w, h)

            # Default allocation path (out_buf=None)
            got_arr, got_raw, got_clus, got_max = cgr.scan_rgba_diff_heatmap(raw, w, h)
            self.assertIsInstance(got_arr, bytearray)
            self.assertEqual((got_raw, got_clus, got_max), (ref_raw, ref_clus, ref_max))
            self.assertEqual(bytes(got_arr), ref_bytes)

            # Zero-copy direct ctypes buffer path (out_buf=heat_buf)
            heat_buf = (ctypes.c_ubyte * (w * h * 4))()
            ret_buf, z_raw, z_clus, z_max = cgr.scan_rgba_diff_heatmap(raw, w, h, out_buf=heat_buf)
            self.assertIs(ret_buf, heat_buf)
            self.assertEqual((z_raw, z_clus, z_max), (ref_raw, ref_clus, ref_max))
            self.assertEqual(bytes(heat_buf), ref_bytes)

    def test_extract_feature_points_line_midpoint_avoids_evaluator_and_instanced_phys_cache(self):
        import cad_parity as cp

        # 1. Line3D edge midpoint computed directly from startVertex/endVertex without touching evaluator
        class _BoomEval:
            def getParameterExtents(self):
                raise AssertionError("Line3D edge should not call CurveEvaluator3D!")

        line_edge = types.SimpleNamespace(
            geometry=types.SimpleNamespace(curveType=0),
            startVertex=types.SimpleNamespace(geometry=ff.FakePoint3D(0.0, 0.0, 0.0)),
            endVertex=types.SimpleNamespace(geometry=ff.FakePoint3D(2.0, 4.0, 6.0)),
            evaluator=_BoomEval(),
        )
        body = types.SimpleNamespace(
            vertices=ff.FakeCollection([line_edge.startVertex, line_edge.endVertex]),
            edges=ff.FakeCollection([line_edge]),
        )
        pts = cp._extract_body_feature_points_mm(body)
        self.assertIn((10.0, 20.0, 30.0), pts)

        # 2. Instanced custom occurrences cache native physical properties once & transform CoM by transform2
        phys_calls = {"native": 0, "proxy": 0}

        def _mk_phys(cx, cy, cz):
            return types.SimpleNamespace(
                centerOfMass=ff.FakePoint3D(cx, cy, cz),
                mass=0.05,
                getPrincipalMomentsOfInertia=lambda: (True, 0.01, 0.02, 0.03),
            )

        class _NativeBody:
            entityToken = "tok-body-native"

            def getPhysicalProperties(self, acc=None):
                phys_calls["native"] += 1
                return _mk_phys(1.0, 0.0, 0.0)

        native_b = _NativeBody()

        def _mk_proxy(name, tx_cm, is_visible=True):
            b = _make_fake_box_tb(name, min_cm=(tx_cm, 0.0, 0.0), max_cm=(tx_cm + 2.0, 2.0, 1.0))
            b.isVisible = is_visible
            b.nativeObject = native_b

            def _proxy_phys(acc=None):
                phys_calls["proxy"] += 1
                return _mk_phys(tx_cm + 1.0, 0.0, 0.0)

            b.getPhysicalProperties = _proxy_phys
            return b

        comp_inst = types.SimpleNamespace(
            id="comp-inst",
            name="Link",
            entityToken="tok-comp-inst",
            attributes=ff.FakeAttributes(),
        )
        occ1 = types.SimpleNamespace(
            name="Link:1",
            fullPathName="Link:1",
            isReferencedComponent=False,
            isVisible=True,
            isLightBulbOn=True,
            assemblyContext=None,
            transform2=ff.FakeMatrix3D([1, 0, 0, 0.0, 0, 1, 0, 0.0, 0, 0, 1, 0.0, 0, 0, 0, 1]),
            component=comp_inst,
            bRepBodies=ff.FakeCollection([_mk_proxy("Body1", 0.0, True), _mk_proxy("HiddenOrphan", 0.0, False)]),
            childOccurrences=ff.FakeCollection([]),
        )
        occ2 = types.SimpleNamespace(
            name="Link:2",
            fullPathName="Link:2",
            isReferencedComponent=False,
            isVisible=True,
            isLightBulbOn=True,
            assemblyContext=None,
            transform2=ff.FakeMatrix3D([1, 0, 0, 3.0, 0, 1, 0, 0.0, 0, 0, 1, 0.0, 0, 0, 0, 1]),
            component=comp_inst,
            bRepBodies=ff.FakeCollection([_mk_proxy("Body1", 3.0, True)]),
            childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            id="root",
            name="Root",
            bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ1, occ2]),
        )
        des = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=types.SimpleNamespace(documentReferences=ff.FakeCollection([])),
        )
        fake_adsk, _ = _make_parity_fake_adsk(lambda _p: [])
        with ff.patch_adsk([cp], fake_adsk):
            vis, _ref, orphans, _cots = cp._collect_live_custom_and_cots(des)
        self.assertEqual(len(vis), 2)
        self.assertEqual(len(orphans), 1)
        # Native physical properties queried ONCE for both instances; hidden orphan queried ZERO times!
        self.assertEqual(phys_calls["native"], 1)
        self.assertEqual(phys_calls["proxy"], 0)
        self.assertEqual(vis[0][1]["com_mm"], [10.0, 0.0, 0.0])
        self.assertEqual(vis[1][1]["com_mm"], [40.0, 0.0, 0.0])

    def test_compare_body_group_xor_reuses_unions_and_skips_hausdorff_on_decisive_fail(self):
        import cad_parity as cp

        old_tb = _make_fake_box_tb("Old", vol_cm3=4.0)
        new_tb = _make_fake_box_tb("New", vol_cm3=4.0)
        fake_adsk, tbm = _make_parity_fake_adsk(lambda _p: [old_tb])

        with ff.patch_adsk([cp], fake_adsk):
            # 1. Exact 0.0 mm^3 match: only 4 copies (old_u, new_u, m_res, tool for Old\New); New\Old reuses new_u & old_u!
            res_ok = cp._compare_body_group_xor(tbm, [old_tb], [new_tb], 4000.0)
            self.assertEqual(res_ok["status"], "PASS")
            self.assertEqual(res_ok["hausdorff_mm"], 0.0)
            self.assertTrue(res_ok["hausdorff_skipped_exact_xor"])
            self.assertEqual(tbm.copy_calls, 4)

            # 2. Unwaived decisive exact-XOR failure skips Hausdorff (unless always_hausdorff=True)
            big_lump = types.SimpleNamespace(
                volume=0.1,  # 100 mm^3
                area=1.2,    # 120 mm^2 -> t_eff = 1.67 mm -> FAIL
                boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (0.5, 0.5, 0.4)),
                faces=ff.FakeCollection([
                    types.SimpleNamespace(
                        area=1.2,
                        centroid=ff.FakePoint3D(0.25, 0.25, 0.2),
                        geometry=types.SimpleNamespace(surfaceType=0),
                    )
                ]),
            )

            def _diff_with_defect(target, tool, op):
                if op == 2:
                    target.lumps = ff.FakeCollection([big_lump])
                    target.volume = 0.1
                return True

            tbm.booleanOperation = _diff_with_defect
            res_fail = cp._compare_body_group_xor(tbm, [old_tb], [new_tb], 4000.0)
            self.assertEqual(res_fail["status"], "FAIL")
            self.assertTrue(res_fail["hausdorff_skipped_exact_xor"])
            self.assertIsNone(res_fail["hausdorff_mm"])

            res_forced = cp._compare_body_group_xor(tbm, [old_tb], [new_tb], 4000.0, always_hausdorff=True)
            self.assertFalse(res_forced["hausdorff_skipped_exact_xor"])
            self.assertIsNotNone(res_forced["hausdorff_mm"])

    def test_verify_cad_parity_layer5_measures_only_old_clrs_pairs(self):
        import json
        import os
        import tempfile
        import cad_parity as cp

        # Three nearby bodies A, B, C (all within 5 mm of each other), but old_clrs only tracks (A, B)
        tb_a = _make_fake_box_tb("A", min_cm=(0.0, 0.0, 0.0), max_cm=(1.0, 1.0, 1.0), vol_cm3=1.0)
        tb_b = _make_fake_box_tb("B", min_cm=(1.05, 0.0, 0.0), max_cm=(2.05, 1.0, 1.0), vol_cm3=1.0)
        tb_c = _make_fake_box_tb("C", min_cm=(0.0, 1.05, 0.0), max_cm=(1.0, 2.05, 1.0), vol_cm3=1.0)

        def _mk_occ(name, body):
            comp = types.SimpleNamespace(
                id=f"c-{name}",
                name=name,
                entityToken=f"tok-{name}",
                attributes=ff.FakeAttributes(),
                features=types.SimpleNamespace(threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
            )
            body.parentComponent = comp
            return types.SimpleNamespace(
                name=f"{name}:1",
                fullPathName=f"{name}:1",
                isReferencedComponent=False,
                isVisible=True,
                isLightBulbOn=True,
                assemblyContext=None,
                transform2=ff.FakeMatrix3D(),
                component=comp,
                bRepBodies=ff.FakeCollection([body]),
                childOccurrences=ff.FakeCollection([]),
            )

        clean_a = _make_fake_box_tb("A", min_cm=(0.0, 0.0, 0.0), max_cm=(1.0, 1.0, 1.0), vol_cm3=1.0)
        clean_b = _make_fake_box_tb("B", min_cm=(1.05, 0.0, 0.0), max_cm=(2.05, 1.0, 1.0), vol_cm3=1.0)
        clean_c = _make_fake_box_tb("C", min_cm=(0.0, 1.05, 0.0), max_cm=(1.0, 2.05, 1.0), vol_cm3=1.0)
        root = types.SimpleNamespace(
            id="root",
            name="Root",
            bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([_mk_occ("A", clean_a), _mk_occ("B", clean_b), _mk_occ("C", clean_c)]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            features=types.SimpleNamespace(threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        clean_design = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=types.SimpleNamespace(name="CleanDoc", creationId="clean-2", documentReferences=ff.FakeCollection([])),
            timeline=ff.FakeTimeline([]),
        )

        measured = []

        class _MeasureMgr:
            def measureMinimumDistance(self, b1, b2):
                measured.append(tuple(sorted((b1.name, b2.name))))
                return types.SimpleNamespace(value=0.05)  # 0.5 mm

        fake_adsk, _ = _make_parity_fake_adsk(lambda _p: [tb_a, tb_b, tb_c])
        fake_adsk.core.Application.get().measureManager = _MeasureMgr()

        with ff.patch_adsk([cp], fake_adsk), tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"FAKE_SMT_3")
            packet = {
                "meta": {"document_name": "DirtyDoc", "creation_id": "dirty-1"},
                "smt_path": smt_path,
                "custom_bodies": [
                    {"key": "A:1/A", "component": "A", "body_name": "A", "smt_index": 0, "is_visible": True, "is_ref": False, "material": "Aluminum 6061", "volume_mm3": 1000.0, "area_mm2": 1600.0, "bbox_mm": [0, 0, 0, 10, 10, 10]},
                    {"key": "B:1/B", "component": "B", "body_name": "B", "smt_index": 1, "is_visible": True, "is_ref": False, "material": "Aluminum 6061", "volume_mm3": 1000.0, "area_mm2": 1600.0, "bbox_mm": [10.5, 0, 0, 20.5, 10, 10]},
                    {"key": "C:1/C", "component": "C", "body_name": "C", "smt_index": 2, "is_visible": True, "is_ref": False, "material": "Aluminum 6061", "volume_mm3": 1000.0, "area_mm2": 1600.0, "bbox_mm": [0, 10.5, 0, 10, 20.5, 10]},
                ],
                "neighbor_clearances": [
                    {"a": "A:1/A", "b": "B:1/B", "distance_mm": 0.5},
                ],
            }
            pkt_path = os.path.join(td, "spec_packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump(packet, fh)

            res = cp.verify_cad_parity(clean_design, pkt_path)
            self.assertEqual(res["verdict"], "PASS", f"Unexpected fail: {res['failed_layers']}")
            # Only (A, B) should be measured — NOT (A, C) or (B, C)!
            self.assertEqual(measured, [("A", "B")])


class TestMode2DeduplicationIntentAndVisuals(unittest.TestCase):
    def setUp(self):
        import cad_parity as cp
        cp._SMT_CACHE.clear()
        cp._PACKET_CACHE.clear()

    def tearDown(self):
        import cad_parity as cp
        cp._SMT_CACHE.clear()
        cp._PACKET_CACHE.clear()

    @staticmethod
    def _make_visual_fake_adsk(smt_bodies_factory):
        """Extend parity fake adsk with CustomGraphics, Color, Camera, Viewport, and SaveImageFileOptions."""
        base, tbm = _make_parity_fake_adsk(smt_bodies_factory)
        records = {
            "cg_groups": [],
            "cam_extents": [],
            "saved_tiles": [],
            "color_effects": [],
            "opacity_calls": [],
            "camera_restored": False,
        }

        class _FakeCGBody:
            def __init__(self, tb):
                self.body = tb
                self.color = None

            def setOpacity(self, op, is_unique=True):
                records["opacity_calls"].append((float(op), bool(is_unique)))

        class _FakeCGGroup:
            def __init__(self):
                self.bodies = []
                self.deleted = False

            def addBRepBody(self, tb):
                b = _FakeCGBody(tb)
                self.bodies.append(b)
                return b

            def deleteMe(self):
                self.deleted = True
                return True

        class _FakeCGGroups:
            def add(self):
                g = _FakeCGGroup()
                records["cg_groups"].append(g)
                return g

        class _FakeCamera:
            def __init__(self, tag="cur"):
                self.tag = tag
                self.cameraType = 0
                self.isSmoothTransition = True
                self.isFitView = True
                self.target = ff.FakePoint3D(0, 0, 0)
                self.eye = ff.FakePoint3D(0, 0, 10)
                self.upVector = ff.FakeVector3D(0, 1, 0)
                self.viewExtents = 5.0

        orig_cam = _FakeCamera("orig")

        class _FakeViewport:
            def __init__(self):
                self._cam = orig_cam

            @property
            def camera(self):
                return self._cam

            @camera.setter
            def camera(self, c):
                if c is orig_cam:
                    records["camera_restored"] = True
                else:
                    records["cam_extents"].append(float(c.viewExtents))
                self._cam = c

            def refresh(self):
                return True

            def saveAsImageFileWithOptions(self, opts):
                records["saved_tiles"].append((opts.filename, opts.width, opts.height))
                # Write a minimal valid 2x2 24-bit BMP (valid image for CoreGraphics / PIL / fallback)
                with open(opts.filename, "wb") as fh:
                    # 2x2 uncompressed BMP
                    import struct
                    px = b"\x80\x80\x80\x80\x80\x80\x00\x00" * 2
                    fh.write(struct.pack("<2sIHHI", b"BM", 54 + len(px), 0, 0, 54))
                    fh.write(struct.pack("<IiiHHIIiiII", 40, 2, 2, 1, 24, 0, len(px), 2835, 2835, 0, 0))
                    fh.write(px)
                return True

        class _FakeSaveOpts:
            def __init__(self, filename):
                self.filename = filename
                self.width = 0
                self.height = 0
                self.isAntiAliased = False

        base.core.Color = types.SimpleNamespace(create=lambda r, g, b, a: (r, g, b, a))
        base.core.CameraTypes = types.SimpleNamespace(OrthographicCameraType=0, PerspectiveCameraType=1)
        base.core.SaveImageFileOptions = types.SimpleNamespace(create=lambda fn: _FakeSaveOpts(fn))
        base.fusion.CustomGraphicsBasicMaterialColorEffect = types.SimpleNamespace(
            create=lambda dif, amb, spc, emi, gloss, op: (
                records["color_effects"].append({"dif": dif, "amb": amb, "emi": emi, "opacity": float(op)})
                or {"dif": dif, "amb": amb, "emi": emi, "opacity": float(op)}
            )
        )
        base.fusion.DesignTypes = types.SimpleNamespace(DirectDesignType=0, ParametricDesignType=1)
        base.fusion.FeatureHealthStates = types.SimpleNamespace(
            HealthyFeatureHealthState=0, WarningFeatureHealthState=1, ErrorFeatureHealthState=2, SuppressedFeatureHealthState=3
        )
        app = base.core.Application.get()
        app.activeViewport = _FakeViewport()
        return base, tbm, records, _FakeCGGroups

    def test_is_trivial_axisymmetric_and_parts_deduplication(self):
        import json
        import os
        import tempfile
        from unittest import mock

        import audit_design
        import cad_parity as cp
        import cad_sdk

        # 1. Pure-Python is_trivial_axisymmetric checks
        bushing_rec = {
            "tier1": {
                "face_count": 4,
                "area_by_surface_type_mm2": {"Cylinder": 420.0, "Plane": 180.0},
                "cylinders": [
                    {"diameter_mm": 12.0, "origin_mm": [0.0, 0.0, 0.0], "center_mm": [0.0, 0.0, 5.0], "axis": [0.0, 0.0, 1.0]},
                    {"diameter_mm": 6.0, "origin_mm": [0.0, 0.0, 2.0], "center_mm": [0.0, 0.0, 5.0], "axis": [0.0, 0.0, 1.0]},
                ],
            }
        }
        self.assertTrue(cp.is_trivial_axisymmetric(bushing_rec))

        # Multi-hole prismatic link (non-coaxial cylinders) -> False
        prismatic_link = {
            "tier1": {
                "face_count": 10,
                "area_by_surface_type_mm2": {"Cylinder": 300.0, "Plane": 500.0},
                "cylinders": [
                    {"diameter_mm": 5.0, "center_mm": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0]},
                    {"diameter_mm": 5.0, "center_mm": [20.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0]},
                ],
            }
        }
        self.assertFalse(cp.is_trivial_axisymmetric(prismatic_link))

        # NURBS face present -> False
        nurbs_rec = {
            "tier1": {
                "face_count": 4,
                "area_by_surface_type_mm2": {"Cylinder": 400.0, "Plane": 100.0, "Nurbs": 1.0},
                "cylinders": [],
            }
        }
        self.assertFalse(cp.is_trivial_axisymmetric(nurbs_rec))

        # 2. Instanced component grouped into 1 part_id while root-body soup stays separate + blueprint deduplication
        native_link = types.SimpleNamespace(entityToken="tok-native-link")
        b_inst1 = _make_fake_box_tb("LinkBody", min_cm=(0, 0, 0), max_cm=(2, 2, 1))
        b_inst2 = _make_fake_box_tb("LinkBody", min_cm=(5, 0, 0), max_cm=(7, 2, 1))
        b_inst1.nativeObject = native_link
        b_inst2.nativeObject = native_link
        b_inst1.entityToken, b_inst2.entityToken = "tok-p1", "tok-p2"

        comp_link = types.SimpleNamespace(
            id="c-link", name="ArmLink", entityToken="tok-comp-link", attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]), meshBodies=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, item=lambda i: None, threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
            bRepBodies=ff.FakeCollection([b_inst1]),
        )
        b_inst1.parentComponent = comp_link
        b_inst2.parentComponent = comp_link

        occ1 = types.SimpleNamespace(
            name="ArmLink:1", fullPathName="ArmLink:1", isReferencedComponent=False,
            isVisible=True, isLightBulbOn=True, assemblyContext=None, transform2=ff.FakeMatrix3D(),
            component=comp_link, bRepBodies=ff.FakeCollection([b_inst1]), childOccurrences=ff.FakeCollection([]),
        )
        occ2 = types.SimpleNamespace(
            name="ArmLink:2", fullPathName="ArmLink:2", isReferencedComponent=False,
            isVisible=True, isLightBulbOn=True, assemblyContext=None,
            transform2=ff.FakeMatrix3D([1, 0, 0, 5.0, 0, 1, 0, 0.0, 0, 0, 1, 0.0, 0, 0, 0, 1]),
            component=comp_link, bRepBodies=ff.FakeCollection([b_inst2]), childOccurrences=ff.FakeCollection([]),
        )

        # Two root soup bodies must stay separate
        r_body1 = _make_fake_box_tb("SoupA", min_cm=(0, 5, 0), max_cm=(1, 6, 1))
        r_body2 = _make_fake_box_tb("SoupB", min_cm=(2, 5, 0), max_cm=(3, 6, 1))
        r_body1.entityToken, r_body2.entityToken = "tok-soup-a", "tok-soup-b"

        root = types.SimpleNamespace(
            id="c-root", name="Root", entityToken="tok-root",
            bRepBodies=ff.FakeCollection([r_body1, r_body2]),
            occurrences=ff.FakeCollection([occ1, occ2]),
            allOccurrences=ff.FakeCollection([occ1, occ2]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]), meshBodies=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, item=lambda i: None, threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        r_body1.parentComponent = root
        r_body2.parentComponent = root
        doc = types.SimpleNamespace(name="InstDoc", creationId="dirty-inst", dataFile=None, documentReferences=ff.FakeCollection([]))
        design = types.SimpleNamespace(
            rootComponent=root, parentDocument=doc, designType=1,
            allComponents=ff.FakeCollection([root, comp_link]), timeline=ff.FakeTimeline([]),
        )

        fake_adsk, tbm = _make_parity_fake_adsk(lambda _p: [r_body1, r_body2, b_inst1, b_inst2])
        with ff.patch_adsk([cp, audit_design, cad_sdk], fake_adsk), tempfile.TemporaryDirectory() as td:
            with mock.patch.object(audit_design, "audit", return_value={"cleanup_triage": {"verdict": "CLEAN_SHEET_REMASTER"}}), \
                 mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res = cp.extract_forensic_packet(design, out_dir=td, include_locked_pngs=False)

            self.assertEqual(res["counts"]["custom_visible_bodies"], 4)
            self.assertEqual(res["counts"]["unique_parts"], 3)
            with open(res["spec_packet_path"], "r", encoding="utf-8") as fh:
                pkt = json.load(fh)
            self.assertEqual(len(pkt["custom_bodies"]), 4)
            self.assertEqual(len(pkt["parts"]), 3)

            arm_part = next(p for p in pkt["parts"] if p["component"] == "ArmLink")
            self.assertEqual(arm_part["instance_count"], 2)
            self.assertEqual(arm_part["smt_indices"], [2, 3])
            self.assertEqual(arm_part["canonical_smt_index"], 2)
            self.assertFalse(arm_part["is_root_body"])
            self.assertTrue(os.path.isfile(arm_part["intent_path"]))

            root_parts = [p for p in pkt["parts"] if p["is_root_body"]]
            self.assertEqual(len(root_parts), 2)
            self.assertEqual({p["body_name"] for p in root_parts}, {"SoupA", "SoupB"})

            # inspect_part_blueprints deduplicates ArmLink into 1 blueprint under parts/<part_id>/blueprint.json
            bp_res = cp.inspect_part_blueprints(res["spec_packet_path"])
            self.assertEqual(bp_res["count"], 3)
            arm_bp = os.path.join(arm_part["part_dir"], "blueprint.json")
            arm_dg = os.path.join(arm_part["part_dir"], "blueprint.digest.json")
            self.assertTrue(os.path.isfile(arm_bp))
            self.assertTrue(os.path.isfile(arm_dg))

    def test_bounded_intent_json_direct_parametric_hacks_and_feature_counts(self):
        import json
        import os
        import tempfile
        from unittest import mock

        import audit_design
        import cad_parity as cp
        import cad_sdk

        # 1. Pure-Python packer guarantees <= 1536 bytes under huge synthetic timeline
        huge_intent = {
            "part_id": "giant_housing",
            "design_type": "parametric",
            "ordered_ops": [
                {"op": "ExtrudeFeature", "name": f"Extrude_Long_Feature_Name_{i}", "exprs": [f"wall_t * {i} + 12.345 mm", "45.0 deg", "10.0 mm"]}
                for i in range(60)
            ],
            "fx_expressions": {f"d{i}": f"wall_t * {i + 1} + clearance_mm" for i in range(30)},
            "dirty_hack_flags": ["offset_faces", "split_body"],
            "trust_brep_over_timeline": True,
        }
        packed = cp._pack_part_intent_json(huge_intent, max_bytes=1536)
        self.assertLessEqual(len(json.dumps(packed, separators=(",", ":")).encode("utf-8")), 1536)
        self.assertTrue(packed.get("ops_truncated"))

        # 2. Parametric timeline pass with body attribution, ModelParameter.createdBy (incl. non-numeric text param!),
        #    throwing Joint.entityToken, dirty_hack_flags, and part_feature_counts in one single pass
        comp_a = types.SimpleNamespace(
            id="c-a", name="BracketA", entityToken="tok-comp-a", attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]), meshBodies=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, item=lambda i: None, threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        comp_base = types.SimpleNamespace(
            id="c-b", name="ImportedB", entityToken="tok-comp-b", attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]), meshBodies=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, item=lambda i: None, threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        b_a = _make_fake_box_tb("BodyA")
        b_a.entityToken, b_a.parentComponent = "tok-body-a", comp_a
        b_b = _make_fake_box_tb("BodyB")
        b_b.entityToken, b_b.parentComponent = "tok-body-b", comp_base
        r_s1 = _make_fake_box_tb("Soup1")
        r_s2 = _make_fake_box_tb("Soup2")
        r_s1.entityToken, r_s2.entityToken = "tok-rs1", "tok-rs2"

        occ_a = types.SimpleNamespace(
            name="BracketA:1", fullPathName="BracketA:1", isReferencedComponent=False,
            isVisible=True, isLightBulbOn=True, assemblyContext=None, transform2=ff.FakeMatrix3D(),
            component=comp_a, bRepBodies=ff.FakeCollection([b_a]), childOccurrences=ff.FakeCollection([]),
        )
        occ_b = types.SimpleNamespace(
            name="ImportedB:1", fullPathName="ImportedB:1", isReferencedComponent=False,
            isVisible=True, isLightBulbOn=True, assemblyContext=None, transform2=ff.FakeMatrix3D(),
            component=comp_base, bRepBodies=ff.FakeCollection([b_b]), childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            id="c-root", name="Root", entityToken="tok-root",
            bRepBodies=ff.FakeCollection([r_s1, r_s2]),
            occurrences=ff.FakeCollection([occ_a, occ_b]),
            allOccurrences=ff.FakeCollection([occ_a, occ_b]),
            joints=ff.FakeCollection([]), asBuiltJoints=ff.FakeCollection([]),
            sketches=ff.FakeCollection([]), meshBodies=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, item=lambda i: None, threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        r_s1.parentComponent = root
        r_s2.parentComponent = root

        # Throwing Joint entity & non-numeric text ModelParameter (Empirical Finding #3)
        class _ThrowingJoint:
            objectType = "adsk::fusion::Joint"
            name = "Joint1"
            parentComponent = root

            @property
            def entityToken(self):
                raise RuntimeError("InternalValidationError: Joint has no entityToken")

        class _TextModelParam:
            name = "d_text"
            expression = "M3x0.5"
            createdBy = None

            @property
            def value(self):
                raise RuntimeError("Parameter is not numeric type")

        ent_sk = types.SimpleNamespace(objectType="adsk::fusion::Sketch", name="Sk1", entityToken="tok-sk1", parentComponent=comp_a)
        ent_ext = types.SimpleNamespace(
            objectType="adsk::fusion::ExtrudeFeature", name="PadMain", entityToken="tok-ext1",
            parentComponent=comp_a, bodies=ff.FakeCollection([b_a]),
        )
        ent_hole = types.SimpleNamespace(
            objectType="adsk::fusion::HoleFeature", name="MountHole", entityToken="tok-hole1",
            parentComponent=comp_a, participantBodies=ff.FakeCollection([b_a]),
        )
        ent_fil = types.SimpleNamespace(
            objectType="adsk::fusion::FilletFeature", name="EdgeFillet", entityToken="tok-fil1",
            parentComponent=comp_a, bodies=ff.FakeCollection([b_a]),
        )
        ent_base = types.SimpleNamespace(
            objectType="adsk::fusion::BaseFeature", name="BaseFeature1", entityToken="tok-bf1",
            parentComponent=comp_base, bodies=ff.FakeCollection([b_b]),
        )
        ent_df = types.SimpleNamespace(
            objectType="adsk::fusion::DeleteFaceFeature", name="DeleteFace1", entityToken="tok-df1",
            parentComponent=root, bodies=ff.FakeCollection([r_s1]),
        )
        ent_r2 = types.SimpleNamespace(
            objectType="adsk::fusion::ExtrudeFeature", name="Soup2Pad", entityToken="tok-r2ext",
            parentComponent=root, bodies=ff.FakeCollection([r_s2]),
        )

        def _tlo(idx, ent, sup=False, health=0):
            return types.SimpleNamespace(
                index=idx, isGroup=False, parentGroup=None, entity=ent,
                name=getattr(ent, "name", f"Op{idx}"), isSuppressed=sup, healthState=health,
            )

        tl_items = [
            _tlo(0, ent_sk),
            _tlo(1, ent_ext),
            _tlo(2, ent_hole),   # HoleFeature excluded from part_feature_counts
            _tlo(3, ent_fil),
            _tlo(4, ent_base),   # BaseFeature omits ImportedB from part_feature_counts & sets base_feature hack
            _tlo(5, ent_df, health=2),  # DeleteFace + unhealthy on Soup1 ONLY (not Soup2!)
            _tlo(6, ent_r2),     # Clean extrude on Soup2 ONLY
            _tlo(7, _ThrowingJoint()),
        ]
        tp = _TextModelParam()
        tp.createdBy = ent_ext
        all_params = [
            types.SimpleNamespace(name="d1", expression="wall_t + 2 mm", createdBy=ent_ext),
            types.SimpleNamespace(name="d2", expression="0.0 deg", createdBy=ent_ext),  # trivial, skipped
            types.SimpleNamespace(name="d3", expression="3 mm", createdBy=ent_fil),
            tp,  # non-numeric .value must NOT crash!
        ]
        user_params = [types.SimpleNamespace(name="wall_t", expression="4 mm")]

        doc = types.SimpleNamespace(name="ParamDoc", creationId="dirty-param", dataFile=None, documentReferences=ff.FakeCollection([]))
        design = types.SimpleNamespace(
            rootComponent=root, parentDocument=doc, designType=1,
            allComponents=ff.FakeCollection([root, comp_a, comp_base]),
            timeline=ff.FakeTimeline(tl_items),
            allParameters=ff.FakeCollection(all_params),
            userParameters=ff.FakeCollection(user_params),
        )

        fake_adsk, _, _, _ = self._make_visual_fake_adsk(lambda _p: [r_s1, r_s2, b_a, b_b])
        with ff.patch_adsk([cp, audit_design, cad_sdk], fake_adsk), tempfile.TemporaryDirectory() as td:
            with mock.patch.object(audit_design, "audit", return_value={"cleanup_triage": {"verdict": "CLEAN_SHEET_REMASTER"}}), \
                 mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res = cp.extract_forensic_packet(design, out_dir=td, include_locked_pngs=False)

            with open(res["spec_packet_path"], "r", encoding="utf-8") as fh:
                pkt = json.load(fh)

            # part_feature_counts computed in same single pass: BracketA has Extrude+Fillet=2 (Sketch & Hole excluded); ImportedB excluded (BaseFeature)
            self.assertEqual(pkt["part_feature_counts"], {"BracketA": 2})

            by_pid = {}
            for p in pkt["parts"]:
                with open(p["intent_path"], "r", encoding="utf-8") as fh:
                    by_pid[p["part_id"]] = json.load(fh)
            int_a = by_pid["bracketa"]
            self.assertEqual(int_a["design_type"], "parametric")
            self.assertEqual(int_a["fx_expressions"], {"d1": "wall_t + 2 mm"})
            self.assertFalse(int_a["trust_brep_over_timeline"])
            ext_op = next(o for o in int_a["ordered_ops"] if o["op"] == "ExtrudeFeature")
            self.assertIn("wall_t + 2 mm", ext_op["exprs"])
            self.assertNotIn("0.0 deg", ext_op["exprs"])

            int_b = by_pid["importedb"]
            self.assertIn("base_feature", int_b["dirty_hack_flags"])
            self.assertTrue(int_b["trust_brep_over_timeline"])

            # Root-body soup cleanly isolated between Soup1 (DeleteFace+unhealthy) and Soup2 (Extrude only)
            int_s1, int_s2 = by_pid["soup1"], by_pid["soup2"]
            self.assertIn("delete_face", int_s1["dirty_hack_flags"])
            self.assertIn("unhealthy_feature", int_s1["dirty_hack_flags"])
            self.assertIn("root_body_soup", int_s1["dirty_hack_flags"])
            self.assertTrue(int_s1["trust_brep_over_timeline"])
            self.assertNotIn("delete_face", int_s2["dirty_hack_flags"])
            self.assertEqual([o["op"] for o in int_s2["ordered_ops"]], ["ExtrudeFeature"])

            # 3. Direct Modeling fallback when designType == DirectDesignType (0)
            design.designType = 0
            with mock.patch.object(audit_design, "audit", return_value={"cleanup_triage": {"verdict": "CLEAN_SHEET_REMASTER"}}), \
                 mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res_dm = cp.extract_forensic_packet(design, out_dir=os.path.join(td, "dm"), include_locked_pngs=False)
            with open(res_dm["spec_packet_path"], "r", encoding="utf-8") as fh:
                pkt_dm = json.load(fh)
            self.assertEqual(pkt_dm["part_feature_counts"], {})
            for p in pkt_dm["parts"]:
                with open(p["intent_path"], "r", encoding="utf-8") as fh:
                    d_int = json.load(fh)
                self.assertEqual(d_int["design_type"], "direct")
                self.assertEqual(d_int["dirty_hack_flags"], ["direct_modeling"])
                self.assertTrue(d_int["trust_brep_over_timeline"])

    def test_render_part_reference_skip_cache_safety_extents_and_cleanup(self):
        import json
        import os
        import tempfile

        import _part_visuals as pv
        import cad_parity as cp
        import cad_sdk

        # Tiny 0.5 mm (0.05 cm) cube to verify 2 mm (0.2 cm) extents floor!
        bushing_tb = _make_fake_box_tb("BushingBody", min_cm=(0.0, 0.0, 0.0), max_cm=(1.0, 1.0, 1.0))
        tiny_tb = _make_fake_box_tb("TinyPart", min_cm=(0.0, 0.0, 0.0), max_cm=(0.05, 0.05, 0.05))
        fake_adsk, tbm, records, FakeCGGroups = self._make_visual_fake_adsk(lambda _p: [bushing_tb, tiny_tb])

        lit_occ = types.SimpleNamespace(name="Existing:1", isLightBulbOn=True, isValid=True)
        lit_body = types.SimpleNamespace(name="RootSolid", isLightBulbOn=True, isValid=True)
        off_occ = types.SimpleNamespace(name="Hidden:1", isLightBulbOn=False, isValid=True)
        root = types.SimpleNamespace(
            name="Root",
            occurrences=ff.FakeCollection([lit_occ, off_occ]),
            bRepBodies=ff.FakeCollection([lit_body]),
            customGraphicsGroups=FakeCGGroups(),
        )
        clean_design = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=types.SimpleNamespace(name="CleanDoc", creationId="clean-777"),
        )
        dirty_design = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=types.SimpleNamespace(name="DirtyDoc", creationId="dirty-111"),
        )

        with ff.patch_adsk([cp, pv, cad_sdk], fake_adsk), tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"SMT_V1")
            bushing_dir = os.path.join(td, "parts", "bushing")
            bracket_dir = os.path.join(td, "parts", "tiny_bracket")
            pkt = {
                "meta": {"document_name": "DirtyDoc", "creation_id": "dirty-111"},
                "smt_path": smt_path,
                "custom_bodies": [
                    {"key": "Bushing:1/B1", "component": "Bushing", "body_name": "B1", "smt_index": 0, "is_visible": True},
                    {"key": "TinyBracket:1/TinyPart", "component": "TinyBracket", "body_name": "TinyPart", "smt_index": 1, "is_visible": True},
                ],
                "parts": [
                    {
                        "part_id": "bushing", "component": "Bushing", "body_name": "B1",
                        "canonical_smt_index": 0, "smt_indices": [0], "instance_count": 1,
                        "is_visible": True, "is_trivial_axisymmetric": True, "part_dir": bushing_dir,
                    },
                    {
                        "part_id": "tiny_bracket", "component": "TinyBracket", "body_name": "TinyPart",
                        "canonical_smt_index": 1, "smt_indices": [1], "instance_count": 1,
                        "is_visible": True, "is_trivial_axisymmetric": False, "part_dir": bracket_dir,
                    },
                ],
            }
            pkt_path = os.path.join(td, "spec_packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump(pkt, fh)

            # 1. Refuses same document as Dirty unless allow_same_document=True
            with self.assertRaises(RuntimeError):
                cp.render_part_reference(dirty_design, pkt_path, "tiny_bracket")

            # 2. Skips trivial axisymmetric unless force=True
            r_skip = cp.render_part_reference(clean_design, pkt_path, "bushing")
            self.assertTrue(r_skip["skipped"])
            self.assertEqual(r_skip["reason"], "trivial_axisymmetric")
            self.assertIsNone(r_skip["sheet_path"])
            self.assertEqual(tbm.create_from_file_calls, 0)

            # 3. Renders non-trivial part, enforces 2 mm (0.2 cm) extents floor, cleans up CG group & restores light bulbs
            r1 = cp.render_part_reference(clean_design, pkt_path, "tiny_bracket")
            self.assertFalse(r1["skipped"])
            self.assertFalse(r1["cache_hit"])
            self.assertTrue(os.path.isfile(r1["sheet_path"]))
            self.assertEqual(len(records["saved_tiles"]), 4)
            self.assertTrue(all(e >= 0.2 - 1e-9 for e in records["cam_extents"]))
            self.assertTrue(all(g.deleted for g in records["cg_groups"]))
            self.assertTrue(lit_occ.isLightBulbOn)
            self.assertTrue(lit_body.isLightBulbOn)
            self.assertFalse(off_occ.isLightBulbOn)
            self.assertTrue(records["camera_restored"])

            # 4. Cache hit on repeat call makes ZERO additional Fusion / viewport calls
            n_tiles_before = len(records["saved_tiles"])
            r2 = cp.render_part_reference(clean_design, pkt_path, "tiny_bracket")
            self.assertTrue(r2["cache_hit"])
            self.assertEqual(r2["sheet_path"], r1["sheet_path"])
            self.assertEqual(len(records["saved_tiles"]), n_tiles_before)

            # 5. Cache invalidates when .smt size changes, and force=True overrides skip on trivial axisymmetric
            with open(smt_path, "wb") as fh:
                fh.write(b"SMT_V2_LONGER")
            r3 = cp.render_part_reference(clean_design, pkt_path, "tiny_bracket")
            self.assertFalse(r3["cache_hit"])
            self.assertEqual(len(records["saved_tiles"]), n_tiles_before + 4)

            r_force = cp.render_part_reference(clean_design, pkt_path, "bushing", force=True)
            self.assertFalse(r_force["skipped"])
            self.assertTrue(os.path.isfile(r_force["sheet_path"]))

    def test_verify_part_parity_xor_overlay_only_on_fail(self):
        import json
        import os
        import tempfile

        import _part_visuals as pv
        import audit_design
        import cad_parity as cp
        import cad_sdk

        old_tb = _make_fake_box_tb("Plate", min_cm=(0, 0, 0), max_cm=(2, 2, 1), vol_cm3=4.0)
        new_body = _make_fake_box_tb("Plate", min_cm=(0, 0, 0), max_cm=(2, 2, 1), vol_cm3=4.0)
        fake_adsk, tbm, records, FakeCGGroups = self._make_visual_fake_adsk(lambda _p: [old_tb])

        comp = types.SimpleNamespace(
            id="c-plate", name="Plate", attributes=ff.FakeAttributes(),
            sketches=ff.FakeCollection([]),
            features=types.SimpleNamespace(count=0, item=lambda i: None, threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
        )
        new_body.parentComponent = comp
        occ = types.SimpleNamespace(
            name="Plate:1", fullPathName="Plate:1", isReferencedComponent=False,
            isVisible=True, isLightBulbOn=True, isValid=True, assemblyContext=None,
            transform2=ff.FakeMatrix3D(), component=comp,
            bRepBodies=ff.FakeCollection([new_body]), childOccurrences=ff.FakeCollection([]),
        )
        root = types.SimpleNamespace(
            id="c-root", name="Root",
            bRepBodies=ff.FakeCollection([]),
            occurrences=ff.FakeCollection([occ]),
            features=types.SimpleNamespace(threadFeatures=ff.FakeCollection([]), holeFeatures=ff.FakeCollection([])),
            customGraphicsGroups=FakeCGGroups(),
        )
        clean_design = types.SimpleNamespace(
            rootComponent=root,
            parentDocument=types.SimpleNamespace(name="CleanDoc", creationId="clean-ov"),
        )

        with ff.patch_adsk([cp, pv, audit_design, cad_sdk], fake_adsk), tempfile.TemporaryDirectory() as td:
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"SMT_OV")
            part_dir = os.path.join(td, "parts", "plate")
            os.makedirs(part_dir, exist_ok=True)
            pkt = {
                "meta": {"document_name": "DirtyDoc", "creation_id": "dirty-ov"},
                "smt_path": smt_path,
                "custom_bodies": [{
                    "key": "Plate:1/Plate", "component": "Plate", "body_name": "Plate", "smt_index": 0,
                    "is_visible": True, "is_ref": False, "material": "Aluminum 6061",
                    "volume_mm3": 4000.0, "area_mm2": 1600.0, "bbox_mm": [0, 0, 0, 20, 20, 10], "com_mm": [10, 10, 5],
                }],
                "parts": [{
                    "part_id": "plate", "component": "Plate", "body_name": "Plate",
                    "canonical_smt_index": 0, "smt_indices": [0], "instance_count": 1,
                    "is_visible": True, "is_trivial_axisymmetric": False, "part_dir": part_dir,
                }],
            }
            pkt_path = os.path.join(td, "spec_packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump(pkt, fh)

            # 1. PASS -> xor_overlay_path is None, no CustomGraphics group created
            res_pass = cp.verify_part_parity(
                clean_design, "Plate", pkt_path, check_neighbors=False, check_dfm=False, check_coaxial=False, check_hygiene=False,
            )
            self.assertEqual(res_pass["verdict"], "PASS")
            self.assertIsNone(res_pass["xor_overlay_path"])
            self.assertEqual(records["cg_groups"], [])
            self.assertNotIn("_missing_body", res_pass)
            self.assertNotIn("_extra_body", res_pass)

            # 2. FAIL with XOR missing & extra lumps -> renders translucent gray + opaque red + opaque cyan overlay!
            big_lump = types.SimpleNamespace(
                volume=0.1, area=1.2,
                boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (0.5, 0.5, 0.4)),
                faces=ff.FakeCollection([types.SimpleNamespace(area=1.2, centroid=ff.FakePoint3D(0.25, 0.25, 0.2), geometry=types.SimpleNamespace(surfaceType=0))]),
            )

            def _diff_fail(target, tool, op):
                if op == 2:
                    target.lumps = ff.FakeCollection([big_lump])
                    target.volume = 0.1
                return True

            tbm.booleanOperation = _diff_fail
            res_fail = cp.verify_part_parity(
                clean_design, "Plate", pkt_path, check_neighbors=False, check_dfm=False, check_coaxial=False, check_hygiene=False,
            )
            self.assertEqual(res_fail["verdict"], "FAIL")
            self.assertEqual(res_fail["xor_overlay_path"], os.path.join(part_dir, "xor_overlay.jpg"))
            self.assertTrue(os.path.isfile(res_fail["xor_overlay_path"]))
            self.assertNotIn("_missing_body", res_fail)
            self.assertNotIn("_extra_body", res_fail)
            self.assertEqual(len(records["cg_groups"]), 1)
            self.assertTrue(records["cg_groups"][0].deleted)
            self.assertIn((0.32, True), records["opacity_calls"])
            difs = [e["dif"] for e in records["color_effects"]]
            self.assertIn((170, 176, 184, 255), difs)
            self.assertIn((235, 45, 45, 255), difs)
            self.assertIn((0, 200, 235, 255), difs)
            self.assertTrue(occ.isLightBulbOn)

    def test_patch_c_spec_from_digest_preserves_unmatched_small_holes(self):
        base_digest = {
            "component": "MountPlate",
            "material": "Aluminum 6061",
            "frame": {
                "origin_mm": [0.0, 0.0, 0.0],
                "u1": [1.0, 0.0, 0.0],
                "u2": [0.0, 1.0, 0.0],
                "u3": [0.0, 0.0, 1.0],
            },
            "bbox_mm": [0.0, 0.0, 0.0, 50.0, 30.0, 6.0],
            "slices": [{
                "coord_mm": 0.0,
                "faces": [{
                    "area_mm2": 1400.0,
                    "loops": [
                        {
                            "outer": True,
                            "loops_2d": [[
                                ["L", 0.0, 0.0, 50.0, 0.0],
                                ["L", 50.0, 0.0, 50.0, 30.0],
                                ["L", 50.0, 30.0, 0.0, 30.0],
                                ["L", 0.0, 30.0, 0.0, 0.0],
                            ]],
                        },
                        {"outer": False, "loops_2d": [[["C", 10.0, 15.0, 2.0]]]},
                        {"outer": False, "loops_2d": [[["C", 35.0, 15.0, 2.0]]]},
                    ],
                }],
            }],
            "hole_ops": [],
        }

        # 1. Empty hole_ops -> BOTH r=2 through-holes stay subtracted in the base shape
        spec_empty = cb.spec_from_digest(base_digest, include_holes=True)
        sh_empty = spec_empty["ops"][0]["shape"]
        self.assertTrue(sh_empty.contains(25.0, 15.0))
        self.assertFalse(sh_empty.contains(10.0, 15.0))
        self.assertFalse(sh_empty.contains(35.0, 15.0))

        # 2. hole_ops matches only (10, 15) -> (10, 15) promoted to HoleFeature; unmatched (35, 15) stays cut!
        digest_one = dict(base_digest, hole_ops=[{
            "op": "holes", "axis": [0, 0, 1], "dia_mm": 4.0, "origins_mm": [[10.0, 15.0, 0.0]],
        }])
        spec_one = cb.spec_from_digest(digest_one, include_holes=True)
        sh_one = spec_one["ops"][0]["shape"]
        self.assertTrue(sh_one.contains(10.0, 15.0))
        self.assertFalse(sh_one.contains(35.0, 15.0))
        hole_ops_emitted = [op for op in spec_one["ops"] if op["op"] == "holes"]
        self.assertEqual(len(hole_ops_emitted), 1)
        self.assertEqual(hole_ops_emitted[0]["points"], [(10.0, 15.0)])

        # 3. include_holes=False -> BOTH r=2 holes stay cut in base shape even when hole_ops lists one
        spec_no_holes = cb.spec_from_digest(digest_one, include_holes=False)
        sh_no_holes = spec_no_holes["ops"][0]["shape"]
        self.assertFalse(sh_no_holes.contains(10.0, 15.0))
        self.assertFalse(sh_no_holes.contains(35.0, 15.0))
        self.assertEqual([op for op in spec_no_holes["ops"] if op["op"] == "holes"], [])

    def test_patch_c_extract_unlinks_blueprint_digest_and_verify_rejects_stale_blueprint(self):
        import json
        import os
        import tempfile
        import types
        from unittest import mock
        import cad_parity as cp
        fake_adsk = ff.build_fake_adsk()

        with tempfile.TemporaryDirectory() as td:
            part_dir = os.path.join(td, "parts", "plate")
            os.makedirs(part_dir, exist_ok=True)
            smt_path = os.path.join(td, "baseline.smt")
            with open(smt_path, "wb") as fh:
                fh.write(b"fake-smt-v2")
            st = os.stat(smt_path)

            # 1. verify_part_parity rejects stale cross-model blueprint.json (mismatched creation_id)
            stale_bp_path = os.path.join(part_dir, "blueprint.json")
            stale_bp = {
                "schema_version": "1.2",
                "creation_id": "OTHER-DOC-STALE",
                "smt_mtime_ns": int(st.st_mtime_ns),
                "smt_size": int(st.st_size),
                "frame": {"origin_mm": [0, 0, 0], "u1": [1, 0, 0], "u2": [0, 1, 0], "u3": [0, 0, 1]},
                "hole_stacks": [],
                "planar_levels": [],
            }
            with open(stale_bp_path, "w", encoding="utf-8") as fh:
                json.dump(stale_bp, fh)

            pkt = {
                "meta": {"creation_id": "CURRENT-DOC-1", "up_axis": [0, 0, 1]},
                "smt_path": smt_path,
                "custom_bodies": [{
                    "key": "Plate:1/Plate", "component": "Plate", "body_name": "Plate", "smt_index": 0,
                    "is_visible": True, "is_ref": False, "material": "Aluminum 6061",
                    "volume_mm3": 4000.0, "area_mm2": 1600.0, "bbox_mm": [0, 0, 0, 20, 20, 10], "com_mm": [10, 10, 5],
                }],
                "parts": [{
                    "part_id": "plate", "component": "Plate", "body_name": "Plate",
                    "canonical_smt_index": 0, "smt_indices": [0], "instance_count": 1,
                    "is_visible": True, "is_trivial_axisymmetric": False, "part_dir": part_dir,
                }],
            }
            pkt_path = os.path.join(td, "spec_packet.json")
            with open(pkt_path, "w", encoding="utf-8") as fh:
                json.dump(pkt, fh)

            plate_comp = types.SimpleNamespace(
                id="c1", name="Plate", sketches=ff.FakeCollection([]), features=ff.FakeCollection([]),
            )
            live_body = types.SimpleNamespace(
                name="Plate", isSolid=True, isVisible=True, volume=4.0, area=16.0,
                boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 1.0)),
                faces=ff.FakeCollection([]), edges=ff.FakeCollection([]),
                material=types.SimpleNamespace(name="Aluminum 6061"),
                parentComponent=plate_comp,
            )
            plate_occ = types.SimpleNamespace(
                name="Plate:1", fullPathName="Plate:1", isVisible=True, isLightBulbOn=True,
                isReferencedComponent=False, component=plate_comp,
                bRepBodies=ff.FakeCollection([live_body]),
                childOccurrences=ff.FakeCollection([]),
            )
            live_rec = dict(pkt["custom_bodies"][0])
            clean_design = types.SimpleNamespace(
                parentDocument=types.SimpleNamespace(name="CleanPlate", creationId="clean-1"),
                rootComponent=types.SimpleNamespace(
                    occurrences=ff.FakeCollection([plate_occ]),
                    bRepBodies=ff.FakeCollection([]),
                ),
            )
            fake_cmp = {
                "status": "FAIL", "parity_method": "asm_xor", "missing_vol_mm3": 50.0,
                "extra_vol_mm3": 0.0, "sliver_noise_mm3": 0.0, "hausdorff_mm": 0.0,
                "unwaived_defects": 1, "waived_defects": 0, "shifted_pairs": [],
                "defects": [{"severity": "FAIL", "kind": "missing_material", "center_mm": [5, 5, 5], "bbox_mm": [4, 4, 4, 6, 6, 6], "volume_mm3": 50.0}],
                "problem_faces": [{"kind": "missing_material", "vol_mm3": 50.0}],
                "reasons": ["1 unwaived XOR defect lump(s)"],
            }
            def _export_smt(bodies, p):
                with open(p, "wb") as _ef:
                    _ef.write(b"smt")
                return True

            tbm = types.SimpleNamespace(
                copy=lambda b: types.SimpleNamespace(volume=4.0),
                exportToFile=_export_smt,
            )
            fake_adsk.fusion.TemporaryBRepManager = types.SimpleNamespace(get=lambda: tbm)
            with (
                ff.patch_adsk([cp], fake_adsk),
                mock.patch.object(cp, "_load_smt_bodies_cached", return_value=[types.SimpleNamespace(volume=4.0)]),
                mock.patch.object(cp, "_compare_body_group_xor", return_value=dict(fake_cmp)),
                mock.patch.object(cp, "_attribute_xor_defects", side_effect=lambda d, b: d) as m_attr,
            ):
                cp.verify_part_parity(
                    clean_design, "Plate", pkt_path,
                    check_neighbors=False, check_dfm=False, check_coaxial=False, check_hygiene=False,
                    render_overlay_on_fail=False,
                )
                self.assertEqual(m_attr.call_count, 0)

                # Updating blueprint.json to match current creation_id / smt_mtime_ns / smt_size allows attribution
                fresh_bp = dict(stale_bp, creation_id="CURRENT-DOC-1")
                with open(stale_bp_path, "w", encoding="utf-8") as fh:
                    json.dump(fresh_bp, fh)
                cp.verify_part_parity(
                    clean_design, "Plate", pkt_path,
                    check_neighbors=False, check_dfm=False, check_coaxial=False, check_hygiene=False,
                    render_overlay_on_fail=False,
                )
                self.assertEqual(m_attr.call_count, 1)

            # 2. extract_forensic_packet unlinks stale blueprint.digest.json as well as blueprint.json & digest.json
            stale_files = [
                os.path.join(part_dir, "blueprint.json"),
                os.path.join(part_dir, "blueprint.digest.json"),
                os.path.join(part_dir, "digest.json"),
            ]
            for sf in stale_files:
                with open(sf, "w", encoding="utf-8") as fh:
                    fh.write("{}")

            doc = types.SimpleNamespace(name="DirtyPlate", creationId="CURRENT-DOC-1", dataFile=None)
            dirty_design = types.SimpleNamespace(parentDocument=doc, rootComponent=types.SimpleNamespace(occurrences=ff.FakeCollection([])))
            parts_idx = [{
                "part_id": "plate", "component": "Plate", "body_name": "Plate",
                "canonical_smt_index": 0, "smt_indices": [0], "instance_count": 1,
                "is_visible": True, "is_trivial_axisymmetric": False,
                "part_dir": part_dir, "intent_path": os.path.join(part_dir, "intent.json"),
            }]
            import audit_design as _ad_mod
            with (
                ff.patch_adsk([cp], fake_adsk),
                mock.patch.object(_ad_mod, "audit", return_value={"verdict": "PASS", "interferences": [], "fastener_crash_interferences": [], "unhealthy_features": [], "sliver_or_surface_bodies": []}),
                mock.patch.object(_ad_mod, "classify_cleanup_triage", return_value={"recommended_mode": "mode2_remaster"}),
                mock.patch.object(cp, "_collect_live_custom_and_cots", return_value=([(live_body, live_rec)], [], [], [])),
                mock.patch.object(cp, "_extract_thread_metadata", return_value=[]),
                mock.patch.object(cp, "_extract_kinematic_joints", return_value=[]),
                mock.patch.object(cp, "_extract_neighbor_clearances", return_value=[]),
                mock.patch.object(cp, "_extract_coaxial_stacks", return_value=[]),
                mock.patch.object(cp, "_detect_special_features", return_value=[]),
                mock.patch.object(cp, "_build_parts_index", return_value=(parts_idx, {}, {}, {}, {})),
                mock.patch.object(cp, "_extract_parts_intent_and_counts", return_value=({"plate": {}}, {})),
            ):
                cp.extract_forensic_packet(dirty_design, out_dir=td, include_locked_pngs=False, up_axis=(0, 0, 1))
            for sf in stale_files:
                self.assertFalse(os.path.exists(sf), f"stale file should be unlinked: {sf}")

    def test_validate_part_spec_blocks_hand_modeled_standard_fasteners_unless_waived(self):
        # Standard catalog fastener spec fails strict_hygiene preflight
        for bad_name in ("M3_SHCS_12mm", "DIN 912 M4x10", "M3_Hex_Nut", "Flat_Washer_M4"):
            with self.subTest(bad_name=bad_name):
                res = cb.validate_part_spec({"name": bad_name, "ops": []}, strict_hygiene=True)
                self.assertFalse(res["ok"])
                codes = {e["code"] for e in res["hygiene_errors"]}
                self.assertIn("HYGIENE_HAND_MODELED_FASTENER", codes)

        # Empty/whitespace waiver does NOT bypass the gate
        res_blank = cb.validate_part_spec(
            {"name": "M3_SHCS_12mm", "allow_custom_fastener": "   ", "ops": []},
            strict_hygiene=True,
        )
        self.assertFalse(res_blank["ok"])
        self.assertIn("HYGIENE_HAND_MODELED_FASTENER", {e["code"] for e in res_blank["hygiene_errors"]})

        # Explicit non-empty waiver passes preflight
        res_waived = cb.validate_part_spec(
            {"name": "M3_SHCS_12mm", "allow_custom_fastener": "Custom left-hand titanium shoulder screw", "ops": []},
            strict_hygiene=True,
        )
        self.assertTrue(res_waived["ok"])
        self.assertEqual(res_waived["hygiene_errors"], [])

        # strict_hygiene=False skips the hygiene check
        res_relaxed = cb.validate_part_spec({"name": "M3_SHCS_12mm", "ops": []}, strict_hygiene=False)
        self.assertTrue(res_relaxed["ok"])

        # Structural hosts & non-fastener COTS are NOT blocked
        for ok_name in ("M3_Nut_Trap", "Motor_Mount_Flange", "M3_Heat_Set_Insert", "Z_Lead_Screw"):
            with self.subTest(ok_name=ok_name):
                res_ok = cb.validate_part_spec({"name": ok_name, "ops": []}, strict_hygiene=True)
                self.assertTrue(res_ok["ok"])


if __name__ == "__main__":
    unittest.main()

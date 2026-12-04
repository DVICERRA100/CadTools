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

        # Verify default parameter contracts (Items 1, 2, 15)
        self.assertIs(inspect.signature(cp.extract_forensic_packet).parameters["include_part_blueprints"].default, False)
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
            # 1. Default include_part_blueprints=False -> skips eager slicing even on CLEAN_SHEET_REMASTER
            with mock.patch.object(
                audit_design, "audit", return_value={"cleanup_triage": {"verdict": "CLEAN_SHEET_REMASTER"}}
            ), mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res_default = cp.extract_forensic_packet(design, out_dir=os.path.join(td, "d1"), include_locked_pngs=False)
                self.assertEqual(res_default["counts"]["part_blueprints"], 0)

            # 2. include_part_blueprints=True on SURGICAL_REWRITE -> STILL skips eager slicing!
            with mock.patch.object(
                audit_design, "audit", return_value={"cleanup_triage": {"verdict": "SURGICAL_REWRITE"}}
            ), mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res_surg = cp.extract_forensic_packet(
                    design, out_dir=os.path.join(td, "d2"), include_locked_pngs=False, include_part_blueprints=True
                )
                self.assertEqual(res_surg["counts"]["part_blueprints"], 0)

            # 3. include_part_blueprints=True on CLEAN_SHEET_REMASTER -> writes .json AND minified .digest.json + single-pass faces!
            body.faces.item_reads = 0
            out_remaster = os.path.join(td, "d3")
            with mock.patch.object(
                audit_design, "audit", return_value={"cleanup_triage": {"verdict": "CLEAN_SHEET_REMASTER"}}
            ), mock.patch.object(cad_sdk, "load_brief", return_value={"up_axis": [0, 0, 1]}):
                res_rem = cp.extract_forensic_packet(
                    design, out_dir=out_remaster, include_locked_pngs=False, include_part_blueprints=True
                )
            self.assertEqual(res_rem["counts"]["part_blueprints"], 1)
            with open(res_rem["spec_packet_path"], "r", encoding="utf-8") as fh:
                pkt = json.load(fh)
            entry = pkt["part_blueprints"][0]
            self.assertTrue(os.path.isfile(entry["blueprint_path"]))
            self.assertTrue(entry["digest_path"].endswith(".digest.json"))
            self.assertTrue(os.path.isfile(entry["digest_path"]))
            # Verify minified separators=(",", ":") in digest file
            with open(entry["digest_path"], "r", encoding="utf-8") as fh:
                raw_digest_txt = fh.read()
            self.assertNotIn("\n", raw_digest_txt)
            digest_obj = json.loads(raw_digest_txt)
            self.assertEqual(digest_obj["digest_path"], entry["digest_path"])
            self.assertEqual(digest_obj["blueprint_path"], entry["blueprint_path"])
            # Verify extract_part_blueprint walks tb.faces in a SINGLE pass (2 faces read once, not twice!)
            self.assertEqual(body.faces.item_reads, 4)  # 2 from live Tier-1 + 2 from single-pass extract_part_blueprint
            tb_single = _make_fake_box_tb("SinglePass")
            cp.extract_part_blueprint(fake_adsk.fusion.TemporaryBRepManager.get(), tb_single, {"smt_index": 0})
            self.assertEqual(tb_single.faces.item_reads, 2)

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


if __name__ == "__main__":
    unittest.main()

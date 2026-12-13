"""Behavioral unit tests for V5 audit engine fixes:
1. Brownfield baseline timeline/occurrence scoping & Fusion component-insert whitespace fix.
2. Mechanical fastener stack-up checks (planar seat, radial bearing ledge, PCB termination, thread engagement).
3. Keep-out & pairwise interference 3D AABB pre-filter + intra-baseline COTS batch skipping.
"""

from __future__ import annotations

import json
import math
import types
import unittest

import _helpers  # noqa: F401 - adds scripts/ to sys.path
import fakes_fusion as ff

import audit_design


class _FullVec(ff.FakeVector3D):
    @property
    def length(self):
        return math.sqrt(self.x ** 2 + self.y ** 2 + self.z ** 2)

    def dotProduct(self, other):
        return self.x * other.x + self.y * other.y + self.z * other.z

    def crossProduct(self, other):
        return _FullVec(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )


def _mk_fake_adsk():
    fake = ff.build_fake_adsk()
    fake.core.Vector3D = _FullVec
    fake.fusion.PointContainment = types.SimpleNamespace(
        PointInsidePointContainment=0,
        PointOnPointContainment=1,
        PointOutsidePointContainment=2,
    )
    fake.core.Application.get().measureManager = None
    return fake


def _mk_plane_face(normal_xyz, point_mm, bbox_mm):
    """Create a behavioral planar BRepFace fake (Fusion cm units internally)."""
    nx, ny, nz = normal_xyz
    pt = ff.FakePoint3D(point_mm[0] * 0.1, point_mm[1] * 0.1, point_mm[2] * 0.1)
    bb = ff.FakeBoundingBox3D(
        (bbox_mm[0] * 0.1, bbox_mm[1] * 0.1, bbox_mm[2] * 0.1),
        (bbox_mm[3] * 0.1, bbox_mm[4] * 0.1, bbox_mm[5] * 0.1),
    )
    return types.SimpleNamespace(
        geometry=types.SimpleNamespace(surfaceType=0, normal=ff.FakeVector3D(nx, ny, nz)),
        pointOnFace=pt,
        boundingBox=bb,
        evaluator=types.SimpleNamespace(getNormalAtPoint=lambda _p: (True, ff.FakeVector3D(nx, ny, nz))),
    )


def _mk_cyl_face(origin_mm, axis_xyz, dia_mm, bbox_mm, *, is_threaded: bool = False):
    """Create a behavioral cylindrical BRepFace fake (Fusion cm units internally)."""
    ox, oy, oz = origin_mm
    ax, ay, az = axis_xyz
    r_cm = (dia_mm * 0.5) * 0.1
    bb = ff.FakeBoundingBox3D(
        (bbox_mm[0] * 0.1, bbox_mm[1] * 0.1, bbox_mm[2] * 0.1),
        (bbox_mm[3] * 0.1, bbox_mm[4] * 0.1, bbox_mm[5] * 0.1),
    )
    return types.SimpleNamespace(
        geometry=types.SimpleNamespace(
            surfaceType=1,
            radius=r_cm,
            axis=ff.FakeVector3D(ax, ay, az),
            origin=ff.FakePoint3D(ox * 0.1, oy * 0.1, oz * 0.1),
        ),
        boundingBox=bb,
        is_threaded=is_threaded,
    )


def _mk_bolt_body(
    name: str,
    *,
    x_mm: float = 0.0,
    y_mm: float = 0.0,
    seat_z_mm: float = 0.0,
    head_od_mm: float = 5.5,
    head_h_mm: float = 3.0,
    shank_d_mm: float = 3.0,
    shank_len_mm: float = 10.0,
):
    """Build a vertical SHCS bolt body along -Z with head above `seat_z_mm` and shank below."""
    hr = head_od_mm * 0.5
    sr = shank_d_mm * 0.5
    faces = [
        # Head outer cylinder: seat_z .. seat_z + head_h
        _mk_cyl_face(
            (x_mm, y_mm, seat_z_mm),
            (0.0, 0.0, 1.0),
            head_od_mm,
            (x_mm - hr, y_mm - hr, seat_z_mm, x_mm + hr, y_mm + hr, seat_z_mm + head_h_mm),
        ),
        # Head top planar face
        _mk_plane_face(
            (0.0, 0.0, 1.0),
            (x_mm, y_mm, seat_z_mm + head_h_mm),
            (x_mm - hr, y_mm - hr, seat_z_mm + head_h_mm, x_mm + hr, y_mm + hr, seat_z_mm + head_h_mm),
        ),
        # Head seating underside planar face at seat_z
        _mk_plane_face(
            (0.0, 0.0, -1.0),
            (x_mm + sr + 0.5, y_mm, seat_z_mm),
            (x_mm - hr, y_mm - hr, seat_z_mm, x_mm + hr, y_mm + hr, seat_z_mm),
        ),
        # Shank cylinder: seat_z - shank_len .. seat_z
        _mk_cyl_face(
            (x_mm, y_mm, seat_z_mm),
            (0.0, 0.0, 1.0),
            shank_d_mm,
            (x_mm - sr, y_mm - sr, seat_z_mm - shank_len_mm, x_mm + sr, y_mm + sr, seat_z_mm),
        ),
        # Shank tip planar face
        _mk_plane_face(
            (0.0, 0.0, -1.0),
            (x_mm, y_mm, seat_z_mm - shank_len_mm),
            (x_mm - sr, y_mm - sr, seat_z_mm - shank_len_mm, x_mm + sr, y_mm + sr, seat_z_mm - shank_len_mm),
        ),
    ]
    bb = ff.FakeBoundingBox3D(
        ((x_mm - hr) * 0.1, (y_mm - hr) * 0.1, (seat_z_mm - shank_len_mm) * 0.1),
        ((x_mm + hr) * 0.1, (y_mm + hr) * 0.1, (seat_z_mm + head_h_mm) * 0.1),
    )
    return types.SimpleNamespace(
        name=name,
        entityToken=f"tok_{name}",
        isSolid=True,
        isVisible=True,
        volume=0.15,
        boundingBox=bb,
        faces=ff.FakeCollection(faces),
        material=types.SimpleNamespace(name="Stainless Steel"),
        nativeObject=None,
    )


def _mk_solid_rec(body, occ_name: str, *, is_custom: bool = True, is_hw_leaf: bool = False, top: str = None):
    comp = occ_name.split(":", 1)[0]
    top_eff = top or occ_name
    bb = body.boundingBox
    return {
        "body": body,
        "top": top_eff,
        "group_key": top_eff,
        "comp": comp,
        "occ_name": occ_name,
        "path": f"{occ_name}/{body.name}",
        "bbox": (
            bb.minPoint.x, bb.minPoint.y, bb.minPoint.z,
            bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z,
        ),
        "vol_mm3": float(getattr(body, "volume", 1.0)) * 1000.0,
        "is_hw_leaf": is_hw_leaf,
        "is_custom": is_custom,
    }


def _mk_simple_comp(name: str, body, *, material_name: str = "PA6-CF"):
    mat = types.SimpleNamespace(name=material_name, appearance=types.SimpleNamespace(id="app_1", name="Mat"))
    if hasattr(body, "material"):
        body.material = mat
    return types.SimpleNamespace(
        name=name,
        entityToken=f"comp_{name}",
        material=mat,
        bRepBodies=ff.FakeCollection([body]),
        constructionPlanes=ff.FakeCollection([]),
        sketches=ff.FakeCollection([]),
        modelParameters=ff.FakeCollection([]),
        features=types.SimpleNamespace(
            count=2,
            extrudeFeatures=ff.FakeCollection([]),
            combineFeatures=ff.FakeCollection([]),
            mirrorFeatures=ff.FakeCollection([]),
            loftFeatures=ff.FakeCollection([]),
            shellFeatures=ff.FakeCollection([]),
            splitBodyFeatures=ff.FakeCollection([]),
        ),
        attributes=ff.FakeAttributes(),
        getPhysicalProperties=lambda _acc: types.SimpleNamespace(
            mass=0.05,
            centerOfMass=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, copy=lambda: types.SimpleNamespace(x=0.0, y=0.0, z=0.0, transformBy=lambda _t: None)),
        ),
    )


def _mk_occ(name: str, comp, *, is_grounded: bool = False, is_ref: bool = False, is_visible: bool = True, bbox_cm=(0, 0, 0, 2, 2, 2)):
    return types.SimpleNamespace(
        name=name,
        fullPathName=name,
        entityToken=f"occ_{name}",
        isReferencedComponent=is_ref,
        isVisible=is_visible,
        isLightBulbOn=is_visible,
        isGrounded=is_grounded,
        component=comp,
        bRepBodies=comp.bRepBodies,
        childOccurrences=ff.FakeCollection([]),
        boundingBox=ff.FakeBoundingBox3D(bbox_cm[:3], bbox_cm[3:]),
    )


class TestBaselineScopedTimelineHygiene(unittest.TestCase):
    def _build_brownfield_design(self, *, extra_ungrouped_new: bool = False, extra_grounded_custom: bool = False):
        base_body = types.SimpleNamespace(
            name="OldChassisBody", entityToken="tok_old_ch", isSolid=True, isVisible=True, volume=50.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 1)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        base_pcb_body = types.SimpleNamespace(
            name="PCB_Body", entityToken="tok_old_pcb", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (5, 5, 1)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        new_body = types.SimpleNamespace(
            name="NewBracketBody", entityToken="tok_new_br", isSolid=True, isVisible=True, volume=20.0,
            boundingBox=ff.FakeBoundingBox3D((10, 0, 0), (14, 4, 2)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        comp_old = _mk_simple_comp("OldChassis", base_body, material_name="Steel")
        comp_pcb = _mk_simple_comp("LegacyPCB", base_pcb_body, material_name="Steel")
        comp_new = _mk_simple_comp("NewBracket", new_body, material_name="PA6-CF")

        occ_old = _mk_occ("OldChassis:1", comp_old, is_grounded=True, is_ref=False, bbox_cm=(0, 0, 0, 5, 5, 1))
        occ_pcb = _mk_occ("LegacyPCB:1", comp_pcb, is_grounded=True, is_ref=True, bbox_cm=(0, 0, 0, 5, 5, 1))
        occ_hidden_base = _mk_occ("HiddenBaseCOTS:1", comp_pcb, is_grounded=False, is_ref=True, is_visible=False)
        occ_new = _mk_occ("NewBracket:1", comp_new, is_grounded=True, is_ref=False, bbox_cm=(10, 0, 0, 14, 4, 2))
        occs = [occ_old, occ_pcb, occ_hidden_base, occ_new]

        if extra_grounded_custom:
            new2_body = types.SimpleNamespace(
                name="NewCoverBody", entityToken="tok_new_cov", isSolid=True, isVisible=True, volume=15.0,
                boundingBox=ff.FakeBoundingBox3D((20, 0, 0), (24, 4, 2)),
                faces=ff.FakeCollection([]), nativeObject=None,
            )
            comp_new2 = _mk_simple_comp("NewCover", new2_body, material_name="PA6-CF")
            occ_new2 = _mk_occ("NewCover:1", comp_new2, is_grounded=True, is_ref=False, bbox_cm=(20, 0, 0, 24, 4, 2))
            occs.append(occ_new2)

        # 8 pre-existing ungrouped baseline timeline items (indices 0..7) including unhealthy + BaseFeature
        base_items = [
            ff.FakeTimelineItem(f"LegacyFeat_{i}", health_state=(2 if i == 3 else 0))
            for i in range(8)
        ]
        # New grouped items starting at index 8 (including Fusion-native leading-space component insert)
        occ_insert_ent = types.SimpleNamespace(objectType="adsk::fusion::Occurrence", entityToken="occ_NewBracket:1", name="NewBracket:1")
        g_new = ff.FakeTimelineGroup("NewBracket", [
            ff.FakeTimelineItem(" NewBracket:1", entity=occ_insert_ent),
            ff.FakeTimelineItem("EXT_Bracket_Base"),
        ])
        g_new.isCollapsed = True
        tl_items = list(base_items) + [g_new]
        if extra_ungrouped_new:
            tl_items.append(ff.FakeTimelineItem("EXT_Forgotten_Ungrouped"))

        tl = types.SimpleNamespace(
            count=len(tl_items),
            item=lambda i: tl_items[i],
            timelineGroups=ff.FakeCollection([g_new]),
        )

        brief = {
            "baseline_tl_end": 8,
            "baseline_occurrences": ["OldChassis:1", "LegacyPCB", "HiddenBaseCOTS"],
            "parts": {
                "NewBracket": {"material": "PA6-CF", "process": "fdm", "primary_axis": [0, 0, 1]},
                **({"NewCover": {"material": "PA6-CF", "process": "fdm", "primary_axis": [0, 0, 1]}} if extra_grounded_custom else {}),
            },
        }
        attrs = ff.FakeAttributes({("senior_cad", "design_brief"): json.dumps(brief)})

        root = types.SimpleNamespace(
            name="Root",
            occurrences=ff.FakeCollection(occs),
            bRepBodies=ff.FakeCollection([]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([]),
            constructionPlanes=ff.FakeCollection([]),
        )

        class _Design:
            parentDocument = types.SimpleNamespace(name="CricketV5", creationId="cid-v5", dataFile=object(), allDocumentReferences=ff.FakeCollection([]))
            designType = 1  # ParametricDesignType in ff.build_fake_adsk()
            rootComponent = root
            unitsManager = types.SimpleNamespace(defaultLengthUnits="mm")
            attributes = attrs
            userParameters = ff.FakeCollection([])
            allComponents = ff.FakeCollection([root, comp_old, comp_pcb, comp_new])
            timeline = tl

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                raise AssertionError("analyzeInterference should NOT be called for baseline-only or disjoint bodies")

        return _Design()

    def test_baseline_tl_end_and_occurrences_suppress_false_failures_and_partition_report(self):
        """Baseline items (< baseline_tl_end) & baseline_occurrences do not fail new design; real new ungrouped items still fail."""
        fake_adsk = _mk_fake_adsk()

        # 1. Clean new work on noisy brownfield baseline -> PASS, new_design_fail_reasons empty, baseline_cots_findings populated
        des_clean = self._build_brownfield_design(extra_ungrouped_new=False)
        with ff.patch_adsk([audit_design], fake_adsk):
            hyg = audit_design.audit_timeline_hygiene(des_clean)
            rep = audit_design.audit(des_clean, detailed=True)

        self.assertEqual(hyg["verdict"], "PASS", hyg["reasons"])
        self.assertEqual(hyg["ungrouped_items"], [])
        self.assertEqual(hyg["multiple_grounded_occurrences"], [])
        self.assertEqual(hyg["untrimmed_timeline_names"], [])
        self.assertEqual(rep["verdict"], "PASS", rep["fail_reasons"])
        self.assertEqual(rep["fail_reasons"], [])
        self.assertEqual(rep["new_design_fail_reasons"], [])
        self.assertTrue(len(rep["baseline_cots_findings"]) >= 2, rep["baseline_cots_findings"])

        # 2. Genuinely ungrouped new feature at index >= baseline_tl_end -> FAILS both hygiene & audit new_design_fail_reasons
        des_ungrouped = self._build_brownfield_design(extra_ungrouped_new=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            hyg_bad = audit_design.audit_timeline_hygiene(des_ungrouped)
            rep_bad = audit_design.audit(des_ungrouped, detailed=True)

        self.assertEqual(hyg_bad["verdict"], "FAIL")
        self.assertEqual([u["name"] for u in hyg_bad["ungrouped_items"]], ["EXT_Forgotten_Ungrouped"])
        self.assertEqual(rep_bad["verdict"], "FAIL")
        self.assertTrue(any("EXT_Forgotten_Ungrouped" in r for r in rep_bad["fail_reasons"]))
        self.assertTrue(any("EXT_Forgotten_Ungrouped" in r for r in rep_bad["new_design_fail_reasons"]))

        # 3. Multiple grounded NEW occurrences still fail even when baseline grounded occurrences are excluded
        des_2ground = self._build_brownfield_design(extra_grounded_custom=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            hyg_2g = audit_design.audit_timeline_hygiene(des_2ground)
        self.assertEqual(hyg_2g["verdict"], "FAIL")
        self.assertEqual(sorted(hyg_2g["multiple_grounded_occurrences"]), ["NewBracket:1", "NewCover:1"])

    def test_fusion_native_component_insert_whitespace_exempt_while_user_whitespace_fails(self):
        """Fusion native `' Lower_Chassis_Cradle:1'` insert label passes, while `'Shell '` and `' CUT_Bar'` still fail."""
        fake_adsk = ff.build_fake_adsk()
        root = types.SimpleNamespace(
            name="Root",
            occurrences=ff.FakeCollection([]),
            bRepBodies=ff.FakeCollection([]),
            constructionPlanes=ff.FakeCollection([]),
        )
        occ_ent = types.SimpleNamespace(objectType="adsk::fusion::Occurrence", entityToken="tok_lcc", name="Lower_Chassis_Cradle:1")
        g_ok = ff.FakeTimelineGroup("Chassis", [
            ff.FakeTimelineItem(" Lower_Chassis_Cradle:1", entity=occ_ent),
            ff.FakeTimelineItem("EXT_Wall"),
        ])
        g_ok.isCollapsed = True
        tl_ok = types.SimpleNamespace(count=1, item=lambda i: g_ok, timelineGroups=ff.FakeCollection([g_ok]))
        des_ok = types.SimpleNamespace(rootComponent=root, timeline=tl_ok, attributes=ff.FakeAttributes())

        with ff.patch_adsk([audit_design], fake_adsk):
            hyg_ok = audit_design.audit_timeline_hygiene(des_ok)
        self.assertEqual(hyg_ok["verdict"], "PASS", hyg_ok["reasons"])
        self.assertEqual(hyg_ok["untrimmed_timeline_names"], [])

        # Now verify user whitespace errors STILL fail: trailing space on group, leading space on feature,
        # double leading space or trailing space on insert name, and non-Occurrence feature with ':1'.
        occ_ent2 = types.SimpleNamespace(objectType="adsk::fusion::Occurrence", entityToken="tok_dl", name="DoubleLead:1")
        occ_ent3 = types.SimpleNamespace(objectType="adsk::fusion::Occurrence", entityToken="tok_ts", name="TrailSpace:1")
        ext_ent = types.SimpleNamespace(objectType="adsk::fusion::ExtrudeFeature", entityToken="tok_ext1")
        g_bad = ff.FakeTimelineGroup("Shell ", [
            ff.FakeTimelineItem(" CUT_Bar"),
            ff.FakeTimelineItem("  DoubleLead:1", entity=occ_ent2),
            ff.FakeTimelineItem(" TrailSpace:1 ", entity=occ_ent3),
            ff.FakeTimelineItem(" NotAnInsert:1", entity=ext_ent),
        ])
        g_bad.isCollapsed = True
        tl_bad = types.SimpleNamespace(count=1, item=lambda i: g_bad, timelineGroups=ff.FakeCollection([g_bad]))
        des_bad = types.SimpleNamespace(rootComponent=root, timeline=tl_bad, attributes=ff.FakeAttributes())

        with ff.patch_adsk([audit_design], fake_adsk):
            hyg_bad = audit_design.audit_timeline_hygiene(des_bad)
        self.assertEqual(hyg_bad["verdict"], "FAIL")
        flagged_names = {u["name"] for u in hyg_bad["untrimmed_timeline_names"]}
        self.assertEqual(
            flagged_names,
            {"Shell ", " CUT_Bar", "  DoubleLead:1", " TrailSpace:1 ", " NotAnInsert:1"},
        )


class TestFastenerStackupAudit(unittest.TestCase):
    def _dummy_design(self):
        return types.SimpleNamespace(
            rootComponent=types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([])),
            attributes=ff.FakeAttributes(),
        )

    def test_catches_44_deg_v_gable_non_planar_bearing_seat_and_passes_on_flat_seat(self):
        """Bolt seating on 44.4-deg pointed V-gable fails `non_planar_bearing_seat`; perpendicular flat face passes."""
        fake_adsk = ff.build_fake_adsk()
        bolt = _mk_bolt_body("M3x10_SHCS", seat_z_mm=0.0, head_od_mm=5.5, shank_d_mm=3.0, shank_len_mm=10.0)
        bolt_rec = _mk_solid_rec(bolt, "M3x10_SHCS:1", is_custom=False, is_hw_leaf=True)

        # 44.4 deg gable faces meeting at ridge z=0
        ang = math.radians(44.4)
        f_left = _mk_plane_face((-math.sin(ang), 0.0, math.cos(ang)), (-2.0, 0.0, -2.0 * math.tan(ang)), (-10, -10, -10, 0, 10, 0))
        f_right = _mk_plane_face((math.sin(ang), 0.0, math.cos(ang)), (2.0, 0.0, -2.0 * math.tan(ang)), (0, -10, -10, 10, 10, 0))
        gable_body = types.SimpleNamespace(
            name="GableRoof", entityToken="tok_gable", isSolid=True, isVisible=True, volume=20.0,
            boundingBox=ff.FakeBoundingBox3D((-1.0, -1.0, -1.0), (1.0, 1.0, 0.0)),
            faces=ff.FakeCollection([f_left, f_right]), nativeObject=None,
        )
        gable_rec = _mk_solid_rec(gable_body, "Chassis_Gable:1", is_custom=True)

        with ff.patch_adsk([audit_design], fake_adsk):
            res_fail = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, gable_rec])

        self.assertEqual(res_fail["checked"], 1)
        self.assertEqual(res_fail["verdict"], "FAIL")
        self.assertEqual([i["kind"] for i in res_fail["issues"]], ["non_planar_bearing_seat"])
        self.assertEqual(res_fail["issues"][0]["severity"], "fail")

        # Positive control: flat horizontal seat at z=0 with normal (0, 0, 1) -> PASS
        f_flat = _mk_plane_face((0.0, 0.0, 1.0), (3.0, 0.0, 0.0), (-10, -10, 0, 10, 10, 0))
        flat_body = types.SimpleNamespace(
            name="FlatPlate", entityToken="tok_flat", isSolid=True, isVisible=True, volume=20.0,
            boundingBox=ff.FakeBoundingBox3D((-1.0, -1.0, -0.5), (1.0, 1.0, 0.0)),
            faces=ff.FakeCollection([f_flat]), nativeObject=None,
        )
        flat_rec = _mk_solid_rec(flat_body, "Chassis_Plate:1", is_custom=True)

        with ff.patch_adsk([audit_design], fake_adsk):
            res_pass = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, flat_rec])

        self.assertEqual(res_pass["checked"], 1)
        self.assertEqual(res_pass["verdict"], "PASS")
        self.assertEqual(res_pass["issues"], [])

    def test_radial_bearing_ledge_fails_below_0_50mm_and_passes_with_washer_or_adequate_ledge(self):
        """0.40 mm radial ledge without washer fails; adding a washer OR >=0.50 mm ledge passes."""
        fake_adsk = ff.build_fake_adsk()
        bolt = _mk_bolt_body("M3x10_SHCS", seat_z_mm=0.0, head_od_mm=5.5, shank_d_mm=3.0, shank_len_mm=10.0)
        bolt_rec = _mk_solid_rec(bolt, "M3x10_SHCS:1", is_custom=False, is_hw_leaf=True)

        def _plate_with_bore(bore_d_mm: float, *, top_z_mm: float = 0.0, add_counterbore: bool = False):
            br = bore_d_mm * 0.5
            faces = [
                _mk_plane_face((0.0, 0.0, 1.0), (4.0, 0.0, top_z_mm), (-10, -10, top_z_mm, 10, 10, top_z_mm)),
                _mk_cyl_face((0.0, 0.0, top_z_mm), (0.0, 0.0, 1.0), bore_d_mm, (-br, -br, top_z_mm - 4.0, br, br, top_z_mm)),
            ]
            if add_counterbore:
                # Counterbore Ø6.0 mm strictly on HEAD side (above seat_z=0): must NOT false-trigger ledge failure!
                faces.append(_mk_cyl_face((0.0, 0.0, top_z_mm), (0.0, 0.0, 1.0), 6.0, (-3.0, -3.0, top_z_mm, 3.0, 3.0, top_z_mm + 3.2)))
            body = types.SimpleNamespace(
                name="Plate", entityToken=f"tok_p_{bore_d_mm}", isSolid=True, isVisible=True, volume=20.0,
                boundingBox=ff.FakeBoundingBox3D((-1.0, -1.0, (top_z_mm - 4.0) * 0.1), (1.0, 1.0, (top_z_mm + (3.2 if add_counterbore else 0.0)) * 0.1)),
                faces=ff.FakeCollection(faces), nativeObject=None,
            )
            return _mk_solid_rec(body, "Clamped_Plate:1", is_custom=True)

        # 1. Ø4.70 mm bore under Ø5.50 mm head -> radial ledge = 0.40 mm (< 0.50 mm) -> FAIL
        with ff.patch_adsk([audit_design], fake_adsk):
            res_thin = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, _plate_with_bore(4.7)])
        self.assertEqual(res_thin["verdict"], "FAIL")
        self.assertEqual([i["kind"] for i in res_thin["issues"]], ["insufficient_bearing_ledge"])
        self.assertAlmostEqual(res_thin["issues"][0]["ledge_mm"], 0.40, places=3)

        # 2. Same Ø4.70 mm bore WITH M3 washer sitting at seating plane -> PASS
        washer_body = types.SimpleNamespace(
            name="WasherBody", entityToken="tok_washer", isSolid=True, isVisible=True, volume=0.05,
            boundingBox=ff.FakeBoundingBox3D((-0.35, -0.35, -0.08), (0.35, 0.35, 0.0)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        washer_rec = _mk_solid_rec(washer_body, "M3_Flat_Washer:1", is_custom=False, is_hw_leaf=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            res_washer = audit_design.audit_fastener_stackup(
                self._dummy_design(),
                body_records=[bolt_rec, washer_rec, _plate_with_bore(4.7, top_z_mm=-0.8)],
            )
        self.assertEqual(res_washer["verdict"], "PASS", res_washer["issues"])

        # 3. Ø4.50 mm bore -> radial ledge = 0.50 mm (>= 0.50 mm) -> PASS
        with ff.patch_adsk([audit_design], fake_adsk):
            res_ok = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, _plate_with_bore(4.5)])
        self.assertEqual(res_ok["verdict"], "PASS", res_ok["issues"])

        # 4. Ø3.40 mm clearance bore + Ø6.0 mm head-side counterbore -> PASS
        with ff.patch_adsk([audit_design], fake_adsk):
            res_cb = audit_design.audit_fastener_stackup(
                self._dummy_design(),
                body_records=[bolt_rec, _plate_with_bore(3.4, add_counterbore=True)],
            )
        self.assertEqual(res_cb["verdict"], "PASS", res_cb["issues"])

    def test_shank_terminates_in_pcb_and_passes_with_standoff_or_pass_through(self):
        """Shank tip ending inside a PCB fails `shank_terminates_in_pcb`; standoff at tip or passing through passes."""
        fake_adsk = ff.build_fake_adsk()
        bolt = _mk_bolt_body("M3x12_SHCS", seat_z_mm=0.0, head_od_mm=5.5, shank_d_mm=3.0, shank_len_mm=12.0)
        bolt_rec = _mk_solid_rec(bolt, "M3x12_SHCS:1", is_custom=False, is_hw_leaf=True)

        # PCB spanning z = -13..-11 mm -> tip at z = -12 mm terminates strictly inside PCB!
        pcb_body = types.SimpleNamespace(
            name="MainBoard", entityToken="tok_pcb", isSolid=True, isVisible=True, volume=30.0,
            boundingBox=ff.FakeBoundingBox3D((-4.0, -4.0, -1.3), (4.0, 4.0, -1.1)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        pcb_rec = _mk_solid_rec(pcb_body, "SCOUT_PCB:1", is_custom=False)

        with ff.patch_adsk([audit_design], fake_adsk):
            res_pcb = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, pcb_rec])
        self.assertEqual(res_pcb["verdict"], "FAIL")
        self.assertEqual([i["kind"] for i in res_pcb["issues"]], ["shank_terminates_in_pcb"])

        # Positive control 1: threaded standoff at tip (z = -12..-8 mm, 4 mm engagement >= 3 mm) -> PASS
        standoff_body = types.SimpleNamespace(
            name="StandoffBody", entityToken="tok_so", isSolid=True, isVisible=True, volume=0.2,
            boundingBox=ff.FakeBoundingBox3D((-0.3, -0.3, -1.2), (0.3, 0.3, -0.8)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        standoff_rec = _mk_solid_rec(standoff_body, "M3_Standoff:1", is_custom=False, is_hw_leaf=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            res_so = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, pcb_rec, standoff_rec])
        self.assertEqual(res_so["verdict"], "PASS", res_so["issues"])

        # Positive control 2: bolt passes completely through PCB (z = -5..-3.4 mm) and ends at z = -12 mm -> PASS
        pcb_through = types.SimpleNamespace(
            name="LidarBoard", entityToken="tok_pcb2", isSolid=True, isVisible=True, volume=30.0,
            boundingBox=ff.FakeBoundingBox3D((-4.0, -4.0, -0.5), (4.0, 4.0, -0.34)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        pcb_through_rec = _mk_solid_rec(pcb_through, "Lidar_Module:1", is_custom=False)
        with ff.patch_adsk([audit_design], fake_adsk):
            res_thru = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bolt_rec, pcb_through_rec])
        self.assertEqual(res_thru["verdict"], "PASS", res_thru["issues"])

    def test_insufficient_thread_engagement_below_1d_and_pass_above_1d(self):
        """M3 bolt with 2.0 mm (< 1.0D = 3.0 mm) thread engagement fails; 4.0 mm engagement passes."""
        fake_adsk = ff.build_fake_adsk()
        # Receiving tapped boss from z = -12..-6 mm with Ø2.50 mm M3 tap-drill bore
        tap_bore = _mk_cyl_face((0.0, 0.0, -6.0), (0.0, 0.0, 1.0), 2.5, (-1.25, -1.25, -12.0, 1.25, 1.25, -6.0))
        boss_body = types.SimpleNamespace(
            name="TappedBoss", entityToken="tok_boss", isSolid=True, isVisible=True, volume=15.0,
            boundingBox=ff.FakeBoundingBox3D((-1.0, -1.0, -1.2), (1.0, 1.0, -0.6)),
            faces=ff.FakeCollection([tap_bore]), nativeObject=None,
        )
        boss_rec = _mk_solid_rec(boss_body, "Lower_Boss:1", is_custom=True)

        # Short M3x8 bolt -> engages z = -8..-6 mm = 2.0 mm (< 3.0 mm) -> FAIL
        short_bolt = _mk_bolt_body("M3x8_SHCS", seat_z_mm=0.0, head_od_mm=5.5, shank_d_mm=3.0, shank_len_mm=8.0)
        short_rec = _mk_solid_rec(short_bolt, "M3x8_SHCS:1", is_custom=False, is_hw_leaf=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            res_short = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[short_rec, boss_rec])
        self.assertEqual(res_short["verdict"], "FAIL")
        self.assertEqual([i["kind"] for i in res_short["issues"]], ["insufficient_thread_engagement"])
        self.assertAlmostEqual(res_short["issues"][0]["engagement_mm"], 2.0, places=3)

        # Proper M3x10 bolt -> engages z = -10..-6 mm = 4.0 mm (>= 3.0 mm) -> PASS
        long_bolt = _mk_bolt_body("M3x10_SHCS", seat_z_mm=0.0, head_od_mm=5.5, shank_d_mm=3.0, shank_len_mm=10.0)
        long_rec = _mk_solid_rec(long_bolt, "M3x10_SHCS:1", is_custom=False, is_hw_leaf=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            res_long = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[long_rec, boss_rec])
        self.assertEqual(res_long["verdict"], "PASS", res_long["issues"])

    def test_fastener_stackup_graceful_on_face_less_mocks_and_wired_into_audit_and_concise_report(self):
        """Mock bodies lacking faces return checked=0 PASS; real stack-up fails surface in audit() and build_concise_report()."""
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.Application.get().measureManager = None

        # 1. Mock fastener without faces -> graceful checked=0, PASS
        bare_body = types.SimpleNamespace(
            name="Body1", entityToken="tok_bare", isSolid=True, isVisible=True, volume=0.1,
            boundingBox=ff.FakeBoundingBox3D((0, 0, 0), (0.5, 0.5, 1.0)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        bare_rec = _mk_solid_rec(bare_body, "M3x10_SHCS:1", is_custom=False, is_hw_leaf=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            res_bare = audit_design.audit_fastener_stackup(self._dummy_design(), body_records=[bare_rec])
        self.assertEqual(res_bare, {"checked": 0, "issues": [], "verdict": "PASS"})

        # 2. End-to-end audit() wiring: bolt on 44.4-deg gable fails audit() and surfaces in concise report
        bolt = _mk_bolt_body("M3x10_SHCS", seat_z_mm=0.0, head_od_mm=5.5, shank_d_mm=3.0, shank_len_mm=10.0)
        ang = math.radians(44.4)
        gable_body = types.SimpleNamespace(
            name="GableRoof", entityToken="tok_gable_e2e", isSolid=True, isVisible=True, volume=20.0,
            boundingBox=ff.FakeBoundingBox3D((-1.0, -1.0, -1.0), (1.0, 1.0, 0.0)),
            faces=ff.FakeCollection([
                _mk_plane_face((-math.sin(ang), 0.0, math.cos(ang)), (-2.0, 0.0, -2.0 * math.tan(ang)), (-10, -10, -10, 0, 10, 0)),
                _mk_plane_face((math.sin(ang), 0.0, math.cos(ang)), (2.0, 0.0, -2.0 * math.tan(ang)), (0, -10, -10, 10, 10, 0)),
            ]),
            nativeObject=None,
        )
        comp_gable = _mk_simple_comp("Chassis_Gable", gable_body, material_name="PA6-CF")
        comp_bolt = _mk_simple_comp("M3x10_SHCS", bolt, material_name="Stainless Steel")
        occ_gable = _mk_occ("Chassis_Gable:1", comp_gable, is_grounded=True, is_ref=False, bbox_cm=(-1, -1, -1, 1, 1, 0))
        occ_bolt = _mk_occ("M3x10_SHCS:1", comp_bolt, is_grounded=False, is_ref=True, bbox_cm=(-0.3, -0.3, -1.0, 0.3, 0.3, 0.3))
        root = types.SimpleNamespace(
            name="Root",
            occurrences=ff.FakeCollection([occ_gable, occ_bolt]),
            bRepBodies=ff.FakeCollection([]),
            joints=ff.FakeCollection([]),
            asBuiltJoints=ff.FakeCollection([]),
            rigidGroups=ff.FakeCollection([types.SimpleNamespace(occurrences=ff.FakeCollection([occ_gable, occ_bolt]), isSuppressed=False)]),
            constructionPlanes=ff.FakeCollection([]),
        )
        grp = ff.FakeTimelineGroup("Gable", [ff.FakeTimelineItem("EXT_Gable")])
        grp.isCollapsed = True
        tl = types.SimpleNamespace(count=1, item=lambda i: grp, timelineGroups=ff.FakeCollection([grp]))

        class _E2EDesign:
            parentDocument = types.SimpleNamespace(name="StackupDoc", creationId="cid-su", dataFile=object(), allDocumentReferences=ff.FakeCollection([]))
            designType = 1
            rootComponent = root
            unitsManager = types.SimpleNamespace(defaultLengthUnits="mm")
            attributes = ff.FakeAttributes()
            userParameters = ff.FakeCollection([])
            allComponents = ff.FakeCollection([root, comp_gable, comp_bolt])
            timeline = tl

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                return ff.FakeCollection([])

        with ff.patch_adsk([audit_design], fake_adsk):
            rep_full = audit_design.audit(_E2EDesign(), detailed=True)
            rep_concise = audit_design.audit(_E2EDesign(), detailed=False)

        self.assertEqual(rep_full["verdict"], "FAIL")
        self.assertEqual(rep_full["fastener_stackup"]["verdict"], "FAIL")
        self.assertTrue(any("fastener stack-up" in r.lower() for r in rep_full["fail_reasons"]))
        self.assertTrue(any("fastener stack-up" in r.lower() for r in rep_full["new_design_fail_reasons"]))
        self.assertIn("fastener_stackup", rep_concise)
        self.assertEqual(rep_concise["fastener_stackup"]["verdict"], "FAIL")


class TestInterferenceAabbAndBaselineSkipping(unittest.TestCase):
    def test_keepout_aabb_prefilter_skips_disjoint_and_fires_for_overlapping(self):
        """check_keepout_violations skips analyzeInterference for disjoint AABBs (>0.05 mm) and runs only on overlapping pairs."""
        fake_adsk = ff.build_fake_adsk()
        ko_body = types.SimpleNamespace(
            name="KEEP_OUT_Lidar", entityToken="tok_ko", isSolid=True, isVisible=False, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (2.0, 2.0, 2.0)), nativeObject=None,
        )
        # 2 disjoint solids (>0.05 mm = 0.005 cm away) + 1 overlapping solid
        far_a = types.SimpleNamespace(
            name="FarA", entityToken="tok_fa", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((2.1, 0.0, 0.0), (4.0, 2.0, 2.0)), nativeObject=None,
        )
        far_b = types.SimpleNamespace(
            name="FarB", entityToken="tok_fb", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0.0, 5.0, 0.0), (2.0, 7.0, 2.0)), nativeObject=None,
        )
        hit_c = types.SimpleNamespace(
            name="HitC", entityToken="tok_hc", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((1.5, 0.0, 0.0), (3.5, 2.0, 2.0)), nativeObject=None,
        )

        ko_recs = [{"body": ko_body, "top": "Lidar:1", "occ_name": "Lidar:1", "comp": "Lidar", "path": "Lidar:1/KEEP_OUT_Lidar", "bbox": (0.0, 0.0, 0.0, 2.0, 2.0, 2.0), "visible": False}]
        disjoint_solids = [_mk_solid_rec(far_a, "PartA:1"), _mk_solid_rec(far_b, "PartB:1")]
        mixed_solids = disjoint_solids + [_mk_solid_rec(hit_c, "PartC:1")]

        calls = []

        class _CountingDesign:
            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                calls.append([getattr(x, "name", "") for x in items])
                return ff.FakeCollection([
                    types.SimpleNamespace(
                        entityOne=items[0],
                        entityTwo=items[1],
                        interferenceBody=types.SimpleNamespace(volume=0.05),  # 50 mm^3
                    )
                ])

        # 1. All disjoint -> 0 analyzeInterference calls
        telem_disj = {}
        with ff.patch_adsk([audit_design], fake_adsk):
            v0 = audit_design.check_keepout_violations(_CountingDesign(), disjoint_solids, ko_recs, telemetry_out=telem_disj)
        self.assertEqual(len(calls), 0)
        self.assertEqual(v0, [])
        self.assertEqual(telem_disj["skipped_disjoint_aabb"], 2)

        # 2. 2 disjoint + 1 overlapping -> exactly 1 analyzeInterference call (for HitC only)
        telem_mix = {}
        with ff.patch_adsk([audit_design], fake_adsk):
            v1 = audit_design.check_keepout_violations(_CountingDesign(), mixed_solids, ko_recs, telemetry_out=telem_mix)
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0], ["KEEP_OUT_Lidar", "HitC"])
        self.assertEqual(len(v1), 1)
        self.assertEqual(telem_mix["skipped_disjoint_aabb"], 2)

    def test_check_interferences_skips_intra_baseline_cots_and_disjoint_but_checks_overlapping_new_parts(self):
        """Intra-baseline COTS-vs-COTS and disjoint pairs make 0 analyzeInterference calls; overlapping new part fires."""
        fake_adsk = _mk_fake_adsk()

        # 20 bodies inside baseline SCOUT_PCB:1 + 10 bodies inside baseline Lidar_Unit:1 (ALL overlapping at origin!)
        pcb_recs = []
        for i in range(20):
            # Spread slightly in X so only first 2 overlap NewBracket later
            x0 = float(i) * 2.0  # 0, 2, 4, ..., 38 cm
            b = types.SimpleNamespace(
                name=f"PCB_Comp_{i}", entityToken=f"tok_pcb_{i}", isSolid=True, isVisible=True, volume=0.5,
                boundingBox=ff.FakeBoundingBox3D((x0, 0.0, 0.0), (x0 + 1.5, 1.5, 1.0)),
                faces=ff.FakeCollection([]), nativeObject=None,
            )
            pcb_recs.append(_mk_solid_rec(b, "SCOUT_PCB:1", is_custom=False))

        lidar_recs = []
        for j in range(10):
            b = types.SimpleNamespace(
                name=f"Lidar_Comp_{j}", entityToken=f"tok_lid_{j}", isSolid=True, isVisible=True, volume=0.5,
                boundingBox=ff.FakeBoundingBox3D((0.0, 0.0, 0.0), (5.0, 1.5, 1.0)),
                faces=ff.FakeCollection([]), nativeObject=None,
            )
            lidar_recs.append(_mk_solid_rec(b, "Lidar_Unit:1", is_custom=False))

        # 2 disjoint new custom parts far from PCBs and from each other
        br_far = types.SimpleNamespace(
            name="BracketFar", entityToken="tok_br_far", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((100.0, 0.0, 0.0), (105.0, 5.0, 2.0)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        cov_far = types.SimpleNamespace(
            name="CoverFar", entityToken="tok_cov_far", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((200.0, 0.0, 0.0), (205.0, 5.0, 2.0)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        disjoint_new = [_mk_solid_rec(br_far, "NewBracket:1", is_custom=True), _mk_solid_rec(cov_far, "NewCover:1", is_custom=True)]

        brief = {"baseline_occurrences": ["SCOUT_PCB:1", "Lidar_Unit"]}
        calls = []

        class _CountingInterfDesign:
            rootComponent = types.SimpleNamespace(name="Root", occurrences=ff.FakeCollection([]), bRepBodies=ff.FakeCollection([]))
            attributes = ff.FakeAttributes({("senior_cad", "design_brief"): json.dumps(brief)})

            def createInterferenceInput(self, col):
                return types.SimpleNamespace(entities=col, areCoincidentFacesIncluded=False)

            def analyzeInterference(self, inp):
                items = list(inp.entities._items)
                calls.append([getattr(x, "name", "") for x in items])
                out = []
                by_name = {getattr(x, "name", ""): x for x in items}
                if "BracketHit" in by_name and "PCB_Comp_0" in by_name:
                    out.append(types.SimpleNamespace(
                        entityOne=by_name["BracketHit"],
                        entityTwo=by_name["PCB_Comp_0"],
                        interferenceBody=types.SimpleNamespace(
                            volume=0.02,
                            boundingBox=ff.FakeBoundingBox3D((0.5, 0.2, 0.1), (1.0, 0.8, 0.5)),
                        ),
                    ))
                return ff.FakeCollection(out)

        # 1. Overlapping baseline COTS + disjoint new parts -> ZERO analyzeInterference calls!
        with ff.patch_adsk([audit_design], fake_adsk):
            res0 = audit_design.check_interferences(_CountingInterfDesign(), body_records=pcb_recs + lidar_recs + disjoint_new)

        self.assertEqual(len(calls), 0)
        self.assertEqual(res0["batches"], 0)
        self.assertEqual(res0["skipped_baseline_pairs"], 200)  # 20 PCB x 10 Lidar skipped
        self.assertGreater(res0["skipped_disjoint_aabb"], 0)
        self.assertEqual(res0["interferences"], [])

        # 2. Overlapping new custom part (hits PCB_Comp_0 and PCB_Comp_1, disjoint from PCB_Comp_2..19) -> fires ONLY for overlapping bodies!
        br_hit = types.SimpleNamespace(
            name="BracketHit", entityToken="tok_br_hit", isSolid=True, isVisible=True, volume=10.0,
            boundingBox=ff.FakeBoundingBox3D((0.5, 0.0, 0.0), (2.5, 1.5, 1.0)),
            faces=ff.FakeCollection([]), nativeObject=None,
        )
        hit_rec = _mk_solid_rec(br_hit, "NewBracket:1", is_custom=True)
        with ff.patch_adsk([audit_design], fake_adsk):
            res1 = audit_design.check_interferences(_CountingInterfDesign(), body_records=pcb_recs + lidar_recs + [hit_rec])

        self.assertGreaterEqual(len(calls), 1)
        # Verify ONLY BracketHit + overlapping PCB/Lidar bodies were passed, NEVER PCB_Comp_10..19
        flat_checked = {n for batch_names in calls for n in batch_names}
        self.assertIn("BracketHit", flat_checked)
        self.assertIn("PCB_Comp_0", flat_checked)
        self.assertNotIn("PCB_Comp_10", flat_checked)
        self.assertEqual(res1["skipped_baseline_pairs"], 200)
        self.assertGreater(res1["skipped_disjoint_aabb"], 0)
        self.assertEqual(len(res1["interferences"]), 1)
        self.assertIn("NewBracket:1/BracketHit", (res1["interferences"][0]["body1"], res1["interferences"][0]["body2"]))


if __name__ == "__main__":
    unittest.main()

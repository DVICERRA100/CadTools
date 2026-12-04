"""Offline unit tests for the Fusion add-in (convert.py, PrismaticMeshToSolid.py) and tooling
(tools/vendor_numpy.py, tools/fixture_exporter/fixture_exporter.py).

No Autodesk Fusion runtime is required: pure math/geometry/state-machine helpers are tested
directly and Fusion API calls are exercised with lightweight mocks.
"""

import importlib.util
import json
import os
import sys
import types
import warnings
import zipfile
from types import SimpleNamespace

import numpy as np
import pytest

from prismatic import Mesh
from prismatic.bspline import basis_many
from prismatic.primitives import Cone, Plane, Torus
from prismatic.topology import Edge, Face, Line, Topology

REPO_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
ADDIN_DIR = os.path.join(REPO_ROOT, 'addin', 'PrismaticMeshToSolid')
TOOLS_DIR = os.path.join(REPO_ROOT, 'tools')


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


convert = _load_module('test_prismatic_convert', os.path.join(ADDIN_DIR, 'convert.py'))
vendor_numpy = _load_module('test_vendor_numpy', os.path.join(TOOLS_DIR, 'vendor_numpy.py'))
fixture_exporter = _load_module(
    'test_fixture_exporter',
    os.path.join(TOOLS_DIR, 'fixture_exporter', 'fixture_exporter.py'),
)


# ---------------------------------------------------------------------------
# Lightweight Fusion API fakes for state-machine / rollback / blend tests
# ---------------------------------------------------------------------------

class _FakePoint3D:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    @classmethod
    def create(cls, x, y, z):
        return cls(x, y, z)

    def distanceTo(self, other):
        return float(np.linalg.norm([self.x - other.x, self.y - other.y, self.z - other.z]))


class _FakeVector3D:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    @classmethod
    def create(cls, x, y, z):
        return cls(x, y, z)


class _FakeCollection:
    def __init__(self, items=()):
        self._items = list(items)

    @property
    def count(self):
        return len(self._items)

    def item(self, idx):
        return self._items[idx]

    def add(self, obj):
        self._items.append(obj)

    def contains(self, obj):
        return obj in self._items

    def __iter__(self):
        return iter(self._items)

    @classmethod
    def create(cls):
        return cls()


class _FakeTimelineEntity:
    def __init__(self, name, timeline):
        self.name = name
        self._timeline = timeline
        self.deleted = False

    def deleteMe(self):
        self.deleted = True
        self._timeline._remove_entity(self)


class _FakeTimelineItem:
    def __init__(self, entity):
        self.entity = entity


class _FakeTimelineGroups:
    def __init__(self):
        self.groups = []

    def add(self, start, end):
        g = SimpleNamespace(start=start, end=end, name='')
        self.groups.append(g)
        return g


class _FakeTimeline:
    """Mimics Fusion's timeline including rolled-back markerPosition < count."""

    def __init__(self, initial_names=(), marker_position=None):
        self._items = [_FakeTimelineItem(_FakeTimelineEntity(n, self)) for n in initial_names]
        self.markerPosition = len(self._items) if marker_position is None else marker_position
        self.timelineGroups = _FakeTimelineGroups()

    @property
    def count(self):
        return len(self._items)

    def item(self, idx):
        return self._items[idx]

    def insert_entity(self, entity):
        self._items.insert(self.markerPosition, _FakeTimelineItem(entity))
        self.markerPosition += 1
        return entity

    def insert_null_item(self):
        self._items.insert(self.markerPosition, _FakeTimelineItem(None))
        self.markerPosition += 1

    def _remove_entity(self, entity):
        for idx, it in enumerate(self._items):
            if it.entity is entity:
                self._items.pop(idx)
                if idx < self.markerPosition:
                    self.markerPosition -= 1
                return

    @property
    def names(self):
        return [it.entity.name if it.entity is not None else None for it in self._items]


def _make_fake_adsk(app=None):
    health = SimpleNamespace(
        HealthyFeatureHealthState=0,
        WarningFeatureHealthState=1,
        ErrorFeatureHealthState=2,
    )
    design_types = SimpleNamespace(ParametricDesignType=0, DirectDesignType=1)
    nurbs_props = SimpleNamespace(
        OpenNurbsSurface=1,
        ClosedNurbsSurface=2,
        RationalNurbsSurface=8,
    )
    surface_types = SimpleNamespace(
        PlaneSurfaceType=0,
        CylinderSurfaceType=1,
        ConeSurfaceType=2,
        SphereSurfaceType=3,
        TorusSurfaceType=4,
        EllipticalCylinderSurfaceType=5,
        EllipticalConeSurfaceType=6,
        NurbsSurfaceType=7,
    )
    doc_types = SimpleNamespace(FusionDesignDocumentType=0)
    mesh_units = SimpleNamespace(
        MillimeterMeshUnit='mm',
        CentimeterMeshUnit='cm',
        InchMeshUnit='in',
        MeterMeshUnit='m',
    )
    refinements = SimpleNamespace(
        MeshRefinementLow=0,
        MeshRefinementMedium=1,
        MeshRefinementHigh=2,
    )

    class _ValueInput:
        @staticmethod
        def createByString(s):
            return SimpleNamespace(expr=s)

    class _Design:
        @staticmethod
        def cast(obj):
            return obj if getattr(obj, '_is_design', False) else None

    class _MeshBody:
        @staticmethod
        def cast(obj):
            return obj if getattr(obj, '_is_mesh_body', False) else None

    core = SimpleNamespace(
        Application=SimpleNamespace(get=lambda: app),
        Point3D=_FakePoint3D,
        Vector3D=_FakeVector3D,
        ObjectCollection=_FakeCollection,
        ValueInput=_ValueInput,
        NurbsSurfaceProperties=nurbs_props,
        SurfaceTypes=surface_types,
        DocumentTypes=doc_types,
        Plane=SimpleNamespace(create=lambda p, n: ('plane', p, n), cast=lambda s: s),
        Cylinder=SimpleNamespace(create=lambda p, a, r: ('cylinder', p, a, r), cast=lambda s: s),
        Cone=SimpleNamespace(create=lambda p, a, r, ha: ('cone', p, a, r, ha), cast=lambda s: s),
        Sphere=SimpleNamespace(create=lambda c, r: ('sphere', c, r), cast=lambda s: s),
        Torus=SimpleNamespace(cast=lambda s: s),
        EllipticalCylinder=SimpleNamespace(cast=lambda s: s),
        EllipticalCone=SimpleNamespace(cast=lambda s: s),
        NurbsSurface=SimpleNamespace(create=lambda *args: ('nurbs', args)),
        CommandCreatedEventHandler=object,
        CommandEventHandler=object,
    )
    fusion = SimpleNamespace(
        FeatureHealthStates=health,
        DesignTypes=design_types,
        DistanceUnits=SimpleNamespace(MillimeterDistanceUnits=0),
        MeshUnits=mesh_units,
        MeshRefinementSettings=refinements,
        Design=_Design,
        MeshBody=_MeshBody,
    )
    return SimpleNamespace(core=core, fusion=fusion, doEvents=lambda: None)


def _eval_rational_nurbs_surface(control_pts, weights, nu, nv, knots_u, knots_v, u_vals, v_vals):
    """Evaluate a rational degree (2, 2) tensor-product NURBS surface on a grid."""
    pts = np.asarray(control_pts, dtype=np.float64).reshape(nu, nv, 3)
    w = np.asarray(weights, dtype=np.float64).reshape(nu, nv)
    bu = basis_many(np.asarray(knots_u, dtype=np.float64), 2, np.asarray(u_vals, dtype=np.float64), nu)
    bv = basis_many(np.asarray(knots_v, dtype=np.float64), 2, np.asarray(v_vals, dtype=np.float64), nv)
    # Numerator: sum_{i,j} bu[a,i] * bv[b,j] * w[i,j] * pts[i,j,:]
    weighted_pts = pts * w[:, :, None]
    num = np.einsum('ai,bj,ijk->abk', bu, bv, weighted_pts)
    den = np.einsum('ai,bj,ij->ab', bu, bv, w)
    return (num / den[:, :, None]).reshape(-1, 3)


def _box_triangles(x0, x1, y0, y1, z0, z1):
    """Return 6 faces as (face_idx, 'plane', verts, tris) for an axis-aligned box."""
    faces = [
        # -Z, +Z, -Y, +Y, -X, +X
        np.array([[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]], float),
        np.array([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], float),
        np.array([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], float),
        np.array([[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]], float),
        np.array([[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]], float),
        np.array([[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], float),
    ]
    tris = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64)
    return [(i, 'plane', v, tris) for i, v in enumerate(faces)]


# ---------------------------------------------------------------------------
# 1. Ericson 5.1.5 point_to_triangle_distance & bidirectional deviation (C3)
# ---------------------------------------------------------------------------

class TestPointToTriangleDistance:
    def test_all_seven_voronoi_regions(self):
        # Right triangle in z=0 plane: A=(0,0,0), B=(2,0,0), C=(0,2,0)
        verts = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]])
        tris = np.array([[0, 1, 2]], dtype=np.int64)

        cases = [
            # (point, expected_closest)
            ([-1.0, -1.0, 3.0], [0.0, 0.0, 0.0]),   # Region 1: vertex A
            ([4.0, -1.0, -2.0], [2.0, 0.0, 0.0]),   # Region 2: vertex B
            ([1.0, -2.0, 4.0], [1.0, 0.0, 0.0]),    # Region 3: edge AB
            ([-1.0, 4.0, 1.0], [0.0, 2.0, 0.0]),    # Region 4: vertex C
            ([-3.0, 1.0, 0.5], [0.0, 1.0, 0.0]),    # Region 5: edge AC
            ([2.0, 2.0, -3.0], [1.0, 1.0, 0.0]),    # Region 6: edge BC
            ([0.5, 0.5, 2.5], [0.5, 0.5, 0.0]),     # Region 7: interior
            ([0.25, 0.25, 0.0], [0.25, 0.25, 0.0]), # On triangle interior
        ]
        pts = np.array([c[0] for c in cases])
        expected = np.linalg.norm(pts - np.array([c[1] for c in cases]), axis=1)

        with warnings.catch_warnings():
            warnings.simplefilter('error', RuntimeWarning)
            got = convert.point_to_triangle_distance(pts, verts, tris, chunk=3)
        np.testing.assert_allclose(got, expected, atol=1e-12)

    def test_degenerate_zero_area_triangles_no_warnings(self):
        # Cover all degenerate shapes: point, A==B!=C, B==C!=A, A==C!=B, 3 collinear
        verts = np.array([
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],  # dup of 0
            [2.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],  # midpoint on segment (0,0,0)-(2,0,0)
            [2.0, 0.0, 0.0],  # dup of 2
        ])
        degenerate_tris = [
            np.array([[0, 1, 0]]),  # all identical -> point (0,0,0)
            np.array([[0, 1, 2]]),  # A==B != C -> segment [0,2] on x
            np.array([[0, 2, 4]]),  # B==C != A -> segment [0,2] on x
            np.array([[0, 2, 1]]),  # A==C != B -> segment [0,2] on x
            np.array([[0, 2, 3]]),  # 3 collinear with C between A and B
            np.array([[3, 2, 0]]),  # 3 collinear with A between B and C
        ]
        pts = np.array([
            [1.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [0.5, 2.0, 0.0],
        ])

        with warnings.catch_warnings():
            warnings.simplefilter('error', RuntimeWarning)
            # Point triangle
            d0 = convert.point_to_triangle_distance(pts, verts, degenerate_tris[0])
            np.testing.assert_allclose(d0, np.linalg.norm(pts, axis=1), atol=1e-12)
            # All segment triangles cover [0, 2] on x-axis
            expected_seg = np.array([1.0, 1.0, 1.0, 2.0])
            for tri in degenerate_tris[1:]:
                d = convert.point_to_triangle_distance(pts, verts, tri)
                np.testing.assert_allclose(d, expected_seg, atol=1e-12)

    def test_chunking_invariance_and_callback(self):
        rng = np.random.default_rng(42)
        verts = rng.uniform(-10, 10, size=(30, 3))
        tris = rng.integers(0, 30, size=(40, 3))
        pts = rng.uniform(-12, 12, size=(55, 3))

        ref = convert.point_to_triangle_distance(pts, verts, tris, chunk=100, tri_chunk=100)
        calls = [0]
        got = convert.point_to_triangle_distance(
            pts, verts, tris, chunk=7, tri_chunk=11, on_chunk=lambda: calls.__setitem__(0, calls[0] + 1)
        )
        np.testing.assert_allclose(got, ref, atol=1e-12)
        assert calls[0] == int(np.ceil(len(pts) / 7))

    def test_empty_inputs(self):
        verts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        tris = np.array([[0, 1, 2]])
        assert len(convert.point_to_triangle_distance(np.empty((0, 3)), verts, tris)) == 0
        d_inf = convert.point_to_triangle_distance(np.array([[0.0, 0.0, 0.0]]), verts, np.empty((0, 3), dtype=int))
        assert np.isinf(d_inf).all()

    def test_randomized_non_axis_aligned_3d_collinear_and_sliver_stress(self):
        """1,000 randomized non-axis-aligned 3D collinear and ultra-thin sliver triangles."""
        rng = np.random.default_rng(2026)

        def seg_dist(p, u, v):
            uv = v - u
            denom = float(uv @ uv)
            t = 0.0 if denom <= 0.0 else float(np.clip(((p - u) @ uv) / denom, 0.0, 1.0))
            return float(np.linalg.norm(p - (u + t * uv)))

        n_trials = 1000
        with warnings.catch_warnings():
            warnings.simplefilter('error', RuntimeWarning)
            for idx in range(n_trials):
                origin = rng.uniform(-100.0, 100.0, size=3)
                direction = rng.normal(size=3)
                direction /= np.linalg.norm(direction)
                length = float(rng.uniform(0.5, 50.0))
                a = origin
                b = origin + length * direction
                t_c = float(rng.uniform(-0.5, 1.5))
                if idx < n_trials // 2:
                    # Strictly collinear in arbitrary 3D orientation (IEEE-754 rounding creates tiny area noise)
                    c = a + t_c * (b - a)
                else:
                    # Ultra-thin 3D sliver triangle (perpendicular offset 1e-13..1e-10 * length)
                    perp = np.cross(direction, rng.normal(size=3))
                    perp /= np.linalg.norm(perp)
                    eps = length * float(10.0 ** rng.uniform(-13.0, -10.0))
                    c = a + t_c * (b - a) + eps * perp

                p = origin + rng.uniform(-150.0, 150.0, size=3)
                verts = np.vstack([a, b, c])
                tris = np.array([[0, 1, 2]], dtype=np.int64)
                got = float(convert.point_to_triangle_distance(p[None], verts, tris)[0])
                expected = min(seg_dist(p, a, b), seg_dist(p, a, c), seg_dist(p, b, c))
                assert got == pytest.approx(expected, abs=1e-7, rel=1e-7)


class TestBidirectionalDeviation:
    def test_untrimmed_surface_caught_by_body_to_mesh(self):
        # Input mesh is a 10x10x10 cube; built body has face #5 (+X) untrimmed/extended to y=15
        box_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        m_verts = np.vstack([v for _, _, v, _ in box_faces])
        m_tris = np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(box_faces)])

        bad_faces = list(box_faces)
        bad_verts = np.array([[10.0, 0.0, 0.0], [10.0, 15.0, 0.0], [10.0, 15.0, 10.0], [10.0, 0.0, 10.0]])
        bad_faces[5] = (5, 'plane', bad_verts, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64))

        res = convert.bidirectional_deviation(m_verts, m_tris, bad_faces, tol=0.05)
        assert res['mesh_to_body']['max'] < 1e-9
        assert res['body_to_mesh']['max'] == pytest.approx(5.0, abs=1e-6)
        assert res['worst_faces']
        assert res['worst_faces'][0][0] == 5
        assert res['worst_faces'][0][1] == 'plane'
        assert res['worst_faces'][0][2] == pytest.approx(5.0, abs=1e-6)

    def test_capped_hole_inside_solid_not_masked_as_zero(self):
        # Built body is a solid 10x10x10 box (capped over a blind hole).
        # Input mesh has outer box PLUS internal pocket vertices at z=5 (5 mm inside the solid!).
        body_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        m_verts = np.vstack([v for _, _, v, _ in body_faces] + [
            np.array([[4.0, 4.0, 5.0], [6.0, 4.0, 5.0], [5.0, 6.0, 5.0]])
        ])
        base = 4 * len(body_faces)
        m_tris = np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(body_faces)] + [
            np.array([[base, base + 1, base + 2]], dtype=np.int64)
        ])

        res = convert.bidirectional_deviation(m_verts, m_tris, body_faces, tol=0.05)
        # Nearest boundary face to (5, 5, 5) is 4.0 mm away (x=4..6, y=4..6, z=5 -> dist to x=0/10 is 4 mm)
        assert res['mesh_to_body']['max'] >= 4.0 - 1e-6

    def test_empty_mesh_returns_none(self):
        body_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        assert convert.bidirectional_deviation(np.empty((0, 3)), np.empty((0, 3), int), body_faces) is None


# ---------------------------------------------------------------------------
# 2. Torus _arc & NURBS patch builder (C2) + Cone origin height (M3)
# ---------------------------------------------------------------------------

class TestTorusAndConeGeometry:
    def test_arc_empty_guard(self):
        ctrl, knots, is_closed = convert._arc([])
        assert is_closed is True
        assert len(ctrl) == 9
        assert ctrl[0] == ctrl[-1]
        assert knots[0] == 0.0 and knots[-1] == 1.0

    @pytest.mark.parametrize('n_pts', [12, 36, 60, 89])
    def test_arc_coarse_closed_360_rings(self, n_pts):
        angles = np.linspace(0.0, 2 * np.pi, n_pts, endpoint=False)
        ctrl, knots, is_closed = convert._arc(angles)
        assert is_closed is True
        assert ctrl[0] == ctrl[-1]
        assert len(ctrl) == 9  # four 90-deg rational quadratic spans = full 2*pi
        # Evaluate unit circle and verify full 360 coverage
        u = np.linspace(0.0, 1.0, 200)
        b = basis_many(np.asarray(knots), 2, u, len(ctrl))
        xyw = np.asarray(ctrl)
        xy = (b @ (xyw[:, :2] * xyw[:, 2:3])) / (b @ xyw[:, 2:3])
        np.testing.assert_allclose(np.linalg.norm(xy, axis=1), 1.0, atol=1e-12)
        eval_angles = np.mod(np.arctan2(xy[:, 1], xy[:, 0]), 2 * np.pi)
        eval_angles.sort()
        max_gap = np.diff(np.r_[eval_angles, eval_angles[0] + 2 * np.pi]).max()
        assert max_gap < 0.05  # covers all 360 deg with no hole

    def test_arc_open_partial_spans_not_falsely_closed(self):
        for deg in (90, 180, 270, 310):
            angles = np.linspace(0.0, np.radians(deg), 60)
            ctrl, knots, is_closed = convert._arc(angles)
            assert is_closed is False

    def test_torus_over_180_tube_with_interior_covers_true_arc_not_complement(self):
        torus = Torus(
            center=np.array([0.0, 0.0, 0.0]),
            axis=np.array([0.0, 0.0, 1.0]),
            major_radius=20.0,
            minor_radius=5.0,
        )
        # Full 360 deg ring (12 coarse segments) x 240 deg tube (-120 deg to +120 deg)
        thetas = np.linspace(0.0, 2 * np.pi, 12, endpoint=False)
        phis_boundary = np.radians([-120.0, 120.0])
        phis_interior = np.radians(np.linspace(-120.0, 120.0, 25))

        def torus_pts(th_arr, ph_arr):
            th, ph = np.meshgrid(th_arr, ph_arr, indexing='ij')
            r = torus.major_radius + torus.minor_radius * np.cos(ph)
            return np.column_stack([
                (r * np.cos(th)).ravel(),
                (r * np.sin(th)).ravel(),
                (torus.minor_radius * np.sin(ph)).ravel(),
            ])

        boundary = torus_pts(thetas, phis_boundary)
        interior = torus_pts(thetas, phis_interior)
        samples = np.vstack([boundary, interior])

        pts_mm, weights, nu, nv, ku, kv, r_closed, t_closed = convert._torus_nurbs_data(torus, samples)
        assert r_closed is True
        assert t_closed is False

        # Evaluate rational NURBS surface and verify exact torus match
        grid = _eval_rational_nurbs_surface(pts_mm, weights, nu, nv, ku, kv, np.linspace(0, 1, 49), np.linspace(0, 1, 49))
        assert torus.distance(grid).max() < 1e-11

        # Midpoint of true 240-deg arc (phi = 0 deg -> outer equator at x=25, z=0) MUST be covered
        true_mid = np.array([[25.0, 0.0, 0.0]])
        assert np.linalg.norm(grid - true_mid, axis=1).min() < 0.2

        # Midpoint of complementary 120-deg missing arc (phi = 180 deg -> inner equator at x=15, z=0) MUST NOT be covered
        comp_mid = np.array([[15.0, 0.0, 0.0]])
        assert np.linalg.norm(grid - comp_mid, axis=1).min() > 4.0

    def test_torus_surface_sets_closed_nurbs_property(self, monkeypatch):
        fake = _make_fake_adsk()
        monkeypatch.setattr(convert, 'adsk', fake)
        torus = Torus(np.zeros(3), np.array([0.0, 0.0, 1.0]), 20.0, 4.0)
        thetas = np.linspace(0.0, 2 * np.pi, 12, endpoint=False)
        phis = np.radians(np.linspace(-45.0, 45.0, 7))
        th, ph = np.meshgrid(thetas, phis, indexing='ij')
        r = 20.0 + 4.0 * np.cos(ph)
        pts = np.column_stack([(r * np.cos(th)).ravel(), (r * np.sin(th)).ravel(), (4.0 * np.sin(ph)).ravel()])

        tag, args = convert._surface(torus, pts)
        assert tag == 'nurbs'
        u_prop, v_prop = args[8], args[9]
        props = fake.core.NurbsSurfaceProperties
        assert u_prop == (props.ClosedNurbsSurface | props.RationalNurbsSurface)
        assert v_prop == (props.OpenNurbsSurface | props.RationalNurbsSurface)

    def test_cone_centroid_height_for_shallow_draft(self):
        # 0.5 degree draft cone; face sits around h = 500 mm from apex
        half_angle = np.radians(0.5)
        cone = Cone(apex=np.array([0.0, 0.0, 0.0]), axis=np.array([0.0, 0.0, 1.0]), half_angle=half_angle)
        boundary = np.array([
            [500.0 * np.tan(half_angle), 0.0, 490.0],
            [-500.0 * np.tan(half_angle), 0.0, 510.0],
        ])
        origin, radius = convert._cone_origin_and_radius(cone, boundary)
        np.testing.assert_allclose(origin, [0.0, 0.0, 500.0], atol=1e-12)
        assert radius == pytest.approx(500.0 * np.tan(half_angle), rel=1e-12)
        assert radius > 4.0  # well above kernel tolerance (vs 0.0087 mm at h=1.0)

        # Fallback to h = 1.0 if boundary is empty or at/behind apex
        origin_fb, radius_fb = convert._cone_origin_and_radius(cone, np.array([[0.0, 0.0, -5.0]]))
        np.testing.assert_allclose(origin_fb, [0.0, 0.0, 1.0], atol=1e-12)
        assert radius_fb == pytest.approx(np.tan(half_angle), rel=1e-12)


# ---------------------------------------------------------------------------
# 3. Mesh face triangulation & multi-shell grouping (M2)
# ---------------------------------------------------------------------------

class TestTriangulationAndShells:
    def test_quad_splits_along_shorter_diagonal(self):
        # Diamond stretched along x (AC length = 10, BD length = 2 -> must split along BD)
        coords = np.array([
            [-5.0, 0.0, 0.0],  # 0 (A)
            [0.0, -1.0, 0.0],  # 1 (B)
            [5.0, 0.0, 0.0],   # 2 (C)
            [0.0, 1.0, 0.0],   # 3 (D)
        ])
        _, tris = convert.triangulate_mesh_faces(coords, quad_idx=[0, 1, 2, 3])
        assert tris.shape == (2, 3)
        edges = {tuple(sorted((int(a), int(b)))) for t in tris for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0]))}
        assert (1, 3) in edges
        assert (0, 2) not in edges
        # Verify outward +Z winding preserved
        m = Mesh(coords, tris)
        assert (m.triangle_normals()[:, 2] > 0.99).all()

        # Diamond stretched along y (AC length = 2, BD length = 10 -> must split along AC)
        coords2 = np.array([
            [-1.0, 0.0, 0.0],
            [0.0, -5.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 5.0, 0.0],
        ])
        _, tris2 = convert.triangulate_mesh_faces(coords2, quad_idx=[0, 1, 2, 3])
        edges2 = {tuple(sorted((int(a), int(b)))) for t in tris2 for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0]))}
        assert (0, 2) in edges2
        assert (1, 3) not in edges2

    def test_concave_dart_quad_splits_along_internal_diagonal_without_inversion(self):
        # Concave dart/arrowhead: A=(0,0), B=(10,-1), C=(9,0), D=(10,1).
        # Shorter diagonal BD has length 2 (OUTSIDE the dart!); internal diagonal AC has length 9.
        coords = np.array([
            [0.0, 0.0, 0.0],    # 0 (A)
            [10.0, -1.0, 0.0],  # 1 (B)
            [9.0, 0.0, 0.0],    # 2 (C) - reflex vertex
            [10.0, 1.0, 0.0],   # 3 (D)
        ])
        for label, tris in (
            ('quad_idx', convert.triangulate_mesh_faces(coords, quad_idx=[0, 1, 2, 3])[1]),
            ('poly_idx', convert.triangulate_mesh_faces(coords, poly_idx=[0, 1, 2, 3], poly_counts=[4])[1]),
        ):
            assert tris.shape == (2, 3), label
            edges = {tuple(sorted((int(a), int(b)))) for t in tris for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0]))}
            assert (0, 2) in edges, label  # internal diagonal AC chosen
            assert (1, 3) not in edges, label  # exterior diagonal BD rejected
            m = Mesh(coords, tris)
            assert (m.triangle_normals()[:, 2] > 0.99).all(), label  # consistent non-inverted +Z normals
            assert m.triangle_areas().sum() == pytest.approx(9.0, abs=1e-12), label

    def test_concave_ngon_ear_clipping_exact_area(self):
        # Concave L-shaped 6-gon in XY plane: 4x4 square minus 2x2 upper-right quadrant -> area = 12.0
        coords = np.array([
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.0, 2.0, 0.0],
            [2.0, 2.0, 0.0],
            [2.0, 4.0, 0.0],
            [0.0, 4.0, 0.0],
        ])
        _, tris = convert.triangulate_mesh_faces(coords, poly_idx=[0, 1, 2, 3, 4, 5], poly_counts=[6])
        assert len(tris) == 4
        m = Mesh(coords, tris)
        assert m.triangle_areas().sum() == pytest.approx(12.0, abs=1e-12)
        assert (m.triangle_normals()[:, 2] > 0.99).all()

    def test_group_face_shells_disjoint_and_void(self):
        # Shell 0: faces 0, 1 sharing edge 0
        # Shell 1: faces 2, 3, 4 sharing edges 1, 2
        # Shell 2: isolated face 5 on edge 3
        p = Plane(np.zeros(3), np.array([0.0, 0.0, 1.0]))
        pts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        edges = [Edge(0, 1, Line(pts[0], pts[1]), pts) for _ in range(4)]
        faces = [
            Face(p, False, [[(0, False)]]),
            Face(p, False, [[(0, True)]]),
            Face(p, False, [[(1, False)]]),
            Face(p, False, [[(1, True), (2, False)]]),
            Face(p, False, [[(2, True)]]),
            Face(p, False, [[(3, False)]]),
        ]
        topo = Topology([pts[0], pts[1]], edges, faces)
        assert convert.group_face_shells(topo) == [[0, 1], [2, 3, 4], [5]]


# ---------------------------------------------------------------------------
# 4. Timeline rollback, chamfer flip, healthState, body/param cleanup, JSON (C1, H1, H2, M1, M4, L1, L2)
# ---------------------------------------------------------------------------

class TestFusionStateMachines:
    def test_undo_with_marker_before_end_preserves_tail_features(self):
        tl = _FakeTimeline(['U0', 'U1', 'U2', 'U3', 'U4'], marker_position=2)
        design = SimpleNamespace(timeline=tl)

        start = tl.markerPosition
        before = tl.count
        tl.insert_entity(_FakeTimelineEntity('F0', tl))
        tl.insert_null_item()  # guard item.entity is None
        tl.insert_entity(_FakeTimelineEntity('F2', tl))
        assert tl.names == ['U0', 'U1', 'F0', None, 'F2', 'U2', 'U3', 'U4']

        convert._undo(design, start, before)
        # F0 and F2 deleted; None item safely skipped; U2, U3, U4 completely untouched!
        assert 'F0' not in tl.names
        assert 'F2' not in tl.names
        assert [n for n in tl.names if n is not None] == ['U0', 'U1', 'U2', 'U3', 'U4']

    def test_added_rejects_warning_and_zero_bodies_preserving_tail(self, monkeypatch):
        fake = _make_fake_adsk()
        monkeypatch.setattr(convert, 'adsk', fake)

        tl = _FakeTimeline(['U0', 'U1', 'U2'], marker_position=1)
        design = SimpleNamespace(timeline=tl)

        def make_collection(health_state, body_count):
            def _add(inp):
                ent = _FakeTimelineEntity('feat', tl)
                tl.insert_entity(ent)
                return SimpleNamespace(
                    healthState=health_state,
                    bodies=_FakeCollection([object()] * body_count),
                )
            return SimpleNamespace(add=_add)

        # Warning -> rejected and rolled back without touching U1, U2
        warn_col = make_collection(fake.fusion.FeatureHealthStates.WarningFeatureHealthState, 1)
        assert convert._added(design, warn_col, object()) is None
        assert tl.names == ['U0', 'U1', 'U2']

        # Healthy but 0 bodies -> rejected and rolled back
        empty_col = make_collection(fake.fusion.FeatureHealthStates.HealthyFeatureHealthState, 0)
        assert convert._added(design, empty_col, object()) is None
        assert tl.names == ['U0', 'U1', 'U2']

        # Healthy with 1 body -> accepted
        ok_col = make_collection(fake.fusion.FeatureHealthStates.HealthyFeatureHealthState, 1)
        feat = convert._added(design, ok_col, object())
        assert feat is not None
        assert tl.names == ['U0', 'feat', 'U1', 'U2']

    def test_two_distance_chamfer_tries_flipped_true_when_false_fails(self, monkeypatch):
        fake = _make_fake_adsk(app=SimpleNamespace(measureManager=None))
        monkeypatch.setattr(convert, 'adsk', fake)

        tl = _FakeTimeline(['base'])
        design = SimpleNamespace(timeline=tl)
        attempts = []

        class _EdgeSets:
            def __init__(self):
                self.flipped = None
                self.chain = None

            def addTwoDistancesChamferEdgeSet(self, edges, d1, d2, flipped, chain):
                self.flipped = flipped
                self.chain = chain

        class _ChamferFeatures:
            def createInput2(self):
                return SimpleNamespace(chamferEdgeSets=_EdgeSets())

            def add(self, inp):
                es = inp.chamferEdgeSets
                attempts.append((es.chain, es.flipped))
                ent = _FakeTimelineEntity(f'ch_{es.chain}_{es.flipped}', tl)
                tl.insert_entity(ent)
                if not es.flipped:
                    # flipped=False fails with Warning/Error -> _added returns None
                    return SimpleNamespace(
                        healthState=fake.fusion.FeatureHealthStates.ErrorFeatureHealthState,
                        bodies=_FakeCollection(),
                    )
                return SimpleNamespace(
                    healthState=fake.fusion.FeatureHealthStates.HealthyFeatureHealthState,
                    bodies=_FakeCollection(['body']),
                    faces=_FakeCollection(),
                    deleteMe=lambda: ent.deleteMe(),
                )

        # Fake body with 1 edge on the blend's sides
        p_edge = _FakePoint3D(0.0, 0.0, 0.0)
        evaluator = SimpleNamespace(
            getParameterExtents=lambda: (True, 0.0, 1.0),
            getPointsAtParameters=lambda ts: (True, [p_edge for _ in ts]),
        )
        edge = SimpleNamespace(isDegenerate=False, evaluator=evaluator, faces=_FakeCollection())
        body = SimpleNamespace(edges=_FakeCollection([edge]))

        comp = SimpleNamespace(
            parentDesign=design,
            features=SimpleNamespace(chamferFeatures=_ChamferFeatures()),
        )
        seg = SimpleNamespace(surfaces=[Plane(np.zeros(3), np.array([1.0, 0.0, 0.0])), Plane(np.zeros(3), np.array([0.0, 1.0, 0.0]))])
        blend = {
            'kind': 'chamfer',
            'faces': [2],
            'sides': ([0], [1]),
            'distances': (1.0, 3.0),
            'pieces': [{'face': 2, 'sides': ([0], [1]), 'setback': 3.0}],
        }
        monkeypatch.setattr(convert, '_swapped', lambda f, s, b: False)

        feat = convert._feature(comp, body, seg, [blend], [[np.array([[0.0, 0.0, 0.0]])]], ['chamfer_d1', 'chamfer_d2'], {}, [blend])
        assert feat is not None
        assert attempts == [(False, False), (False, True)]

    def test_add_body_cleans_up_base_feature_on_failure(self, monkeypatch):
        fake = _make_fake_adsk()
        monkeypatch.setattr(convert, 'adsk', fake)

        events = []

        class _Base:
            def __init__(self, body_count=0):
                self.bodies = _FakeCollection([object()] * body_count)

            def startEdit(self):
                events.append('startEdit')
                return True

            def finishEdit(self):
                events.append('finishEdit')

            def deleteMe(self):
                events.append('deleteMe')

        # Case 1: bRepBodies.add raises RuntimeError -> finishEdit AND deleteMe called
        base1 = _Base(0)
        comp1 = SimpleNamespace(
            parentDesign=SimpleNamespace(designType=fake.fusion.DesignTypes.ParametricDesignType),
            features=SimpleNamespace(baseFeatures=SimpleNamespace(add=lambda: base1)),
            bRepBodies=SimpleNamespace(add=lambda b, bf: (_ for _ in ()).throw(RuntimeError('boom'))),
        )
        with pytest.raises(RuntimeError, match='boom'):
            convert._add_body(comp1, object())
        assert events == ['startEdit', 'finishEdit', 'deleteMe']

        # Case 2: bRepBodies.add succeeds but produces 0 bodies -> deleteMe called
        events.clear()
        base2 = _Base(0)
        comp2 = SimpleNamespace(
            parentDesign=SimpleNamespace(designType=fake.fusion.DesignTypes.ParametricDesignType),
            features=SimpleNamespace(baseFeatures=SimpleNamespace(add=lambda: base2)),
            bRepBodies=SimpleNamespace(add=lambda b, bf: None),
        )
        with pytest.raises(RuntimeError, match='no bodies'):
            convert._add_body(comp2, object())
        assert events == ['startEdit', 'finishEdit', 'deleteMe']

    def test_convert_cancel_rolls_back_timeline_and_deletes_parameters(self, monkeypatch):
        tl = _FakeTimeline(['U0', 'U1'], marker_position=1)
        deleted_params = []

        class _Param:
            def __init__(self, name):
                self.name = name
                self.isDeletable = False  # even non-deletable flag won't stop abort cleanup

            def deleteMe(self):
                deleted_params.append(self.name)

        progress = SimpleNamespace(
            isCancelButtonShown=False,
            message='',
            progressValue=0,
            wasCancelled=False,
            hidden=False,
            show=lambda *a: None,
            hide=lambda: setattr(progress, 'hidden', True),
        )
        app = SimpleNamespace(
            activeProduct=None,
            userInterface=SimpleNamespace(createProgressDialog=lambda: progress),
        )
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(convert, 'adsk', fake)

        design = SimpleNamespace(
            _is_design=True,
            designType=fake.fusion.DesignTypes.ParametricDesignType,
            timeline=tl,
            userParameters=SimpleNamespace(itemByName=lambda n: None, add=lambda n, *a: _Param(n)),
        )
        app.activeProduct = design
        comp = SimpleNamespace(parentDesign=design)
        mesh_body = SimpleNamespace(nativeObject=None, parentComponent=comp, isLightBulbOn=True)

        # Stub pipeline stages; trigger cancel during _blends after body was added to timeline
        box_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        dummy_mesh = Mesh(
            np.vstack([v for _, _, v, _ in box_faces]),
            np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(box_faces)]),
        )
        dummy_seg = SimpleNamespace(left_sharp=[], surfaces=[], labels=np.zeros(len(dummy_mesh.triangles), int))
        dummy_topo = Topology([], [], [])
        dummy_def = SimpleNamespace(createBody=lambda: object(), outcomeInfo=[])

        monkeypatch.setattr(convert, '_read_mesh', lambda mb: dummy_mesh)
        monkeypatch.setattr(convert, 'fine', lambda m: True)
        monkeypatch.setattr(convert, 'segment_strips', lambda m: dummy_seg)
        monkeypatch.setattr(convert, 'regularize', lambda m, s: s)
        monkeypatch.setattr(convert, 'patch_unbounded', lambda m, s: s)
        monkeypatch.setattr(convert, 'detect_blends', lambda m, s: [{'kind': 'fillet', 'radius': 2.0}])
        monkeypatch.setattr(convert, 'sharp_topology', lambda m, s, b, k: (dummy_topo, set()))
        monkeypatch.setattr(convert, '_definition', lambda t, m, s: dummy_def)

        def fake_add_body(c, b):
            tl.insert_entity(_FakeTimelineEntity('base_body', tl))
            return object()

        def fake_blends(c, b, m, s, bl, k, n, check_cancel=None):
            progress.wasCancelled = True
            check_cancel(force_events=True)

        monkeypatch.setattr(convert, '_add_body', fake_add_body)
        monkeypatch.setattr(convert, '_blends', fake_blends)

        result = convert.convert(mesh_body)
        assert result == 'Conversion cancelled.'
        assert tl.names == ['U0', 'U1']  # base_body rolled back; U0 and U1 preserved
        assert deleted_params == ['fillet_r1']
        assert mesh_body.isLightBulbOn is True  # original mesh stays visible
        assert progress.hidden is True

    def test_parse_outcome_info_json_and_fallback(self):
        outcome = [
            json.dumps({'code': 4, 'description': 'benign info'}),
            json.dumps({'code': 99, 'description': 'Edge simplified automatically'}),
            json.dumps({'code': 12, 'description': 'Gap exceeds tolerance'}),
            json.dumps({'code': 12, 'description': 'Gap exceeds tolerance'}),
            'Raw unstructured warning',
            '{"code":4, malformed',
        ]
        counts = convert._parse_outcome_info(outcome)
        assert counts == {'Gap exceeds tolerance': 2, 'Raw unstructured warning': 1}

    def test_blends_two_element_batch_no_redundant_attempts(self, monkeypatch):
        calls = []
        monkeypatch.setattr(convert, 'sharp_edges', lambda m, s, b: [[[]], [[]]])
        monkeypatch.setattr(convert, '_touching', lambda m, l: {(10, 11), (11, 10)})

        def fake_feature(comp, body, seg, blends, points, names, made, every):
            calls.append(tuple(b['id'] for b in blends))
            return None  # force fallback splitting

        monkeypatch.setattr(convert, '_feature', fake_feature)
        blends = [
            {'id': 0, 'kind': 'fillet', 'faces': [10], 'after': []},
            {'id': 1, 'kind': 'fillet', 'faces': [11], 'after': []},
        ]
        seg = SimpleNamespace(labels=np.zeros(1, int))
        _, refused = convert._blends(None, None, None, seg, blends, set(), [['fillet_r1'], ['fillet_r1']])
        # Should try (0, 1), then (0,) once and (1,) once — NOT (1,), (0,), (0,), (1,)!
        assert calls == [(0, 1), (0,), (1,)]
        assert refused == {0, 1}

    def test_swapped_ignores_degenerate_and_uses_medians(self):
        # Side A is plane x=0, side B is plane y=0; distances=(4.0, 1.0) so rail on A should be ~1 from B?
        # Wait: distance_a > distance_b -> rail on side A should be further from B than rail on B is from A.
        seg = SimpleNamespace(surfaces=[
            Plane(np.zeros(3), np.array([1.0, 0.0, 0.0])),
            Plane(np.zeros(3), np.array([0.0, 1.0, 0.0])),
        ])
        blend = {'sides': ([0], [1]), 'distances': (4.0, 1.0)}

        def make_edge(pts_mm, degen=False, ok_ext=True, ok_pts=True):
            ev = SimpleNamespace(
                getParameterExtents=lambda: (ok_ext, 0.0, 1.0),
                getPointsAtParameters=lambda ts: (ok_pts, [_FakePoint3D(*(p * convert.CM)) for p in pts_mm]),
            )
            return SimpleNamespace(isDegenerate=degen, evaluator=ev)

        # Put rails swapped: rail on side A (x=0) is only 1 mm from B (y=1),
        # rail on side B (y=0) is 4 mm from A (x=4), plus a degenerate edge and bad evaluator edge.
        edges = [
            make_edge(np.array([[0.0, 1.0, 0.0]] * 3)),
            make_edge(np.array([[0.0, 1.0, 5.0]] * 3)),
            make_edge(np.array([[4.0, 0.0, 0.0]] * 3)),
            make_edge(np.array([[0.0, 99.0, 0.0]] * 3), degen=True),
            make_edge(np.array([[0.0, 99.0, 0.0]] * 3), ok_ext=False),
            make_edge([], ok_pts=True),
        ]
        feat = SimpleNamespace(faces=_FakeCollection([SimpleNamespace(edges=_FakeCollection(edges))]))
        assert convert._swapped(feat, seg, blend) is True

    def test_report_guards_zero_mesh_volume(self, monkeypatch):
        fake = _make_fake_adsk()
        monkeypatch.setattr(convert, 'adsk', fake)
        monkeypatch.setattr(convert, '_deviation', lambda *a, **kw: None)

        # Single flat triangle -> volume() == 0.0
        flat_mesh = Mesh(np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]), np.array([[0, 1, 2]]))
        topo = Topology([], [], [])
        body = SimpleNamespace(isSolid=True, volume=1.0, faces=_FakeCollection())
        text = convert._report(flat_mesh, None, topo, body, [], [], set(), set(), [], [], 0.0)
        assert 'mesh volume unavailable' in text

    def test_report_formats_bidirectional_deviation_and_worst_faces(self, monkeypatch):
        fake = _make_fake_adsk()
        monkeypatch.setattr(convert, 'adsk', fake)
        dev = {
            'mesh_to_body': {'median': 0.001, 'p95': 0.01, 'p99': 0.02, 'max': 0.03, 'count': 100},
            'body_to_mesh': {'median': 0.002, 'p95': 0.02, 'p99': 0.08, 'max': 0.25, 'count': 200},
            'worst_faces': [(3, 'cylinder', 0.25)],
        }
        monkeypatch.setattr(convert, '_deviation', lambda *a, **kw: dev)
        box_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        mesh = Mesh(
            np.vstack([v for _, _, v, _ in box_faces]),
            np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(box_faces)]),
        )
        body = SimpleNamespace(isSolid=True, volume=1.0, faces=_FakeCollection())
        text = convert._report(mesh, None, Topology([], [], []), body, [], [], set(), set(), [], [], 0.0)
        assert 'Mesh -> body surface:' in text
        assert 'Body -> mesh:' in text
        assert '#3 (cylinder, 0.2500 mm)' in text

    def test_deviation_falls_back_to_face_level_measure_when_tessellation_missing(self, monkeypatch):
        # Face with no displayMeshes / meshManager -> falls back to per-face measureMinimumDistance
        measured_targets = []

        def fake_measure(pt, target):
            measured_targets.append(target)
            # Distance from point to face plane x=0 (in cm)
            return SimpleNamespace(value=abs(pt.x - target.x_cm))

        app = SimpleNamespace(measureManager=SimpleNamespace(measureMinimumDistance=fake_measure))
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(convert, 'adsk', fake)

        f0 = SimpleNamespace(meshManager=None, x_cm=0.0)
        f1 = SimpleNamespace(meshManager=None, x_cm=1.0)
        body = SimpleNamespace(faces=_FakeCollection([f0, f1]))
        mesh = Mesh(np.array([[3.0, 0.0, 0.0], [5.0, 0.0, 0.0], [4.0, 1.0, 0.0]]), np.array([[0, 1, 2]]))
        res = convert._deviation(mesh, body)
        assert res['body_to_mesh'] is None
        # Point x=5mm -> 0.5cm -> nearest of x=0cm and x=1cm is 0.5cm = 5.0mm (NOT 0.0!)
        assert res['mesh_to_body']['max'] == pytest.approx(5.0, abs=1e-9)
        assert all(t in (f0, f1) for t in measured_targets)

    def test_convert_rejects_external_or_inactive_design_early(self, monkeypatch):
        other_design = SimpleNamespace(_is_design=True, name='external')
        active_design = SimpleNamespace(_is_design=True, name='active')
        app = SimpleNamespace(activeProduct=active_design)
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(convert, 'adsk', fake)

        comp = SimpleNamespace(parentDesign=other_design)
        mesh_body = SimpleNamespace(nativeObject=None, parentComponent=comp)
        with pytest.raises(RuntimeError, match='external or inactive'):
            convert.convert(mesh_body)

    def test_convert_groups_timeline_only_when_multiple_features_added_at_marker(self, monkeypatch):
        tl = _FakeTimeline(['U0', 'U1', 'U2'], marker_position=1)
        progress = SimpleNamespace(
            isCancelButtonShown=False,
            message='',
            progressValue=0,
            wasCancelled=False,
            show=lambda *a: None,
            hide=lambda: None,
        )
        app = SimpleNamespace(
            activeProduct=None,
            userInterface=SimpleNamespace(createProgressDialog=lambda: progress),
        )
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(convert, 'adsk', fake)

        design = SimpleNamespace(
            _is_design=True,
            designType=fake.fusion.DesignTypes.ParametricDesignType,
            timeline=tl,
            userParameters=SimpleNamespace(itemByName=lambda n: None, add=lambda *a: None),
        )
        app.activeProduct = design
        comp = SimpleNamespace(parentDesign=design)
        mesh_body = SimpleNamespace(nativeObject=None, parentComponent=comp, isLightBulbOn=True)

        box_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        dummy_mesh = Mesh(
            np.vstack([v for _, _, v, _ in box_faces]),
            np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(box_faces)]),
        )
        dummy_seg = SimpleNamespace(left_sharp=[], surfaces=[], labels=np.zeros(len(dummy_mesh.triangles), int))
        dummy_body = SimpleNamespace(isSolid=True, volume=1.0, faces=_FakeCollection())

        monkeypatch.setattr(convert, '_read_mesh', lambda mb: dummy_mesh)
        monkeypatch.setattr(convert, 'fine', lambda m: True)
        monkeypatch.setattr(convert, 'segment_strips', lambda m: dummy_seg)
        monkeypatch.setattr(convert, 'regularize', lambda m, s: s)
        monkeypatch.setattr(convert, 'patch_unbounded', lambda m, s: s)
        monkeypatch.setattr(convert, 'detect_blends', lambda m, s: [])
        monkeypatch.setattr(convert, 'sharp_topology', lambda m, s, b, k: (Topology([], [], []), set()))
        monkeypatch.setattr(convert, '_definition', lambda t, m, s: SimpleNamespace(createBody=lambda: dummy_body, outcomeInfo=[]))
        monkeypatch.setattr(convert, '_deviation', lambda *a, **kw: None)

        def add_two_features(c, b):
            tl.insert_entity(_FakeTimelineEntity('base', tl))
            return dummy_body

        def add_blend_feature(c, b, *a, **kw):
            tl.insert_entity(_FakeTimelineEntity('fillet', tl))
            return dummy_body, set()

        monkeypatch.setattr(convert, '_add_body', add_two_features)
        monkeypatch.setattr(convert, '_blends', add_blend_feature)

        convert.convert(mesh_body)
        assert tl.names == ['U0', 'base', 'fillet', 'U1', 'U2']
        assert len(tl.timelineGroups.groups) == 1
        g = tl.timelineGroups.groups[0]
        assert (g.start, g.end, g.name) == (1, 2, 'Mesh to Solid')
        assert progress.progressValue == len(convert.STEPS)

    def test_read_mesh_handles_quads_polygons_and_null_mesh(self):
        with pytest.raises(ValueError, match='no polygon mesh'):
            convert._read_mesh(SimpleNamespace(mesh=None))

        # 4 vertices forming a unit square quad in cm (0.0..1.0 cm -> 0..10 mm)
        pm = SimpleNamespace(
            nodeCoordinatesAsDouble=[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0],
            triangleCount=0,
            triangleNodeIndices=[],
            quadCount=1,
            quadNodeIndices=[0, 1, 2, 3],
            polygonCount=0,
            polygonNodeIndices=[],
            nodeCountPerPolygon=[],
        )
        mesh = convert._read_mesh(SimpleNamespace(mesh=pm))
        assert len(mesh.triangles) == 2
        assert mesh.triangle_areas().sum() == pytest.approx(100.0, abs=1e-9)

    def test_index_skips_degenerate_and_failed_evaluators(self):
        good_ev = SimpleNamespace(
            getParameterExtents=lambda: (True, 0.0, 1.0),
            getPointsAtParameters=lambda ts: (True, [_FakePoint3D(1.0, 0.0, 0.0) for _ in ts]),
        )
        bad_ext = SimpleNamespace(getParameterExtents=lambda: (False, 0.0, 0.0))
        bad_pts = SimpleNamespace(
            getParameterExtents=lambda: (True, 0.0, 1.0),
            getPointsAtParameters=lambda ts: (False, []),
        )
        edges = [
            SimpleNamespace(isDegenerate=True, evaluator=good_ev, faces=_FakeCollection()),
            SimpleNamespace(isDegenerate=False, evaluator=bad_ext, faces=_FakeCollection()),
            SimpleNamespace(isDegenerate=False, evaluator=bad_pts, faces=_FakeCollection()),
            SimpleNamespace(isDegenerate=False, evaluator=good_ev, faces=_FakeCollection([SimpleNamespace(tempId=7)])),
        ]
        idx = convert._index(SimpleNamespace(edges=_FakeCollection(edges)))
        assert len(idx) == 1
        assert idx[0][2] == {7}

    def test_feature_returns_none_on_empty_edges_or_runtime_error(self, monkeypatch):
        fake = _make_fake_adsk(app=SimpleNamespace(measureManager=None))
        monkeypatch.setattr(convert, 'adsk', fake)

        # Edge set creation raises RuntimeError -> returns None cleanly
        p_edge = _FakePoint3D(0.0, 0.0, 0.0)
        ev = SimpleNamespace(
            getParameterExtents=lambda: (True, 0.0, 1.0),
            getPointsAtParameters=lambda ts: (True, [p_edge for _ in ts]),
        )
        edge = SimpleNamespace(isDegenerate=False, evaluator=ev, faces=_FakeCollection())
        body = SimpleNamespace(edges=_FakeCollection([edge]))

        class _BadFilletEdgeSets:
            def addConstantRadiusEdgeSet(self, *a):
                raise RuntimeError('invalid edge set')

        comp = SimpleNamespace(
            parentDesign=SimpleNamespace(timeline=_FakeTimeline()),
            features=SimpleNamespace(
                filletFeatures=SimpleNamespace(createInput=lambda: SimpleNamespace(edgeSetInputs=_BadFilletEdgeSets()))
            ),
        )
        seg = SimpleNamespace(surfaces=[Plane(np.zeros(3), np.array([1.0, 0.0, 0.0])), Plane(np.zeros(3), np.array([0.0, 1.0, 0.0]))])
        blend = {
            'kind': 'fillet',
            'faces': [2],
            'sides': ([0], [1]),
            'pieces': [{'face': 2, 'sides': ([0], [1]), 'setback': 2.0}],
        }
        assert convert._feature(comp, body, seg, [blend], [[np.array([[0.0, 0.0, 0.0]])]], ['fillet_r1'], {}, [blend]) is None

    def test_two_distance_chamfer_tries_chain_true_when_both_flips_fail(self, monkeypatch):
        fake = _make_fake_adsk(app=SimpleNamespace(measureManager=None))
        monkeypatch.setattr(convert, 'adsk', fake)

        tl = _FakeTimeline(['base'])
        design = SimpleNamespace(timeline=tl)
        attempts = []

        class _EdgeSets:
            def addTwoDistancesChamferEdgeSet(self, edges, d1, d2, flipped, chain):
                self.flipped = flipped
                self.chain = chain

        class _ChamferFeatures:
            def createInput2(self):
                return SimpleNamespace(chamferEdgeSets=_EdgeSets())

            def add(self, inp):
                es = inp.chamferEdgeSets
                attempts.append((es.chain, es.flipped))
                ent = _FakeTimelineEntity('ch', tl)
                tl.insert_entity(ent)
                if not es.chain:
                    return None
                return SimpleNamespace(
                    healthState=fake.fusion.FeatureHealthStates.HealthyFeatureHealthState,
                    bodies=_FakeCollection(['body']),
                )

        p_edge = _FakePoint3D(0.0, 0.0, 0.0)
        ev = SimpleNamespace(
            getParameterExtents=lambda: (True, 0.0, 1.0),
            getPointsAtParameters=lambda ts: (True, [p_edge for _ in ts]),
        )
        body = SimpleNamespace(edges=_FakeCollection([SimpleNamespace(isDegenerate=False, evaluator=ev, faces=_FakeCollection())]))
        comp = SimpleNamespace(parentDesign=design, features=SimpleNamespace(chamferFeatures=_ChamferFeatures()))
        seg = SimpleNamespace(surfaces=[Plane(np.zeros(3), np.array([1.0, 0.0, 0.0])), Plane(np.zeros(3), np.array([0.0, 1.0, 0.0]))])
        blend = {
            'kind': 'chamfer',
            'faces': [2],
            'sides': ([0], [1]),
            'distances': (1.0, 3.0),
            'pieces': [{'face': 2, 'sides': ([0], [1]), 'setback': 3.0}],
        }
        monkeypatch.setattr(convert, '_swapped', lambda f, s, b: False)

        feat = convert._feature(comp, body, seg, [blend], [[np.array([[0.0, 0.0, 0.0]])]], ['chamfer_d1', 'chamfer_d2'], {}, [blend])
        assert feat is not None
        assert attempts == [(False, False), (False, True), (True, False)]

    def test_tessellate_empty_best_mesh_falls_back_to_mesh_calculator(self, monkeypatch):
        fake = _make_fake_adsk()
        monkeypatch.setattr(convert, 'adsk', fake)

        empty_tm = SimpleNamespace(nodeCoordinatesAsDouble=[], nodeIndices=[])
        calc_tm = SimpleNamespace(
            nodeCoordinatesAsDouble=[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            nodeIndices=[0, 1, 2],
        )
        calc_called = [False]

        class _Calc:
            surfaceTolerance = None

            def calculate(self):
                calc_called[0] = True
                return calc_tm

        mm = SimpleNamespace(
            displayMeshes=SimpleNamespace(count=1, bestMesh=empty_tm, item=lambda i: empty_tm),
            createMeshCalculator=lambda: _Calc(),
        )
        face = SimpleNamespace(meshManager=mm, geometry=SimpleNamespace(surfaceType=fake.core.SurfaceTypes.PlaneSurfaceType))
        body = SimpleNamespace(faces=_FakeCollection([face]))

        faces = convert._tessellate_body_faces(body)
        assert calc_called[0] is True
        assert len(faces) == 1
        assert faces[0][0] == 0
        assert faces[0][1] == 'plane'
        assert faces[0][2].shape == (3, 3)
        assert faces[0][3].shape == (1, 3)

    def test_deviation_partial_face_tessellation_falls_back_to_face_measure(self, monkeypatch):
        measured = []

        def fake_measure(pt, face):
            measured.append(face)
            return SimpleNamespace(value=abs(pt.x - face.x_cm))

        app = SimpleNamespace(measureManager=SimpleNamespace(measureMinimumDistance=fake_measure))
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(convert, 'adsk', fake)

        # Face 0 tessellates cleanly, Face 1 has no tessellation -> partial coverage (1 of 2)
        good_tm = SimpleNamespace(
            nodeCoordinatesAsDouble=[0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            nodeIndices=[0, 1, 2],
        )
        f0 = SimpleNamespace(
            x_cm=0.0,
            meshManager=SimpleNamespace(displayMeshes=SimpleNamespace(count=1, bestMesh=good_tm, item=lambda i: good_tm)),
            geometry=SimpleNamespace(surfaceType=fake.core.SurfaceTypes.PlaneSurfaceType),
        )
        f1 = SimpleNamespace(x_cm=1.0, meshManager=None, geometry=SimpleNamespace(surfaceType=fake.core.SurfaceTypes.PlaneSurfaceType))
        body = SimpleNamespace(faces=_FakeCollection([f0, f1]))
        mesh = Mesh(np.array([[10.0, 0.0, 0.0], [10.0, 1.0, 0.0], [10.0, 0.0, 1.0]]), np.array([[0, 1, 2]]))

        # Must fall back out of bidirectional_deviation so face 1 isn't omitted
        res = convert._deviation(mesh, body)
        assert res['body_to_mesh'] is None
        assert res['mesh_to_body']['max'] == pytest.approx(0.0, abs=1e-9)  # lies on face 1 (x = 1.0 cm = 10 mm)
        assert f1 in measured

    def test_convert_ignores_timeline_group_runtime_error_without_rollback(self, monkeypatch):
        tl = _FakeTimeline(['U0', 'U1'], marker_position=1)
        tl.timelineGroups = SimpleNamespace(add=lambda s, e: (_ for _ in ()).throw(RuntimeError('group denied')))
        progress = SimpleNamespace(
            isCancelButtonShown=False,
            message='',
            progressValue=0,
            wasCancelled=False,
            show=lambda *a: None,
            hide=lambda: None,
        )
        app = SimpleNamespace(
            activeProduct=None,
            userInterface=SimpleNamespace(createProgressDialog=lambda: progress),
        )
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(convert, 'adsk', fake)

        design = SimpleNamespace(
            _is_design=True,
            designType=fake.fusion.DesignTypes.ParametricDesignType,
            timeline=tl,
            userParameters=SimpleNamespace(itemByName=lambda n: None, add=lambda *a: None),
        )
        app.activeProduct = design
        comp = SimpleNamespace(parentDesign=design)
        mesh_body = SimpleNamespace(nativeObject=None, parentComponent=comp, isLightBulbOn=True)

        box_faces = _box_triangles(0, 10, 0, 10, 0, 10)
        dummy_mesh = Mesh(
            np.vstack([v for _, _, v, _ in box_faces]),
            np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(box_faces)]),
        )
        dummy_seg = SimpleNamespace(left_sharp=[], surfaces=[], labels=np.zeros(len(dummy_mesh.triangles), int))
        dummy_body = SimpleNamespace(isSolid=True, volume=1.0, faces=_FakeCollection())

        monkeypatch.setattr(convert, '_read_mesh', lambda mb: dummy_mesh)
        monkeypatch.setattr(convert, 'fine', lambda m: True)
        monkeypatch.setattr(convert, 'segment_strips', lambda m: dummy_seg)
        monkeypatch.setattr(convert, 'regularize', lambda m, s: s)
        monkeypatch.setattr(convert, 'patch_unbounded', lambda m, s: s)
        monkeypatch.setattr(convert, 'detect_blends', lambda m, s: [])
        monkeypatch.setattr(convert, 'sharp_topology', lambda m, s, b, k: (Topology([], [], []), set()))
        monkeypatch.setattr(convert, '_definition', lambda t, m, s: SimpleNamespace(createBody=lambda: dummy_body, outcomeInfo=[]))
        monkeypatch.setattr(convert, '_deviation', lambda *a, **kw: None)
        monkeypatch.setattr(convert, '_add_body', lambda c, b: (tl.insert_entity(_FakeTimelineEntity('base', tl)), dummy_body)[1])
        monkeypatch.setattr(convert, '_blends', lambda c, b, *a, **kw: (tl.insert_entity(_FakeTimelineEntity('fillet', tl)), (dummy_body, set()))[1])

        report = convert.convert(mesh_body)
        assert 'Result: solid' in report
        assert tl.names == ['U0', 'base', 'fillet', 'U1']  # NOT rolled back!
        assert mesh_body.isLightBulbOn is False


# ---------------------------------------------------------------------------
# 5. PrismaticMeshToSolid.py add-in lifecycle & safety (H3)
# ---------------------------------------------------------------------------

class TestAddinLifecycle:
    def test_command_destroy_removes_handlers_and_reentrancy_guard(self, monkeypatch):
        messages = []
        panel_controls = {}
        cmd_defs = {}

        class _Ctrl:
            def __init__(self, cid):
                self.cid = cid

            def deleteMe(self):
                panel_controls.pop(self.cid, None)

        class _CmdDef:
            def __init__(self, cid):
                self.cid = cid
                self.commandCreated = SimpleNamespace(add=lambda h: None)

            def deleteMe(self):
                cmd_defs.pop(self.cid, None)

        panel = SimpleNamespace(
            controls=SimpleNamespace(
                itemById=lambda cid: panel_controls.get(cid),
                addCommand=lambda cd: panel_controls.setdefault(cd.cid, _Ctrl(cd.cid)),
            )
        )
        ui = SimpleNamespace(
            allToolbarPanels=SimpleNamespace(itemById=lambda pid: panel if pid == 'SolidScriptsAddinsPanel' else None),
            commandDefinitions=SimpleNamespace(
                itemById=lambda cid: cmd_defs.get(cid),
                addButtonDefinition=lambda cid, *a: cmd_defs.setdefault(cid, _CmdDef(cid)),
            ),
            messageBox=lambda msg, title='': messages.append(msg),
        )
        app = SimpleNamespace(userInterface=ui)
        fake = _make_fake_adsk(app=app)

        addin = _load_module('test_prismatic_addin', os.path.join(ADDIN_DIR, 'PrismaticMeshToSolid.py'))
        monkeypatch.setattr(addin, 'adsk', fake)

        # Verify convert loads under unique module name, not bare 'convert'
        mod = addin._load_convert()
        assert addin.CONVERT_MODULE_NAME in sys.modules
        assert mod is sys.modules[addin.CONVERT_MODULE_NAME]

        # Simulate CommandCreated -> destroy cleans up per-invocation handlers
        addin._handlers.clear()
        destroy_cbs = []
        execute_cbs = []
        sel_input = SimpleNamespace(addSelectionFilter=lambda *a: None, setSelectionLimits=lambda *a: None)
        cmd = SimpleNamespace(
            commandInputs=SimpleNamespace(addSelectionInput=lambda *a: sel_input),
            execute=SimpleNamespace(add=lambda h: execute_cbs.append(h)),
            destroy=SimpleNamespace(add=lambda h: destroy_cbs.append(h)),
        )
        addin._CommandCreated().notify(SimpleNamespace(command=cmd))
        assert len(addin._handlers) == 2  # execute + destroy
        destroy_cbs[0].notify(SimpleNamespace())
        assert len(addin._handlers) == 0  # cleaned up, no memory leak!

        # Re-entrancy guard prevents overlapping conversions
        addin._running = True
        try:
            execute_cbs[0].notify(SimpleNamespace(command=None))
            assert any('already in progress' in m for m in messages)
        finally:
            addin._running = False

        # Missing panel in run()/stop() handled gracefully without crashing
        ui_no_panel = SimpleNamespace(
            allToolbarPanels=SimpleNamespace(itemById=lambda pid: None),
            commandDefinitions=SimpleNamespace(itemById=lambda cid: None),
            messageBox=lambda msg, title='': messages.append(msg),
        )
        fake_no_panel = _make_fake_adsk(app=SimpleNamespace(userInterface=ui_no_panel))
        monkeypatch.setattr(addin, 'adsk', fake_no_panel)
        messages.clear()
        addin.run({})
        assert any('not found' in m for m in messages)
        addin.stop({})  # must not raise

    def test_manifests_are_valid_json_with_expected_metadata(self):
        with open(os.path.join(ADDIN_DIR, 'PrismaticMeshToSolid.manifest')) as f:
            addin_manifest = json.load(f)
        desc = addin_manifest['description'][''].lower()
        for word in ('planes', 'cylinders', 'cones', 'spheres', 'tori', 'ruled', 'freeform', 'fillets', 'chamfers'):
            assert word in desc

        with open(os.path.join(TOOLS_DIR, 'fixture_exporter', 'fixture_exporter.manifest')) as f:
            exp_manifest = json.load(f)
        assert exp_manifest['version'] == '0.1.0'


# ---------------------------------------------------------------------------
# 6. tools/vendor_numpy.py (H4)
# ---------------------------------------------------------------------------

class TestVendorNumpy:
    @pytest.mark.parametrize(
        'plat,arch,expected',
        [
            ('darwin', 'arm64', 'macosx_14_0_arm64'),
            ('darwin', 'x86_64', 'macosx_10_15_x86_64'),
            ('win32', 'AMD64', 'win_amd64'),
            ('win32', 'ARM64', 'win_arm64'),
        ],
    )
    def test_wheel_platform_matrix(self, plat, arch, expected):
        assert vendor_numpy.wheel_platform(plat, arch) == expected

    @pytest.mark.parametrize('plat,arch', [('linux', 'x86_64'), ('darwin', 'ppc64'), ('win32', 'mips')])
    def test_wheel_platform_rejects_unsupported(self, plat, arch):
        with pytest.raises(SystemExit):
            vendor_numpy.wheel_platform(plat, arch)

    def test_cli_parse_args_defaults_and_overrides(self):
        defaults = vendor_numpy.parse_args([])
        assert defaults.python_version == '3.14'
        assert defaults.numpy_version == '2.5.4'
        assert defaults.platform is None

        custom = vendor_numpy.parse_args(['--python-version', '3.12', '--numpy-version', '2.1.0', '--platform', 'win_arm64'])
        assert custom.python_version == '3.12'
        assert custom.numpy_version == '2.1.0'
        assert custom.platform == 'win_arm64'

    def test_install_wheel_skips_tests_and_swaps_atomically(self, tmp_path):
        lib_dir = tmp_path / 'lib'
        lib_dir.mkdir()
        (lib_dir / 'old_marker.txt').write_text('old')

        whl = tmp_path / 'numpy-2.5.4-cp314-cp314-macosx_14_0_arm64.whl'
        with zipfile.ZipFile(whl, 'w') as zf:
            zf.writestr('numpy/__init__.py', '__version__ = "2.5.4"\n')
            zf.writestr('numpy/_core/_multiarray_umath.cpython-314-darwin.so', b'ELF')
            zf.writestr('numpy/tests/test_big.py', 'should be skipped')
            zf.writestr('numpy/linalg/tests/test_linalg.py', 'should be skipped')

        vendor_numpy.install_wheel(str(whl), str(lib_dir))
        assert (lib_dir / 'numpy' / '__init__.py').is_file()
        assert (lib_dir / 'numpy' / '_core' / '_multiarray_umath.cpython-314-darwin.so').is_file()
        assert not (lib_dir / 'numpy' / 'tests').exists()
        assert not (lib_dir / 'numpy' / 'linalg' / 'tests').exists()
        assert not (lib_dir / 'old_marker.txt').exists()
        assert not (tmp_path / 'lib.tmp').exists()
        assert not (tmp_path / 'lib.bak').exists()

    def test_install_wheel_rollback_on_missing_binary_and_swap_error(self, tmp_path, monkeypatch):
        lib_dir = tmp_path / 'lib'
        lib_dir.mkdir()
        (lib_dir / 'sentinel.txt').write_text('keep-me')

        # 1. Missing compiled _multiarray_umath -> raises and preserves existing lib/
        bad_whl = tmp_path / 'numpy-bad.whl'
        with zipfile.ZipFile(bad_whl, 'w') as zf:
            zf.writestr('numpy/__init__.py', '')
        with pytest.raises(RuntimeError, match='_multiarray_umath'):
            vendor_numpy.install_wheel(str(bad_whl), str(lib_dir))
        assert (lib_dir / 'sentinel.txt').read_text() == 'keep-me'
        assert not (tmp_path / 'lib.tmp').exists()

        # 2. Failure during atomic swap -> restores lib.bak to lib/
        good_whl = tmp_path / 'numpy-good.whl'
        with zipfile.ZipFile(good_whl, 'w') as zf:
            zf.writestr('numpy/__init__.py', '')
            zf.writestr('numpy/_core/_multiarray_umath.pyd', b'MZ')

        real_rename = os.rename
        calls = [0]

        def flaky_rename(src, dst):
            calls[0] += 1
            if calls[0] == 2:  # fail on stage_dir -> lib_dir swap
                raise OSError('simulated swap failure')
            return real_rename(src, dst)

        monkeypatch.setattr(vendor_numpy.os, 'rename', flaky_rename)
        with pytest.raises(OSError, match='simulated swap failure'):
            vendor_numpy.install_wheel(str(good_whl), str(lib_dir))
        assert (lib_dir / 'sentinel.txt').read_text() == 'keep-me'
        assert not (tmp_path / 'lib.tmp').exists()
        assert not (tmp_path / 'lib.bak').exists()

    @pytest.mark.parametrize('evil_member', ['../../evil.txt', '/etc/passwd'])
    def test_install_wheel_blocks_zip_slip(self, tmp_path, evil_member):
        lib_dir = tmp_path / 'lib'
        lib_dir.mkdir()
        (lib_dir / 'sentinel.txt').write_text('untouched')

        evil_whl = tmp_path / 'numpy-evil.whl'
        with zipfile.ZipFile(evil_whl, 'w') as zf:
            zf.writestr('numpy/__init__.py', '')
            zf.writestr('numpy/_core/_multiarray_umath.cpython-314-darwin.so', b'ELF')
            zf.writestr(evil_member, 'pwned')

        with pytest.raises(RuntimeError, match='Unsafe wheel member path'):
            vendor_numpy.install_wheel(str(evil_whl), str(lib_dir))
        assert (lib_dir / 'sentinel.txt').read_text() == 'untouched'
        assert not (tmp_path / 'lib.tmp').exists()
        assert not (tmp_path / 'evil.txt').exists()


# ---------------------------------------------------------------------------
# 7. tools/fixture_exporter/fixture_exporter.py (C4, H5, M6)
# ---------------------------------------------------------------------------

class TestFixtureExporter:
    @pytest.mark.parametrize('true_unit,scale', [('mm', 1.0), ('cm', 10.0), ('in', 25.4), ('m', 1000.0)])
    def test_coarse_12_sided_cylinder_stl_unit_matching(self, true_unit, scale):
        # A 12-sided inscribed cylinder of radius R has inscribed octagon/dodecagon bbox shrunk by
        # cos(pi/12) ~= 0.9659 (3.4% smaller than exact cylinder -> failed old 1e-3 tol, passes 0.05!)
        r_exact = 10.0
        h = 20.0
        ref_diag = float(np.linalg.norm([2 * r_exact, 2 * r_exact, h]))
        # 12-sided prism rotated 15 deg so X/Y span is 2 * r_exact * cos(15 deg)
        angles = np.linspace(0.0, 2 * np.pi, 12, endpoint=False) + np.pi / 12
        xs, ys = r_exact * np.cos(angles), r_exact * np.sin(angles)
        coarse_diag_mm = float(np.linalg.norm([np.ptp(xs), np.ptp(ys), h]))
        assert abs(coarse_diag_mm / ref_diag - 1.0) > 1e-3  # proves old tol would have failed
        assert abs(coarse_diag_mm / ref_diag - 1.0) < 0.05

        deleted = []
        unit_scales = {'mm': 1.0, 'cm': 10.0, 'in': 25.4, 'm': 1000.0}
        probes = [('mm', 'mm'), ('cm', 'cm'), ('in', 'in'), ('m', 'm')]

        def fake_import(unit_enum):
            # STL coordinates were written in true_unit; re-importing with unit_enum scales by unit_scales[unit_enum] / scale
            mesh = SimpleNamespace(
                unit=unit_enum,
                deleteMe=lambda u=unit_enum: deleted.append(u),
            )
            diag = coarse_diag_mm * (unit_scales[unit_enum] / scale)
            return mesh, diag

        mesh, matched = fixture_exporter.select_matching_stl_unit(ref_diag, fake_import, probes)
        assert matched == true_unit
        assert mesh.unit == true_unit
        # Every rejected probe before the match had deleteMe() called
        expected_rejected = [u for u, _ in probes[: [u for u, _ in probes].index(true_unit)]]
        assert deleted == expected_rejected

    def test_select_matching_stl_unit_guards_zero_ref(self):
        with pytest.raises(RuntimeError, match='degenerate'):
            fixture_exporter.select_matching_stl_unit(0.0, lambda u: (None, 1.0), [('mm', 'mm')])

    def test_slug_collision_detection_and_disambiguation(self):
        files = ['Bracket-A.step', 'bracket_a.stp', 'Gear.step']
        collisions = fixture_exporter.detect_slug_collisions(files)
        assert collisions == {'bracket_a': ['Bracket-A.step', 'bracket_a.stp']}

        used = set()
        n1 = fixture_exporter.assign_fixture_name('bracket_a', 0, 1, used)
        n2 = fixture_exporter.assign_fixture_name('bracket_a', 0, 1, used)
        n3 = fixture_exporter.assign_fixture_name('bracket_a', 0, 1, used)
        assert [n1, n2, n3] == ['bracket_a', 'bracket_a_dup2', 'bracket_a_dup3']

    def test_build_face_neighbours_filters_seam_self_loops(self):
        # Face 0: bottom plane, Face 1: cylinder (with seam edge [1, 1]), Face 2: top plane
        edge_faces = [[0, 1], [1, 1], [1, 2]]
        neighbours = fixture_exporter.build_face_neighbours(3, edge_faces)
        assert neighbours == [[1], [0, 2], [1]]

    def test_export_in_throwaway_doc_uses_doc_product_not_active_product(self, tmp_path, monkeypatch):
        active_design_touched = [False]

        class _UntouchedActiveDesign:
            _is_design = True

            @property
            def rootComponent(self):
                active_design_touched[0] = True
                raise AssertionError('Must NOT touch app.activeProduct!')

        class _ReadOnlyUnitsManager:
            @property
            def defaultLengthUnits(self):
                return 'cm'

        units_mgr = _ReadOnlyUnitsManager()
        fusion_units_mgr = SimpleNamespace(distanceDisplayUnits=None)
        closed = [False]
        base_events = []

        fake_face = SimpleNamespace(
            tempId=1,
            area=1.0,
            centroid=_FakePoint3D(0, 0, 0),
            geometry=SimpleNamespace(surfaceType=0, origin=_FakePoint3D(0, 0, 0), normal=_FakeVector3D(0, 0, 1)),
        )
        fake_body = SimpleNamespace(
            faces=_FakeCollection([fake_face]),
            edges=_FakeCollection([]),
            volume=1.0,
            area=6.0,
            boundingBox=SimpleNamespace(minPoint=_FakePoint3D(0, 0, 0), maxPoint=_FakePoint3D(1, 1, 1)),
        )

        class _Base:
            bodies = _FakeCollection([fake_body])

            def startEdit(self):
                base_events.append('startEdit')
                return True

            def finishEdit(self):
                base_events.append('finishEdit')

        throwaway_design = SimpleNamespace(
            _is_design=True,
            designType=None,
            unitsManager=units_mgr,
            fusionUnitsManager=fusion_units_mgr,
            rootComponent=SimpleNamespace(
                features=SimpleNamespace(baseFeatures=SimpleNamespace(add=lambda: _Base())),
                bRepBodies=SimpleNamespace(add=lambda tb, b: None),
            ),
            exportManager=SimpleNamespace(
                createSTLExportOptions=lambda body, stl: SimpleNamespace(meshRefinement=None),
                execute=lambda opts: True,
            ),
        )
        throwaway_doc = SimpleNamespace(
            products=SimpleNamespace(itemByProductType=lambda t: throwaway_design if t == 'DesignProductType' else None),
            close=lambda save: closed.__setitem__(0, True),
        )
        app = SimpleNamespace(
            activeProduct=_UntouchedActiveDesign(),
            documents=SimpleNamespace(add=lambda dt: throwaway_doc),
        )
        fake = _make_fake_adsk(app=app)
        monkeypatch.setattr(fixture_exporter, 'adsk', fake)
        monkeypatch.setattr(fixture_exporter, '_refinements', lambda: [])  # test doc setup + part.json

        fixture_exporter._export_in_throwaway_doc(app, object(), str(tmp_path), {'step_file': 'a.step'})
        assert active_design_touched[0] is False
        assert fusion_units_mgr.distanceDisplayUnits == fake.fusion.DistanceUnits.MillimeterDistanceUnits
        assert base_events == ['startEdit', 'finishEdit']
        assert closed[0] is True
        assert (tmp_path / 'part.json').is_file()

    def test_safe_volume_handles_runtime_error(self):
        class _BadBody:
            @property
            def volume(self):
                raise RuntimeError('unsound')

        assert fixture_exporter._safe_volume(_BadBody()) == -1.0
        assert fixture_exporter._safe_volume(SimpleNamespace(volume=12.5)) == 12.5

    def test_atomic_replace_dir_restores_existing_on_failure(self, tmp_path, monkeypatch):
        out_dir = tmp_path / 'fixture_a'
        out_dir.mkdir()
        (out_dir / 'part.json').write_text('{"old":true}')
        stage_dir = tmp_path / 'fixture_a.tmp_1'
        stage_dir.mkdir()
        (stage_dir / 'part.json').write_text('{"new":true}')

        real_rename = os.rename
        calls = [0]

        def fail_second(src, dst):
            calls[0] += 1
            if calls[0] == 2:
                raise OSError('swap failed')
            return real_rename(src, dst)

        monkeypatch.setattr(fixture_exporter.os, 'rename', fail_second)
        with pytest.raises(OSError, match='swap failed'):
            fixture_exporter._atomic_replace_dir(str(stage_dir), str(out_dir))
        assert (out_dir / 'part.json').read_text() == '{"old":true}'

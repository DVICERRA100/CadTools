from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from prismatic import Mesh
from prismatic.blends import _circle, _enclosed, _measure_fillet, _two_plane_radius, detect_blends
from prismatic.chamfers import rule_strips
from prismatic.fixtures import load_mesh
from prismatic.freeform import absorb_tiny_faces, merge_freeform, patch_unbounded
from prismatic.intent import apply_intent
from prismatic.primitives import Cylinder, Plane
from prismatic.profiles import from_sections
from prismatic.regularize import regularize
from prismatic.segment import segment

UPPER_LINK = Path(__file__).resolve().parents[2] / 'fixtures' / 'upper_link' / 'mesh_medium.json'


def pipeline(mesh):
    seg = segment(mesh)
    seg = merge_freeform(mesh, rule_strips(mesh, regularize(mesh, seg)))
    return patch_unbounded(mesh, apply_intent(mesh, absorb_tiny_faces(mesh, from_sections(mesh, seg))))


def loft(rings, labels=None):
    """Closed mesh through closed rings of points, each end capped by a fan from its
    centre; labels: a face per gap between rings, then one per cap."""
    n = len(rings[0])
    V = np.vstack(list(rings) + [rings[0].mean(axis=0, keepdims=True), rings[-1].mean(axis=0, keepdims=True)])
    i = np.arange(n)
    j = (i + 1) % n
    last = (len(rings) - 1) * n
    T = np.vstack([np.c_[k * n + i, k * n + j, (k + 1) * n + j, k * n + i, (k + 1) * n + j, (k + 1) * n + i].reshape(-1, 3)
                   for k in range(len(rings) - 1)] + [np.c_[np.full(n, len(V) - 2), j, i], np.c_[np.full(n, len(V) - 1), last + i, last + j]])
    v = V[T]
    if np.einsum('ij,ij->i', v[:, 0], np.cross(v[:, 1], v[:, 2])).sum() < 0:
        T = T[:, ::-1]
    return Mesh(V, T, None if labels is None else np.repeat(labels, [2 * n] * (len(rings) - 1) + [n, n]))


def rounded_rect(z, inset, a=20.0, b=15.0, r=5.0, k=8):
    """2a x 2b rectangle with r corners at height z, set in by `inset`."""
    t = np.linspace(0, np.pi / 2, k + 1)
    return np.vstack([np.c_[sx * (a - r) + (r - inset) * np.cos(t + q * np.pi / 2),
                            sy * (b - r) + (r - inset) * np.sin(t + q * np.pi / 2), np.full(k + 1, z)]
                      for q, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)])])


def test_upper_link_fillets_and_chamfers():
    """Six r = 20 mm corner arcs (two rounding outside corners) and five 2 mm chamfer
    chains, each as one blend, measured exactly."""
    mesh, _ = load_mesh(UPPER_LINK)
    seg = pipeline(mesh)
    blends = detect_blends(mesh, seg)
    assert Counter((b['kind'], b['convex']) for b in blends) == {
        ('fillet', True): 2, ('fillet', False): 4, ('chamfer', True): 3, ('chamfer', False): 2}
    for b in blends:
        if b['kind'] == 'fillet':
            assert b['radius'] == pytest.approx(20.0, abs=1e-3)
        else:
            assert b['distances'] == pytest.approx([2.0, 2.0], abs=3e-3)
        assert all(p['sides'][0] and p['sides'][1] for p in b['pieces'])
    # The chamfer chains run along the profile arcs, so they come after them.
    assert any(b['after'] for b in blends)
    assert all(j < k for k in range(len(blends)) for j in blends[k]['after'])


def test_tapered_cut_is_not_a_chamfer():
    """A plane cutting a block's edge 1.5 mm back all along is a chamfer; one whose setback
    runs from d0 to d1 along the edge is not: no constant-distance chamfer makes it."""
    for d0, d1 in ((1.5, 1.5), (1.0, 2.0), (1.2, 1.8)):
        mesh = loft([np.array([(x, 0, 0), (x, 10, 0), (x, 10, 8 - d), (x, 10 - d, 8), (x, 0, 8)])
                     for x, d in zip(np.linspace(-20, 20, 21), np.linspace(d0, d1, 21))])
        blends = detect_blends(mesh, pipeline(mesh))
        assert [b['distances'] for b in blends] == ([pytest.approx([1.5, 1.5])] if d0 == d1 else [])


def test_two_distance_chamfer_chain():
    """A chamfer 2 mm down the walls and 1 mm across the top of a rounded block: one chain
    of plane and cone pieces, each distance given against the side it runs along."""
    mesh = loft([rounded_rect(z, 0) for z in np.linspace(0, 8, 4)] + [rounded_rect(10, 1)])
    seg = pipeline(mesh)
    chamfer, = [b for b in detect_blends(mesh, seg) if b['kind'] == 'chamfer']
    top, = [k for k, side in enumerate(chamfer['sides'])
            if any(seg.surfaces[g].kind == 'plane' and abs(seg.surfaces[g].normal[2]) == 1 for g in side)]
    assert chamfer['distances'][top] == pytest.approx(1.0, abs=1e-3)
    assert chamfer['distances'][1 - top] == pytest.approx(2.0, abs=1e-3)


def test_enclosed_rejects_single_face_over_cap():
    area = np.array([50.0, 10.0])
    nbrs = {0: [1], 1: [0]}
    assert _enclosed(0, nbrs, stop={1}, cap=20.0, area=area) is None
    assert _enclosed(0, nbrs, stop={1}, cap=100.0, area=area) == {0}


def test_two_plane_radius_recovers_convex_and_concave_fillets():
    # Two orthogonal planes x = 0 and y = 0, convex fillet of radius 2.5 along z.
    s1 = Plane(np.zeros(3), np.array([1.0, 0.0, 0.0]))
    s2 = Plane(np.zeros(3), np.array([0.0, 1.0, 0.0]))
    normal = lambda g, p: np.tile(s1.normal if g == 0 else s2.normal, (len(p), 1))
    ang = np.linspace(0.05, np.pi / 2 - 0.05, 15)
    z = np.linspace(0.0, 5.0, 4)
    aa, zz = np.meshgrid(ang, z, indexing='ij')
    r_true = 2.5
    pts_cvx = np.c_[-r_true + r_true * np.cos(aa.ravel()),
                    -r_true + r_true * np.sin(aa.ravel()), zz.ravel()]
    assert _two_plane_radius(pts_cvx, s1, s2, normal, 0, 1, True, 1.8) == pytest.approx(r_true, abs=1e-6)

    # Concave fillet of radius 3.0 between the same two planes (ball centered at (+r, +r)).
    r_ccv = 3.0
    pts_ccv = np.c_[r_ccv - r_ccv * np.cos(aa.ravel()),
                    r_ccv - r_ccv * np.sin(aa.ravel()), zz.ravel()]
    assert _two_plane_radius(pts_ccv, s1, s2, normal, 0, 1, False, 2.0) == pytest.approx(r_ccv, abs=1e-6)

    # Steep 150-degree convex fillet starting from a poor initial guess (r_true=2.5, r0=1.75).
    half = np.radians(75.0)
    p1 = Plane(np.zeros(3), np.array([np.cos(half), np.sin(half), 0.0]))
    p2 = Plane(np.zeros(3), np.array([np.cos(half), -np.sin(half), 0.0]))
    n_steep = lambda g, p: np.tile(p1.normal if g == 0 else p2.normal, (len(p), 1))
    centre = np.array([-r_true / np.cos(half), 0.0, 0.0])
    ang_steep = np.linspace(-half + 0.05, half - 0.05, 15)
    as_, zs = np.meshgrid(ang_steep, z, indexing='ij')
    pts_steep = centre + np.c_[r_true * np.cos(as_.ravel()), r_true * np.sin(as_.ravel()), zs.ravel()]
    assert _two_plane_radius(pts_steep, p1, p2, n_steep, 0, 1, True, 1.75) == pytest.approx(r_true, abs=1e-6)


def test_circle_collinear_points_no_warning_and_measure_fillet_rejects_non_contact():
    # Collinear points must not trigger sqrt RuntimeWarning.
    c, r = _circle(np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]]))
    assert np.isfinite(r) and r >= 0.0

    # A fake fillet with 0 cross-sections whose supports do NOT touch the rolling ball must be rejected.
    verts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]])
    tris = np.array([[0, 1, 2], [1, 3, 2]])
    mesh = Mesh(verts, tris)
    # Cylinder + far-away plane: rolling ball of radius 2.0 does not contact the face vertices.
    s_fil = Cylinder(np.array([0.0, 0.0, -2.0]), np.array([1.0, 0.0, 0.0]), 2.0)
    s_a = Cylinder(np.array([0.0, 0.0, 50.0]), np.array([1.0, 0.0, 0.0]), 5.0)
    s_b = Plane(np.array([0.0, 100.0, 0.0]), np.array([0.0, 1.0, 0.0]))
    surfaces = [s_fil, s_a, s_b]
    normal = lambda g, p: surfaces[g].normal_at(p)
    rail = dict(edges=np.array([[0, 1]]), length=1.0)
    cand = dict(kind='fillet', face=0, rails=(rail, rail), sides=([1], [2]),
                size=2.0, turn=90.0, convex=1.0, rail_length=1.0)
    assert _measure_fillet(cand, mesh, np.array([0, 1]), surfaces, normal, tol=1e-3) is None

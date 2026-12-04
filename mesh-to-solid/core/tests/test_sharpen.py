from itertools import product
from pathlib import Path

import numpy as np
import pytest

from prismatic import Mesh
from prismatic.blends import detect_blends
from prismatic.check import _from_polyline, check
from prismatic.fixtures import load_mesh
from prismatic.freeform import FreeformSurface
from prismatic.primitives import Cone, Cylinder, Plane, Sphere, Torus
from prismatic.segment import Segmentation
from prismatic.sharpen import _meet, _new, _resolve, _spots, sharp_edges, sharp_topology, sharpen
from prismatic.topology import Edge, Face, Line, Topology
from test_blends import loft, pipeline

FIXTURES = Path(__file__).resolve().parents[2] / 'fixtures'


@pytest.mark.parametrize('name', ['upper_link', 'lower_link'])
def test_sharp_body(name):
    """Every fillet and chamfer comes off: the sharp body is sound, and each feature's
    edge points lie on the sharp edge between its two sides (the chamfers riding on the
    corner arcs get theirs from the arc's fillet, applied first)."""
    mesh, _ = load_mesh(FIXTURES / name / 'mesh_medium.json')
    seg = pipeline(mesh)
    blends = detect_blends(mesh, seg)
    topo, kept = sharp_topology(mesh, seg, blends)
    assert not kept
    assert not check(topo)
    assert len(topo.faces) == len(seg.surfaces) - sum(len(b['faces']) for b in blends)

    _, _, face_of = sharpen(mesh, seg, blends)
    faces_of = {}
    for f, face in enumerate(topo.faces):
        for loop in face.loops:
            for e, _ in loop:
                faces_of.setdefault(e, set()).add(int(face_of[f]))
    removed = {f for b in blends for f in b['faces']}
    t = np.linspace(0, 1, 2000)
    for b, points in zip(blends, sharp_edges(mesh, seg, blends)):
        for p, q in zip(b['pieces'], points):
            a, c = set(p['sides'][0]), set(p['sides'][1])
            if (a | c) & removed:
                continue
            edges = [e for e, fs in faces_of.items() if fs & a and fs & c]
            d = np.min([_from_polyline(q, topo.edges[e].curve.at(t)) for e in edges], axis=0)
            assert np.median(d) < 0.01


def test_blends_already_kept_stay_kept():
    mesh, _ = load_mesh(FIXTURES / 'upper_link' / 'mesh_medium.json')
    seg = pipeline(mesh)
    blends = detect_blends(mesh, seg)
    k = next(k for k, b in enumerate(blends) if not b['after'])
    topo, kept = sharp_topology(mesh, seg, blends, {k})
    assert kept == {k} and not check(topo)


def rounded_box(a=20.0, b=15.0, c=10.0, r=3.0, k=8, n=12):
    """2a x 2b x 2c box with every edge filleted r: 6 planes, 12 quarter cylinders and 8
    sphere corners, each its own exact face."""
    half, inner = np.array([a, b, c]), np.array([a, b, c]) - r
    t = np.linspace(0, np.pi / 2, k + 1)
    grids, surfaces = [], []
    for s in product((-1, 1), repeat=3):
        u, v = np.meshgrid(t, t, indexing='ij')
        grids.append(s * (inner + r * np.stack([np.cos(v) * np.cos(u), np.cos(v) * np.sin(u), np.sin(v)], -1)))
        surfaces.append(Sphere(s * inner, r))
    for i in range(3):
        j, l = (i + 1) % 3, (i + 2) % 3
        for sj, sl in product((-1, 1), repeat=2):
            g = np.zeros((n, k + 1, 3))
            g[..., i], u = np.meshgrid(np.linspace(-inner[i], inner[i], n), t, indexing='ij')
            g[..., j], g[..., l] = sj * (inner[j] + r * np.cos(u)), sl * (inner[l] + r * np.sin(u))
            grids.append(g)
            surfaces.append(Cylinder(np.eye(3)[j] * sj * inner[j] + np.eye(3)[l] * sl * inner[l], np.eye(3)[i], r))
        for si in (-1, 1):
            g = np.zeros((n, n, 3))
            g[..., i] = si * half[i]
            g[..., j], g[..., l] = np.meshgrid(np.linspace(-inner[j], inner[j], n), np.linspace(-inner[l], inner[l], n), indexing='ij')
            grids.append(g)
            surfaces.append(Plane(np.eye(3)[i] * si * half[i], np.eye(3)[i] * si))
    V, T, L = [], [], []
    for label, g in enumerate(grids):
        idx = sum(len(v) for v in V) + np.arange(g.shape[0] * g.shape[1]).reshape(g.shape[:2])
        q = np.c_[idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()]
        V.append(g.reshape(-1, 3))
        T.append(np.r_[q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
        L += [label] * len(T[-1])
    V, T = np.vstack(V), np.vstack(T)
    p = V[T]
    out = np.einsum('ij,ij->i', np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p.mean(axis=1)) < 0
    T[out] = T[out][:, ::-1]  # convex about the origin
    mesh = Mesh(V, T, np.array(L)).welded(1e-6)
    return mesh, Segmentation(mesh.face_groups, surfaces)


def test_rounded_box_is_one_fillet_on_a_box():
    """Twelve edge fillets meeting at eight sphere corners are one Fillet feature, and
    under it is the plain box."""
    mesh, seg = rounded_box()
    blends = detect_blends(mesh, seg)
    assert len(blends) == 1 and sorted(blends[0]['faces']) == [f for f, s in enumerate(seg.surfaces) if s.kind != 'plane']
    assert blends[0]['radius'] == pytest.approx(3.0)
    topo, kept = sharp_topology(mesh, seg, blends)
    assert not kept and not check(topo) and len(topo.faces) == 6
    assert np.allclose(np.sort(np.abs(topo.vertices), axis=0), [[20, 15, 10]] * 8)


def test_plate_and_boss():
    """Revolved plate (rim chamfered 1 mm) under a boss (foot filleted r = 2, top chamfered
    0.5 mm): closed-loop blends, convex and concave, all come off."""
    Z = np.array([0, 0, 1.0])
    prof = [(20, 0), (20, 2), (19, 3), (10, 3)]
    prof += [(10 - 2 * np.sin(p), 5 - 2 * np.cos(p)) for p in np.linspace(0, np.pi / 2, 13)[1:]]
    prof += [(8, z) for z in np.linspace(5, 11.5, 5)[1:]] + [(7.5, 12)]
    labels = [1, 2, 3] + [4] * 12 + [5] * 4 + [6, 0, 7]
    t = np.linspace(0, 2 * np.pi, 96, endpoint=False)
    mesh = loft([np.c_[r * np.cos(t), r * np.sin(t), np.full(96, z)] for r, z in prof], labels)
    seg = Segmentation(mesh.face_groups, [
        Plane(np.zeros(3), -Z), Cylinder(np.zeros(3), Z, 20), Cone(np.array([0, 0, 22.0]), -Z, np.pi / 4),
        Plane(3 * Z, Z), Torus(5 * Z, Z, 10, 2), Cylinder(np.zeros(3), Z, 8), Cone(np.array([0, 0, 19.5]), -Z, np.pi / 4),
        Plane(12 * Z, Z)])
    blends = detect_blends(mesh, seg)
    assert sorted((b['kind'], b['convex'], round(b.get('radius', b.get('distance')), 3)) for b in blends) == [
        ('chamfer', True, 0.5), ('chamfer', True, 1.0), ('fillet', False, 2.0)]
    topo, kept = sharp_topology(mesh, seg, blends)
    assert not kept and not check(topo) and len(topo.faces) == 5


def test_resolve_handles_cycles_symmetrically():
    # Mutual dependency between removed faces 10 and 11: both must receive all surviving
    # faces {1, 2} regardless of dictionary iteration order, with finite setbacks.
    pieces = {
        10: (0, [1, 11], 2.0),
        11: (1, [2, 10], 3.0),
    }
    res = _resolve(pieces)
    assert res[10][1] == {1, 2}
    assert res[11][1] == {1, 2}
    assert res[10][2] == pytest.approx(5.0)
    assert res[11][2] == pytest.approx(5.0)


def test_spots_includes_loop_gap_and_new_compares_problem_kind():
    pts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    topo = Topology(
        vertices=[pts[0], pts[1]],
        edges=[Edge(0, 1, Line(pts[0], pts[1]), pts)],
        faces=[Face(Plane(np.zeros(3), np.array([0, 0, 1.0])), False, loops=[[(0, False)]], label=0)],
    )
    spots = _spots({'loop gap': [(0, 0.0)], 'vertex off face': [(0, 0.02)]}, topo, np.array([0]))
    kinds = {s[1] for s in spots}
    assert kinds == {'loop gap', 'vertex off face'}

    # An existing 'curve swings off its samples' at the same location must NOT suppress a
    # new 'vertex off face' or 'loop gap'.
    before = [(False, 'curve swings off its samples', {0}, pts, 0.5)]
    for s in spots:
        assert _new(s, before)


def test_meet_rejects_fitted_surfaces():
    knots = np.array([0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0])
    ff = FreeformSurface(np.zeros((4, 4, 3)), knots, knots)
    pl = Plane(np.zeros(3), np.array([0.0, 0.0, 1.0]))
    assert not _meet([pl, ff], np.zeros(3), 1.0)

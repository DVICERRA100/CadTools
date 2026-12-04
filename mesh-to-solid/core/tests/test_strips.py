import numpy as np
import pytest
from test_segment import REPO_FIXTURES, prism

from prismatic.fixtures import load_mesh
from prismatic.mesh import Mesh
from prismatic.primitives import Cylinder, Plane, Torus
from prismatic.strips import _Part, _arc_radius, _leave_sharp, _rings, fine, segment_strips


def test_fine_cylinder_is_one_face_plus_caps():
    seg = segment_strips(prism(200))
    assert sorted(s.kind for s in seg.surfaces) == ['cylinder', 'plane', 'plane']
    assert seg.surfaces[seg.labels[0]].radius == pytest.approx(5.0, abs=1e-3)


def test_only_fine_exports_are_read_as_strips():
    assert fine(prism(200))
    assert not fine(prism(24))


@pytest.mark.parametrize('path', sorted(REPO_FIXTURES.glob('*/mesh_*.json')), ids=lambda p: p.parent.name + '/' + p.stem)
def test_fixture_exports_keep_fitted_segmentation(path):
    """The STEP fixtures are coarse exports: they keep the fit-based segmentation."""
    assert not fine(load_mesh(path)[0])


def test_fine_rounds_are_left_sharp_and_listed():
    """A rounded square: its 0.2 mm corners go, and the sides meet in sharp edges."""
    corners = [(5, 5), (-5, 5), (-5, -5), (5, -5)]
    arcs = [c + .2 * np.c_[np.cos(a), np.sin(a)] - .2 * np.sign(c) * [1, 1] for c, a in zip(
        np.array(corners), [np.linspace(q, q + np.pi / 2, 30) for q in np.pi / 2 * np.arange(4)])]
    ring = np.vstack(arcs)
    n = len(ring)
    verts = np.vstack([np.c_[ring, np.zeros(n)], np.c_[ring, np.full(n, 10.0)]])
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris += [(i, j, n + j), (i, n + j, n + i)]
    for i in range(1, n - 1):
        tris += [(0, i + 1, i), (n, n + i, n + i + 1)]
    seg = segment_strips(Mesh(verts, tris))
    assert sorted(seg.left_sharp) == pytest.approx([.2] * 4, abs=.01)
    assert [s.kind for s in seg.surfaces].count('plane') == 6


def test_rings_detects_large_radius_beyond_60mm():
    # A cylinder of radius 80 mm (previously dropped by hardcoded r < 60).
    m = prism(200, radius=80.0, height=20.0)
    part = _Part(m)
    rings = _rings(part, [np.array([0.0, 0.0, 1.0])])
    assert len(rings) == 2
    assert all(r[3] == pytest.approx(80.0, abs=1e-3) for r in rings)


def test_arc_radius_keeps_full_360_small_bore_and_oring():
    # A full 360-degree small cylinder (r = 0.2 mm) must NOT be classified as a fine round.
    m = prism(64, radius=0.2, height=5.0)
    part = _Part(m)
    side_tris = np.flatnonzero(np.abs(part.normals[:, 2]) < 0.5)
    cyl = Cylinder(np.zeros(3), np.array([0.0, 0.0, 1.0]), 0.2)
    assert _arc_radius(part, cyl, side_tris) == 0.0

    # A full 360-degree O-ring torus (minor r = 0.2 mm) must NOT be deleted either.
    u = np.linspace(0, 2 * np.pi, 32, endpoint=False)
    v = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    uu, vv = np.meshgrid(u, v, indexing='ij')
    R, r = 5.0, 0.2
    verts = np.column_stack([((R + r * np.cos(vv)) * np.cos(uu)).ravel(),
                             ((R + r * np.cos(vv)) * np.sin(uu)).ravel(),
                             (r * np.sin(vv)).ravel()])
    nu, nv = len(u), len(v)
    tris = []
    for i in range(nu):
        for j in range(nv):
            a = i * nv + j
            b = ((i + 1) % nu) * nv + j
            c = ((i + 1) % nu) * nv + (j + 1) % nv
            d = i * nv + (j + 1) % nv
            tris += [(a, b, c), (a, c, d)]
    tm = Mesh(verts, np.array(tris))
    tpart = _Part(tm)
    tor = Torus(np.zeros(3), np.array([0.0, 0.0, 1.0]), R, r)
    assert _arc_radius(tpart, tor, np.arange(len(tris))) == 0.0


def test_leave_sharp_preserves_skipped_fine_rounds_during_reconnect():
    """A fine round skipped because it borders a torus (or has < 2 smooth sides) must keep
    its own label and triangles even when another fine round is removed and _reconnect runs."""
    corners = [(5, 5), (-5, 5), (-5, -5), (5, -5)]
    arcs = [c + .2 * np.c_[np.cos(a), np.sin(a)] - .2 * np.sign(c) * [1, 1] for c, a in zip(
        np.array(corners), [np.linspace(q, q + np.pi / 2, 30) for q in np.pi / 2 * np.arange(4)])]
    ring = np.vstack(arcs)
    n = len(ring)
    verts = np.vstack([np.c_[ring, np.zeros(n)], np.c_[ring, np.full(n, 10.0)]])
    i = np.arange(n)
    j = (i + 1) % n
    side = np.c_[i, j, n + j, i, n + j, n + i].reshape(-1, 3)
    bot = np.c_[np.zeros(n - 2, int), np.arange(2, n), np.arange(1, n - 1)]
    top = np.c_[np.full(n - 2, n), np.arange(n + 1, 2 * n - 1), np.arange(n + 2, 2 * n)]
    mesh = Mesh(verts, np.vstack([side, bot, top]))
    part = _Part(mesh)

    # Label each side quad: corners 4, 5, 6, 7; walls 0, 1, 2, 3; caps 8, 9.
    side_quad_labels = np.empty(n, dtype=int)
    for q in range(4):
        side_quad_labels[q * 30:q * 30 + 29] = 4 + q
        side_quad_labels[q * 30 + 29] = q
    labels = np.concatenate([
        np.repeat(side_quad_labels, 2),
        np.full(len(bot), 8, dtype=int),
        np.full(len(top), 9, dtype=int),
    ])
    surfaces = [
        Torus(np.zeros(3), np.array([0.0, 0.0, 1.0]), 5.0, 1.0),          # wall 0: torus -> corners 4 & 5 skipped
        Plane(np.array([-5.0, 0.0, 0.0]), np.array([-1.0, 0.0, 0.0])),    # wall 1
        Plane(np.array([0.0, -5.0, 0.0]), np.array([0.0, -1.0, 0.0])),    # wall 2
        Plane(np.array([5.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])),      # wall 3
        Cylinder(np.array([4.8, 4.8, 0.0]), np.array([0.0, 0.0, 1.0]), 0.2),
        Cylinder(np.array([-4.8, 4.8, 0.0]), np.array([0.0, 0.0, 1.0]), 0.2),
        Cylinder(np.array([-4.8, -4.8, 0.0]), np.array([0.0, 0.0, 1.0]), 0.2),
        Cylinder(np.array([4.8, -4.8, 0.0]), np.array([0.0, 0.0, 1.0]), 0.2),
        Plane(np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, -1.0])),     # bottom cap
        Plane(np.array([0.0, 0.0, 10.0]), np.array([0.0, 0.0, 1.0])),     # top cap
    ]
    c4_tris = np.flatnonzero(labels == 4)
    c5_tris = np.flatnonzero(labels == 5)
    _, left = _leave_sharp(part, labels, surfaces, {4: 0.2, 5: 0.2, 6: 0.2, 7: 0.2})
    # Corners 6 & 7 (between planes) were removed and triggered _reconnect;
    # corners 4 & 5 (bordering torus wall 0) MUST keep all their original triangles.
    assert sorted(left) == pytest.approx([0.2, 0.2])
    assert not np.isin(labels, [6, 7]).any()
    assert (labels[c4_tris] == 4).all()
    assert (labels[c5_tris] == 5).all()

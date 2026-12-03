import numpy as np
import pytest

from prismatic import Mesh
from prismatic.chamfers import rule_strips
from prismatic.fixtures import load_mesh
from prismatic.freeform import absorb_tiny_faces, fit_freeform, merge_freeform
from prismatic.regularize import regularize
from prismatic.segment import segment
from prismatic.topology import build_topology
from test_segment import REPO_FIXTURES


def bump_block(n=40):
    """A 20 x 20 x 5 mm block whose top is a smooth bump: z = 5 + 0.8 sin(pi x/20) sin(pi y/20),
    tessellated finely like a CAD export of a freeform face."""
    g = np.linspace(0, 20, n)
    x, y = np.meshgrid(g, g, indexing='ij')
    top = np.c_[x.ravel(), y.ravel(), 5 + 0.8 * np.sin(np.pi * x.ravel() / 20) * np.sin(np.pi * y.ravel() / 20)]
    bottom = np.c_[x.ravel(), y.ravel(), np.zeros(n * n)]
    verts = np.vstack([top, bottom])
    idx = np.arange(n * n).reshape(n, n)
    tris = []
    for i in range(n - 1):
        for j in range(n - 1):
            a, b, c, d = idx[i, j], idx[i + 1, j], idx[i + 1, j + 1], idx[i, j + 1]
            tris += [(a, b, c), (a, c, d)]                                   # top, up
            tris += [(a + n * n, c + n * n, b + n * n), (a + n * n, d + n * n, c + n * n)]  # bottom, down
    # four side walls
    for edge, outward in ((idx[0, :], (-1, 0)), (idx[-1, :][::-1], (1, 0)), (idx[:, 0][::-1], (0, -1)), (idx[:, -1], (0, 1))):
        for k in range(len(edge) - 1):
            p, q = edge[k], edge[k + 1]
            tris += [(p, p + n * n, q), (q, p + n * n, q + n * n)]
    m = Mesh(verts, np.array(tris))
    # orient every triangle outward (the walls above may be wound either way)
    centre = verts.mean(axis=0)
    c = verts[m.triangles].mean(axis=1)
    flip = np.einsum('ij,ij->i', m.triangle_normals(), c - centre) < 0
    t = m.triangles.copy()
    t[flip] = t[flip][:, [0, 2, 1]]
    return Mesh(verts, t)


def test_bump_becomes_one_freeform_face():
    m = bump_block()
    seg = rule_strips(m, regularize(m, segment(m)))
    assert sum(s.kind == 'plane' for s in seg.surfaces) >= 5
    assert len(seg.surfaces) > 20  # the bump was sliced up
    out = merge_freeform(m, seg)
    kinds = sorted(s.kind for s in out.surfaces)
    assert kinds.count('freeform') == 1
    assert kinds.count('plane') == 5
    bump = [i for i, s in enumerate(out.surfaces) if s.kind == 'freeform'][0]
    top = m.vertices[np.unique(m.triangles[out.labels == bump])]
    assert out.surfaces[bump].distance(top).max() < 0.02
    topo = build_topology(m, out)
    uses = {}
    for face in topo.faces:
        for loop in face.loops:
            for e, _ in loop:
                uses[e] = uses.get(e, 0) + 1
    assert set(uses.values()) == {2}


def test_fit_handles_an_area_that_folds_over_its_plane():
    # A 120-degree arc of a cylinder, with a gentle wobble so no cylinder fits exactly.
    t = np.linspace(-np.pi / 3, np.pi / 3, 60)
    h = np.linspace(0, 10, 25)
    tt, hh = np.meshgrid(t, h, indexing='ij')
    r = 8 + 0.1 * np.sin(3 * tt) * np.cos(hh / 2)
    pts = np.c_[(r * np.cos(tt)).ravel(), (r * np.sin(tt)).ravel(), hh.ravel()]
    normals = np.c_[np.cos(tt).ravel(), np.sin(tt).ravel(), np.zeros(tt.size)]
    surface = fit_freeform(pts, normals, pts, np.ones(len(pts)), tol=0.02)
    assert surface is not None
    assert surface.distance(pts[::7]).max() < 0.02


@pytest.mark.parametrize('name', ['upper_link', 'lower_link', 'motor_mount_1', 'motor_mount_2'])
def test_clean_parts_are_left_alone(name):
    mesh, _ = load_mesh(REPO_FIXTURES / name / 'mesh_medium.json')
    seg = rule_strips(mesh, regularize(mesh, segment(mesh)))
    out = absorb_tiny_faces(mesh, merge_freeform(mesh, seg))
    assert len(out.surfaces) == len(seg.surfaces)

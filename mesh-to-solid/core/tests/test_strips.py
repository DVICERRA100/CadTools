import numpy as np
import pytest
from test_segment import REPO_FIXTURES, prism

from prismatic.fixtures import load_mesh
from prismatic.mesh import Mesh
from prismatic.strips import fine, segment_strips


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

import numpy as np
import pytest

from prismatic.fixtures import fixture_dirs, load_mesh
from prismatic import Mesh
from prismatic.primitives import Cone, Cylinder, fit_plane
from prismatic.regularize import refit, regularize
from prismatic.segment import Segmentation, segment
from test_segment import REPO_FIXTURES, prism


def tilt(v, degrees):
    """Rotate v slightly about the x axis."""
    a = np.radians(degrees)
    rot = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    return rot @ v


def test_snaps_slightly_off_cylinder_to_axis_and_round_radius():
    m = prism(48)
    seg = segment(m)
    i = next(k for k, s in enumerate(seg.surfaces) if s.kind == 'cylinder')
    s = seg.surfaces[i]
    seg.surfaces[i] = Cylinder(s.point + [1e-5, 0, 0], tilt(s.axis, 1e-5), s.radius + 3e-6)
    out = regularize(m, seg).surfaces[i]
    assert np.allclose(abs(out.axis[2]), 1.0, atol=1e-15)
    # The 48-gon's vertices sit on r = 5; rounding to 0.01 mm lands exactly there.
    assert out.radius == pytest.approx(5.0, abs=1e-12)


def test_does_not_snap_what_the_mesh_contradicts():
    m = prism(48)
    seg = segment(m)
    i = next(k for k, s in enumerate(seg.surfaces) if s.kind == 'cylinder')
    s = seg.surfaces[i]
    wrong = Cylinder(s.point, tilt(s.axis, 2.0), s.radius)  # 2° is beyond "nearly parallel"
    seg.surfaces[i] = wrong
    assert regularize(m, seg).surfaces[i] is wrong


def test_refit_follows_the_face_not_triangles_merged_into_it():
    # A 10 mm square at z = 0 in two triangles, merged with a finely cut step 0.2 mm
    # below it (its wall and floor): by vertex count the step wins, by area the square.
    xs = np.linspace(0, 10, 41)
    square = [[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 0]]
    top, bottom, floor = ([[x, 10, z] for x in xs] for z in (0, -0.2, None))
    floor = [[x, 10.5, -0.2] for x in xs]
    v = np.array(square + top + bottom + floor, float)
    t = [[0, 1, 2], [0, 2, 3]]
    n = len(xs)
    for i in range(n - 1):
        a, b, c = 4 + i, 4 + n + i, 4 + 2 * n + i
        t += [[a, b, a + 1], [a + 1, b, b + 1], [b, c, b + 1], [b + 1, c, c + 1]]
    m = Mesh(v, np.array(t))
    seg = Segmentation(np.zeros(len(t), int), [fit_plane(v)])
    out = refit(m, seg).surfaces[0]
    assert abs(out.normal[2]) == 1.0
    assert out.point @ out.normal == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize('fixture', fixture_dirs(REPO_FIXTURES), ids=lambda p: p.name)
def test_snapped_surfaces_still_fit_their_faces(fixture):
    mesh, _ = load_mesh(fixture / 'mesh_medium.json')
    seg = segment(mesh)
    reg = regularize(mesh, seg)
    for i, s in enumerate(reg.surfaces):
        pts = mesh.vertices[np.unique(mesh.triangles[reg.labels == i])]
        assert s.distance(pts).max() <= max(1e-5 * mesh.diagonal, seg.surfaces[i].distance(pts).max())

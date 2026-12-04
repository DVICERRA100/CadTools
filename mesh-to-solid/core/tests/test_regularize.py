import numpy as np
import pytest

from prismatic.fixtures import fixture_dirs, load_mesh
from prismatic import Mesh
from prismatic.primitives import Cone, Cylinder, Plane, Sphere, Torus, fit_plane
from prismatic.regularize import _with_direction, refit, regularize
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


def test_refit_keeps_clean_regularized_snap_and_preserves_metadata():
    # A slightly tilted exact cylinder on prism(48): refit() must keep the regularized
    # axis and round radius instead of reverting via strict '<' against old median error.
    m = prism(48)
    seg = segment(m)
    i = next(k for k, s in enumerate(seg.surfaces) if s.kind == 'cylinder')
    s = seg.surfaces[i]
    seg.surfaces[i] = Cylinder(s.point + [1e-6, 0, 0], tilt(s.axis, 1e-4), s.radius + 1e-6)
    reach = np.zeros(len(m.vertices))
    seg = Segmentation(seg.labels, seg.surfaces, seg.noise, reach=reach, left_sharp=(0.2,))
    out = refit(m, seg)
    cyl = next(f for f in out.surfaces if f.kind == 'cylinder')
    assert abs(cyl.axis[2]) == pytest.approx(1.0, abs=1e-12)
    assert cyl.radius == pytest.approx(5.0, abs=1e-12)
    assert out.reach is reach and out.left_sharp == (0.2,)


def test_far_apex_cone_pivots_around_frustum_centroid():
    # Shallow 1-degree draft cone whose apex is ~573 mm away from the frustum at z in [0, 10].
    half = np.radians(1.0)
    apex = np.array([0.0, 0.0, -10.0 / np.tan(half)])
    axis = np.array([0.0, 0.0, 1.0])
    ang = np.linspace(0, 2 * np.pi, 36, endpoint=False)
    pts = np.vstack([
        np.c_[(10.0 + z * np.tan(half)) * np.cos(ang),
              (10.0 + z * np.tan(half)) * np.sin(ang),
              np.full(len(ang), z)]
        for z in (0.0, 5.0, 10.0)
    ])
    # Slightly tilted starting cone (0.01 deg): pivoting around frustum centroid snaps cleanly.
    tilted_axis = tilt(axis, 0.01)
    pivot = np.array([0.0, 0.0, 5.0])
    tilted_apex = pivot - (5.0 - apex[2]) * tilted_axis
    cone = Cone(tilted_apex, tilted_axis, half)
    snapped = _with_direction(cone, axis, pts)
    assert snapped is not None
    assert snapped.distance(pts).max() < 1e-9


def test_atomic_direction_snapping_rejects_partial_group_snap():
    # Two planes within PARALLEL (0.5 deg) of Z: face 0 is exact Z, face 1 is truly tilted
    # 0.3 deg (exceeds tol on a 100 mm face). Atomic group snapping must leave BOTH intact
    # instead of snapping face 0 while leaving face 1 tilted.
    ang = np.radians(0.3)
    n0 = np.array([0.0, 0.0, 1.0])
    n1 = np.array([0.0, np.sin(ang), np.cos(ang)])
    v0 = np.array([[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]], float)
    v1 = np.array([[0, 0, 10], [100, 0, 10], [100, 100, 10 - 100 * np.tan(ang)], [0, 100, 10 - 100 * np.tan(ang)]], float)
    m = Mesh(np.vstack([v0, v1]), np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]]))
    s0 = Plane(v0.mean(0), tilt(n0, 0.001))
    s1 = Plane(v1.mean(0), n1)
    seg = Segmentation(np.array([0, 0, 1, 1]), [s0, s1])
    out = regularize(m, seg, tol=1e-3)
    assert out.surfaces[0] is s0
    assert out.surfaces[1] is s1


def test_regularize_snaps_sphere_and_torus_radii_and_torus_axis():
    # Sphere of exact radius 5.0 with slightly perturbed fitted radius 5.00003
    d = np.random.default_rng(0).normal(size=(40, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    sv = 5.0 * d
    st = np.array([[0, i, (i + 1) % len(sv)] for i in range(1, len(sv) - 1)])
    sm = Mesh(sv, st)
    s_seg = Segmentation(np.zeros(len(st), int), [Sphere(np.zeros(3), 5.00003)])
    s_out = regularize(sm, s_seg, tol=1e-3)
    assert s_out.surfaces[0].radius == pytest.approx(5.0, abs=1e-12)

    # Torus of exact R=10.0, r=2.0 about Z with perturbed axis and radii
    u = np.linspace(0, np.pi / 2, 16)
    v = np.linspace(0, np.pi / 2, 12)
    uu, vv = np.meshgrid(u, v, indexing='ij')
    tv = np.column_stack([((10.0 + 2.0 * np.cos(vv)) * np.cos(uu)).ravel(),
                          ((10.0 + 2.0 * np.cos(vv)) * np.sin(uu)).ravel(),
                          (2.0 * np.sin(vv)).ravel()])
    tt = np.array([[0, i, i + 1] for i in range(1, len(tv) - 1)])
    tm = Mesh(tv, tt)
    t_seg = Segmentation(np.zeros(len(tt), int), [Torus(np.zeros(3), tilt(np.array([0, 0, 1.0]), 0.001), 10.0002, 2.0002)])
    t_out = regularize(tm, t_seg, tol=2e-3)
    assert abs(t_out.surfaces[0].axis[2]) == pytest.approx(1.0, abs=1e-12)
    assert t_out.surfaces[0].major_radius == pytest.approx(10.0, abs=1e-12)
    assert t_out.surfaces[0].minor_radius == pytest.approx(2.0, abs=1e-12)

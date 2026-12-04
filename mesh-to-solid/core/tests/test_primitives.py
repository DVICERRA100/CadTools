import numpy as np
import pytest

from prismatic.primitives import (Cone, Cylinder, Plane, Sphere, Torus, _unit, fit_axial, fit_curved,
                                  fit_plane, fit_sphere, fit_torus, from_brep, project, refine)

rng = np.random.default_rng(1)
AXIS = np.array([1.0, 2.0, 2.0]) / 3.0
U = np.cross(AXIS, [0, 0, 1.0])
U /= np.linalg.norm(U)
V = np.cross(AXIS, U)
ORIGIN = np.array([3.0, -2.0, 7.0])


def ring_points(radius_at, heights, count=24):
    """Points on a surface of revolution about AXIS, plus facet normals and centres."""
    angles = np.linspace(0, 2 * np.pi, count, endpoint=False)
    pts = np.array([ORIGIN + h * AXIS + radius_at(h) * (np.cos(t) * U + np.sin(t) * V)
                    for h in heights for t in angles])
    mid = (angles + np.pi / count)[:-1]
    h = np.mean(heights)
    slope = (radius_at(heights[-1]) - radius_at(heights[0])) / (heights[-1] - heights[0])
    radial = np.array([np.cos(t) * U + np.sin(t) * V for t in mid])
    normals = radial - slope * AXIS
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    centres = ORIGIN + h * AXIS + radius_at(h) * radial * np.cos(np.pi / count)
    return pts, normals, centres, np.ones(len(mid))


def test_fits_cylinder():
    pts, n, c, w = ring_points(lambda h: 4.0, [0.0, 10.0])
    s = fit_curved(pts, n, c, w, tol=1e-6)
    assert s.kind == 'cylinder'
    assert s.radius == pytest.approx(4.0, abs=1e-9)
    assert abs(s.axis @ AXIS) == pytest.approx(1.0, abs=1e-9)


def test_fits_cone():
    pts, n, c, w = ring_points(lambda h: 2.0 + 0.5 * h, [0.0, 3.0, 6.0])
    s = fit_curved(pts, n, c, w, tol=1e-6)
    assert s.kind == 'cone'
    assert s.half_angle == pytest.approx(np.arctan(0.5), abs=1e-9)
    assert s.distance(pts).max() < 1e-9


def test_fits_sphere():
    d = rng.normal(size=(200, 3))
    pts = ORIGIN + 6.0 * d / np.linalg.norm(d, axis=1, keepdims=True)
    s = fit_sphere(pts)
    assert s.radius == pytest.approx(6.0)
    assert np.allclose(s.center, ORIGIN)


def test_refine_recovers_cylinder_from_rough_start():
    pts, *_ = ring_points(lambda h: 4.0, [0.0, 5.0, 10.0])
    rough = Cylinder(ORIGIN + 0.2 * U, AXIS + 0.05 * V, 3.8)
    assert rough.distance(pts).max() > 0.1
    assert refine(rough, pts).distance(pts).max() < 1e-9


def test_from_brep_cone_matches_fusion_convention():
    # Fusion: radius at origin, growing by tan(halfAngle) along the axis.
    face = {'type': 'cone', 'params': {'origin_mm': [0, 0, 0], 'axis': [0, 0, 1],
                                       'radius_mm': 2.0, 'halfAngle_rad': np.pi / 4}}
    cone = from_brep(face)
    assert isinstance(cone, Cone)
    assert np.allclose(cone.apex, [0, 0, -2.0])
    assert cone.distance(np.array([[2.0, 0, 0], [0, 5.0, 3.0]])).max() < 1e-12


def test_torus_found_for_a_fillet_along_an_arc():
    """A 1.2 mm fillet swept 70 degrees round a 20 mm arc, with export noise."""
    rng = np.random.default_rng(1)
    major, minor = 20.0, 1.2
    u, v = rng.uniform(0, 1.2, 3000), rng.uniform(np.pi, 1.5 * np.pi, 3000)
    centre, axis = np.array([108.0, 243.2, 8.6]), np.array([0.0, 1.0, 0.0])
    spoke = np.outer(np.cos(u), [1.0, 0, 0]) + np.outer(np.sin(u), np.cross(axis, [1.0, 0, 0]))
    points = centre + (major + minor * np.cos(v))[:, None] * spoke + np.outer(minor * np.sin(v), axis)
    normals = points - (centre + major * spoke)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    points += rng.normal(0, 0.005, points.shape)
    torus = fit_torus(points, normals, points, np.ones(len(points)))[0]
    assert torus.major_radius == pytest.approx(major, abs=0.01)
    assert torus.minor_radius == pytest.approx(minor, abs=0.01)
    assert abs(torus.axis @ axis) == pytest.approx(1.0)


def test_zero_division_guards_in_normals_and_unit():
    s = Sphere(np.array([1.0, 2.0, 3.0]), 5.0)
    n_s = s.normal_at(np.array([[1.0, 2.0, 3.0]]))
    assert np.allclose(n_s, 0.0)

    c = Cylinder(np.zeros(3), np.array([0.0, 0.0, 1.0]), 4.0)
    n_c = c.normal_at(np.array([[0.0, 0.0, 5.0]]))
    assert np.allclose(n_c, 0.0)

    t = Torus(np.zeros(3), np.array([0.0, 0.0, 1.0]), 10.0, 2.0)
    n_t = t.normal_at(np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]]))
    assert np.isfinite(n_t).all()
    assert np.allclose(n_t[1], 0.0)

    assert np.allclose(_unit(np.zeros(3)), 0.0)


def test_project_guards_empty_and_non_finite():
    pl = Plane(np.zeros(3), np.array([0.0, 0.0, 1.0]))
    empty = project([pl], np.zeros((0, 3)))
    assert empty.shape == (0, 3)

    class _Broken:
        def signed_distance(self, p):
            return np.full(len(p), np.nan)

        def normal_at(self, p):
            return np.full_like(p, np.nan)

    p0 = np.array([[1.0, 2.0, 3.0]])
    out = project([_Broken()], p0)
    assert np.allclose(out, p0)


def test_mean_centered_sphere_and_torus_at_large_offset():
    far = np.array([1e6, -2e6, 5e5])
    d = rng.normal(size=(200, 3))
    pts = far + 6.0 * d / np.linalg.norm(d, axis=1, keepdims=True)
    s = fit_sphere(pts)
    assert s.radius == pytest.approx(6.0, abs=1e-6)
    assert np.allclose(s.center, far, atol=1e-6)

    u = np.linspace(0, 1.5, 40)
    v = np.linspace(0, np.pi, 20)
    uu, vv = np.meshgrid(u, v, indexing='ij')
    uu, vv = uu.ravel(), vv.ravel()
    major, minor = 12.0, 2.0
    axis = np.array([0.0, 0.0, 1.0])
    spoke = np.c_[np.cos(uu), np.sin(uu), np.zeros_like(uu)]
    t_pts = far + (major + minor * np.cos(vv))[:, None] * spoke + np.outer(minor * np.sin(vv), axis)
    t_n = t_pts - (far + major * spoke)
    t_n /= np.linalg.norm(t_n, axis=1, keepdims=True)
    torus = fit_torus(t_pts, t_n, t_pts, np.ones(len(t_pts)))[0]
    assert torus.major_radius == pytest.approx(major, abs=1e-4)
    assert torus.minor_radius == pytest.approx(minor, abs=1e-4)


def test_zero_weights_fallback_and_constant_height_no_rank_warning():
    angles = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    pts = np.array([ORIGIN + 4.0 * (np.cos(t) * U + np.sin(t) * V) for t in angles])
    n = np.array([np.cos(t) * U + np.sin(t) * V for t in angles])
    w0 = np.zeros(len(n))
    fits = fit_axial(pts, n, pts, w0)  # constant height h == 0 -> closed-form regression, no RankWarning
    assert any(f.kind == 'cylinder' and np.isclose(f.radius, 4.0, atol=1e-6) for f in fits)
    pl = fit_plane(np.array([[0.0, 0.0, 5.0], [1.0, 0.0, 5.0], [0.0, 1.0, 5.0]]), weights=np.zeros(3))
    assert abs(pl.normal[2]) == pytest.approx(1.0)


def test_fit_curved_respects_max_radius_for_cones_and_refine_keeps_valid_bounds():
    pts, n, c, w = ring_points(lambda h: 50.0 + 0.5 * h, [0.0, 3.0, 6.0])
    # Effective cone radius ~51.5 mm exceeds max_radius=10.0 -> rejected.
    assert fit_curved(pts, n, c, w, tol=1e-4, max_radius=10.0) is None

    # refine() must never return a cylinder with non-positive radius or invalid torus.
    bad_pts = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 2.0]])
    cyl = refine(Cylinder(np.zeros(3), np.array([0.0, 0.0, 1.0]), 0.5), bad_pts)
    assert cyl.radius > 0
    tor = refine(Torus(np.zeros(3), np.array([0.0, 0.0, 1.0]), 5.0, 1.0), bad_pts)
    assert 0 < tor.minor_radius < tor.major_radius

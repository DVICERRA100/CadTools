import numpy as np
import pytest

from prismatic.primitives import Cone, Cylinder, fit_curved, fit_sphere, fit_torus, from_brep, refine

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

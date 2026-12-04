import numpy as np
import pytest

from prismatic import Mesh
from prismatic.primitives import Cylinder, Plane, Sphere, Torus
from prismatic.profiles import _fit, _signless, _turned, from_sections
from prismatic.segment import Segmentation


def turned(profile, n=48):
    """Closed mesh of a profile (radius, height) turned about z, in rings, capped by fans."""
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    rings = [np.c_[r * np.cos(t), r * np.sin(t), np.full(n, h)] for r, h in profile]
    V = np.vstack(rings + [[[0, 0, profile[0][1]]], [[0, 0, profile[-1][1]]]])
    i, j = np.arange(n), (np.arange(n) + 1) % n
    last = (len(rings) - 1) * n
    T = np.vstack([np.c_[k * n + i, k * n + j, (k + 1) * n + j, k * n + i, (k + 1) * n + j, (k + 1) * n + i].reshape(-1, 3)
                   for k in range(len(rings) - 1)] + [np.c_[np.full(n, len(V) - 2), j, i], np.c_[np.full(n, len(V) - 1), last + i, last + j]])
    return Mesh(V, T), 2 * n * (len(rings) - 1)


def test_turned_profile_from_its_rings():
    """A cylinder rounded into its top face (r = 2): the rings it is tessellated in give the
    exact cylinder and torus back, though segmentation called the side one wrong cylinder."""
    angles = np.radians(np.arange(10, 81, 10))
    profile = [(10.0, 0.0), (10.0, 2.5), (10.0, 5.0)] + [(8 + 2 * np.cos(a), 5 + 2 * np.sin(a)) for a in angles] + [(8.0, 7.0)]
    mesh, side = turned(profile)
    z = np.array([0, 0, 1.0])
    labels = np.r_[np.zeros(side, int), np.ones(48, int), np.full(48, 2)]
    seg = Segmentation(labels, [Cylinder(np.zeros(3), z, 9.5), Plane(np.zeros(3), -z), Plane(np.array([0, 0, 7.0]), z)])
    out = from_sections(mesh, seg)
    kinds = {out.surfaces[f].kind: out.surfaces[f] for f in np.unique(out.labels[:side])}
    assert set(kinds) == {'cylinder', 'torus'}
    assert kinds['cylinder'].radius == pytest.approx(10.0, abs=1e-6)
    torus = kinds['torus']
    assert (torus.major_radius, torus.minor_radius) == pytest.approx((8.0, 2.0), abs=1e-6)
    assert torus.center == pytest.approx([0, 0, 5.0], abs=1e-6)
    assert np.all(out.labels[side:] == np.r_[np.full(48, out.labels[side]), np.full(48, out.labels[-1])])


def test_bored_part_in_any_triangle_order():
    """A bored part's profile closes on itself (its end faces join the outside to the
    bore), and an export stores triangles in no particular order: the torus is found."""
    angles = np.radians(np.arange(10, 81, 10))
    profile = [(10.0, 0.0), (10.0, 2.5), (10.0, 5.0)] + [(8 + 2 * np.cos(a), 5 + 2 * np.sin(a)) for a in angles] + [(8.0, 7.0), (5.0, 7.0), (5.0, 0.0)]
    n = 48
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    V = np.vstack([np.c_[r * np.cos(t), r * np.sin(t), np.full(n, h)] for r, h in profile])
    i, j = np.arange(n), (np.arange(n) + 1) % n
    K = len(profile)
    T = np.vstack([np.c_[k * n + i, k * n + j, b * n + j, k * n + i, b * n + j, b * n + i].reshape(-1, 3)
                   for k, b in zip(range(K), [*range(1, K), 0])])
    labels = np.repeat([0] * (K - 3) + [1, 2, 3], 2 * n)
    z = np.array([0, 0, 1.0])
    surfaces = [Cylinder(np.zeros(3), z, 9.5), Plane(np.array([0, 0, 7.0]), z), Cylinder(np.zeros(3), z, 5.0), Plane(np.zeros(3), -z)]
    order = np.random.default_rng(1).permutation(len(T))
    out = from_sections(Mesh(V, T[order]), Segmentation(labels[order], surfaces))
    side = labels[order] == 0
    kinds = {out.surfaces[f].kind: out.surfaces[f] for f in np.unique(out.labels[side])}
    assert set(kinds) == {'cylinder', 'torus'}
    assert (kinds['torus'].major_radius, kinds['torus'].minor_radius) == pytest.approx((8.0, 2.0), abs=1e-6)


def test_turned_rejects_spindle_negative_and_thin_tori():
    axis_pt, d = np.zeros(3), np.array([0.0, 0.0, 1.0])
    # Spindle torus (rc <= r) rejected
    assert _turned(('arc', np.array([1.0, 0.0]), 2.0), axis_pt, d, 1e-4, thinnest=0.1) is None
    # Negative major radius rejected
    assert _turned(('arc', np.array([-5.0, 0.0]), 2.0), axis_pt, d, 1e-4, thinnest=0.1) is None
    # Below thinnest tube rejected
    assert _turned(('arc', np.array([5.0, 0.0]), 0.05), axis_pt, d, 1e-4, thinnest=0.1) is None
    # Sphere (|rc| <= tol) accepted
    assert isinstance(_turned(('arc', np.array([0.0, 3.0]), 2.0), axis_pt, d, 1e-4, thinnest=0.1), Sphere)
    # Valid ring torus accepted
    assert isinstance(_turned(('arc', np.array([5.0, 3.0]), 1.0), axis_pt, d, 1e-4, thinnest=0.1), Torus)


def test_signless_zero_vector_and_fit_max_radius_and_offset():
    assert _signless(np.zeros(3), 4) == (0.0, 0.0, 0.0)
    # Arc far from origin with radius 5.0
    a = np.linspace(0.0, np.pi / 2, 12)
    pts = np.c_[1e5 + 5.0 * np.cos(a), -1e5 + 5.0 * np.sin(a)]
    res = _fit(pts, 1e-4, max_radius=10.0)
    assert res is not None and res[0] == 'arc' and res[2] == pytest.approx(5.0, abs=1e-4)
    # Exceeding max_radius rejected
    assert _fit(pts, 1e-4, max_radius=3.0) is None


def test_from_sections_preserves_metadata():
    angles = np.radians(np.arange(10, 81, 10))
    profile = [(10.0, 0.0), (10.0, 2.5), (10.0, 5.0)] + [(8 + 2 * np.cos(a), 5 + 2 * np.sin(a)) for a in angles] + [(8.0, 7.0)]
    mesh, side = turned(profile)
    z = np.array([0, 0, 1.0])
    labels = np.r_[np.zeros(side, int), np.ones(48, int), np.full(48, 2)]
    reach = np.full(len(mesh.vertices), 0.25)
    seg = Segmentation(labels, [Cylinder(np.zeros(3), z, 9.5), Plane(np.zeros(3), -z), Plane(np.array([0, 0, 7.0]), z)],
                       reach=reach, left_sharp=(0.2,))
    out = from_sections(mesh, seg)
    assert out.reach is reach
    assert out.left_sharp == (0.2,)

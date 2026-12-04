import numpy as np
import pytest

from prismatic.chamfers import _well_formed, rule_strips
from prismatic.fixtures import load_mesh
from prismatic.regularize import regularize
from prismatic.ruled import ruled_between
from prismatic.segment import segment
from prismatic.topology import build_topology
from test_segment import REPO_FIXTURES


def test_ruled_surface_through_two_arcs_is_the_cone_between_them():
    # A 45° chamfer round a hole: arcs of radius 5 at z=0 and radius 6 at z=-1.
    t = np.linspace(0, np.pi, 40)
    a = np.c_[5 * np.cos(t), 5 * np.sin(t), np.zeros_like(t)]
    b = np.c_[6 * np.cos(t), 6 * np.sin(t), -np.ones_like(t)]
    s = ruled_between(a, b)
    assert s.distance(a).max() < 1e-9
    # Points on the true cone between the arcs.
    mid = np.c_[5.5 * np.cos(t[5:-5]), 5.5 * np.sin(t[5:-5]), -0.5 * np.ones(len(t) - 10)]
    assert s.distance(mid).max() < 1e-3


def test_long_straight_stretch_does_not_overshoot():
    # A chamfer side as a CAD export tessellates it: one 50 mm straight segment, then a
    # tangent 2 mm-radius bend in short steps. The curve must stay on the straight.
    t = np.linspace(0, np.pi / 2, 12)
    bend = np.c_[50 + 2 * np.sin(t), 2 - 2 * np.cos(t), np.zeros_like(t)]
    a = np.vstack([[0, 0, 0], bend])
    s = ruled_between(a, a + [0, 0, -1.4])
    straight = np.c_[np.linspace(1, 49, 25), np.zeros(25), np.zeros(25)]
    assert s.distance(straight).max() < 0.005


def test_motor_mount_chamfer_strips_become_single_faces():
    mesh, _ = load_mesh(REPO_FIXTURES / 'motor_mount_1' / 'mesh_medium.json')
    seg = regularize(mesh, segment(mesh))
    out = rule_strips(mesh, seg)
    # All 8 freeform chamfer strips in the original become one ruled face each.
    assert sum(s.kind == 'ruled' for s in out.surfaces) == 8
    assert len(out.surfaces) <= len(seg.surfaces) - 100
    topo = build_topology(mesh, out)
    uses = {}
    for face in topo.faces:
        for loop in face.loops:
            for edge, _ in loop:
                uses[edge] = uses.get(edge, 0) + 1
    assert set(uses.values()) == {2}


@pytest.mark.parametrize('name', ['upper_link', 'lower_link', 'motor_mount_2'])
def test_exact_chamfers_are_left_alone(name):
    mesh, _ = load_mesh(REPO_FIXTURES / name / 'mesh_medium.json')
    seg = regularize(mesh, segment(mesh))
    assert len(rule_strips(mesh, seg).surfaces) == len(seg.surfaces)


def test_ruled_pointed_end_coincident_points_and_closed_seam():
    # Pointed chamfer end: side_a[0] == side_b[0] must not produce NaN or warnings.
    t = np.linspace(0, 1, 15)
    a = np.c_[10 * t, np.zeros_like(t), np.zeros_like(t)]
    b = np.c_[10 * t, 2 * t, -2 * t]
    # Duplicate an interior point to test deduplication before solve.
    a_dup = np.insert(a, 5, a[5], axis=0)
    b_dup = np.insert(b, 5, b[5], axis=0)
    s = ruled_between(a_dup, b_dup)
    d = s.distance(a)
    n = s.normal_at(a)
    assert np.isfinite(d).all() and d.max() < 1e-6
    assert np.isfinite(n).all()

    # Closed ring in least-squares mode (n > control): exact seam closure control[0] == control[-1].
    ang = np.linspace(0, 2 * np.pi, 80)
    r_a = np.c_[5 * np.cos(ang), 5 * np.sin(ang), np.zeros_like(ang)]
    r_b = np.c_[6 * np.cos(ang), 6 * np.sin(ang), -np.ones_like(ang)]
    r_a[-1] = r_a[0]
    r_b[-1] = r_b[0]
    ring = ruled_between(r_a, r_b, control=20)
    assert np.array_equal(ring.control_a[0], ring.control_a[-1])
    assert np.array_equal(ring.control_b[0], ring.control_b[-1])
    assert np.all(np.diff(ring.knots[ring.degree:-ring.degree]) > 0)


def test_well_formed_rejects_bowtie_twist():
    t = np.linspace(0, 1, 20)
    # Side A runs +x along y=0; Side B runs -x along y=2 (inverted -> bowtie hourglass).
    a = np.c_[10 * t, np.zeros_like(t), np.zeros_like(t)]
    b = np.c_[10 * (1 - t), np.full_like(t, 2.0), np.zeros_like(t)]
    # Construct directly as a RuledSurface to bypass _march.
    knots = np.r_[np.zeros(4), np.linspace(0, 1, 18)[1:-1], np.ones(4)]
    from prismatic.ruled import RuledSurface
    twisted = RuledSurface(a, b, knots, 3)
    assert not _well_formed(twisted)


def test_ruled_between_low_control_counts_reduce_degree_cleanly():
    t = np.linspace(0, 1, 10)
    a = np.c_[10 * t, t ** 2, np.zeros_like(t)]
    b = np.c_[10 * t, t ** 2, np.full_like(t, 2.0)]

    s2 = ruled_between(a, b, control=2)
    assert s2.degree == 1 and len(s2.control_a) == 2 and len(s2.control_b) == 2
    assert np.isfinite(s2.distance(a)).all() and np.isfinite(s2.normal_at(a)).all()

    s3 = ruled_between(a, b, control=3)
    assert s3.degree == 2 and len(s3.control_a) == 3 and len(s3.control_b) == 3
    assert np.allclose(s3.control_a[0], a[0]) and np.allclose(s3.control_a[-1], a[-1])
    assert s3.distance(a).max() < 5e-3 and s3.distance(b).max() < 5e-3

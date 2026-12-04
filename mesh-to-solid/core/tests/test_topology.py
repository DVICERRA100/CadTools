import numpy as np
import pytest

from prismatic.check import check
from prismatic.fixtures import fixture_dirs, load_mesh
from prismatic.primitives import Plane
from prismatic.segment import segment
from prismatic.topology import (Arc, Line, _arc, _forward, _off_line, _spline, _without_islands,
                                boundary_loops, build_topology)
from test_mesh import cube
from test_segment import REPO_FIXTURES, prism

# Worst edge-sample error, as a fraction of part size. Motor Mount's freeform blends are
# approximated by plain surfaces, so its edges there are looser.
MAX_EDGE_ERROR = {'motor_mount_1': 5e-4}


def check_closed(topo):
    """Every edge is used exactly twice, once each way; curves start and end at their
    vertices."""
    uses = {}
    for face in topo.faces:
        for loop in face.loops:
            for edge, opposed in loop:
                uses.setdefault(edge, []).append(opposed)
    assert sorted(uses) == list(range(len(topo.edges)))
    assert all(sorted(u) == [False, True] for u in uses.values())
    for e in topo.edges:
        assert np.allclose(e.samples[0], topo.vertices[e.start])
        assert np.allclose(e.samples[-1], topo.vertices[e.end])


def test_boundary_loop_follows_winding():
    loops = boundary_loops(cube(), np.array([0, 1]))  # the z = 0 face
    assert len(loops) == 1 and sorted(loops[0].tolist()) == [0, 1, 2, 3]


def test_cube():
    m = cube()
    topo = build_topology(m, segment(m))
    assert (len(topo.vertices), len(topo.edges), len(topo.faces)) == (8, 12, 6)
    assert all(isinstance(e.curve, Line) for e in topo.edges)
    assert all(len(f.loops) == 1 and len(f.loops[0]) == 4 for f in topo.faces)
    check_closed(topo)


def test_cylinder_edges_are_full_circles():
    m = prism(24)
    topo = build_topology(m, segment(m))
    assert (len(topo.vertices), len(topo.edges), len(topo.faces)) == (2, 2, 3)
    for e in topo.edges:
        assert isinstance(e.curve, Arc)
        assert e.curve.sweep == pytest.approx(2 * np.pi)
        assert e.curve.radius == pytest.approx(5.0)
    check_closed(topo)


def test_check_finds_nothing_wrong_with_exact_parts():
    for m in (cube(), prism(24)):
        assert check(build_topology(m, segment(m))) == {}


@pytest.mark.parametrize('fixture', fixture_dirs(REPO_FIXTURES), ids=lambda p: p.name)
def test_fixture_topology_is_closed_and_exact(fixture):
    mesh, _ = load_mesh(fixture / 'mesh_medium.json')
    seg = segment(mesh)
    topo = build_topology(mesh, seg)
    check_closed(topo)
    # Edge samples lie on the surfaces of both faces that share the edge, to within what
    # 32-bit STL coordinates and fitted surfaces allow (~0.01 mm on a 100 mm part).
    owner = {}
    for f, face in enumerate(topo.faces):
        for loop in face.loops:
            for edge, _ in loop:
                owner.setdefault(edge, []).append(face.surface)
    worst = max(s.distance(topo.edges[e].samples).max() for e, ss in owner.items() for s in ss)
    assert worst < MAX_EDGE_ERROR.get(fixture.name, 2e-4) * mesh.diagonal
    # Every loop joins up, and curves follow their samples (Motor Mount's blends, cut
    # into slices here, give some edges a wavy run of samples).
    problems = check(topo)
    assert not set(problems) & {'loop gap', 'edge not used once each way'}
    swing = max((size for _, size in problems.get('curve swings off its samples', [])), default=0.0)
    assert swing < MAX_EDGE_ERROR.get(fixture.name, 2e-4) * mesh.diagonal


def test_forward_preserves_small_loops_and_wide_open_arcs():
    # 5-point closed loop (4 edges): must not be wiped out.
    a = np.linspace(0, 2 * np.pi, 5)
    loop5 = np.c_[np.cos(a), np.sin(a), np.zeros(5)]
    loop5[-1] = loop5[0]
    assert len(_forward(loop5)) == 5

    # 270-degree open arc with 9 points: must keep interior points.
    b = np.linspace(0, 1.5 * np.pi, 9)
    arc270 = np.c_[5 * np.cos(b), 5 * np.sin(b), np.zeros(9)]
    out = _forward(arc270)
    assert len(out) == 9


def test_spline_drops_near_duplicate_trailing_points_and_off_line_zero_span():
    # Near-duplicate right before last point must be dropped without singular fit.
    pts = np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 0.0], [2.0, 1.0, 0.0],
                    [3.0 - 1e-9, 0.0, 0.0], [3.0, 0.0, 0.0]])
    sp = _spline(pts)
    assert np.allclose(sp.at(0.0)[0], pts[0], atol=1e-6)
    assert np.allclose(sp.at(1.0)[0], pts[-1], atol=1e-6)

    # Identical endpoints in _off_line must not produce NaN.
    d = _off_line(pts, pts[0], pts[0])
    assert np.isfinite(d) and d > 2.5


def test_arc_full_circle_orientation_from_total_swept_area():
    # CCW circle in XY plane, with sample[1] perturbed slightly backward along the circle so
    # single-step samples[0] -> samples[1] points CW while total swept area stays CCW.
    a = np.linspace(0, 2 * np.pi, 25)
    pts = np.c_[5 * np.cos(a), 5 * np.sin(a), np.zeros_like(a)]
    pts[1] = np.array([5 * np.cos(-0.01), 5 * np.sin(-0.01), 0.0])
    pts[-1] = pts[0]
    arc = _arc(pts, closed=True, tol=1e-3, max_radius=100.0)
    assert arc is not None and arc.normal[2] > 0.99


def test_without_islands_preserves_large_non_coplanar_island():
    # A 10x10 cube where face 0 has two disconnected pieces: one at z=0 (large) and one
    # on a raised boss at z=10 (large, surrounded only by another label). The raised piece
    # does NOT lie on the surrounding plane and must NOT be swallowed.
    m = cube()
    # Suppose tris 0,1 (z=0) and tris 2,3 (z=10) share label 0, while all side walls are label 1.
    labels = np.array([0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1])
    surfaces = [Plane(np.zeros(3), np.array([0, 0, -1.0])),
                Plane(np.zeros(3), np.array([0, -1.0, 0]))]
    out = _without_islands(m, labels, surfaces, tiny=1.0, fit_tol=0.05)
    assert (out[2:4] == 0).all()

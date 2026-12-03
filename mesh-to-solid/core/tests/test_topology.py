import numpy as np
import pytest

from prismatic.check import check
from prismatic.fixtures import fixture_dirs, load_mesh
from prismatic.segment import segment
from prismatic.topology import Arc, Line, boundary_loops, build_topology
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

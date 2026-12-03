import numpy as np
import pytest

from prismatic.chamfers import find_strips, rule_strips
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

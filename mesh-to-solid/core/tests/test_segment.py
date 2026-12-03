from pathlib import Path

import numpy as np
import pytest

from prismatic import Mesh
from prismatic.evaluate import score, truth_labels
from prismatic.fixtures import fixture_dirs, load_mesh, load_part
from prismatic.segment import segment

REPO_FIXTURES = Path(__file__).resolve().parents[2] / 'fixtures'

# Share of real-face triangles our segmentation must put in the right face, per fixture.
# Motor Mount loses a little next to its freeform blends, which aren't handled yet.
MIN_CORRECT = {'motor_mount_1': 0.97}


def prism(sides, radius=5.0, height=10.0):
    """A closed prism tessellated like a CAD export: side quads, caps fanned from the rim
    with no centre vertex (so every cap vertex also lies on the circumscribed cylinder)."""
    t = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    ring = np.c_[radius * np.cos(t), radius * np.sin(t)]
    verts = np.vstack([np.c_[ring, np.zeros(sides)], np.c_[ring, np.full(sides, height)]])
    tris = []
    for i in range(sides):
        j = (i + 1) % sides
        tris += [(i, j, sides + j), (i, sides + j, sides + i)]
    for i in range(1, sides - 1):
        tris += [(0, i + 1, i), (sides, sides + i, sides + i + 1)]
    return Mesh(verts, tris)


def test_round_cylinder_is_one_face_plus_caps():
    seg = segment(prism(24))
    assert sorted(s.kind for s in seg.surfaces) == ['cylinder', 'plane', 'plane']


def test_hex_prism_stays_flat():
    seg = segment(prism(6))
    assert [s.kind for s in seg.surfaces] == ['plane'] * 8


@pytest.mark.parametrize('fixture', fixture_dirs(REPO_FIXTURES), ids=lambda p: p.name)
def test_fixture_segmentation(fixture):
    mesh, _ = load_mesh(fixture / 'mesh_medium.json')
    truth = truth_labels(mesh, load_part(fixture / 'part.json'))
    ours = score(segment(mesh).labels, truth)
    fusion = score(mesh.face_groups, truth)
    assert ours.correct >= MIN_CORRECT.get(fixture.name, 0.99)
    assert ours.correct >= fusion.correct

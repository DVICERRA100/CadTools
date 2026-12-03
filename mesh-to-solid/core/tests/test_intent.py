import numpy as np

from prismatic.intent import mirror_plane, prefer_planes, symmetrize
from prismatic.primitives import Cylinder
from prismatic.segment import Segmentation, segment
from test_mesh import cube
from test_segment import prism


def test_nearly_flat_cylinder_becomes_a_plane():
    m = cube()
    seg = segment(m)
    bottom = next(i for i, s in enumerate(seg.surfaces) if abs(s.normal[2]) > 0.99 and abs(s.point[2]) < 1e-6)
    surfaces = list(seg.surfaces)
    surfaces[bottom] = Cylinder(np.array([5.0, 0.0, 1e5]), np.array([0.0, 1.0, 0.0]), 1e5)
    out = prefer_planes(m, Segmentation(seg.labels, surfaces, seg.noise))
    assert all(s.kind == 'plane' for s in out.surfaces)


def test_real_cylinder_stays():
    m = prism(24)
    out = prefer_planes(m, segment(m))
    assert sorted(s.kind for s in out.surfaces) == ['cylinder', 'plane', 'plane']


def test_mirror_halves_get_the_same_faces():
    """A face split off one side only (a quarter of the cylinder, fitted slightly off)
    goes: the other half of the part has no such split."""
    m = prism(24)
    seg = segment(m)
    assert mirror_plane(m, seg) is not None
    side = next(i for i, s in enumerate(seg.surfaces) if s.kind == 'cylinder')
    centres = m.vertices[m.triangles].mean(axis=1)
    labels = seg.labels.copy()
    labels[(labels == side) & (centres[:, 0] > 0) & (centres[:, 1] < 0)] = len(seg.surfaces)
    split = seg.surfaces[side]
    surfaces = list(seg.surfaces) + [Cylinder(split.point, split.axis, split.radius + 5e-4)]
    out = symmetrize(m, Segmentation(labels, surfaces, seg.noise))
    assert sorted(s.kind for s in out.surfaces) == ['cylinder', 'plane', 'plane']

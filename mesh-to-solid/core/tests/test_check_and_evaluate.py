import json

import numpy as np

from prismatic.check import check, summary
from prismatic.evaluate import ambiguous_triangles, score, truth_labels
from prismatic.fixtures import load_mesh
from prismatic.primitives import Cylinder
from prismatic.segment import Segmentation, segment
from prismatic.topology import Edge, Line, build_topology
from test_mesh import cube
from test_segment import prism


def test_check_reports_orphan_edges_without_crashing():
    m = cube()
    topo = build_topology(m, segment(m))
    # Append an orphan edge not referenced by any face loop.
    orphan = Edge(0, 1, Line(topo.vertices[0], topo.vertices[1]),
                  np.vstack([topo.vertices[0], topo.vertices[1]]))
    topo.edges.append(orphan)
    problems = check(topo)
    assert 'edge not used once each way' in problems
    assert (len(topo.edges) - 1, 0.0) in problems['edge not used once each way']
    assert 'edge not used once each way' in summary(problems)
    assert summary({}) == 'sound'


def test_check_detects_loop_gap_and_vertex_off_face():
    m = cube()
    topo = build_topology(m, segment(m))
    # Break loop connectivity on face 0 by flipping one coedge direction.
    e0, opp0 = topo.faces[0].loops[0][0]
    topo.faces[0].loops[0][0] = (e0, not opp0)
    # Perturb a vertex off its faces.
    topo.vertices[0] = topo.vertices[0] + np.array([0.5, 0.0, 0.0])
    problems = check(topo)
    assert 'loop gap' in problems
    assert 'vertex off face' in problems
    assert 'curve end off vertex' in problems


def test_truth_labels_masks_unknown_freeform_triangles():
    m = cube()
    # B-rep containing only a single plane (z = 0) plus a freeform face: the other 5 cube
    # faces must be -1 (unknown), not marked ambiguous or voted onto face 0.
    brep = {'faces': [
        {'type': 'plane', 'params': {'origin_mm': [0, 0, 0], 'normal': [0, 0, -1]}},
        {'type': 'nurbs', 'params': {}},
    ]}
    labels = truth_labels(m, brep)
    assert (labels[:2] == 0).all()
    assert (labels[2:] == -1).all()


def test_score_handles_all_unknown_truth():
    s = score(np.array([0, 0, 1]), np.array([-1, -1, -1]))
    assert s.correct == 1.0
    assert s.lumped == 0 and s.split == 0 and s.faces == 0 and s.segments == 0


def test_ambiguous_triangles_uses_normal_agreement_for_true_surface():
    # On a cylinder prism, every cap vertex also lies on the cylinder surface.
    # Listing the cylinder BEFORE the cap plane in brep['faces'] must still pick the
    # cap plane as true_surface for the cap face, not the cylinder.
    m = prism(24, radius=5.0, height=10.0)
    brep = {'faces': [
        {'type': 'cylinder', 'params': {'origin_mm': [0, 0, 0], 'axis': [0, 0, 1], 'radius_mm': 5.0}},
        {'type': 'plane', 'params': {'origin_mm': [0, 0, 0], 'normal': [0, 0, -1]}},
        {'type': 'plane', 'params': {'origin_mm': [0, 0, 10], 'normal': [0, 0, 1]}},
    ]}
    truth = truth_labels(m, brep)
    # Deliberately mislabel all cap triangles as the cylinder: they must NOT be marked ambiguous
    # because their facet normals are orthogonal to the cylinder normal.
    cyl = Cylinder(np.zeros(3), np.array([0.0, 0.0, 1.0]), 5.0)
    wrong_seg = Segmentation(np.zeros(len(m.triangles), int), [cyl])
    amb = ambiguous_triangles(m, wrong_seg, brep, truth)
    cap_tris = np.flatnonzero(np.abs(m.triangle_normals()[:, 2]) > 0.9)
    assert not amb[cap_tris].any()


def test_load_mesh_without_face_groups(tmp_path):
    p = tmp_path / 'mesh.json'
    p.write_text(json.dumps({
        'format': 'prismatic-fixture/1', 'units': 'mm',
        'vertices': [0, 0, 0, 1, 0, 0, 0, 1, 0],
        'triangles': [0, 1, 2],
    }))
    mesh, _ = load_mesh(p)
    assert mesh.face_groups is None
    assert len(mesh.triangles) == 1

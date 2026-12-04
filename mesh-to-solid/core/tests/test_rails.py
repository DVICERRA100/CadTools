import numpy as np
import pytest

from prismatic import Mesh
from prismatic.rails import _levels, _runs, _section_radius, rails
from test_segment import prism


def test_rails_finds_circular_end_chains_on_cylinder():
    m = prism(32, radius=5.0, height=10.0)
    chains = rails(m, np.array([0.0, 0.0, 1.0]))
    assert len(chains) == 2
    heights = sorted(float(np.mean(m.vertices[c, 2])) for c in chains)
    assert heights == pytest.approx([0.0, 10.0], abs=1e-6)


def test_levels_terminates_on_rounding_boundary():
    # Edge whose endpoint heights differ by exact 2 * near (boundary of rounding tolerance).
    near = 0.006
    pts = np.array([
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 2.0 * near],
        [2.0, 0.0, 1e-16],
    ])
    edges = np.array([[0, 1], [1, 2]])
    h = pts[:, 2]
    levels = _levels(pts, h, edges, near)
    assert np.isfinite(levels).all()


def test_section_radius_degenerate_and_valid():
    # Zero-length reference chain returns inf.
    pts = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    assert np.isinf(_section_radius(pts, [np.array([0, 1])]))

    # Fewer than 3 chains returns inf.
    pts2 = np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [10.0, 1.0, 0.0]])
    assert np.isinf(_section_radius(pts2, [np.array([0, 1]), np.array([2, 3])]))

    # 4 parallel straight lines lying on a cylinder of radius 4.0 far from origin.
    angles = np.linspace(0.0, np.pi / 2, 4)
    offset = np.array([1000.0, -500.0, 200.0])
    verts, chains = [], []
    for a in angles:
        base = len(verts)
        p0 = offset + np.array([0.0, 4.0 * np.cos(a), 4.0 * np.sin(a)])
        p1 = p0 + np.array([10.0, 0.0, 0.0])
        verts.extend([p0, p1])
        chains.append(np.array([base, base + 1]))
    assert _section_radius(np.array(verts), chains) == pytest.approx(4.0, abs=1e-6)


def test_runs_handles_mesh_with_no_shared_edges():
    # Single triangle has no interior edges (empty `key` in _runs).
    m = Mesh(np.array([[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [0.0, 5.0, 0.0]]), np.array([[0, 1, 2]]))
    assert _runs(m, [np.array([0.0, 0.0, 1.0])]) == []

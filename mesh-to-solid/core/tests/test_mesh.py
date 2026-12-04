import numpy as np
import pytest

from prismatic import Mesh, scaled_tolerance

# Unit cube, 12 triangles, outward winding; one face group per cube face.
CUBE_VERTS = np.array([
    [0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
    [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1],
], dtype=float) * 10.0
CUBE_TRIS = np.array([
    [0, 2, 1], [0, 3, 2],  # z = 0
    [4, 5, 6], [4, 6, 7],  # z = 10
    [0, 1, 5], [0, 5, 4],  # y = 0
    [2, 3, 7], [2, 7, 6],  # y = 10
    [1, 2, 6], [1, 6, 5],  # x = 10
    [3, 0, 4], [3, 4, 7],  # x = 0
])
CUBE_GROUPS = np.repeat(np.arange(6), 2)


def cube():
    return Mesh(CUBE_VERTS, CUBE_TRIS, CUBE_GROUPS)


def stl_soup(mesh):
    """Unwelded copy: every triangle gets its own three vertices, like a raw STL."""
    verts = mesh.vertices[mesh.triangles].reshape(-1, 3)
    tris = np.arange(len(verts)).reshape(-1, 3)
    return Mesh(verts, tris, mesh.face_groups)


def test_bbox_and_diagonal():
    lo, hi = cube().bbox
    assert lo.tolist() == [0, 0, 0]
    assert hi.tolist() == [10, 10, 10]
    assert cube().diagonal == pytest.approx(10 * np.sqrt(3))


def test_normals_point_outward():
    m = cube()
    centres = m.vertices[m.triangles].mean(axis=1)
    outward = centres - 5.0
    assert np.all(np.einsum('ij,ij->i', m.triangle_normals(), outward) > 0)


def test_areas_sum_to_surface_area():
    assert cube().triangle_areas().sum() == pytest.approx(600.0)


def test_volume():
    assert cube().volume() == pytest.approx(1000.0)


def test_weld_restores_shared_vertices():
    soup = stl_soup(cube())
    assert len(soup.vertices) == 36
    welded = soup.welded(1e-4)
    assert len(welded.vertices) == 8
    assert len(welded.triangles) == 12
    assert welded.face_groups.tolist() == CUBE_GROUPS.tolist()


def test_weld_absorbs_jitter_and_drops_collapsed_triangles():
    soup = stl_soup(cube())
    rng = np.random.default_rng(0)
    soup.vertices += rng.uniform(-1e-7, 1e-7, soup.vertices.shape)
    sliver = Mesh(np.vstack([soup.vertices, [[5, 5, 0], [5, 5, 1e-8]]]),
                  np.vstack([soup.triangles, [[0, 36, 37]]]),
                  np.append(soup.face_groups, 0))
    welded = sliver.welded(1e-4)
    assert len(welded.triangles) == 12


def test_group_lookup():
    m = cube()
    assert m.group_triangles(2).tolist() == [4, 5]
    assert m.group_vertices(2).tolist() == [0, 1, 4, 5]


def test_rejects_bad_input():
    with pytest.raises(ValueError):
        Mesh(CUBE_VERTS, CUBE_TRIS, CUBE_GROUPS[:-1])
    with pytest.raises(ValueError):
        Mesh(CUBE_VERTS, CUBE_TRIS + 8)


def test_scaled_tolerance():
    assert scaled_tolerance(100.0) == pytest.approx(1e-3)
    assert scaled_tolerance(0.0) == 1e-6
    for bad in (-1.0, np.nan, np.inf, -np.inf):
        with pytest.raises(ValueError):
            scaled_tolerance(bad)


def test_welded_validates_tolerance_and_compacts_orphan_vertices():
    soup = stl_soup(cube())
    for bad in (0.0, -1e-4, np.nan, np.inf):
        with pytest.raises(ValueError):
            soup.welded(bad)
    # Add a collapsed sliver triangle with its own unique vertices far from the cube.
    extra_v = np.vstack([soup.vertices, [[50, 50, 0], [50, 50, 1e-8], [50, 50, 2e-8]]])
    extra_t = np.vstack([soup.triangles, [[36, 37, 38]]])
    m = Mesh(extra_v, extra_t)
    w = m.welded(1e-4)
    assert len(w.triangles) == 12
    assert len(w.vertices) == 8  # orphan vertex from collapsed triangle compacted away


def test_adjacent_triangles_handles_non_manifold_and_degenerate():
    # Three triangles sharing edge (0, 1): must emit all 3 pairs (0,1), (0,2), (1,2).
    verts = np.array([
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0],
        [0.5, 1.0, 0.0], [0.5, -1.0, 0.0], [0.5, 0.0, 1.0],
    ])
    tris = np.array([[0, 1, 2], [0, 1, 3], [0, 1, 4]])
    pairs = {tuple(sorted(p)) for p in Mesh(verts, tris).adjacent_triangles().tolist()}
    assert pairs == {(0, 1), (0, 2), (1, 2)}

    # Degenerate triangle (0, 0, 1) must not report self-adjacency (0, 0).
    deg = Mesh(verts[:2], np.array([[0, 0, 1]]))
    assert len(deg.adjacent_triangles()) == 0

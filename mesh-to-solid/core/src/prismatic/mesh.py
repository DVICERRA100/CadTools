"""Triangle mesh container with optional per-triangle face-group labels."""

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class Mesh:
    """vertices: (N, 3) float, mm. triangles: (M, 3) int indices into vertices.
    face_groups: optional (M,) int label per triangle; -1 means ungrouped."""

    vertices: np.ndarray
    triangles: np.ndarray
    face_groups: Optional[np.ndarray] = None

    def __post_init__(self):
        self.vertices = np.asarray(self.vertices, dtype=np.float64).reshape(-1, 3)
        self.triangles = np.asarray(self.triangles, dtype=np.int64).reshape(-1, 3)
        if self.face_groups is not None:
            self.face_groups = np.asarray(self.face_groups, dtype=np.int64).reshape(-1)
            if len(self.face_groups) != len(self.triangles):
                raise ValueError('face_groups has {} entries for {} triangles'.format(
                    len(self.face_groups), len(self.triangles)))
        if len(self.triangles) and (self.triangles.min() < 0 or self.triangles.max() >= len(self.vertices)):
            raise ValueError('triangle indices out of range')

    @property
    def bbox(self):
        """(min, max) corners, each a (3,) array."""
        return self.vertices.min(axis=0), self.vertices.max(axis=0)

    @property
    def diagonal(self):
        lo, hi = self.bbox
        return float(np.linalg.norm(hi - lo))

    def triangle_normals(self):
        """Unit normals, (M, 3). Degenerate triangles get a zero normal."""
        v = self.vertices[self.triangles]
        n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
        length = np.linalg.norm(n, axis=1, keepdims=True)
        return np.divide(n, length, out=np.zeros_like(n), where=length > 0)

    def triangle_areas(self):
        v = self.vertices[self.triangles]
        return 0.5 * np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)

    def welded(self, tolerance_mm):
        """Merge vertices closer than about tolerance_mm and drop triangles that collapse.

        STL files store each triangle's corners separately, so a raw STL needs this before
        any adjacency work. Vertices are snapped to a grid of the given spacing, so two
        points just either side of a cell boundary may stay separate; pick a tolerance well
        above the expected jitter and well below the smallest feature.
        """
        if not np.isfinite(tolerance_mm) or tolerance_mm <= 0:
            raise ValueError('tolerance_mm must be positive and finite')
        keys = np.round(self.vertices / tolerance_mm).astype(np.int64)
        _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
        inverse = inverse.reshape(-1)
        tris = inverse[self.triangles]
        keep = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
        tris = tris[keep]
        groups = self.face_groups[keep] if self.face_groups is not None else None
        verts = self.vertices[first]
        if len(tris):
            used, remap = np.unique(tris, return_inverse=True)
            verts = verts[used]
            tris = remap.reshape(-1, 3)
        else:
            verts = verts[:0]
        return Mesh(verts, tris, groups)

    def volume(self):
        """Enclosed volume in mm³, for a closed mesh with outward-facing triangles."""
        v = self.vertices[self.triangles]
        return float(np.einsum('ij,ij->i', v[:, 0], np.cross(v[:, 1], v[:, 2])).sum() / 6)

    def adjacent_triangles(self):
        """(K, 2) pairs of triangles that share an edge."""
        t = self.triangles
        if len(t) == 0:
            return np.zeros((0, 2), dtype=np.int64)
        edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
        owner = np.tile(np.arange(len(t)), 3)
        order = np.lexsort((edges[:, 1], edges[:, 0]))
        edges, owner = edges[order], owner[order]
        same = np.all(edges[1:] == edges[:-1], axis=1)
        if not (len(same) >= 2 and (same[:-1] & same[1:]).any()):
            a, b = owner[:-1][same], owner[1:][same]
            diff = a != b
            return np.stack([a[diff], b[diff]], axis=1)
        starts = np.r_[0, np.flatnonzero(~same) + 1]
        ends = np.r_[starts[1:], len(edges)]
        counts = ends - starts
        twos = starts[counts == 2]
        a2, b2 = owner[twos], owner[twos + 1]
        diff2 = a2 != b2
        extra = []
        for s, e in zip(starts[counts > 2].tolist(), ends[counts > 2].tolist()):
            grp = owner[s:e]
            for i in range(len(grp)):
                for j in range(i + 1, len(grp)):
                    if grp[i] != grp[j]:
                        extra.append((grp[i], grp[j]))
        base = np.stack([a2[diff2], b2[diff2]], axis=1)
        if not extra:
            return base
        return np.vstack([base, np.array(extra, dtype=np.int64)])

    def group_triangles(self, label):
        """Indices of the triangles carrying a face-group label."""
        if self.face_groups is None:
            raise ValueError('mesh has no face groups')
        return np.flatnonzero(self.face_groups == label)

    def group_vertices(self, label):
        """Indices of the vertices used by a face group's triangles."""
        return np.unique(self.triangles[self.group_triangles(label)])

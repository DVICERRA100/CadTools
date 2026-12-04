"""Triangle mesh container with optional per-triangle face-group labels."""

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from .regions import connected_labels


def _readonly(arr):
    arr.flags.writeable = False
    return arr


@dataclass
class Mesh:
    """vertices: (N, 3) float, mm. triangles: (M, 3) int indices into vertices.
    face_groups: optional (M,) int label per triangle; -1 means ungrouped."""

    vertices: np.ndarray
    triangles: np.ndarray
    face_groups: Optional[np.ndarray] = None
    _cache: dict = field(default_factory=dict, init=False, repr=False, compare=False)

    def __post_init__(self):
        self.vertices = np.asarray(self.vertices, dtype=np.float64).reshape(-1, 3)
        if not np.isfinite(self.vertices).all():
            raise ValueError('vertices contain non-finite values')
        self.triangles = np.asarray(self.triangles, dtype=np.int64).reshape(-1, 3)
        if self.face_groups is not None:
            self.face_groups = np.asarray(self.face_groups, dtype=np.int64).reshape(-1)
            if len(self.face_groups) != len(self.triangles):
                raise ValueError('face_groups has {} entries for {} triangles'.format(
                    len(self.face_groups), len(self.triangles)))
        if len(self.triangles) and (self.triangles.min() < 0 or self.triangles.max() >= len(self.vertices)):
            raise ValueError('triangle indices out of range')

    def invalidate_cache(self):
        """Clear lazily computed geometric caches (call if vertices/triangles are mutated)."""
        self._cache.clear()

    @property
    def bbox(self):
        """(min, max) corners, each a read-only (3,) array."""
        cached = self._cache.get('bbox')
        if cached is None:
            lo = _readonly(self.vertices.min(axis=0).copy())
            hi = _readonly(self.vertices.max(axis=0).copy())
            cached = (lo, hi)
            self._cache['bbox'] = cached
        return cached

    @property
    def diagonal(self):
        cached = self._cache.get('diagonal')
        if cached is None:
            lo, hi = self.bbox
            cached = float(np.linalg.norm(hi - lo))
            self._cache['diagonal'] = cached
        return cached

    def _compute_normals_and_areas(self):
        if len(self.triangles) == 0:
            normals = _readonly(np.zeros((0, 3), dtype=np.float64))
            areas = _readonly(np.zeros(0, dtype=np.float64))
        else:
            v = self.vertices[self.triangles]
            n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
            length = np.linalg.norm(n, axis=1)
            normals = _readonly(np.divide(n, length[:, None], out=np.zeros_like(n), where=length[:, None] > 0))
            areas = _readonly(0.5 * length)
        self._cache['normals'] = normals
        self._cache['areas'] = areas

    def triangle_normals(self):
        """Unit normals, (M, 3) read-only. Degenerate triangles get a zero normal."""
        normals = self._cache.get('normals')
        if normals is None:
            self._compute_normals_and_areas()
            normals = self._cache['normals']
        return normals

    def triangle_areas(self):
        """Triangle areas in mm², (M,) read-only."""
        areas = self._cache.get('areas')
        if areas is None:
            self._compute_normals_and_areas()
            areas = self._cache['areas']
        return areas

    def triangle_centres(self):
        """Triangle centroids in mm, (M, 3) read-only."""
        centres = self._cache.get('centres')
        if centres is None:
            if len(self.triangles) == 0:
                centres = _readonly(np.zeros((0, 3), dtype=np.float64))
            else:
                centres = _readonly(self.vertices[self.triangles].mean(axis=1))
            self._cache['centres'] = centres
        return centres

    def welded(self, tolerance_mm):
        """Merge vertices within tolerance_mm using 27-neighbor spatial-hash union-find
        clustering (boundary-safe across cell boundaries) and drop triangles that collapse.

        STL files store each triangle's corners separately, so a raw STL needs this before
        any adjacency work.
        """
        if not np.isfinite(tolerance_mm) or tolerance_mm <= 0:
            raise ValueError('tolerance_mm must be positive and finite')
        v = self.vertices
        n = len(v)
        if n == 0:
            groups = self.face_groups.copy() if self.face_groups is not None else None
            return Mesh(v.copy(), self.triangles.copy(), groups)

        tol = float(tolerance_mm)
        tol2 = tol * tol
        keys = np.floor(v / tol).astype(np.int64)
        order = np.lexsort((keys[:, 2], keys[:, 1], keys[:, 0]))
        skeys = keys[order]
        change = np.ones(n, dtype=bool)
        if n > 1:
            change[1:] = np.any(skeys[1:] != skeys[:-1], axis=1)
        starts = np.flatnonzero(change)
        ends = np.r_[starts[1:], n]
        n_cells = len(starts)
        cell_keys = skeys[starts]

        cell_id_of_sorted = np.repeat(np.arange(n_cells, dtype=np.int64), ends - starts)
        first_orig = order[starts]
        diff0 = v[order] - v[first_orig[cell_id_of_sorted]]
        d0_sq = np.einsum('ij,ij->i', diff0, diff0)
        cell_max_d2 = np.zeros(n_cells, dtype=np.float64)
        np.maximum.at(cell_max_d2, cell_id_of_sorted, d0_sq)
        # Collapse a cell directly when all its vertices lie within 1% of tol of each other.
        simple_cell = cell_max_d2 <= (0.01 * tol) ** 2

        if simple_cell.all():
            rep_orig = np.full(n_cells, n, dtype=np.int64)
            np.minimum.at(rep_orig, cell_id_of_sorted, order)
            init_rep = np.empty(n, dtype=np.int64)
            init_rep[order] = cell_id_of_sorted
            rep_pos = v[rep_orig]
            rep_starts = np.arange(n_cells, dtype=np.int64)
            rep_ends = rep_starts + 1
        else:
            rep_orig_list = []
            rep_starts = np.empty(n_cells, dtype=np.int64)
            rep_ends = np.empty(n_cells, dtype=np.int64)
            init_rep = np.empty(n, dtype=np.int64)
            cursor = 0
            for c in range(n_cells):
                s, e = int(starts[c]), int(ends[c])
                members = order[s:e]
                rep_starts[c] = cursor
                if simple_cell[c]:
                    rep_orig_list.append(int(members.min()))
                    init_rep[members] = cursor
                    cursor += 1
                else:
                    for m in np.sort(members).tolist():
                        rep_orig_list.append(m)
                        init_rep[m] = cursor
                        cursor += 1
                rep_ends[c] = cursor
            rep_orig = np.array(rep_orig_list, dtype=np.int64)
            rep_pos = v[rep_orig]

        n_reps = len(rep_orig)
        pairs_a = []
        pairs_b = []

        if not simple_cell.all():
            for c in np.flatnonzero(~simple_cell).tolist():
                rs, re = int(rep_starts[c]), int(rep_ends[c])
                if re - rs > 1:
                    sub = rep_pos[rs:re]
                    d2 = np.sum((sub[:, None, :] - sub[None, :, :]) ** 2, axis=2)
                    ii, jj = np.where(np.triu(d2 <= tol2, k=1))
                    if len(ii):
                        pairs_a.append(rs + ii)
                        pairs_b.append(rs + jj)

        forward_offsets = np.array([
            (0, 0, 1),
            (0, 1, -1), (0, 1, 0), (0, 1, 1),
            (1, -1, -1), (1, -1, 0), (1, -1, 1),
            (1, 0, -1), (1, 0, 0), (1, 0, 1),
            (1, 1, -1), (1, 1, 0), (1, 1, 1),
        ], dtype=np.int64)

        c_min = cell_keys.min(axis=0)
        c_span = (cell_keys.max(axis=0) - c_min) + 3
        sx, sy, sz = int(c_span[0]), int(c_span[1]), int(c_span[2])
        use_packed = (sx * sy * sz) < (1 << 60)

        if use_packed:
            shifted_keys = cell_keys - c_min + 1
            cell_codes = (shifted_keys[:, 0] * sy + shifted_keys[:, 1]) * sz + shifted_keys[:, 2]
            for off in forward_offsets:
                delta = int((off[0] * sy + off[1]) * sz + off[2])
                target = cell_codes + delta
                pos = np.searchsorted(cell_codes, target)
                hit_c = np.flatnonzero(pos < n_cells)
                if len(hit_c) == 0:
                    continue
                hit_p = pos[hit_c]
                match = cell_codes[hit_p] == target[hit_c]
                ca = hit_c[match]
                cb = hit_p[match]
                if len(ca) == 0:
                    continue
                if simple_cell.all():
                    diff = rep_pos[ca] - rep_pos[cb]
                    ok = np.einsum('ij,ij->i', diff, diff) <= tol2
                    if ok.any():
                        pairs_a.append(ca[ok])
                        pairs_b.append(cb[ok])
                else:
                    for ci, cj in zip(ca.tolist(), cb.tolist()):
                        ra0, ra1 = int(rep_starts[ci]), int(rep_ends[ci])
                        rb0, rb1 = int(rep_starts[cj]), int(rep_ends[cj])
                        sub_a = rep_pos[ra0:ra1]
                        sub_b = rep_pos[rb0:rb1]
                        d2 = np.sum((sub_a[:, None, :] - sub_b[None, :, :]) ** 2, axis=2)
                        ii, jj = np.where(d2 <= tol2)
                        if len(ii):
                            pairs_a.append(ra0 + ii)
                            pairs_b.append(rb0 + jj)
        else:
            cell_map = {tuple(k): i for i, k in enumerate(cell_keys.tolist())}
            for ci, (kx, ky, kz) in enumerate(cell_keys.tolist()):
                ra0, ra1 = int(rep_starts[ci]), int(rep_ends[ci])
                for dx, dy, dz in forward_offsets.tolist():
                    cj = cell_map.get((kx + dx, ky + dy, kz + dz))
                    if cj is None:
                        continue
                    rb0, rb1 = int(rep_starts[cj]), int(rep_ends[cj])
                    sub_a = rep_pos[ra0:ra1]
                    sub_b = rep_pos[rb0:rb1]
                    d2 = np.sum((sub_a[:, None, :] - sub_b[None, :, :]) ** 2, axis=2)
                    ii, jj = np.where(d2 <= tol2)
                    if len(ii):
                        pairs_a.append(ra0 + ii)
                        pairs_b.append(rb0 + jj)

        if pairs_a:
            all_pairs = np.column_stack([np.concatenate(pairs_a), np.concatenate(pairs_b)])
            comp = connected_labels(n_reps, all_pairs)
            n_comp = int(comp.max()) + 1
            first = np.full(n_comp, n, dtype=np.int64)
            np.minimum.at(first, comp, rep_orig)
            inverse = comp[init_rep]
        else:
            first = rep_orig
            inverse = init_rep

        tris = inverse[self.triangles]
        keep = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
        tris = tris[keep]
        groups = self.face_groups[keep] if self.face_groups is not None else None
        verts = v[first]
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
        """(K, 2) read-only pairs of triangles that share an edge."""
        cached = self._cache.get('adjacent')
        if cached is not None:
            return cached
        t = self.triangles
        if len(t) == 0:
            res = _readonly(np.zeros((0, 2), dtype=np.int64))
            self._cache['adjacent'] = res
            return res
        edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
        owner = np.tile(np.arange(len(t)), 3)
        order = np.lexsort((edges[:, 1], edges[:, 0]))
        edges, owner = edges[order], owner[order]
        same = np.all(edges[1:] == edges[:-1], axis=1)
        if not (len(same) >= 2 and (same[:-1] & same[1:]).any()):
            a, b = owner[:-1][same], owner[1:][same]
            diff = a != b
            res = _readonly(np.stack([a[diff], b[diff]], axis=1))
            self._cache['adjacent'] = res
            return res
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
            res = _readonly(base)
        else:
            res = _readonly(np.vstack([base, np.array(extra, dtype=np.int64)]))
        self._cache['adjacent'] = res
        return res

    def group_triangles(self, label):
        """Indices of the triangles carrying a face-group label."""
        if self.face_groups is None:
            raise ValueError('mesh has no face groups')
        return np.flatnonzero(self.face_groups == label)

    def group_vertices(self, label):
        """Indices of the vertices used by a face group's triangles."""
        return np.unique(self.triangles[self.group_triangles(label)])

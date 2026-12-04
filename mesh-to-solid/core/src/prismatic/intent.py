"""Design intent across faces: the simpler surface where the data can't tell, and the
part's mirror symmetry.

Every other step judges a face on its own triangles. On a noisy export that leaves
borderline calls (plane or cylinder, one face or two) to chance, and a part drawn
symmetric comes out labelled differently on each side, because the exporter triangulated
the two halves differently.

- merge_neighbours: neighbouring curved faces one surface fits (as tightly as a real
  face) are one face.
- prefer_planes: a curved face a plane fits about as well (within the export's scatter)
  is a plane.
- symmetrize: finds a mirror plane the part matches on most of its surface, labels the
  noisier half like the cleaner one wherever the geometry really mirrors (an engraving on
  one side stays), and fits each face and its mirror twin as one surface from both
  sides' points.
"""

import numpy as np

from .freeform import SLICE, THINNEST_TUBE, FreeformSurface, _refit, _split_disconnected, absorb_tiny_faces, intent_tolerance, scatter
from .primitives import Cone, Cylinder, Plane, Sphere, Torus, fit_plane, fit_sphere, fit_torus
from .regions import group_indices
from .ruled import RuledSurface
from .units import scaled_tolerance

MIRROR_SHARE = 0.85  # share of the surface that must mirror onto the part for a mirror plane
MIRROR_SAMPLE = 20000  # vertices tried per candidate plane
CELL = 1.5e-3  # neighbour-search grid, x part size
CROSSING = 0.2  # a face with this share of its area on each side is its own mirror twin
CURVED = ('cylinder', 'cone', 'sphere', 'torus')
SNUG = 95  # percentile of a merged face's vertices that must fit like noise...
NOISY = 1.5  # ...within this x their scatter about the surface (or the slice limit)


def apply_intent(mesh, segmentation):
    return prefer_planes(mesh, absorb_tiny_faces(mesh, symmetrize(mesh, merge_neighbours(mesh, segmentation))))


def merge_neighbours(mesh, segmentation):
    """The segmentation with neighbouring curved faces that one surface fits merged into
    one face: a surface curving two ways (an arc revolved round an axis) comes out of
    the segmentation as strips of whatever fits each. The merged face must fit as a real
    face does, its misfit noise rather than a bow: SNUG of its vertices within the slice
    limit or NOISY x their scatter, every one within the design-intent tolerance, and
    the facets between them about as close as to the faces' own surfaces."""
    labels = segmentation.labels.copy()
    surfaces = list(segmentation.surfaces)
    fit_tol = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 5e-5))
    loose = intent_tolerance(mesh, segmentation)
    normals, centres, areas = mesh.triangle_normals(), mesh.triangle_centres(), mesh.triangle_areas()
    pairs = mesh.adjacent_triangles()

    def fits(surface, points, mids, before):
        d = surface.distance(points)
        limit = max(SLICE * fit_tol, NOISY * scatter(surface, points))
        if d.max() > loose or np.percentile(d, SNUG) > limit:
            return False
        # A few rings of vertices fit almost any torus; the facets between them must
        # lie on it about as well as on the faces' own surfaces.
        return np.percentile(surface.distance(mids) - before, SNUG) <= limit

    order = np.argsort(-np.bincount(labels, weights=areas, minlength=len(surfaces)))
    for f in order:
        if surfaces[f].kind not in CURVED:
            continue
        grown = True
        while grown:
            grown = False
            mine = labels == f
            across = pairs[mine[pairs[:, 0]] != mine[pairs[:, 1]]]
            for g in sorted(set(labels[across].ravel().tolist()) - {f}):
                if surfaces[g].kind not in CURVED:
                    continue
                both = mine | (labels == g)
                tris = np.flatnonzero(both)
                points = mesh.vertices[np.unique(mesh.triangles[tris])]
                corners = mesh.vertices[mesh.triangles[tris]]
                mids = ((corners + np.roll(corners, 1, axis=1)) / 2).reshape(-1, 3)
                owner = np.repeat(np.where(labels[tris] == f, f, g), 3)
                before = np.where(owner == f, surfaces[f].distance(mids), surfaces[g].distance(mids))
                candidates = [_refit(surfaces[f], points), _refit(surfaces[g], points)]
                candidates += [_refit(t, points) for t in fit_torus(points, normals[tris], centres[tris], areas[tris])[:1]
                               if t.minor_radius >= scaled_tolerance(mesh.diagonal, THINNEST_TUBE)]
                good = [c for c in candidates if fits(c, points, mids, before)]
                if good:
                    surfaces[f] = min(good, key=lambda c: c.distance(points).max())
                    labels[labels == g] = f
                    grown = True
                    break
    used, labels = np.unique(labels, return_inverse=True)
    return segmentation.with_faces(labels, [surfaces[u] for u in used])


def prefer_planes(mesh, segmentation):
    """The segmentation with each curved face that a plane fits about as well (within the
    fit tolerance) made a plane."""
    margin = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 5e-5))
    surfaces = list(segmentation.surfaces)
    face_tris = group_indices(segmentation.labels, len(surfaces))
    for i, s in enumerate(surfaces):
        if s.kind in CURVED and len(face_tris[i]):
            points = mesh.vertices[np.unique(mesh.triangles[face_tris[i]])]
            surfaces[i] = _simplest(s, points, margin)
    return segmentation.with_faces(segmentation.labels, surfaces)


def _simplest(surface, points, margin):
    if surface.kind not in CURVED:
        return surface
    plane = fit_plane(points)
    return plane if plane.distance(points).max() <= surface.distance(points).max() + margin else surface


def symmetrize(mesh, segmentation):
    """The segmentation made symmetric about the part's mirror plane, if it has one."""
    mirror = mirror_plane(mesh, segmentation)
    if mirror is None:
        return segmentation
    normal, offset = mirror
    labels, surfaces = segmentation.labels, segmentation.surfaces
    k = len(surfaces)
    centres = mesh.triangle_centres()
    areas = mesh.triangle_areas()
    side = centres @ normal - offset

    # The cleaner half has fewer faces; its labels are copied to the other half.
    share = np.bincount(labels, weights=areas * (side > 0), minlength=k) / np.maximum(np.bincount(labels, weights=areas, minlength=k), 1e-30)
    keep = 1.0 if (share > 0.5).sum() <= (share < 0.5).sum() else -1.0
    crossing = (share >= CROSSING) & (share <= 1 - CROSSING)
    twin = np.where(crossing, np.arange(k), np.arange(k) + k)

    # Triangles straddling the mirror plane are their own mirror image: they stay.
    corner_side = (mesh.vertices @ normal - offset)[mesh.triangles] * keep
    other = np.flatnonzero((corner_side < 0).all(axis=1))
    kept = np.flatnonzero(side * keep >= 0)
    cell = scaled_tolerance(mesh.diagonal, CELL)
    near, found = _nearest_wide(_reflect(centres[other], normal, offset), centres[kept], cell)
    source = labels[kept[near]]
    # Only where the mirrored face's surface fits the triangle about as well as its own:
    # an engraving on one side isn't on the other.
    tol = intent_tolerance(mesh, segmentation)
    corners = mesh.vertices[mesh.triangles[other]]
    mirrored = _reflect(corners.reshape(-1, 3), normal, offset).reshape(-1, 3, 3)
    there = _distances(surfaces, source, mirrored)
    here = _distances(surfaces, labels[other], corners)
    ok = found & (there <= np.maximum(tol, here + tol))

    out = labels.copy()
    out[other] = 2 * k + labels[other]
    out[other[ok]] = twin[source[ok]]
    # Triangles no mirror reached (big facets in coarse areas) follow the rest of their
    # old face, if they fit where it went.
    for old in np.unique(labels[other]):
        rows = labels[other] == old
        went = source[rows & ok]
        rest = np.flatnonzero(rows & ~ok)
        if len(went) == 0 or len(rest) == 0:
            continue
        f = np.bincount(went).argmax()
        target = surfaces[f] if twin[f] == f else _mirror(surfaces[f], normal, offset)
        fits = target.distance(corners[rest].reshape(-1, 3)).reshape(-1, 3).max(axis=1) <= np.maximum(tol, here[rest] + tol)
        out[other[rest[fits]]] = twin[f]
    out_tris = group_indices(out, 2 * k)
    fitted = [_pooled(surfaces[f], mesh, out_tris, f, twin[f], normal, offset, tol) for f in range(k)]
    every = fitted + [_mirror(s, normal, offset) for s in fitted] + list(surfaces)
    used, out = np.unique(out, return_inverse=True)
    every = [every[u] for u in used]
    out = _split_disconnected(mesh, out, every)
    return absorb_tiny_faces(mesh, segmentation.with_faces(out, every))


def mirror_plane(mesh, segmentation):
    """(unit normal, offset) of the plane the part mirrors about, or None. Candidates run
    through the bounding box's centre square to each axis and to each principal
    direction; the offset is then refined on matched vertices. A plane counts if
    MIRROR_SHARE of a vertex sample, mirrored, lands within the design-intent tolerance
    of the tangent plane at the nearest vertex. Mirrored points with no vertex near
    (inside a big flat facet) don't count either way; most of the sample must find one."""
    if len(mesh.vertices) == 0:
        return None
    rng = np.random.default_rng(0)
    sample = mesh.vertices[rng.choice(len(mesh.vertices), min(MIRROR_SAMPLE, len(mesh.vertices)), replace=False)]
    lo, hi = mesh.bbox
    centre = 0.5 * (lo + hi)
    spread = mesh.vertices - mesh.vertices.mean(axis=0)
    candidates = list(np.eye(3)) + list(np.linalg.eigh(spread.T @ spread)[1].T)
    tol = intent_tolerance(mesh, segmentation)
    cell = scaled_tolerance(mesh.diagonal, CELL)
    normals = _vertex_normals(mesh)
    grid_fine = _SpatialGrid(mesh.vertices, cell)
    grid_wide_box = [None]
    best = None
    for normal in candidates:
        if best is not None and abs(normal @ best[1]) > 0.999:
            continue
        offset = centre @ normal
        for _ in range(3):
            mirrored = _reflect(sample, normal, offset)
            near, found = _nearest_wide(mirrored, mesh.vertices, cell, grid_fine=grid_fine, grid_wide_box=grid_wide_box)
            if found.mean() < 0.5:
                break
            offset += np.median((mesh.vertices[near[found]] - mirrored[found]) @ normal) / 2
        else:
            gap = np.abs(np.einsum('ij,ij->i', mirrored - mesh.vertices[near], normals[near]))
            share = float(np.mean(gap[found] <= tol))
            if share >= MIRROR_SHARE and (best is None or share > best[0]):
                best = (share, normal, float(offset))
    return None if best is None else (best[1], best[2])


def _vertex_normals(mesh):
    out = np.zeros_like(mesh.vertices)
    weighted = mesh.triangle_normals() * mesh.triangle_areas()[:, None]
    for k in range(3):
        np.add.at(out, mesh.triangles[:, k], weighted)
    return out / np.maximum(np.linalg.norm(out, axis=1, keepdims=True), 1e-30)


def _pooled(surface, mesh, out_tris, face, twin, normal, offset, tol):
    """The face's surface fitted to its own points and its twin's, mirrored back."""
    t_face = out_tris[face] if face < len(out_tris) else np.empty(0, dtype=np.int64)
    if len(t_face) == 0 or surface.kind not in ('plane',) + CURVED:
        return surface
    points = mesh.vertices[np.unique(mesh.triangles[t_face])]
    if twin != face and twin < len(out_tris) and len(out_tris[twin]):
        twin_points = mesh.vertices[np.unique(mesh.triangles[out_tris[twin]])]
    else:
        twin_points = points
    pooled = np.vstack([points, _reflect(twin_points, normal, offset)])
    if surface.kind == 'plane':
        fitted = fit_plane(pooled)
    elif surface.kind == 'sphere':
        fitted = fit_sphere(pooled)
    else:
        fitted = _refit(surface, pooled)
    # A refit that fits worse than the face's own surface by more than the tolerance
    # means the twin isn't really the same shape; keep the face's own.
    if fitted.distance(pooled).max() > surface.distance(points).max() + tol:
        return surface
    return _simplest(fitted, pooled, tol / 2)


def _reflect(points, normal, offset):
    return points - 2 * np.outer(points @ normal - offset, normal)


def _mirror(s, normal, offset):
    point = lambda p: _reflect(np.atleast_2d(p), normal, offset)[0]
    direction = lambda v: v - 2 * (v @ normal) * normal
    if s.kind == 'plane':
        return Plane(point(s.point), direction(s.normal))
    if s.kind == 'cylinder':
        return Cylinder(point(s.point), direction(s.axis), s.radius)
    if s.kind == 'cone':
        return Cone(point(s.apex), direction(s.axis), s.half_angle)
    if s.kind == 'sphere':
        return Sphere(point(s.center), s.radius)
    if s.kind == 'torus':
        return Torus(point(s.center), direction(s.axis), s.major_radius, s.minor_radius)
    if s.kind == 'freeform':
        control = _reflect(s.control.reshape(-1, 3), normal, offset).reshape(s.control.shape)
        return FreeformSurface(control, s.knots_u, s.knots_v, s.degree)
    if s.kind == 'ruled':
        return RuledSurface(_reflect(s.control_a, normal, offset), _reflect(s.control_b, normal, offset), s.knots, s.degree)
    raise TypeError(s.kind)


def _distances(surfaces, labels, points):
    """For each row of points (n, m, 3), the largest distance to the surface of its label."""
    out = np.zeros(len(labels))
    for lab, rows in enumerate(group_indices(labels, len(surfaces))):
        if len(rows):
            out[rows] = surfaces[lab].distance(points[rows].reshape(-1, 3)).reshape(len(rows), -1).max(axis=1)
    return out


class _SpatialGrid:
    """Reusable uniform 3D spatial grid for bounded-radius nearest-neighbor lookup."""

    _OFFSETS = np.array(
        sorted(
            ((dx, dy, dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)),
            key=lambda t: t[0] * t[0] + t[1] * t[1] + t[2] * t[2],
        ),
        dtype=np.int64,
    )

    def __init__(self, refs, cell):
        self.refs = np.asarray(refs, dtype=np.float64).reshape(-1, 3)
        self.cell = float(cell)
        if len(self.refs) == 0:
            self.lo = np.zeros(3, dtype=np.int64)
            self.size = np.ones(3, dtype=np.int64)
            self.order = np.empty(0, dtype=np.int64)
            self.sorted_refs = np.empty((0, 3), dtype=np.float64)
            self.unique_codes = np.empty(0, dtype=np.int64)
            self.cell_starts = np.empty(0, dtype=np.int64)
            self.cell_stops = np.empty(0, dtype=np.int64)
            return
        kr = np.floor(self.refs / self.cell).astype(np.int64)
        self.lo = kr.min(axis=0) - 1
        self.size = kr.max(axis=0) - self.lo + 2
        codes = self._code(kr)
        self.order = np.argsort(codes, kind='stable')
        sorted_codes = codes[self.order]
        self.sorted_refs = np.ascontiguousarray(self.refs[self.order])
        unique_codes, starts, counts = np.unique(sorted_codes, return_index=True, return_counts=True)
        self.unique_codes = unique_codes
        self.cell_starts = starts
        self.cell_stops = starts + counts

    def _code(self, k):
        return ((k[:, 0] - self.lo[0]) * self.size[1] + (k[:, 1] - self.lo[1])) * self.size[2] + (k[:, 2] - self.lo[2])

    def query(self, queries):
        queries = np.asarray(queries, dtype=np.float64).reshape(-1, 3)
        n = len(queries)
        if n == 0:
            return np.empty(0, dtype=np.int64), np.empty(0, dtype=bool)
        if len(self.refs) == 0:
            return np.zeros(n, dtype=np.int64), np.zeros(n, dtype=bool)
        kq = np.floor(queries / self.cell).astype(np.int64)
        best_sq = np.full(n, np.inf, dtype=np.float64)
        index = np.zeros(n, dtype=np.int64)
        hi = self.lo + self.size
        uc = self.unique_codes
        n_uc = len(uc)
        for offset in self._OFFSETS:
            k = kq + offset
            in_idx = np.flatnonzero(np.all((k >= self.lo) & (k < hi), axis=1))
            if len(in_idx) == 0:
                continue
            c = self._code(k[in_idx])
            pos = np.searchsorted(uc, c, 'left')
            hit = (pos < n_uc) & (uc[np.minimum(pos, n_uc - 1)] == c)
            if not hit.any():
                continue
            todo = in_idx[hit]
            pos = pos[hit]
            cur = self.cell_starts[pos].copy()
            stop = self.cell_stops[pos]
            while len(todo):
                diff = self.sorted_refs[cur] - queries[todo]
                d_sq = np.einsum('ij,ij->i', diff, diff)
                better = d_sq < best_sq[todo]
                if better.any():
                    bt = todo[better]
                    best_sq[bt] = d_sq[better]
                    index[bt] = self.order[cur[better]]
                cur += 1
                alive = cur < stop
                todo = todo[alive]
                cur = cur[alive]
                stop = stop[alive]
        return index, best_sq <= self.cell * self.cell


def _nearest_wide(queries, refs, cell, grid_fine=None, grid_wide_box=None):
    """_nearest, looking eight cells wide where nothing is within one: coarse areas have
    triangles far bigger than a cell."""
    if len(queries) == 0:
        return np.empty(0, dtype=np.int64), np.empty(0, dtype=bool)
    if grid_fine is None:
        grid_fine = _SpatialGrid(refs, cell)
    near, found = grid_fine.query(queries)
    missing = np.flatnonzero(~found)
    if len(missing):
        if grid_wide_box is not None:
            if grid_wide_box[0] is None:
                grid_wide_box[0] = _SpatialGrid(refs, 8 * cell)
            grid_wide = grid_wide_box[0]
        else:
            grid_wide = _SpatialGrid(refs, 8 * cell)
        near[missing], found[missing] = grid_wide.query(queries[missing])
    return near, found


def _nearest(queries, refs, cell):
    """(index of the nearest ref, whether one was within a cell) for each query, by a grid
    of the refs (cells a neighbour-search wide)."""
    if len(queries) == 0:
        return np.empty(0, dtype=np.int64), np.empty(0, dtype=bool)
    return _SpatialGrid(refs, cell).query(queries)

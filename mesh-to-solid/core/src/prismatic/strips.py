"""Split a CAD export into faces by the spacing of its strips.

An exporter tessellates each face on its own, stepping across a curved face with a fixed
chord sag, so a curved face is a stack of flat strips of even width between neighbouring
isolines, and a plane is one wide flat patch. So:

1. Flat patches: triangles meeting at (almost) no fold.
2. Planes: the widest patches that are not strips (a flat patch beside one as wide across
   a smooth fold is a strip), grown over neighbouring patches lying in them.
3. Cylinders from parallel rings: circular rails (rails.py) about one axis with one radius
   at two or more heights are a hole's or boss's edges; the face is what lies on that
   cylinder between them.
4. Curved faces: neighbouring strips are one face where the surface curves across them
   alike. A face whose curvature drifts and that no one surface fits is re-merged region
   by region.
5. Faces that lie on one surface are one face: fragments join the neighbour whose surface
   they lie on, two pieces join when one surface holds each of them, and a face mostly on
   a neighbour's surface gives that part to it.

Creases always separate. Lengths are in mm: exporters round coordinates to 0.01 mm, and
the tolerances here allow for that, not for part size.
"""

from collections import defaultdict

import numpy as np

from .freeform import (DIVISIONS, MAX_GRID, MIN_PIECE, MOST_POINTS, SMOOTHINGS, _absorb_leftovers, _connected_pieces,
                       THINNEST_TUBE, _coordinates, _fit_pieces, _prepare_grid, _shared_edge_lengths, _solve_grid,
                       fit_freeform, folds)
from .primitives import _PARAMS, Cylinder, Plane, fit_axial, fit_plane, fit_sphere, fit_torus, refine
from .profiles import _off
from .rails import ROUNDED, rails
from .regions import connected_labels, group_indices
from .segment import Segmentation
from .sharpen import _meet, _reconnect
from .topology import CORNER as CORNER_REACH

FLAT = 0.25  # degrees: facets folding less than this lie in one strip
CREASE = 20.0  # degrees: a fold sharper than this is an edge
CURVE = 1.5  # neighbouring strips curving alike within this factor are one face
ON_PLANE = 0.008  # mm: a patch this close to a plane (or ring cylinder) lies in it
MIN_PLANE = 0.2  # mm²: smaller patches don't seed planes
MIN_WIDTH = 0.5  # mm: ...nor narrower ones
SAME_WIDTH = 0.25  # a strip's neighbour is as wide within this share
PLANE_TILT = 1.5  # degrees: a patch joining a plane faces like it within this...
LOOSE = 0.05  # mm²: ...unless it is smaller than this
DIRECTION = 0.02  # share of the planar area a plane direction needs to carry rails
RING = 0.004  # mm: rms misfit of a rail that is a circle
RING_SPAN = 60.0  # degrees a ring must turn through
RING_KEY = 0.02  # mm: rings within this share an axis and radius
SQUARE = 0.9  # share of a ring cylinder's area whose facets must run along its axis
CORNER = 30.0  # degrees: rails are cut where they turn more
SPREAD = 1.75  # curvature range (area p90 / p10) beyond which a face drifted across radii
REGION = 1.25  # regions of a drifted face join only if their curvatures agree within this
TOL = 0.012  # mm: a face lies on a surface within this
SNAP = 0.02  # mm: ...a fragment within this
FRAGMENT = 1.0, 12  # mm², triangles: a face smaller than either is a fragment
HOLD = 0.995  # share of each face's area a joint surface must hold
FRINGE = 0.95  # share of a face on a neighbour's surface that makes it that neighbour's
UNION = 3000  # triangles: beyond this a pair keeps the surfaces its faces already have
NEAR = 2.0  # mm: a neighbour's surface near a fragment, when no surface fits all of it
SHARE = 0.95  # share of a face's area its surface must hold
FREEFORM = 0.05  # mm: a face no standard surface fits gets a patch within this
BACK = 0.005  # share of a patch's area that may face away from its layout plane (noise)
SECTIONS = 4.0, 2.0, 1.0  # mm: lengths a face no one surface fits is walked in
SECTION_SHARE = 0.9  # share of a section its surface must hold
MIN_SECTION = 0.2  # mm²: smaller pieces of a surface are scraps
ROUND = 3.0  # mm: largest radius a blend made of sections has
FINE_ROUND = 0.25  # mm: rounds up to this are left sharp for the user to add back
ARC = 3.5  # radians: a round turns through less than this; a bore more
SETBACK = 1.5  # a sharp edge lies within this x the round's radius of the mesh
SAME_RADIUS = 0.05  # radii this close (share) are one
ONE_RADIUS = 0.6  # share of a face's curved area on one radius that makes it a round
SPLITS = 6  # ...or is halved up to this many times (a round running round the whole outline)
SIMPLE = ('plane', 'cylinder', 'cone', 'sphere', 'torus')  # near-ties go to the simpler
CURVED = 'cylinder', 'cone', 'torus'
SLIVER_TORUS = 0.5  # mm²: a torus this small about an axis of its own is a sliver...
SLIVER_FLAT = 0.1  # mm: ...and a plane if it is this flat
CORNER_SPAN = 4.0  # mm: a blend's corner is compact
AXIS = 3.0  # degrees: an axis this close to a designed one is that one
SMOOTH = 10.0  # degrees: a freeform piece turning less than this into a freeform neighbour is part of it
PIECE = 2.0  # mm²: ...if it is smaller than this
FLAT_FOLD = 0.5  # degrees: facets folding less than this fold alike
FINE = 5.0  # degrees: on a fine export, 90% of curved facets turn by less than this


def fine(mesh):
    """Whether curved faces are tessellated finely enough to be read as strips: a coarse
    export turns tens of degrees from facet to facet, and its faces are segmented by fit."""
    pairs, n = mesh.adjacent_triangles(), mesh.triangle_normals()
    fold = np.degrees(np.arccos(np.clip((n[pairs[:, 0]] * n[pairs[:, 1]]).sum(1), -1, 1)))
    curved = fold[(fold > FLAT) & (fold < 45)]
    return len(curved) > 0 and np.percentile(curved, 90) <= FINE


def segment_strips(mesh, check_cancel=None):
    part = _Part(mesh)
    if check_cancel is not None:
        check_cancel()
    planes, plane_of = _planes(part)
    directions = _directions(part, planes, plane_of)
    part.axes = _axes(directions)
    part.directions = np.array(directions)
    if check_cancel is not None:
        check_cancel()
    cylinders = _ring_cylinders(part, directions, plane_of)
    for t, k in zip(np.flatnonzero(cylinders >= 0), cylinders[cylinders >= 0]):
        plane_of[part.patch[t]] = len(planes) + k  # ring cylinders are fixed faces, like planes
    if check_cancel is not None:
        check_cancel()
    labels = _curved(part, plane_of)
    if check_cancel is not None:
        check_cancel()
    labels = np.unique(_join(part, labels, check_cancel=check_cancel), return_inverse=True)[1]
    if check_cancel is not None:
        check_cancel()
    labels = np.unique(_straighten(part, labels), return_inverse=True)[1]
    if check_cancel is not None:
        check_cancel()
    return Segmentation(*_surfaces(part, labels, check_cancel=check_cancel))


class _Part:
    """The mesh's arrays, its interior edges (the two triangles, length, fold in
    degrees), its flat patches and their borders."""

    def __init__(self, mesh):
        self.mesh = mesh
        v, t = self.vertices, self.triangles = mesh.vertices, mesh.triangles
        self.normals, self.areas = mesh.triangle_normals(), mesh.triangle_areas()
        self.centres = mesh.triangle_centres()
        self.vertex_area = np.bincount(t.ravel(), np.repeat(self.areas / 3, 3), minlength=len(v))
        self.pairs = mesh.adjacent_triangles()
        self.length = _shared_edge_lengths(mesh, self.pairs) if len(self.pairs) else np.zeros(0, dtype=np.float64)
        n = self.normals
        self.fold = np.degrees(np.arccos(np.clip((n[self.pairs[:, 0]] * n[self.pairs[:, 1]]).sum(1), -1, 1)))
        self.neighbours = defaultdict(set)
        for a, b in self.pairs.tolist():
            self.neighbours[a].add(b)
            self.neighbours[b].add(a)
        self.axes = self.directions = None  # designed axes and main directions, once known
        self._patches()

    def _patches(self):
        v, t, a = self.vertices, self.triangles, self.areas
        self.patch = patch = connected_labels(len(t), self.pairs[self.fold < FLAT].tolist())
        n = patch.max() + 1
        self.parea = np.bincount(patch, a, minlength=n)
        lo, hi = np.full((n, 3), np.inf), np.full((n, 3), -np.inf)
        for k in range(3):
            np.minimum.at(lo, patch, v[t[:, k]])
            np.maximum.at(hi, patch, v[t[:, k]])
        self.span = np.linalg.norm(hi - lo, axis=1)
        self.width = self.parea / np.maximum(self.span, 1e-9)
        self.pnormal = np.zeros((n, 3))
        np.add.at(self.pnormal, patch, self.normals * a[:, None])
        self.pnormal /= np.maximum(np.linalg.norm(self.pnormal, axis=1, keepdims=True), 1e-12)
        self.pcentre = np.zeros((n, 3))
        np.add.at(self.pcentre, patch, self.centres * a[:, None])
        self.pcentre /= np.maximum(self.parea, 1e-15)[:, None]
        self.ptris = _groups(patch)
        # borders between patches: length, mean fold (radians), the two patches
        border = np.flatnonzero(patch[self.pairs[:, 0]] != patch[self.pairs[:, 1]])
        p, q = patch[self.pairs[border, 0]], patch[self.pairs[border, 1]]
        keys, inverse = np.unique(np.minimum(p, q) * n + np.maximum(p, q), return_inverse=True)
        self.blen = np.bincount(inverse, self.length[border])
        self.bfold = np.bincount(inverse, self.length[border] * np.radians(self.fold[border])) / np.maximum(self.blen, 1e-12)
        self.ba, self.bb = keys // n, keys % n
        self.crease = np.degrees(self.bfold) > CREASE
        self.smooth = defaultdict(list)  # patch -> its smooth borders
        for i in np.flatnonzero(~self.crease).tolist():
            self.smooth[self.ba[i]].append(i)
            self.smooth[self.bb[i]].append(i)

    def other(self, i, x):
        """The patch across border i from patch x."""
        return self.ba[i] + self.bb[i] - x

    def points(self, tris):
        return self.vertices[np.unique(self.triangles[tris])]

    def off(self, surface, tris):
        return _off(self.mesh, surface, tris)

    def settle(self, surface, tris, tol):
        """Refine a surface on the triangles within tol of it, each corner weighted by its
        area (a fringe of tiny triangles mustn't outvote the face)."""
        if surface.kind not in _PARAMS:
            return surface
        for _ in range(3):
            on = tris[self.off(surface, tris) <= tol]
            if len(on) < 3:
                break
            vs = np.unique(self.triangles[on])
            surface = refine(surface, self.vertices[vs], weights=self.vertex_area[vs])
        return surface

    def robust_surface(self, tris, tol, share=SHARE):
        """The standard surface most of the triangles lie on: every candidate (plane,
        cylinder, cone, sphere, top torus axes) settled on its own inliers; of those
        holding (nearly) the most area, the simplest, if that is at least `share`."""
        if len(np.unique(self.triangles[tris])) < 4:
            return None
        a = self.areas
        total = a[tris].sum()
        if total <= 0.0:
            return None

        def candidates(ts):
            pts, n, c = self.points(ts), self.normals[ts], self.centres[ts]
            # Narrow torus candidates to the top 3 best-fitting axes (instead of all 13).
            tori = fit_torus(pts, n, c, a[ts])[:3]
            return [fit_plane(pts)] + fit_axial(pts, n, c, a[ts]) + [fit_sphere(pts)] + tori

        # fitted from every corner, many tiny triangles outvote a few large ones: also fit
        # the triangles that hold most of the area
        big = tris[np.argsort(-a[tris])]
        big = big[:np.searchsorted(np.cumsum(a[big]), 0.9 * total) + 1]
        found = candidates(tris) + (candidates(big) if 4 <= len(big) < len(tris) // 2 else [])
        fitted = []
        for c in found:
            if c.kind in _PARAMS:
                on_mask = self.off(c, tris) <= tol
                if on_mask.sum() >= 3:
                    c = self.settle(c, tris, tol)
                    on_mask = self.off(c, tris) <= tol
            else:
                on_mask = self.off(c, tris) <= tol
            if total >= PIECE or self.designed(c):
                fitted.append((a[tris][on_mask].sum() / total, c))
        if not fitted:
            return None
        top = max(s for s, _ in fitted)
        if top < share:
            return None
        return min((c for s, c in fitted if s >= top - 0.002), key=lambda c: SIMPLE.index(c.kind))

    def designed(self, surface):
        """Whether a surface's axis is one the part was designed with: a main direction,
        or the edge line where two main planes meet (a fillet's). A small piece of a
        blend that no standard surface fits (a fillet's corner, a chamfer where it crosses
        a fillet) fits one about an axis of its own; pieces that small are held to this."""
        axis = getattr(surface, 'axis', None)
        return axis is None or self.axes is None or np.abs(self.axes @ axis).max() >= np.cos(np.radians(AXIS))

    def surface_of(self, tris):
        """A plane, unless a curved surface fits clearly tighter than the plane's
        rounding-level fit (a narrow strip of a small fillet is flat to within TOL too)."""
        pts = self.points(tris)
        plane = fit_plane(pts)
        d = plane.distance(pts).max()
        if d <= ROUNDED:
            return plane
        s = self.robust_surface(tris, TOL)
        if d <= TOL and (s is None or s.kind == 'plane' or self.off(s, tris).max() > d / 2):
            return plane
        return s


_groups = group_indices


def _planes(part):
    """Planes grown from the largest flat patches that are not strips, by distance (the
    rounding tilts small facets). Returns the planes and each patch's plane (-1: none)."""
    p = part
    pverts = [np.unique(p.triangles[ts]) for ts in p.ptris]
    across = defaultdict(set)
    for i in np.flatnonzero(~p.crease).tolist():
        across[p.ba[i]].add(p.bb[i])
        across[p.bb[i]].add(p.ba[i])

    def strip(x):  # a flat patch beside one as wide across a smooth fold: consistent spacing
        return any(p.blen[i] > 0.5 * p.span[x] and abs(p.width[p.other(i, x)] / p.width[x] - 1) < SAME_WIDTH
                   for i in p.smooth[x])

    plane_of = np.full(len(p.parea), -1)
    planes = []
    tilt = np.cos(np.radians(PLANE_TILT))
    for seed in np.argsort(-p.parea):
        if p.parea[seed] < MIN_PLANE:
            break
        if plane_of[seed] >= 0 or p.width[seed] < MIN_WIDTH or strip(seed):
            continue
        plane = fit_plane(p.vertices[pverts[seed]])
        if plane.distance(p.vertices[pverts[seed]]).max() > ON_PLANE:
            continue
        k = len(planes)
        planes.append(plane)
        plane_of[seed] = k
        todo = list(across[seed])
        while todo:
            c = todo.pop()
            if plane_of[c] < 0 and plane.distance(p.vertices[pverts[c]]).max() <= ON_PLANE and \
                    (p.parea[c] < LOOSE or abs(p.pnormal[c] @ plane.normal) > tilt):
                plane_of[c] = k
                todo.extend(across[c])
    return planes, plane_of


def _directions(part, planes, plane_of):
    """The part's axes and the normals of the planes carrying a fair share of the planar
    area, each once (within a degree)."""
    area = np.bincount(plane_of[plane_of >= 0], part.parea[plane_of >= 0], minlength=len(planes))
    found, held = list(np.eye(3)), [0.0, 0.0, 0.0]
    close = np.cos(np.radians(1))
    for k in np.argsort(-area):
        n = planes[k].normal
        same = np.flatnonzero(np.abs(np.array(found) @ n) >= close)
        if len(same):
            held[same[0]] += area[k]
        else:
            found.append(n)
            held.append(area[k])
    return [d for i, (d, a) in enumerate(zip(found, held)) if i < 3 or a >= DIRECTION * area.sum()]


def _axes(directions):
    """The main directions and, for each pair, the line their planes meet in."""
    found = list(directions)
    for i, a in enumerate(directions):
        for b in directions[:i]:
            c = np.cross(a, b)
            if np.linalg.norm(c) > 0.1 and np.abs(np.array(found) @ c).max() < np.cos(np.radians(AXIS)) * np.linalg.norm(c):
                found.append(c / np.linalg.norm(c))
    return np.array(found)


def _rings(part, directions):
    """Circular rails: (key, axis point, axis, radius, height, vertex indices); rings of
    one key share an axis and radius."""
    v = part.vertices
    max_radius = 2 * part.mesh.diagonal
    out = []
    for i, d in enumerate(directions):
        u = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0])
        u /= np.linalg.norm(u)
        w = np.cross(d, u)
        for chain in rails(part.mesh, d):
            step = np.diff(v[chain], axis=0)
            step /= np.maximum(np.linalg.norm(step, axis=1, keepdims=True), 1e-12)
            cuts = np.flatnonzero((step[:-1] * step[1:]).sum(1) < np.cos(np.radians(CORNER))) + 1
            for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(chain) - 1]):
                c = chain[a:b + 1]
                if len(c) < 6:
                    continue
                flat = np.c_[v[c] @ u, v[c] @ w]
                mean = flat.mean(axis=0)
                q = flat - mean
                sol = np.linalg.lstsq(np.c_[2 * q, np.ones(len(c))], (q ** 2).sum(1), rcond=None)[0]
                centre = mean + sol[:2]
                r = float(np.sqrt(max(sol[2] + sol[:2] @ sol[:2], 0.0)))
                if not 0.05 < r < max_radius or np.sqrt(((np.linalg.norm(flat - centre, axis=1) - r) ** 2).mean()) > RING:
                    continue
                turn = np.unwrap(np.arctan2(flat[:, 1] - centre[1], flat[:, 0] - centre[0]))
                if np.ptp(turn) < np.radians(RING_SPAN):
                    continue
                key = (i,) + tuple(np.round(np.r_[centre, r] / RING_KEY).astype(int).tolist())
                out.append((key, centre[0] * u + centre[1] * w, d, r, float(np.median(v[c] @ d)), c))
    return out


def _ring_cylinders(part, directions, plane_of):
    """Each triangle's ring cylinder (-1: none). Rings about one axis with one radius at two
    or more heights are a hole's or boss's edges: the cylinder face is what lies on it
    (within ON_PLANE, outside the planes) connected to them, and must run from ring to
    ring. Cylinders found twice (rings keyed either side of a rounding step) are one."""
    p = part
    rings = _rings(p, directions)
    buckets = defaultdict(list)
    ring_pairs = []
    for k, ring in enumerate(rings):
        key = ring[0]
        cyl_k = Cylinder(ring[1], ring[2], ring[3])
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dr in (-1, 0, 1):
                    for j in buckets.get((key[0], key[1] + dx, key[2] + dy, key[3] + dr), ()):
                        if _same_cylinder(cyl_k, Cylinder(rings[j][1], rings[j][2], rings[j][3])):
                            ring_pairs.append((j, k))
        buckets[key].append(k)
    group_id = connected_labels(len(rings), ring_pairs)
    groups = defaultdict(list)
    for k, g in enumerate(group_id.tolist()):
        groups[g].append(k)
    on_ring = defaultdict(set)
    for k, ring in enumerate(rings):
        for x in ring[5].tolist():
            on_ring[x].add(k)
    smooth = defaultdict(list)
    for (a, b), f in zip(p.pairs.tolist(), (p.fold > CREASE).tolist()):
        if not f:
            smooth[a].append(b)
            smooth[b].append(a)
    at_vertex = defaultdict(list)
    for t, corners in enumerate(p.triangles.tolist()):
        for x in corners:
            at_vertex[x].append(t)
    cylinder_of = np.full(len(p.triangles), -1)
    free = lambda t: cylinder_of[t] < 0 and plane_of[p.patch[t]] < 0

    def grow(cylinder, seeds):
        got = set(seeds)
        todo = list(seeds)
        while todo:
            nxt = [y for y in smooth[todo.pop()] if y not in got and free(y)]
            if nxt:
                for y, ok in zip(nxt, p.off(cylinder, np.array(nxt)) <= ON_PLANE):
                    if ok:
                        got.add(y)
                        todo.append(y)
        return np.array(sorted(got))

    found = []
    for ks in groups.values():
        if len({round(rings[k][4], 3) for k in ks}) < 2:
            continue
        _, point, d, _, _, _ = rings[ks[0]]
        cylinder = Cylinder(point, d, float(np.mean([rings[k][3] for k in ks])))
        seeds = [t for t in {t for k in ks for x in rings[k][5].tolist() for t in at_vertex[x]} if free(t)]
        if not seeds:
            continue
        seeds = np.array(seeds)
        got = grow(cylinder, seeds[p.off(cylinder, seeds) <= ON_PLANE].tolist())
        if not len(got):
            continue
        for _ in range(2):  # the rings place the axis roughly: refine on what it holds, grow again
            cylinder = refine(cylinder, p.points(got))
            got = grow(cylinder, got.tolist())
        touched = {k for x in np.unique(p.triangles[got]).tolist() for k in on_ring.get(x, ()) if k in ks}
        if len({round(rings[k][4], 3) for k in touched}) < 2:
            continue
        # a cylinder's facets run along its axis; a torus band between two rings of one
        # radius either side of its tube's equator only fits a cylinder that closely
        square = np.abs(p.normals[got] @ cylinder.axis) <= np.sin(np.radians(PLANE_TILT))
        if p.areas[got][square].sum() < SQUARE * p.areas[got].sum():
            continue
        same = [k for k, c in enumerate(found) if _same_cylinder(c, cylinder)]
        cylinder_of[got] = same[0] if same else len(found)
        if not same:
            found.append(cylinder)
    return cylinder_of


def _same_cylinder(a, b):
    """Two cylinders within RING_KEY of each other: the same face where they meet."""
    gap = b.point - a.point
    gap -= (gap @ a.axis) * a.axis
    return abs(a.axis @ b.axis) >= np.cos(np.radians(1)) and np.linalg.norm(gap) <= RING_KEY and \
        abs(a.radius - b.radius) <= RING_KEY


def _curvature(part, plane_of):
    """Each curved strip's curvature: the turn between the strips either side of it over
    the distance between them, square to its own direction (so how a strip is split into
    triangles doesn't matter); then the median over the strip and its neighbours two steps
    out, so one triangle's noise doesn't decide. nan where unknown."""
    p = part
    n = len(p.parea)
    t = p.vertices[p.triangles]
    sides = np.stack([t[:, 1] - t[:, 0], t[:, 2] - t[:, 1], t[:, 0] - t[:, 2]], axis=1)
    lengths = np.linalg.norm(sides, axis=2)
    longest = lengths.max(axis=1)
    best = np.zeros(n)
    np.maximum.at(best, p.patch, longest)
    take = longest >= best[p.patch] - 1e-12
    along = np.zeros((n, 3))
    along[p.patch[take]] = sides[take, lengths[take].argmax(axis=1)]
    along /= np.maximum(np.linalg.norm(along, axis=1, keepdims=True), 1e-12)
    curved = lambda i: plane_of[p.ba[i]] < 0 and plane_of[p.bb[i]] < 0
    raw = np.full(n, np.nan)
    for x in range(n):
        js = sorted((i for i in p.smooth[x] if curved(i)), key=lambda i: -p.blen[i])[:2]
        if not js:
            continue
        o1 = p.other(js[0], x)
        o2 = p.other(js[1], x) if len(js) > 1 else x  # a blend's last strip: itself
        gap = p.pcentre[o1] - p.pcentre[o2]
        gap -= (gap @ along[x]) * along[x]
        dist = np.linalg.norm(gap)
        if dist > 1e-6:
            raw[x] = np.arccos(np.clip(p.pnormal[o1] @ p.pnormal[o2], -1, 1)) / dist
    beside = defaultdict(list)
    for i in np.flatnonzero(~p.crease).tolist():
        if curved(i):
            beside[p.ba[i]].append(p.bb[i])
            beside[p.bb[i]].append(p.ba[i])
    kappa = raw.copy()
    for x in np.flatnonzero(~np.isnan(raw)).tolist():
        ring = {x} | set(beside[x])
        for y in beside[x]:
            ring |= set(beside[y])
        kappa[x] = np.nanmedian(raw[list(ring)])
    return kappa


def _curved(part, plane_of):
    """Face label per triangle: patches of one plane or ring cylinder together, and
    neighbouring strips that curve alike. A face that drifted across radii (its curvature
    ranges widely and no one surface fits it) is re-merged region by region instead, two
    regions joining only if their own curvatures agree."""
    p = part
    n = len(p.parea)
    kappa = _curvature(p, plane_of)
    ba, bb = p.ba, p.bb
    merge = (plane_of[ba] >= 0) & (plane_of[ba] == plane_of[bb])
    known = ~np.isnan(kappa)
    cand = np.flatnonzero(~p.crease & (plane_of[ba] < 0) & (plane_of[bb] < 0) & known[ba] & known[bb])
    kx, ky = kappa[ba[cand]], kappa[bb[cand]]
    merge[cand] = np.maximum(kx, ky) <= CURVE * np.maximum(np.minimum(kx, ky), 0.02)
    face = connected_labels(n, np.c_[ba[merge], bb[merge]].tolist())
    tris = _groups(face[p.patch])
    face_patches = _groups(face)

    def spread(f):
        ps = face_patches[f]
        k, w = kappa[ps], p.parea[ps]
        ok = ~np.isnan(k)
        if ok.sum() < 3:
            return 1.0
        w_ok = w[ok]
        w_sum = w_ok.sum()
        if w_sum <= 0:
            return 1.0
        o = np.argsort(k[ok])
        cw = np.cumsum(w_ok[o]) / w_sum
        k = k[ok][o]
        hi = min(int(np.searchsorted(cw, 0.9)), len(k) - 1)
        lo = min(int(np.searchsorted(cw, 0.1)), len(k) - 1)
        return k[hi] / max(k[lo], 1e-6)

    def fits(ts):
        pts = p.points(ts)
        return fit_plane(pts).distance(pts).max() <= TOL or p.robust_surface(ts, TOL) is not None

    # spacing that stays consistent is one face whatever primitive it is; a face drifted
    # only if its curvature ranges widely and no one surface fits it
    drifted = np.array([len(ts) >= 3 and p.areas[ts].sum() > 0.05 and spread(f) > SPREAD and not fits(ts)
                        for f, ts in enumerate(tris)])
    parent = np.arange(n)
    logk = np.where(known, np.log(np.maximum(kappa, 1e-6)), 0.0) * p.parea
    weight = np.where(known, p.parea, 0.0)

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def join(x, y):
        parent[y] = x
        logk[x] += logk[y]
        weight[x] += weight[y]

    for i in np.flatnonzero(merge & ~drifted[face[ba]]):
        x, y = find(ba[i]), find(bb[i])
        if x != y:
            join(x, y)
    inside = cand[drifted[face[ba[cand]]] & (face[ba[cand]] == face[bb[cand]])]
    diff = np.abs(np.log(np.maximum(kappa[ba[inside]], 1e-6)) - np.log(np.maximum(kappa[bb[inside]], 1e-6)))
    for i in inside[np.argsort(diff, kind='stable')]:
        x, y = find(ba[i]), find(bb[i])
        if x != y and abs(logk[x] / max(weight[x], 1e-15) - logk[y] / max(weight[y], 1e-15)) <= np.log(REGION):
            join(x, y)
    roots = np.array([find(i) for i in range(n)])
    same = roots[ba] == roots[bb]
    return connected_labels(n, np.c_[ba[same], bb[same]].tolist())[p.patch]


def _join(part, labels, check_cancel=None):
    """Faces lying on one surface become one. A face that fits a surface over most of its
    area first sheds the stray triangles off it. Then, smallest first, a face joins a
    neighbour at least its size whose surface it lies on (a fragment within SNAP, or near
    a neighbour no one surface fits, on that neighbour's surface there); or one surface
    holds both (two strips of one cylinder, each flat or too narrow to fix its radius);
    or most of it lies on a neighbour's surface, which takes that part while the fringe
    off it (where it ran into the next feature) is placed afresh. A face is looked at
    again once something beside it changes."""
    p = part
    a = p.areas
    labels = labels.copy()
    next_label = int(labels.max()) + 1
    surface = {}
    for f, ts in enumerate(_groups(labels)):
        if a[ts].sum() >= 0.3:
            s = p.surface_of(ts)
            if s is not None:
                surface[f] = s
                stray = ts[p.off(s, ts) > TOL]
                if len(stray):
                    labels[stray] = next_label + np.arange(len(stray))
                    next_label += len(stray)
    faces = {f: ts for f, ts in enumerate(_groups(labels)) if len(ts)}
    area = {f: a[ts].sum() for f, ts in faces.items()}
    failed_joint = set()
    folding_cache = {}

    def beside(f):
        return {labels[y] for t in faces[f].tolist() for y in p.neighbours[t]} - {f}

    def folding(f):
        """How far facets inside f fold (degrees), 90th percentile: most neighbours lie
        along a strip and don't fold at all, so the median says little."""
        cached = folding_cache.get(f)
        if cached is not None:
            return cached
        ts = faces[f].tolist()
        mine = set(ts)
        pairs = [(t, y) for t in ts for y in p.neighbours[t] if y in mine and y > t]
        if not pairs:
            val = 0.0
        else:
            a_, b_ = np.array(pairs).T
            val = float(np.percentile(np.degrees(np.arccos(np.clip((p.normals[a_] * p.normals[b_]).sum(1), -1, 1))), 90))
        folding_cache[f] = val
        return val

    def alike(f, g):
        if len(faces[f]) < FRAGMENT[1]:  # a speck has no folding of its own to compare
            return True
        a_, b_ = sorted((folding(f), folding(g)))
        return b_ <= CURVE * max(a_, FLAT_FOLD)

    def turn(f, g):
        """Mean fold (degrees) across the border of f and g."""
        pairs = [(t, y) for t in faces[f].tolist() for y in p.neighbours[t] if labels[y] == g]
        a_, b_ = np.array(pairs).T
        return np.degrees(np.arccos(np.clip((p.normals[a_] * p.normals[b_]).sum(1), -1, 1))).mean()

    def joint(f, g):
        """One surface holding (almost) all of each face, or None."""
        key = (f, g) if f < g else (g, f)
        if key in failed_joint:
            return None
        ts = np.r_[faces[f], faces[g]]

        def holds(c):
            return c is not None and all(a[faces[x]][p.off(c, faces[x]) <= TOL].sum() >= HOLD * area[x] for x in (f, g))

        for c in [surface[x] for x in (f, g) if x in surface]:
            c = p.settle(c, ts, TOL)
            if holds(c):
                return c
        if len(ts) > UNION:
            failed_joint.add(key)
            return None
        c = p.robust_surface(ts, TOL, share=HOLD)
        if holds(c):
            return c
        failed_joint.add(key)
        return None

    def split(f, keep):
        """Keep f's triangles `keep`; the rest become faces of their own. Returns those."""
        nonlocal next_label, failed_joint
        ts = faces[f]
        new = []
        for t in ts[~keep].tolist():
            k = next_label
            next_label += 1
            labels[t] = k
            faces[k], area[k] = np.array([t]), a[t]
            new.append(k)
        faces[f] = ts[keep]
        area[f] = a[faces[f]].sum()
        folding_cache.pop(f, None)
        failed_joint = {pair for pair in failed_joint if f not in pair}
        return new

    dirty = set(faces)
    while dirty:
        again = set()
        for step_idx, f in enumerate(sorted(dirty, key=lambda x: area.get(x, 0))):
            if check_cancel is not None and (step_idx & 63) == 0:
                check_cancel()
            if f not in faces:
                continue
            ts = faces[f]
            fragment = area[f] < FRAGMENT[0] or len(ts) < FRAGMENT[1]
            best, closest, joined = None, SNAP if fragment else TOL, None
            cands = [g for g in beside(f) if area[g] >= area[f]]
            for g in cands:
                s = surface.get(g)
                if s is None and fragment:
                    # a face no one surface fits (a wall running on into a blend): its surface here
                    near = faces[g][np.linalg.norm(p.centres[faces[g]] - p.centres[ts].mean(0), axis=1) < NEAR]
                    s = p.robust_surface(near, TOL) if len(near) >= 6 else None
                    if s is not None and p.off(s, ts).max() <= closest:
                        best, closest, joined = g, p.off(s, ts).max(), None
                    continue
                if s is not None and p.off(s, ts).max() <= closest:
                    best, closest, joined = g, p.off(s, ts).max(), s
            if best is None:
                for g in sorted(cands, key=lambda x: area[x]):
                    joined = joint(f, g)
                    if joined is not None:
                        best = g
                        break
            if best is None and f not in surface and area[f] < PIECE:
                # a piece no designed surface fits joins the freeform area it runs on into
                # most smoothly (a fillet's corner, a chamfer where it crosses a fillet), if
                # its facets fold like that area's (a narrow round along a wall doesn't)
                turns = [(turn(f, g), g) for g in cands if g not in surface and alike(f, g)]
                if turns and min(turns)[0] < SMOOTH:
                    best, joined = min(turns)[1], None
            if best is None and not fragment:
                for g in cands:
                    if g in surface:
                        on = p.off(surface[g], ts) <= TOL
                        if a[ts][on].sum() >= FRINGE * area[f]:
                            again |= set(split(f, on))
                            ts, best, joined = faces[f], g, None
                            break
            if best is None:
                continue
            labels[ts] = best
            faces[best] = np.r_[faces[best], ts]
            area[best] += area[f]
            del faces[f], area[f]
            folding_cache.pop(f, None)
            folding_cache.pop(best, None)
            surface.pop(f, None)
            if joined is not None:
                surface[best] = joined
            failed_joint = {pair for pair in failed_joint if f not in pair and best not in pair}
            again |= beside(best) | {best}
        dirty = {f for f in again if f in faces}
    return labels


def _straighten(part, labels, surface=None, rounds=10):
    """Boundaries along mesh edges. The exporter tessellates each face on its own, so a
    face's edge is a chain of mesh edges: no strip or triangle of one face pokes into
    another, and no strip of one runs between strips of another. A strip piece bordering
    a neighbouring face twice as much as its own (lying between that face's strips; a
    fillet's strip beside the plane it runs into borders each about equally), or a
    triangle bordering it more than its own, is the neighbour's if it lies on that face's
    surface (where no one surface fits all of it, the surface it has nearby) at least as
    closely as on its own face's. Repeated until none moves."""
    p = part
    labels = labels.copy()
    if surface is None:
        surface = [p.surface_of(ts) if p.areas[ts].sum() > 0.005 else None for ts in _groups(labels)]
    local = {}
    label_groups = [None]

    def near(g, ts):
        if surface[g] is not None:
            return surface[g]
        centre = p.centres[ts].mean(0)
        cell = (g,) + tuple(np.floor(centre / NEAR).astype(int).tolist())
        if cell not in local:
            if label_groups[0] is None:
                label_groups[0] = _groups(labels)
            gs = label_groups[0][g] if g < len(label_groups[0]) else np.empty(0, dtype=np.int64)
            gs = gs[np.linalg.norm(p.centres[gs] - centre, axis=1) < NEAR]
            local[cell] = p.robust_surface(gs, TOL) if len(gs) >= 6 else None
        return local[cell]

    pa, pb = p.pairs[:, 0], p.pairs[:, 1]
    nl = labels.max() + 1
    for r in range(2 * rounds):  # strips first, then single triangles (a tooth off a wide patch)
        label_groups[0] = None
        unit = p.patch if r < rounds else np.arange(len(labels))
        piece = np.unique(unit * nl + labels, return_inverse=True)[1]
        cut = np.flatnonzero(piece[pa] != piece[pb])
        # border length of each piece with each face, its own included
        keys = np.r_[piece[pa[cut]] * nl + labels[pb[cut]], piece[pb[cut]] * nl + labels[pa[cut]]]
        keys, inverse = np.unique(keys, return_inverse=True)
        held = np.bincount(inverse, np.r_[p.length[cut], p.length[cut]])
        q, g = keys // nl, keys % nl
        tris = _groups(piece)
        own = defaultdict(float)
        for x, f, l in zip(q.tolist(), g.tolist(), held.tolist()):
            if f == labels[tris[x][0]]:
                own[x] += l
        moves = []
        most = 2.0 if r < rounds else 1.0
        for x, f, l in sorted(zip(q.tolist(), g.tolist(), held.tolist()), key=lambda r_: -r_[2]):
            ts = tris[x]
            if f == labels[ts[0]] or l <= most * own[x]:
                continue
            s = near(f, ts)
            if s is None:
                continue
            off = p.off(s, ts).max()
            mine_s = surface[labels[ts[0]]]
            if off <= TOL and (mine_s is None or off <= p.off(mine_s, ts).max()):
                moves.append((ts, f))
                own[x] = np.inf  # one move per piece a round
        if not moves and r >= rounds:
            break
        for ts, f in moves:
            labels[ts] = f
    return labels


def _sections(part, tris):
    """([(triangles, surface)], triangles left): a face no one surface fits, walked in
    short sections (a round along an edge is a cylinder on the straight, a torus round the
    bend). Each section proposes the surface it lies on; those holding the most area take
    their connected pieces of it, then what is left is walked in shorter sections."""
    p = part
    pieces = []
    left = tris
    for size in SECTIONS + (None,):  # last, what is left whole: a run in long strips has few facets per section
        if size is None:
            sections = _connected(p, left)
        else:
            sections = [left[c == left_cells] for left_cells in [np.unique(np.floor(p.centres[left] / size).astype(int), axis=0, return_inverse=True)[1].reshape(-1)]
                        for c in range(left_cells.max() + 1)]
        found = [p.robust_surface(c, TOL, share=SECTION_SHARE) for c in sections if len(c) >= 6]
        # a narrow strip fits a sphere better than the true surface
        found = [c for c in found if c is not None and c.kind != 'sphere' and p.designed(c) and
                 getattr(c, 'major_radius', 0) < p.mesh.diagonal]
        on = [p.off(c, left) <= TOL for c in found]
        keep = np.ones(len(left), bool)
        while on:
            held = [p.areas[left[keep & o]].sum() for o in on]
            best = int(np.argmax(held))
            if held[best] < MIN_SECTION:
                break
            for piece in _connected(p, left[keep & on[best]]):
                big = p.areas[piece].sum() >= MIN_SECTION
                if found[best].kind == 'plane':  # narrower: one flat strip of the round
                    big = p.areas[piece].sum() >= MIN_WIDTH * np.linalg.norm(np.ptp(p.centres[piece], axis=0))
                if big:
                    pieces.append((piece, found[best]))
                    keep[np.isin(left, piece)] = False
            on[best] = np.zeros(len(left), bool)  # taken; small scraps of it go round again
        left = left[keep]
        if not len(left):
            break
    return pieces, left


def _connected(part, tris):
    """The triangles' edge-connected pieces."""
    todo, out = set(tris.tolist()), []
    while todo:
        stack = [todo.pop()]
        piece = list(stack)
        while stack:
            for y in part.neighbours[stack.pop()]:
                if y in todo:
                    todo.remove(y)
                    stack.append(y)
                    piece.append(y)
        out.append(np.array(sorted(piece)))
    return out


def _round(part, pieces):
    """The radius most of the pieces' curved area shares, if they make a blend, else 0."""
    radii = [(getattr(s, 'minor_radius', getattr(s, 'radius', None)), part.areas[t].sum()) for t, s in pieces]
    radii = [(r, a) for r, a in radii if r is not None]
    if not radii:
        return 0.0
    total = sum(a for _, a in radii)
    held = [(sum(a for r_, a in radii if abs(r_ / r - 1) <= SAME_RADIUS), r) for r, _ in radii]
    return max(held)[1] if max(held)[0] >= ONE_RADIUS * total and max(held)[1] <= ROUND else 0.0


def _patch(part, tris):
    """A freeform patch through the triangles within FREEFORM, or None: over the bases
    fit_freeform tries, else laid out on the plane square to the face's mean facet normal
    (a wall curving one way fits a patch closely, but over a sphere or cylinder it lies
    as a thin band whose empty corners fold)."""
    p = part
    tris = tris[p.areas[tris] > 0]
    points, normals, centres = p.points(tris), p.normals[tris], p.centres[tris]
    s = fit_freeform(points, normals, centres, p.areas[tris], FREEFORM)
    if s is not None:
        return s
    n = (normals * p.areas[tris, None]).sum(0)
    n /= max(np.linalg.norm(n), 1e-12)
    if p.areas[tris][normals @ n <= 0].sum() > BACK * p.areas[tris].sum():
        return None  # folds over any plane (a facet or two of noise aside)
    base = Plane(centres.mean(0), n)
    points = np.vstack([points, centres])
    pick = np.linspace(0, len(points) - 1, min(len(points), MOST_POINTS)).astype(int)
    uv = _coordinates(base, points)
    lo, span = uv.min(axis=0), np.maximum(np.ptp(uv, axis=0), 1e-9)
    uv = (uv - lo) / span
    for divisions in DIVISIONS:
        nu, nv = (int(np.clip(np.ceil(span[k] / (span.max() / divisions)) + 3, 4, MAX_GRID)) for k in (0, 1))
        if nu * nv > len(pick):
            break
        prep = _prepare_grid(points[pick], uv[pick], nu, nv)
        for smoothing in SMOOTHINGS:
            surface = _solve_grid(prep, nu, nv, smoothing)
            at = surface.evaluate(uv[:, 0], uv[:, 1])
            if np.linalg.norm(at - points, axis=1).max() > FREEFORM:
                break
            if not folds(surface):
                return surface
    return None


def _surfaces(part, labels, check_cancel=None):
    """Labels and a surface per face. A face no one standard surface fits gets a freeform
    patch; one no single patch can follow either (an edge round running on round several
    corners, a wall turning back on itself) is built from the planes, cylinders, cones and
    tori it is made of, as the CAD made it, and patches for what is left."""
    p, mesh = part, part.mesh
    labels = labels.copy()
    next_label = int(labels.max()) + 1
    surface = {}
    fine = {}  # label -> radius, of the rounds left sharp
    for tris in _groups(labels):  # one surface per connected piece: a patch can't span a gap
        for piece in _connected(p, tris)[1:]:
            labels[piece] = next_label
            next_label += 1
    for f, tris in enumerate(_groups(labels)):
        if check_cancel is not None and (f & 15) == 0:
            check_cancel()
        s = p.surface_of(tris) if p.areas[tris].sum() > 0.005 else None
        pieces, rest = [], tris
        if s is None and len(tris) >= MIN_PIECE:
            pieces, rest = _sections(p, tris)
        radius = _round(p, pieces)
        if s is None and not radius:  # a wall, not a blend: one patch if it can be
            s = _patch(p, tris) if len(tris) >= 4 else None
            if s is not None:
                pieces, rest = [], tris
        if s is None and len(rest) >= MIN_PIECE:
            pieces += _fit_pieces(mesh, rest, p.normals, p.centres, p.areas, FREEFORM, SPLITS)
        if not pieces:
            surface[f] = s if s is not None else fit_plane(p.points(tris))
            r = _arc_radius(p, surface[f], tris)
            if r and r <= FINE_ROUND:
                fine[f] = r
            continue
        labels[tris] = -1
        fitted = []
        for k, (piece, piece_surface) in enumerate(pieces):
            if k == 0:
                label = f
            else:
                label = next_label
                next_label += 1
            labels[piece] = label
            surface[label] = piece_surface
            fitted.append(label)
        _absorb_leftovers(mesh, labels, tris, fitted, surface, FREEFORM)  # scraps between pieces
        left = tris[labels[tris] == -1]
        for piece in _connected_pieces(mesh, left) if len(left) else []:  # each scrap fitted on its own
            label = next_label
            next_label += 1
            labels[piece] = label
            s = p.surface_of(piece) if len(piece) >= 4 else None
            if s is None and len(piece) >= 4:
                s = _patch(p, piece)
            surface[label] = s if s is not None else fit_plane(p.points(piece))
            fitted.append(label)
        _corners(p, labels, surface, fitted)
        if radius and radius <= FINE_ROUND:
            fine.update((g, radius) for g in fitted)
    _tidy(p, labels, surface)
    reach, left_sharp = _leave_sharp(p, labels, surface, fine)
    used, labels = np.unique(labels, return_inverse=True)
    exact = [surface[u] if surface[u].kind in SIMPLE else None for u in used]  # the rest: as they lie nearby
    kept, labels = np.unique(_straighten(p, labels, exact), return_inverse=True)  # the new boundaries too
    surfaces = [_polished(p, surface[used[k]], tris) for k, tris in zip(kept, _groups(labels))]
    for f, tris in enumerate(_groups(labels)):  # the kernel can't trim these: it builds the whole ring
        s = surfaces[f]
        if s.kind == 'torus':
            if s.minor_radius < THINNEST_TUBE * mesh.diagonal:
                surfaces[f] = _patch(p, tris) or s
            elif p.areas[tris].sum() < SLIVER_TORUS and np.abs(p.directions @ s.axis).max() < np.cos(np.radians(AXIS)):
                plane = fit_plane(p.points(tris))
                if plane.distance(p.points(tris)).max() <= SLIVER_FLAT:
                    surfaces[f] = plane
    return labels, surfaces, 0.0, reach, left_sharp


def _arc_radius(part, surface, tris):
    """The radius of a cylinder or torus face that is a round, not a bore or O-ring: it
    turns through less than ARC in angular span (and area, for cylinders)."""
    p = part
    if surface.kind == 'torus':
        pts = p.points(tris)
        if len(pts) < 3:
            return 0.0
        d = pts - surface.center
        h = d @ surface.axis
        rho = np.linalg.norm(d - np.outer(h, surface.axis), axis=1)
        phi = np.sort(np.arctan2(h, rho - surface.major_radius))
        gaps = np.diff(np.r_[phi, phi[0] + 2 * np.pi])
        return surface.minor_radius if 2 * np.pi - gaps.max() < ARC else 0.0
    if surface.kind != 'cylinder':
        return 0.0
    pts = p.points(tris)
    if len(pts) < 3:
        return 0.0
    d = pts - surface.point
    u = np.cross(surface.axis, [1.0, 0, 0] if abs(surface.axis[0]) < 0.9 else [0, 1.0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(surface.axis, u)
    theta = np.sort(np.arctan2(d @ v, d @ u))
    gaps = np.diff(np.r_[theta, theta[0] + 2 * np.pi])
    if 2 * np.pi - gaps.max() >= ARC:
        return 0.0
    length = np.ptp(pts @ surface.axis)
    return surface.radius if p.areas[tris].sum() < ARC * surface.radius * length else 0.0


def _leave_sharp(part, labels, surface, fine):
    """In place: the fine rounds' triangles go to the faces either side, whose surfaces extend
    to meet in a sharp edge the user can round in one click. Flat strips of a round go too.
    Returns, per vertex, how far the sharp edge may lie from the mesh there, and the radii
    of the rounds left out."""
    p = part
    reach = np.zeros(len(p.vertices))
    fine = dict(fine)
    again = bool(fine)
    label_groups = _groups(labels) if again else None
    while again:  # the round's own flat strips: narrow planes it meets smoothly
        again = False
        for f in set(labels.tolist()) - set(fine):
            ts = label_groups[f]
            if surface[f].kind != 'plane' or p.areas[ts].sum() >= MIN_WIDTH * np.linalg.norm(np.ptp(p.centres[ts], axis=0)):
                continue
            for t in ts.tolist():
                for y in p.neighbours[t]:
                    if labels[y] in fine and p.normals[t] @ p.normals[y] > np.cos(np.radians(CREASE)):
                        fine[f] = fine[labels[y]]
                        again = True
                        break
                if f in fine:
                    break
    if not fine:
        return reach, ()
    band = np.isin(labels, list(fine))
    around = defaultdict(set)
    for t, corners in enumerate(p.triangles.tolist()):
        for v in corners:
            around[v].add(int(labels[t]))
    out = labels.copy()
    removed = np.zeros(len(labels), dtype=bool)
    left_sharp = []
    cos_crease = np.cos(np.radians(CREASE))
    for piece in _connected(p, np.flatnonzero(band)):
        border_dots = defaultdict(list)
        for t in piece.tolist():
            for y in p.neighbours[t]:
                g = int(labels[y])
                if g not in fine:
                    border_dots[g].append(float(p.normals[t] @ p.normals[y]))
        all_nbrs = sorted(border_dots)
        if not all_nbrs or any(surface[g].kind in ('freeform', 'ruled', 'torus') for g in all_nbrs):
            continue
        sides = [g for g in all_nbrs if np.mean(border_dots[g]) >= cos_crease]
        if len(sides) < 2:
            continue
        radius = max(fine[f] for f in set(labels[piece].tolist()))
        left_sharp.append(radius)
        setback = SETBACK * radius
        near = np.stack([surface[g].distance(p.centres[piece]) for g in sides], axis=1)
        # where the band touches a third face, a triangle only goes to a side that meets
        # the faces staying there in one point (as in sharpen)
        d = near.copy()
        sound = {}
        for i, t in enumerate(piece.tolist()):
            for v in p.triangles[t].tolist():
                stay = around[v] - set(fine)
                if stay - set(sides):
                    for k, g in enumerate(sides):
                        meeting = [surface[c] for c in stay | {g}]
                        if all(c.kind in SIMPLE for c in meeting):
                            if (v, g) not in sound:
                                sound[v, g] = _meet(meeting, p.vertices[v], CORNER_REACH * setback)
                            if not sound[v, g]:
                                d[i, k] = np.inf
        lost = np.isinf(d).all(axis=1)
        d[lost] = near[lost]
        np.maximum.at(reach, p.triangles[piece].ravel(), setback)
        removed[piece] = True
        out[piece] = np.asarray(sides)[d.argmin(axis=1)]
    if removed.any():
        _reconnect(p.mesh, out, removed, surfaces=surface)
    labels[:] = out
    return reach, tuple(left_sharp)


def _corners(part, labels, surface, pieces):
    """In place: a patch among a split face's pieces takes the small curved pieces beside it,
    if one patch fits them all: where a blend turns a corner, what fits a torus there is
    only part of the corner."""
    p = part
    grouped = _groups(labels)
    tris = {f: grouped[f] for f in pieces if f < len(grouped)}
    for f in pieces:
        if f not in tris or surface[f].kind in SIMPLE or p.areas[tris[f]].sum() >= PIECE:
            continue
        beside = {labels[y] for t in tris[f].tolist() for y in p.neighbours[t]} - {f}
        for g in sorted(beside & set(tris), key=lambda x: p.areas[tris[x]].sum()):
            both = np.r_[tris[f], tris[g]]
            if surface[g].kind in CURVED and p.areas[tris[g]].sum() < PIECE and \
                    np.linalg.norm(np.ptp(p.centres[both], axis=0)) <= CORNER_SPAN:
                s = _patch(p, both)
                if s is not None:
                    labels[tris[g]] = f
                    tris[f] = np.r_[tris[f], tris.pop(g)]
                    surface[f] = s


def _tidy(part, labels, surface):
    """In place: a flat strip of a round (narrow, and on a neighbour's curved surface: the
    exporter's strips are flat), and a piece on a neighbour's surface of its own kind, join
    that neighbour."""
    p = part
    faces = {f: ts for f, ts in enumerate(_groups(labels)) if len(ts)}
    area = {f: p.areas[ts].sum() for f, ts in faces.items()}
    again = True
    while again:
        again = False
        for f in sorted(faces, key=lambda x: area[x]):
            ts = faces[f]
            flat = surface[f].kind == 'plane' and area[f] < MIN_WIDTH * np.linalg.norm(np.ptp(p.centres[ts], axis=0))
            for g in {labels[y] for t in ts.tolist() for y in p.neighbours[t]} - {f}:
                if area[g] >= area[f] and surface[g].kind in CURVED and (flat or surface[f].kind == surface[g].kind) \
                        and p.off(surface[g], ts).max() <= SNAP:
                    labels[ts] = g
                    faces[g] = np.r_[faces[g], ts]
                    area[g] += area[f]
                    del faces[f], area[f]
                    again = True
                    break
            if again:
                break


def _polished(part, surface, tris):
    """The surface fitted to the triangles lying on it, each corner weighted by its area
    (a fringe of fine facets mustn't outvote the face)."""
    if surface.kind == 'plane':
        on = tris[part.off(surface, tris) <= TOL]
        if len(on) >= 3:
            vs = np.unique(part.triangles[on])
            return fit_plane(part.vertices[vs], weights=part.vertex_area[vs])
        return surface
    return part.settle(surface, tris, TOL)

"""Exact B-rep topology from a segmented mesh: vertices, edges with exact curves, faces.

The mesh already says which face touches which. Walking each face's boundary (in the
mesh's winding, so the face is on the left looking down its outward normal):

- a corner is where the neighbouring face changes; it's solved onto every surface that
  meets there;
- a run of boundary between corners is an edge, shared with the neighbour, who walks it
  the other way;
- the edge's shape is the intersection of the two surfaces: samples along the mesh
  boundary (plus points between them) are projected onto both surfaces, points a noisy
  boundary sends backwards are dropped, and the rest are spread evenly along the curve
  and projected again; then the curve is recognised as a line or circular arc, or
  interpolated with a cubic NURBS.

The mesh only says which faces meet and roughly where: every vertex and edge lies on
the fitted surfaces, not on the mesh. Faces meeting almost tangentially barely pin a
point down sideways; there it settles at the compromise nearest the mesh.
"""

from collections import Counter
from dataclasses import dataclass, field

import numpy as np

from .bspline import basis_many
from .freeform import TINY, _shared_edge_lengths, _split_disconnected
from .primitives import Plane, project
from .regions import connected_labels, group_indices
from .units import scaled_tolerance

SAMPLES_BETWEEN = 3  # extra projected points between neighbouring boundary vertices
TANGENT = np.tan(np.radians(2.5))  # faces meeting within 5 degrees only pin a point down along their normal
LOOKAHEAD = 4  # samples ahead that set which way an edge is going
FITTED = ('ruled', 'freeform')  # surfaces fitted through the mesh rather than exact
OFF = 0.25  # a projection leaving a point further than this x max_move off its surfaces failed
SAG = 3.0  # a point on a chord may move this x its faces' chord sag onto the true edge
ALONG = 1.5  # a boundary point on a removed blend's band may move this x its setback onto the edge...
CORNER = 3.0  # ...and a corner this x (the band's end runs slanted across an end face)


@dataclass
class Line:
    start: np.ndarray
    end: np.ndarray

    def at(self, t):
        return self.start + np.outer(t, self.end - self.start)


@dataclass
class Arc:
    """Counter-clockwise about `normal` from `start` for `sweep` radians (2*pi: full)."""
    center: np.ndarray
    normal: np.ndarray
    start: np.ndarray
    radius: float
    sweep: float

    def at(self, t):
        u = (self.start - self.center) / np.linalg.norm(self.start - self.center)
        a = np.asarray(t) * self.sweep
        return self.center + self.radius * (np.outer(np.cos(a), u) + np.outer(np.sin(a), np.cross(self.normal, u)))


@dataclass
class Spline:
    """Clamped non-rational B-spline."""
    control_points: np.ndarray
    degree: int
    knots: np.ndarray

    def at(self, t):
        return basis_many(self.knots, self.degree, t, len(self.control_points)) @ self.control_points


@dataclass
class Edge:
    start: int  # vertex index
    end: int
    curve: object
    samples: np.ndarray  # exact points along the edge, start to end


@dataclass
class Face:
    surface: object
    reversed: bool  # outward normal opposite to the surface's own normal
    loops: list = field(default_factory=list)  # each a list of (edge index, opposed to edge)
    label: int = -1  # the segmentation face it was built from


@dataclass
class Topology:
    vertices: list
    edges: list
    faces: list


def build_topology(mesh, segmentation, tol=None):
    tol = scaled_tolerance(mesh.diagonal, 1e-5) if tol is None else tol
    # Where a blend was taken out, the mesh boundary runs across its band, up to its
    # setback away from the sharp edge the support surfaces meet in (mm, per vertex).
    reach = np.zeros(len(mesh.vertices)) if segmentation.reach is None else segmentation.reach
    # Where two faces meet tangentially, the surfaces barely constrain points sideways,
    # so their (straight) shared edge is only known to about the segmentation tolerance.
    line_tol = scaled_tolerance(mesh.diagonal, 5e-5)
    # The mesh boundary is within the export's scatter of the true edge; a projection
    # that moves a point much further went astray (surfaces that don't quite meet where
    # the mesh says, or a search on a freeform face that settled on the wrong spot).
    max_move = scaled_tolerance(mesh.diagonal, 5e-4)
    max_radius = 2 * mesh.diagonal
    # Late steps (sharpening, refitting) move triangles between faces: each face must
    # still be one connected region.
    surfaces = list(segmentation.surfaces)
    before = _without_islands(mesh, segmentation.labels, surfaces,
                              scaled_tolerance(mesh.diagonal, TINY) ** 2, max_move)
    labels = _split_disconnected(mesh, before, surfaces)
    origin = np.arange(len(surfaces))
    origin[labels] = before
    normals = mesh.triangle_normals() * mesh.triangle_areas()[:, None]
    face_tris = group_indices(labels, len(surfaces))
    oriented = [_outward(s, mesh, normals, face_tris[i]) for i, s in enumerate(surfaces)]
    surfaces = [s for s, _ in oriented]
    # Band triangles a face took over (every corner on a band) aren't on its surface.
    own = reach[mesh.triangles].min(axis=1) == 0
    sag = [_sag(mesh, face_tris[i][own[face_tris[i]]], s) for i, s in enumerate(surfaces)]

    # Extract only cross-label boundary edges via NumPy sort instead of a 3M-entry dict.
    tris = mesh.triangles
    across = {}
    pinches = set()
    if len(tris):
        directed = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
        undir = np.sort(directed, axis=1)
        e_order = np.lexsort((undir[:, 1], undir[:, 0]))
        s_undir = undir[e_order]
        s_dir = directed[e_order]
        s_lab = np.tile(labels, 3)[e_order]
        same = np.all(s_undir[1:] == s_undir[:-1], axis=1)
        diff = s_lab[:-1][same] != s_lab[1:][same]
        if diff.any():
            idx_a = np.flatnonzero(same)[diff]
            idx_b = idx_a + 1
            for (ua, va), lb, (ub, vb), la in zip(
                s_dir[idx_a].tolist(), s_lab[idx_b].tolist(),
                s_dir[idx_b].tolist(), s_lab[idx_a].tolist(),
            ):
                across[(ua, va)] = lb
                across[(ub, vb)] = la
            border_undir = np.unique(s_undir[idx_a], axis=0)
            degree = np.bincount(border_undir.ravel(), minlength=len(mesh.vertices))
            pinches = set(np.flatnonzero(degree > 2).tolist())

    # CSR vertex -> incident triangles for on-demand corner face lookup (no 3M Python dict).
    flat = tris.ravel()
    v_order = np.argsort(flat, kind='stable')
    v_starts = np.searchsorted(flat[v_order], np.arange(len(mesh.vertices) + 1))

    vertices, vertex_of = [], {}
    edges, edge_of = [], {}

    def vertex(v):
        if v not in vertex_of:
            vertex_of[v] = len(vertices)
            # Where more than three faces meet, fitted surfaces rarely share one point:
            # the corner settles at the least-squares compromise.
            p = mesh.vertices[v]
            inc_labels = np.unique(labels[v_order[v_starts[v]:v_starts[v + 1]] // 3]).tolist()
            around = [surfaces[f] for f in inc_labels]
            limit = max_move + CORNER * reach[v]
            q = project(around, p, TANGENT)[0]
            if not np.isfinite(q).all() or np.linalg.norm(q - p) > limit:
                q = p
            if reach[v] > 0:
                # From a band, the compromise between two faces meeting tangentially
                # stays wherever the band put it; plain Gauss-Newton then slides it onto
                # the line where they touch, if they do.
                r = project(around, q)[0]
                if (np.isfinite(r).all() and np.linalg.norm(r - p) <= limit
                        and max(s.distance(r[None])[0] for s in around) < max(s.distance(q[None])[0] for s in around)):
                    q = r
            vertices.append(q)
        return vertex_of[v]

    faces = []
    for label, (surface, reversed_) in enumerate(oriented):
        face = Face(surface, reversed_, label=int(origin[label]))
        loops = boundary_loops(mesh, face_tris[label])
        loops.sort(key=lambda loop: -_loop_size(mesh.vertices[loop]))
        for loop in loops:
            coedges = []
            for run, neighbour in _runs(loop, label, across, pinches):
                if _out_and_back(run):
                    continue  # (where triangles meet badly) bounds nothing
                key = (min(label, neighbour), max(label, neighbour), frozenset(run))
                if key not in edge_of:
                    pair = [surfaces[label], surfaces[neighbour]]
                    start, end = vertex(run[0]), vertex(run[-1])
                    # Points on a chord are off the true edge by up to the export's
                    # chord sag there; a projection moving them further went astray.
                    move = max(max_move, SAG * max(sag[label], sag[neighbour]))
                    samples = _samples(mesh.vertices[run], pair, vertices[start], vertices[end], move, ALONG * reach[run])
                    if pair[0].kind == pair[1].kind == 'plane' and start != end:
                        # Two planes meet in a line; samples a projection left short only blur it.
                        samples = np.linspace(vertices[start], vertices[end], len(samples))
                    curve = _curve(samples, run[0] == run[-1], tol, line_tol, max_radius)
                    edge_of[key] = len(edges)
                    edges.append(Edge(start, end, curve, samples))
                    coedges.append((edge_of[key], False))
                else:
                    coedges.append((edge_of[key], True))
            if coedges:
                face.loops.append(coedges)
        if face.loops:  # else nothing but spikes: it bounds nothing
            faces.append(face)
    return _without_empty_edges(Topology(vertices, edges, faces))


def _without_empty_edges(topo, empty=1e-9):
    """Two corners solved onto one point are one vertex, and the edge between them goes;
    so does a ring round a hole too small to have any length (and the loops it was):
    the kernel can't build a straight line of no length."""
    gone = {i for i, e in enumerate(topo.edges) if np.linalg.norm(np.diff(e.samples, axis=0), axis=1).sum() <= empty}
    if not gone:
        return topo
    same = {}

    def root(v):
        while same.get(v, v) != v:
            v = same[v]
        return v

    for i in gone:
        a, b = root(topo.edges[i].start), root(topo.edges[i].end)
        same[max(a, b)] = min(a, b)
    kept = [i for i in range(len(topo.edges)) if i not in gone]
    new = {i: k for k, i in enumerate(kept)}
    edges = [Edge(root(topo.edges[i].start), root(topo.edges[i].end), topo.edges[i].curve, topo.edges[i].samples) for i in kept]
    faces = [Face(f.surface, f.reversed, [loop for loop in ([(new[e], o) for e, o in loop if e in new] for loop in f.loops) if loop],
                  f.label) for f in topo.faces]
    return Topology(topo.vertices, edges, [f for f in faces if f.loops])


def boundary_loops(mesh, tris):
    """Closed loops of vertex indices around a set of triangles, following the
    triangles' winding. Where the region pinches (two corners of it touch at one
    vertex), a loop leaves the vertex by the boundary edge it reaches turning through the
    region's own triangles, so each neighbour splits the boundary the same way."""
    t = mesh.triangles[tris]
    if len(t) == 0:
        return []
    # Extract boundary directed edges in NumPy by sorting undirected edges first.
    directed = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]])
    undir = np.sort(directed, axis=1)
    order = np.lexsort((undir[:, 1], undir[:, 0]))
    su = undir[order]
    sd = directed[order]
    same = np.all(su[1:] == su[:-1], axis=1) if len(su) > 1 else np.zeros(0, dtype=bool)
    is_interior = np.zeros(len(su), dtype=bool)
    if len(same):
        is_interior[:-1] |= same
        is_interior[1:] |= same
    bnd = sd[~is_interior]
    if len(bnd) == 0:
        return []

    # Fast path when no vertex is pinched (every boundary vertex has out-degree 1).
    u_vals, counts = np.unique(bnd[:, 0], return_counts=True)
    if counts.max() == 1:
        nxt = dict(bnd.tolist())
        unused = set(nxt.keys())
        loops = []
        while unused:
            start = next(iter(unused))
            loop = []
            cur = start
            while cur in unused:
                unused.remove(cur)
                loop.append(cur)
                cur = nxt[cur]
            loops.append(np.array(loop))
        return loops

    # Pinched region fallback: exact fan-walk around pinch vertices via `third`.
    third = {}
    for a, b, c in t.tolist():
        third[(a, b)], third[(b, c)], third[(c, a)] = c, a, b
    unused = {tuple(e) for e in bnd.tolist()}

    def out_of(u, v):
        x = third[(u, v)]
        while (x, v) in third:
            x = third[(x, v)]
        return x

    loops = []
    while unused:
        a, b = start = next(iter(unused))
        loop = [a]
        edge = start
        while True:
            unused.discard(edge)
            u, v = edge
            edge = (v, out_of(u, v))
            if edge == start or edge not in unused:
                break
            loop.append(v)
        loops.append(np.array(loop))
    return loops


def facing(surface, mesh, normals, mask):
    """+1 where the surface's own normal points out of the solid over the masked
    triangles (normals: area-weighted facet normals), else -1."""
    idx = np.flatnonzero(mask) if np.asarray(mask).dtype == bool else np.asarray(mask, dtype=np.int64)
    if len(idx) == 0:
        return 1.0
    tris = idx[:: max(1, len(idx) // 50)]  # a sample is plenty
    centres = mesh.triangle_centres()[tris]
    return 1.0 if np.einsum('ij,ij->i', normals[tris], surface.normal_at(centres)).sum() >= 0 else -1.0


def _outward(surface, mesh, normals, mask):
    """(surface, reversed): planes are flipped to face outward; curved faces report
    whether the outward normal opposes the surface's own normal."""
    sign = facing(surface, mesh, normals, mask)
    if surface.kind == 'plane':
        return (surface if sign > 0 else Plane(surface.point, -surface.normal)), False
    return surface, sign < 0


def _runs(loop, label, across, pinches=()):
    """Split a closed loop of mesh vertices into runs that each border one neighbour,
    breaking also at pinch vertices. A loop bordering a single neighbour is one closed
    run starting at its lowest vertex, so both faces pick the same start."""
    n = len(loop)
    neighbours = [across[(loop[i], loop[(i + 1) % n])] for i in range(n)]
    corners = [i for i in range(n) if neighbours[i] != neighbours[i - 1] or loop[i] in pinches]
    if not corners:
        start = int(np.argmin(loop))
        ordered = [loop[(start + i) % n] for i in range(n)]
        return [(ordered + [ordered[0]], neighbours[0])]
    runs = []
    for k, c in enumerate(corners):
        nxt = corners[(k + 1) % len(corners)]
        length = (nxt - c) % n or n
        runs.append(([loop[(c + i) % n] for i in range(length + 1)], neighbours[c]))
    return runs


def _without_islands(mesh, labels, surfaces, tiny, fit_tol):
    """Labels with each stray piece of a face (not its largest) given to the neighbour it
    borders most, when it is smaller than tiny (mm^2) or lies wholly inside a single
    neighbour whose surface fits its vertices within fit_tol: touching the rest only at a
    vertex, its outline projects onto the edge as nothing, and a sliver of a torus bounded
    by two edges the kernel can't trim."""
    pairs = mesh.adjacent_triangles()
    a, b = labels[pairs[:, 0]], labels[pairs[:, 1]]
    piece = connected_labels(len(labels), pairs[a == b])
    label_of = np.zeros(piece.max() + 1, dtype=labels.dtype)
    label_of[piece] = labels
    area = np.bincount(piece, mesh.triangle_areas())
    order = np.lexsort((area, label_of))
    largest = set(order[np.r_[label_of[order][1:] != label_of[order][:-1], True]].tolist())
    cross = a != b
    length = _shared_edge_lengths(mesh, pairs[cross])
    around = {}
    for p, other, l in zip(np.r_[piece[pairs[cross, 0]], piece[pairs[cross, 1]]].tolist(),
                           np.r_[b[cross], a[cross]].tolist(), np.r_[length, length]):
        around.setdefault(p, Counter())[other] += l
    piece_tris = group_indices(piece, piece.max() + 1)
    for p, others in around.items():
        if p in largest:
            continue
        if area[p] < tiny:
            label_of[p] = others.most_common(1)[0][0]
        elif len(others) == 1:
            other = next(iter(others))
            pts = mesh.vertices[np.unique(mesh.triangles[piece_tris[p]])]
            if surfaces[other].distance(pts).max() <= fit_tol:
                label_of[p] = other
    return label_of[piece]


def _out_and_back(run):
    """Whether a run goes out along mesh edges and back, each edge both ways."""
    return set(Counter(frozenset(e) for e in zip(run[:-1], run[1:])).values()) == {2}


def _loop_size(points):
    return np.linalg.norm(np.diff(np.vstack([points, points[:1]]), axis=0), axis=1).sum()


@dataclass
class _Sections:
    """A plane through each point across the edge (normal along it): projected onto it
    too, a point lands where the edge crosses its own station instead of sliding along
    the edge, which bunches points up and leaves gaps a cubic swings through."""
    points: np.ndarray
    normals: np.ndarray
    kind = 'plane'

    def signed_distance(self, p):
        return np.einsum('ij,ij->i', p - self.points, self.normals)

    def normal_at(self, p):
        return self.normals


def _projected(surfaces, points, max_move, along=None, reach=None):
    """The points projected onto every surface, each within the plane across `along`
    (the edge's direction there) if given. A point the projection would move more than
    max_move, or leave off the surfaces (two that meet almost tangentially but don't
    quite touch there), is projected onto just the exact surfaces instead, then onto
    each surface alone, and failing all that left where it is."""
    exact = [s for s in surfaces if s.kind not in FITTED]
    reach = np.zeros(len(points)) if reach is None else reach
    out = points.copy()
    todo = np.ones(len(points), dtype=bool)
    dropped = np.zeros(len(points), dtype=bool)
    for subset in [surfaces, exact] + [[s] for s in surfaces]:
        if len(subset) < len(surfaces):
            # A point on a removed blend's band lies on neither surface: it can only
            # move onto the edge where they meet, or go.
            dropped |= todo & (reach > 0)
            todo &= reach == 0
        if not subset or not todo.any():
            continue
        p = points[todo]
        if along is not None:
            a = along[todo] / np.maximum(np.linalg.norm(along[todo], axis=1, keepdims=True), 1e-30)
            q = project(subset + [_Sections(p, a)], p, TANGENT)
        else:
            q = project(subset, p, TANGENT)
        off = np.max([np.abs(s.signed_distance(q)) for s in subset], axis=0)
        good = (np.linalg.norm(q - p, axis=1) <= max_move + reach[todo]) & (off <= OFF * max_move)
        index = np.flatnonzero(todo)[good]
        out[index] = q[good]
        todo[index] = False
    return out, dropped


def _samples(points, surfaces, start, end, max_move, reach, most=200):
    """Points on the intersection of two surfaces along a boundary run, start to end.
    Long runs are thinned first, and runs dense already get no points in between.
    Points across a removed blend's band that don't reach the edge are dropped."""
    if len(points) > most:
        keep = np.unique(np.linspace(0, len(points) - 1, most).round().astype(int))
        points, reach = points[keep], reach[keep]
    between = SAMPLES_BETWEEN if len(points) <= most // 4 else 0
    t = np.linspace(0, 1, between + 2)[:-1]
    dense = np.vstack([a + np.outer(t, b - a) for a, b in zip(points[:-1], points[1:])] + [points[-1:]])
    near = np.r_[np.repeat(np.maximum(reach[:-1], reach[1:]), len(t)), reach[-1:]]
    out, failed = _projected(surfaces, dense, max_move, _directions(dense), near)
    out[0], out[-1] = start, end
    failed[0] = failed[-1] = False
    out, near = out[~failed], near[~failed]
    out, near = _forward(out, near)
    if len(out) < 3:
        return out
    even, even_near = _even(out, near)
    # Evened points lie on chords between those: interpolate local reach along chord length.
    out, failed = _projected(surfaces, even, max_move, _directions(even), even_near)
    out[0], out[-1] = start, end
    failed[0] = failed[-1] = False
    return _forward(out[~failed])


def _directions(points):
    """Which way a polyline runs at each point (central differences)."""
    return np.gradient(points, axis=0) if len(points) > 1 else np.ones_like(points)


def _sag(mesh, tris, surface, most=300):
    """How far the face's facets stray from its surface: the largest distance of a
    sample of its triangles' edge midpoints (the export's chord tolerance there)."""
    if not len(tris):
        return 0.0
    tris = tris[np.unique(np.linspace(0, len(tris) - 1, min(len(tris), most)).astype(int))]
    t = mesh.vertices[mesh.triangles[tris]]
    mid = np.concatenate([(t[:, 0] + t[:, 1]) / 2, (t[:, 1] + t[:, 2]) / 2, (t[:, 2] + t[:, 0]) / 2])
    return float(surface.distance(mid).max())


def _forward(points, values=None):
    """The points without those that step backwards or past the points ahead: a boundary
    the export rounded to a grid zigzags along the edge. A closed run looks ahead past
    its end into its start."""
    n = len(points)
    if n <= 6:
        return (points, values) if values is not None else points
    closed = np.array_equal(points[0], points[-1])
    look = min(LOOKAHEAD, max(1, (n - 1) // 4))
    keep = [0]
    for i in range(1, n - 1):
        j = i + look
        ahead = points[j % (n - 1) if closed else min(j, n - 1)] - points[keep[-1]]
        step = (points[i] - points[keep[-1]]) @ ahead
        if 0 < step < ahead @ ahead:
            keep.append(i)
    keep.append(n - 1)
    return (points[keep], values[keep]) if values is not None else points[keep]


def _even(points, values=None):
    """As many points, evenly spaced along the polyline through them: a cubic through
    unevenly spaced points swings far outside them."""
    chord = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    if chord[-1] <= 0:
        return (points.copy(), values.copy()) if values is not None else points.copy()
    at = np.linspace(0, chord[-1], len(points))
    pts = np.stack([np.interp(at, chord, points[:, k]) for k in range(3)], axis=1)
    if values is not None:
        return pts, np.interp(at, chord, values)
    return pts


def _curve(samples, closed, tol, line_tol, max_radius):
    """Line, arc or spline through the samples."""
    if not closed and _off_line(samples, samples[0], samples[-1]) <= line_tol:
        return Line(samples[0], samples[-1])
    arc = _arc(samples, closed, tol, max_radius)
    return arc if arc is not None else _spline(samples)


def _off_line(points, a, b):
    length = np.linalg.norm(b - a)
    if length <= 1e-12:
        return float(np.linalg.norm(points - a, axis=1).max())
    d = (b - a) / length
    return float(np.linalg.norm(points - a - np.outer((points - a) @ d, d), axis=1).max())


def _arc(samples, closed, tol, max_radius):
    """A circular arc through the samples, or None. The arc passes exactly through its
    first and last sample (the edge's vertices): the kernel rejects an edge whose vertex
    lies off the end of its curve."""
    if len(samples) < 3:
        return None
    centre = samples.mean(axis=0)
    _, sing, vt = np.linalg.svd(samples - centre, full_matrices=False)
    normal = vt[2]
    if np.abs((samples - centre) @ normal).max() > tol:
        return None  # not planar
    if closed:
        u, v = vt[0], vt[1]
        xy = np.c_[(samples - centre) @ u, (samples - centre) @ v]
        # Circle through the points: x^2 + y^2 = 2 a x + 2 b y + c.
        sol = np.linalg.lstsq(np.c_[2 * xy, np.ones(len(xy))], (xy ** 2).sum(axis=1), rcond=None)[0]
        c = centre + sol[0] * u + sol[1] * v
        radius = np.linalg.norm(samples[0] - c)  # exactly through the vertex
    else:
        # Circumcircle of the two ends and the middle sample.
        c = _circumcentre(samples[0], samples[len(samples) // 2], samples[-1])
        if c is None:
            return None
        radius = np.linalg.norm(samples[0] - c)
        normal = np.cross(samples[len(samples) // 2] - samples[0], samples[-1] - samples[0])
        n_len = np.linalg.norm(normal)
        if n_len <= 1e-15:
            return None
        normal /= n_len
    if radius <= 1e-12 or radius > max_radius or np.abs(np.linalg.norm(samples - c, axis=1) - radius).max() > tol:
        return None
    # Orient the normal so the samples run counter-clockwise, then measure the sweep.
    r0 = samples[0] - c
    if closed:
        rel = samples - c
        if np.cross(rel[:-1], rel[1:]).sum(axis=0) @ normal < 0:
            normal = -normal
        sweep = 2 * np.pi
    else:
        turn = np.cross(r0, samples[min(1, len(samples) - 1)] - c) @ normal
        if turn < 0:
            normal = -normal
        angles = np.unwrap([np.arctan2(np.cross(r0, p - c) @ normal, r0 @ (p - c)) for p in samples])
        sweep = float(angles[-1] - angles[0])
    # The arc must be about as long as the samples it replaces, or it goes the wrong way.
    length = np.linalg.norm(np.diff(samples, axis=0), axis=1).sum()
    if abs(radius * sweep - length) > 0.05 * length:
        return None
    return Arc(c, normal, samples[0], float(radius), sweep)


def _circumcentre(a, b, c):
    ab, ac = b - a, c - a
    n = np.cross(ab, ac)
    nn = n @ n
    if nn < 1e-24:
        return None
    return a + (np.cross(n, ab) * (ac @ ac) + np.cross(ac, n) * (ab @ ab)) / (2 * nn)


def _spline(points, degree=3):
    """Global cubic interpolation through the points (Piegl & Tiller, algorithm A9.1).
    Points closer than a millionth of the curve's length are merged first: coincident
    parameters make the system singular."""
    chord = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    if chord[-1] <= 0:
        return Line(points[0], points[-1])
    eps = 1e-6 * chord[-1]
    keep = np.r_[True, np.diff(chord) > eps]
    near_end = not keep[-1]
    keep[-1] = True
    if near_end and len(points) >= 3:
        keep[1:-1] &= (chord[-1] - chord[1:-1]) > eps
    points, chord = points[keep], chord[keep]
    if len(points) < 3:
        return Line(points[0], points[-1])
    n = len(points) - 1
    degree = min(degree, n)
    u = chord / chord[-1]
    knots = np.r_[np.zeros(degree + 1),
                  [u[j:j + degree].mean() for j in range(1, n - degree + 1)],
                  np.ones(degree + 1)]
    basis = basis_many(knots, degree, u, n + 1)
    control = np.linalg.lstsq(basis, points, rcond=None)[0]
    # A cubic through unevenly spaced points can swing far outside them; a polyline
    # through the samples (degree 1) is then the safer edge.
    if np.ptp(control, axis=0).max() > 2 * np.ptp(points, axis=0).max():
        return Spline(points, 1, np.r_[0, u, 1])
    return Spline(control, degree, knots)

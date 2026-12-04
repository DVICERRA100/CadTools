"""Exact surfaces from the mesh's own cross-sections.

Machined and printed parts are mostly profiles of lines and arcs pushed along a
direction or turned about an axis, then cut up by later features: a groove filleted top
and bottom, then crossed by the gaps between teeth. A CAD export samples such a profile
exactly wherever the part is square to it: where a later cut crosses an extrusion (a
tooth's end face holds the groove's profile) and in the rings a revolved face is
tessellated in. Fitting lines and arcs to those sections gives the surfaces themselves,
the same on every piece of the feature, however each piece's facets fit on their own (a
sphere on one tooth, a flat chord on the next, rings of cones at the groove's end):

- per main direction of the part, mesh edges in a plane square to it, but not inside a
  face lying in that plane, are chained into sections;
- each section splits into runs that fit a line or an arc: an arc gives a cylinder
  along the direction, a line a plane through it;
- arcs about one centre on several parallel sections are rings of a revolved face: their
  (radius, height) about that axis split into lines and arcs again, an arc giving a
  torus (a sphere on the axis) and a line a cone or cylinder;
- each surface grows from its sections over the triangles whose corners and centre lie
  on it.
  A face those surfaces cover and fit clearly better than its own surface goes to them
  (or just takes the one surface covering it all); a fitted freeform or ruled face gives
  up what they cover; otherwise only the triangles a face's own surface misses move;
- what is still fitted (freeform, ruled) but lies on an exact surface the part has near
  it takes that surface (a lip a pocket cuts in two, found as a plane on one side).
"""

from collections import defaultdict

import numpy as np

from .freeform import EXACT, THINNEST_TUBE
from .primitives import Cone, Cylinder, Plane, Sphere, Torus
from .regions import connected_labels
from .units import scaled_tolerance

MIN_POINTS = 5  # section points a line or arc needs to propose a surface
MIN_RINGS = 3  # parallel arcs about one centre that make a revolved face
MIN_SECTIONS = 3  # sections a surface must show in to take triangles
DIRECTION_SHARE = 0.02  # share of the planar area a direction's faces need to be a main direction
CLEARLY = 10  # a surface takes a triangle its own face fits this many times worse
MIN_TRIANGLES = 4  # smaller pieces stay with their faces
MAX_STEP = np.radians(30)  # furthest apart neighbouring points of an arc lie, seen from its centre
SAG = np.tan(MAX_STEP / 4) / 2  # a chord's sag per unit length, on an arc stepped MAX_STEP


def from_sections(mesh, segmentation):
    # Sections are fitted tightly, so only exact ones propose (a noisy export's sections
    # break into runs too short to); triangles are taken within the faces' own tolerance.
    exact = scaled_tolerance(mesh.diagonal, 1e-5)
    tol = segmentation.fit_tolerance(exact)
    max_radius = 2 * mesh.diagonal
    t = mesh.triangles
    tris_at = _lists(np.c_[t.ravel(), np.repeat(np.arange(len(t)), 3)], len(mesh.vertices))
    proposals = []  # (surface, vertices of the section run that proposed it, its sections)
    for di, d in enumerate(_directions(mesh, segmentation)):
        rings = []
        u, v = _basis(d)
        for chain in _sections(mesh, d, exact):
            if len(chain) < MIN_POINTS:
                continue
            points = mesh.vertices[chain]
            flat = np.c_[points @ u, points @ v]
            for start, end, fit in _runs(flat, exact, max_radius):
                run = chain[start:end]
                if end - start < MIN_POINTS:
                    continue
                h = float(np.mean(points[start:end] @ d))
                section = {(di, round(h / exact))}
                if fit[0] == 'line':
                    direction = fit[2][0] * u + fit[2][1] * v
                    origin = fit[1][0] * u + fit[1][1] * v + h * d
                    proposals.append((Plane(origin, _unit(np.cross(direction, d))), run, section))
                else:
                    centre = fit[1][0] * u + fit[1][1] * v + h * d
                    proposals.append((Cylinder(centre, d, fit[2]), run, section))
                    rings.append((fit[1], fit[2], h, run))
        proposals += _revolved(mesh, d, di, rings, exact, tris_at, max_radius)
    return _onto_exact(mesh, _take(mesh, segmentation, proposals, tol, exact, tris_at), tol)


def _directions(mesh, segmentation):
    """Normals of the planes carrying a fair share of the planar area, each once."""
    area = np.bincount(segmentation.labels, mesh.triangle_areas(), minlength=len(segmentation.surfaces))
    found = defaultdict(float)
    for s, a in zip(segmentation.surfaces, area):
        if s.kind == 'plane':
            found[_signless(s.normal, 6)] += a
    total = sum(found.values())
    return [np.array(n) for n, a in found.items() if a >= DIRECTION_SHARE * total]


def _sections(mesh, d, tol):
    """Chains of mesh vertices along edges that lie in a plane square to d, leaving out
    edges inside a face lying in that plane. Each chain is an index array, in order; a
    loop ends where it starts."""
    t = mesh.triangles
    h = mesh.vertices @ d
    flat = tol / 10  # vertices of one section share their height to well within this
    edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
    third = np.concatenate([t[:, 2], t[:, 0], t[:, 1]])
    level = np.abs(h[edges[:, 0]] - h[edges[:, 1]]) <= flat
    inside = np.abs(h[third] - h[edges[:, 0]]) <= flat
    interior = defaultdict(lambda: True)  # every triangle at the edge lies in its plane
    for (a, b), i in zip(edges[level].tolist(), inside[level].tolist()):
        interior[a, b] &= i
    neighbours = defaultdict(list)
    for (a, b), i in interior.items():
        if not i:
            neighbours[a].append(b)
            neighbours[b].append(a)
    chains, used = [], set()
    # From every end or junction first, so loops are what is left.
    for s in [x for x, n in neighbours.items() if len(n) != 2] + list(neighbours):
        for n in neighbours[s]:
            if frozenset((s, n)) in used:
                continue
            chain = [s, n]
            used.add(frozenset((s, n)))
            while len(neighbours[chain[-1]]) == 2:
                nxt = [x for x in neighbours[chain[-1]] if frozenset((chain[-1], x)) not in used]
                if not nxt:
                    break
                used.add(frozenset((chain[-1], nxt[0])))
                chain.append(nxt[0])
            chains.append(np.array(chain))
    return chains


def _runs(p, tol, max_radius=np.inf):
    """Split an ordered 2D polyline into runs that each fit a line or a circle within
    tol: (start, end, fit) with p[start:end] the run (neighbouring runs share their
    joining point). Each run is grown as far as it fits, by doubling then halving."""
    out, start = [], 0
    while start < len(p) - 1:
        good, step = start + 2, 1
        while good + step <= len(p) and _fit(p[start:good + step], tol, max_radius):
            good, step = good + step, step * 2
        while step > 1:
            step //= 2
            if good + step <= len(p) and _fit(p[start:good + step], tol, max_radius):
                good += step
        out.append((start, good, _fit(p[start:good], tol, max_radius) or _line(p[start:good])))
        start = good - 1
    return out


def _fit(p, tol, max_radius=np.inf):
    """('line', point, direction) or ('arc', centre, radius) through the points within
    tol, the line when both fit; None when neither does. An arc's points step round it
    by MAX_STEP at most, as a tessellated curve's do: the corners of separate faces can
    lie on a circle too (a cylinder chamfered alike at both ends)."""
    line = _line(p)
    if np.abs((p - line[1]) @ np.array([-line[2][1], line[2][0]])).max() <= tol:
        return line
    if len(p) < 3:
        return None
    mean = p.mean(axis=0)
    q = p - mean
    sol = np.linalg.lstsq(np.c_[2 * q, np.ones(len(q))], (q ** 2).sum(axis=1), rcond=None)[0]
    r2 = float(sol[2] + sol[:2] @ sol[:2])
    if r2 <= 0.0:
        return None
    centre, radius = mean + sol[:2], float(np.sqrt(r2))
    if radius > max_radius:
        return None
    angle = np.arctan2(p[:, 1] - centre[1], p[:, 0] - centre[0])
    steps = np.abs(np.angle(np.exp(1j * np.diff(angle))))
    if np.abs(np.linalg.norm(p - centre, axis=1) - radius).max() <= tol and steps.max() <= MAX_STEP:
        return ('arc', centre, radius)
    return None


def _line(p):
    centre = p.mean(axis=0)
    direction = np.linalg.svd(p - centre, full_matrices=False)[2][0]
    return ('line', centre, direction)


def _revolved(mesh, d, di, rings, tol, tris_at, max_radius=np.inf):
    """Surfaces turned about d: arcs on MIN_RINGS or more parallel sections about one
    centre are rings of them (a ring a section loop started halfway along comes as two
    arcs: they are one). Rings sharing a triangle follow each other along the profile;
    the profile, as (radius, height) per ring, splits into lines and arcs."""
    u, v = _basis(d)
    thinnest = scaled_tolerance(mesh.diagonal, THINNEST_TUBE)
    groups = []
    for centre, radius, height, run in rings:
        for g in groups:
            if np.linalg.norm(g[0] - centre) <= tol:
                g[1].setdefault((round(radius / tol), round(height / tol)), [radius, height, []])[2].append(run)
                break
        else:
            groups.append((centre, {(round(radius / tol), round(height / tol)): [radius, height, [run]]}))
    proposals = []
    for centre, found in groups:
        members = [(r, h, np.unique(np.concatenate(runs))) for r, h, runs in found.values()]
        if len({round(h / tol) for _, h, _ in members}) < MIN_RINGS:
            continue
        axis_point = centre[0] * u + centre[1] * v
        verts = np.concatenate([run for _, _, run in members])
        ring = np.repeat(np.arange(len(members)), [len(run) for _, _, run in members])
        order = np.argsort(verts)
        verts, ring = verts[order], ring[order]
        corners = mesh.triangles[np.unique(_of(tris_at, verts))]
        at = np.clip(np.searchsorted(verts, corners), 0, len(verts) - 1)
        which = np.where(verts[at] == corners, ring[at], -1)
        touching = set()
        for a, b in ((0, 1), (1, 2), (0, 2)):
            x, y = which[:, a], which[:, b]
            keep = (x >= 0) & (y >= 0) & (x != y)
            touching.update(zip(np.minimum(x, y)[keep].tolist(), np.maximum(x, y)[keep].tolist()))
        profile = connected_labels(len(members), touching)
        points = np.array([[r, h] for r, h, _ in members])
        for p in np.unique(profile):
            order = _along(set(np.flatnonzero(profile == p).tolist()), touching, points)
            if len(order) < MIN_RINGS:
                continue
            for start, end, fit in _runs(points[order], tol, max_radius):
                surface = _turned(fit, axis_point, d, tol, thinnest)
                # Any two points make a line and any three an arc: evidence needs one more.
                if end - start >= (4 if fit[0] == 'arc' else 3) and surface is not None:
                    proposals.append((surface, np.concatenate([members[i][2] for i in order[start:end]]),
                                      {(di, round(members[i][1] / tol)) for i in order[start:end]}))
    return proposals


def _along(rings, touching, points):
    """The rings in profile order: a path through the touching pairs, from one end. A
    profile closing on itself (a bored part: its end faces join the outside to the bore)
    is opened at its longest step, the flat across an end face."""
    pairs = [(a, b) for a, b in touching if a in rings and b in rings]
    nbr = defaultdict(list)
    for a, b in pairs:
        nbr[a].append(b)
        nbr[b].append(a)
    ends = [i for i in rings if len(nbr[i]) <= 1]
    if not ends:
        a, b = max(pairs, key=lambda ab: np.linalg.norm(points[ab[0]] - points[ab[1]]))
        nbr[a].remove(b)
        nbr[b].remove(a)
        ends = [a]
    order, placed = [ends[0]], {ends[0]}
    while True:
        nxt = [x for x in nbr[order[-1]] if x not in placed]
        if len(nxt) != 1:
            return order
        order.append(nxt[0])
        placed.add(nxt[0])


def _turned(fit, axis_point, d, tol, thinnest=0.0):
    """The surface a profile line or arc (in radius, height about the axis) sweeps."""
    if fit[0] == 'arc':
        (rc, hc), r = fit[1], fit[2]
        centre = axis_point + hc * d
        if abs(rc) <= tol:
            return Sphere(centre, r)
        if not rc > r >= thinnest:
            return None
        return Torus(centre, d, float(rc), r)
    point, direction = fit[1], fit[2]
    if abs(direction[1]) <= 1e-9:
        return None  # a flat ring lies in a face square to the axis: no ring sections
    if abs(direction[0]) <= 1e-9:
        return Cylinder(axis_point, d, float(point[0]))
    slope = direction[0] / direction[1]  # radius per unit height
    apex = axis_point + (point[1] - point[0] / slope) * d
    return Cone(apex, d if slope > 0 else -d, float(np.arctan(abs(slope))))


def _take(mesh, segmentation, proposals, tol, exact, tris_at):
    """Hand the faces' triangles to the proposed surfaces (sections proposing the same one
    pooled), each grown from its sections over the triangles lying on it (corners and centre).
    Mesh noise alone moves nothing: on an exact face both fits are next to nothing.

    - a fitted (freeform, ruled) face gives up every triangle a surface takes;
    - an exact face whose triangles the surfaces take all of, and fit clearly better
      (its worst triangle against theirs), goes to them: it takes the surface if one
      takes it all, else it dissolves (a cone fitted across a torus and the cylinder it
      runs into, a sphere across a groove's cove and its rounded edge);
    - otherwise only the triangles its own surface misses move.

    Clearly better: CLEARLY times closer, its own fit off by more than `exact`. A
    triangle several surfaces take goes to the closest; of those fitting equally, to the
    one taking most, so near-duplicate proposals don't shred a face."""
    labels, surfaces = segmentation.labels.copy(), list(segmentation.surfaces)
    t, v = mesh.triangles, mesh.vertices
    pairs = mesh.adjacent_triangles()
    nbr = _lists(np.vstack([pairs, pairs[:, ::-1]]), len(t))

    pooled = {}
    for surface, run, sections in proposals:
        entry = pooled.setdefault(_key(surface, tol), (surface, [], set()))
        entry[1].append(run)
        entry[2].update(sections)
    # A profile seen in a single cut or two (a shallow engraving's top and floor) is too
    # little to go on; a groove's shows on every tooth, a turned face's in every ring.
    pooled = [(surface, runs) for surface, runs, sections in pooled.values() if len(sections) >= MIN_SECTIONS]
    chosen = np.full(len(t), -1)  # per triangle: the surface taking it
    dist = np.full(len(t), np.inf)
    rank = np.full((len(t), 2), np.inf)  # (distance in `exact` steps, minus the surface's size)
    seen = np.full(len(t), -1)
    for k, (surface, runs) in enumerate(pooled):
        on, near = [np.zeros(0, int)], [np.zeros(0)]
        todo = np.unique(_of(tris_at, np.unique(np.concatenate(runs))))
        while len(todo):
            seen[todo] = k
            d = _off(mesh, surface, todo)
            on.append(todo[d <= tol])
            near.append(d[d <= tol])
            todo = np.unique(_of(nbr, on[-1]))
            todo = todo[seen[todo] != k]
        on, near = np.concatenate(on), np.concatenate(near)
        r = np.c_[np.round(near / exact), np.full(len(on), -len(on))]
        better = (r[:, 0] < rank[on, 0]) | ((r[:, 0] == rank[on, 0]) & (r[:, 1] < rank[on, 1]))
        chosen[on[better]], dist[on[better]], rank[on[better]] = k, near[better], r[better]

    def clearly(d, own):
        return own > tol or (own > exact and d < own / CLEARLY)

    moved = np.full(len(t), -1)
    covered = chosen >= 0
    by_face = np.argsort(labels, kind='stable')
    bounds = np.searchsorted(labels[by_face], np.arange(len(surfaces) + 1))
    for f in np.unique(labels[covered]):
        tris = by_face[bounds[f]:bounds[f + 1]]
        if surfaces[f].kind not in EXACT:
            moved[tris] = chosen[tris]
            continue
        own = _off(mesh, surfaces[f], tris)
        if covered[tris].all() and clearly(dist[tris].max(), own.max()):
            taken = np.unique(chosen[tris])
            if len(taken) == 1:
                surfaces[f] = pooled[taken[0]][0]
            else:
                moved[tris] = chosen[tris]
            continue
        missed = tris[(own > tol) & covered[tris]]
        moved[missed] = chosen[missed]
    return _moved(mesh, segmentation.with_faces(labels, surfaces),
                  moved, [surface for surface, _ in pooled], pairs)


def _onto_exact(mesh, segmentation, tol):
    """A fitted (freeform, ruled) face's triangles lying on an exact surface the part
    already has near it go to that surface: a lip a pocket cuts in two can be a plane on
    one side and, lumped with the corner it ends in, a fitted patch on the other."""
    labels, surfaces = segmentation.labels, segmentation.surfaces
    t, v = mesh.triangles, mesh.vertices
    by_face = np.argsort(labels, kind='stable')
    bounds = np.searchsorted(labels[by_face], np.arange(len(surfaces) + 1))
    tris = [by_face[bounds[f]:bounds[f + 1]] for f in range(len(surfaces))]
    box = np.array([[v[t[x]].reshape(-1, 3).min(axis=0), v[t[x]].reshape(-1, 3).max(axis=0)] if len(x) else np.full((2, 3), np.nan)
                    for x in tris])
    moved, best = np.full(len(t), -1), np.full(len(t), np.inf)
    for f in range(len(surfaces)):
        if surfaces[f].kind in EXACT or not len(tris[f]):
            continue
        reach = np.linalg.norm(box[f, 1] - box[f, 0])  # near: within its own size
        near = np.all((box[:, 0] <= box[f, 1] + reach) & (box[:, 1] >= box[f, 0] - reach), axis=1)
        for g in np.flatnonzero(near):
            if surfaces[g].kind in EXACT:
                d = _off(mesh, surfaces[g], tris[f])
                take = (d <= tol) & (d < best[tris[f]])
                moved[tris[f][take]], best[tris[f][take]] = g, d[take]
    return _moved(mesh, segmentation, moved, surfaces)


def _moved(mesh, segmentation, moved, targets, pairs=None):
    """The segmentation with each triangle moved to targets[moved] (-1: stays), each
    target's triangles a face per edge-connected piece; scraps stay where they were."""
    labels, surfaces = segmentation.labels.copy(), list(segmentation.surfaces)
    tris = np.flatnonzero(moved >= 0)
    if len(tris):
        pairs = mesh.adjacent_triangles() if pairs is None else pairs
        index = np.full(len(mesh.triangles), -1)
        index[tris] = np.arange(len(tris))
        a, b = pairs.T
        same = (moved[a] >= 0) & (moved[a] == moved[b])
        piece = connected_labels(len(tris), zip(index[a[same]].tolist(), index[b[same]].tolist()))
        by_piece = np.argsort(piece, kind='stable')
        ends = np.searchsorted(piece[by_piece], np.arange(piece.max() + 2))
        for p in range(piece.max() + 1):
            mine = tris[by_piece[ends[p]:ends[p + 1]]]
            if len(mine) >= MIN_TRIANGLES:
                labels[mine] = len(surfaces)
                surfaces.append(targets[moved[mine[0]]])
    used, labels = np.unique(labels, return_inverse=True)
    return segmentation.with_faces(labels, [surfaces[u] for u in used])


def _off(mesh, surface, tris):
    """How far each triangle strays from the surface: its furthest corner, or its centre
    beyond its chord sag (a facet spanning a whole fillet has its corners on the cylinder
    beside it, its middle well inside)."""
    p = mesh.vertices[mesh.triangles[tris]]
    corners = surface.distance(p.reshape(-1, 3)).reshape(-1, 3).max(axis=1)
    across = np.linalg.norm(p - p[:, [1, 2, 0]], axis=2).min(axis=1)
    return np.maximum(corners, surface.distance(p.mean(axis=1)) - SAG * across)


def _key(s, tol):
    """The same surface proposed by several sections gives the same key."""
    def unit(a):
        return _signless(a, 4)

    def length(x):
        return int(round(float(x) / tol))

    def foot(p, a):  # the axis line's point nearest the origin
        return tuple(length(c) for c in p - (p @ a) * a)

    if s.kind == 'plane':
        n = np.array(unit(s.normal))
        return 'plane', tuple(n), length(s.point @ n)
    if s.kind == 'cylinder':
        a = np.array(unit(s.axis))
        return 'cylinder', tuple(a), foot(s.point, a), length(s.radius)
    if s.kind == 'cone':
        return 'cone', tuple(np.round(s.axis, 4)), tuple(length(c) for c in s.apex), round(s.half_angle, 4)
    if s.kind == 'sphere':
        return 'sphere', tuple(length(c) for c in s.center), length(s.radius)
    return 'torus', unit(s.axis), tuple(length(c) for c in s.center), length(s.major_radius), length(s.minor_radius)


def _basis(d):
    u = _unit(np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0]))
    return u, np.cross(d, u)


def _unit(x):
    x = np.asarray(x, dtype=float)
    length = np.linalg.norm(x)
    return np.divide(x, length, out=np.zeros_like(x), where=length > 0)


def _signless(a, decimals):
    """A direction rounded, with the sign of its first non-zero component made positive
    (after rounding: a 45° normal's two equal components mustn't let noise choose)."""
    n = np.round(np.asarray(a, float), decimals) + 0.0
    nz = np.flatnonzero(n)
    if len(nz) == 0:
        return tuple(n)
    return tuple(n * np.sign(n[nz[0]]))


def _lists(pairs, n):
    """For each of n items, the items paired with it ((a, b) lists b under a): (starts,
    flat) with item i's list flat[starts[i]:starts[i + 1]]."""
    order = np.argsort(pairs[:, 0], kind='stable')
    return np.searchsorted(pairs[order, 0], np.arange(n + 1)), pairs[order, 1]


def _of(lists, items):
    """Everything listed under the items, one after another."""
    starts, flat = lists
    s, n = starts[items], starts[items + 1] - starts[items]
    return flat[np.repeat(s - np.cumsum(n) + n, n) + np.arange(n.sum())]

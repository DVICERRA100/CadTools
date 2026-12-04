"""Rails: the boundaries of a part's faces, found as chains of mesh edges in one plane.

A CAD exporter tessellates each face on its own, so a face's boundary curves are chains
of mesh edges. Most of a machined or printed part's boundaries lie in planes square to a
few directions (a wall's top edge, the two edges of a fillet along it), so per direction
the edges lying in one such plane, chained, are its rails.

Exporters round some coordinates to 0.01 mm. Edge by edge, a tolerance that allows for
that lets a chain creep up a slope; so edges are grouped by the plane they lie in: a
connected group of nearly level edges takes the height most of its vertices share, and
keeps the edges within the rounding of it (what it drops starts groups of its own). A
rail meets other edges of its plane where faces end on it; it carries on through such a
junction along its smoothest continuation.

The exporter steps across a curved face with a fixed chord sag, so inside one face the
rails come evenly spaced, and where the radius changes (a fillet's edge) the spacing
jumps. Neighbouring smooth rails across which the surface curves alike are one run: one
face, its surface fitted to the strips between them (from_rails).
"""

from collections import defaultdict

import numpy as np

from .freeform import EXACT, fit_freeform
from .primitives import _PARAMS, fit_curved, fit_torus, refine
from .profiles import _directions, _key, _moved, _off
from .regions import connected_labels
from .units import scaled_tolerance

ROUNDED = 0.006  # mm: exporters round some coordinates to 0.01 mm; a vertex this near a plane lies in it
MAX_TURN = np.radians(60)  # a rail turns at most this much through a junction
BACK = np.radians(135)  # nor this much anywhere: it would be doubling back over a level crest
CORNER = np.radians(30)  # a run's rails are smooth: they are cut where they turn more
CREASE = np.radians(20)  # a rail the facets fold across more than this is a sharp edge
MIN_LENGTH = 1.0  # mm: shorter pieces of rail say little
FLAT = 1 / 60.0  # per mm: a surface curving less is flat here
AGREE = 0.25  # neighbouring rails of one run curve alike within this share
NARROW = 0.6  # a strip between neighbouring rails of a run spans at most this many radians
MIN_RAILS = 4  # rails a run needs
CORE = 0.1  # a run's core curves like its median within this share
HOLD = 0.5  # share of a run's area its surface must hold
MATCH = 0.02  # share a fitted radius may differ from the run's section radius
ON = 2 * ROUNDED  # mm: rail vertices are exact, but for the rounding


def rails(mesh, d, near=ROUNDED):
    """Chains of vertex indices along edges lying in planes square to d (unit), leaving
    out edges inside a face lying in such a plane. Each chain is an index array in order;
    a loop ends where it starts."""
    t = mesh.triangles
    h = mesh.vertices @ d
    edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
    third = np.concatenate([t[:, 2], t[:, 0], t[:, 1]])
    edges, inverse = np.unique(edges, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    height = _levels(mesh.vertices, h, edges, near)
    known = ~np.isnan(height)
    # An edge inside a face lying in its plane has that face's triangles on both sides.
    beside = np.ones(len(edges), bool)
    np.logical_and.at(beside, inverse, np.abs(h[third] - np.nan_to_num(height[inverse])) <= near)
    keep = np.flatnonzero(known & ~beside)
    return _chains(mesh.vertices, d, edges[keep], height[keep])


def _levels(points, h, edges, near):
    """Per edge, the height of the plane it lies in (nan: none). Each connected group of
    nearly level edges takes the height holding most of its edge length within near; the
    edges with a vertex further than near from it are grouped again among themselves."""
    height = np.full(len(edges), np.nan)
    length = np.linalg.norm(points[edges[:, 0]] - points[edges[:, 1]], axis=1)
    span = np.ptp(h) + 4 * near + 1  # keeps groups apart on one line of keys
    todo = np.flatnonzero(np.abs(h[edges[:, 0]] - h[edges[:, 1]]) <= 2 * near)
    while len(todo):
        e = edges[todo]
        vertices, local = np.unique(e, return_inverse=True)
        group = connected_labels(len(vertices), local.reshape(-1, 2).tolist())[local.reshape(-1, 2)[:, 0]]
        mid = h[e].mean(axis=1)
        key = group * span + mid
        order = np.argsort(key)
        weight = np.r_[0, np.cumsum(length[todo][order])]
        held = (weight[np.searchsorted(key[order], key + near, 'right')]
                - weight[np.searchsorted(key[order], key - near, 'left')])
        best = np.lexsort((-held, group))
        first = best[np.r_[True, np.diff(group[best]) != 0]]
        level = np.empty(group.max() + 1)
        level[group[first]] = mid[first]
        on = np.all(np.abs(h[e] - level[group][:, None]) <= near, axis=1)
        on[first] = True
        if not on.any():
            break
        height[todo[on]] = level[group][on]
        todo = todo[~on]
    return height


def _chains(points, d, edges, height):
    """Chain the edges, each level on its own. Through a vertex with two edges a chain
    carries on unless it doubles back; where more meet, the straightest pairs (turning up
    to MAX_TURN) carry on and the rest end there."""
    out = defaultdict(list)  # (vertex, level) -> neighbours
    level = np.unique(height, return_inverse=True)[1].reshape(-1)
    for (a, b), k in zip(edges.tolist(), level.tolist()):
        out[a, k].append(b)
        out[b, k].append(a)
    flat = points - np.outer(points @ d, d)
    link = {}  # (vertex, level, arriving from) -> leaving to
    for (v, k), nbrs in out.items():
        e = flat[nbrs] - flat[v]
        e /= np.maximum(np.linalg.norm(e, axis=1, keepdims=True), 1e-12)
        turn = np.arccos(np.clip(-(e @ e.T), -1, 1))
        most = BACK if len(nbrs) == 2 else MAX_TURN
        free = set(range(len(nbrs)))
        for i, j in sorted(((i, j) for i in range(len(nbrs)) for j in range(i + 1, len(nbrs))),
                           key=lambda ij: turn[ij]):
            if turn[i, j] <= most and i in free and j in free:
                link[v, k, nbrs[i]], link[v, k, nbrs[j]] = nbrs[j], nbrs[i]
                free -= {i, j}
    chains, used = [], set()
    starts = [(v, k, n) for (v, k), nbrs in out.items() for n in nbrs if (v, k, n) not in link]
    loops = [(v, k, n) for (v, k), nbrs in out.items() for n in nbrs]
    for v, k, n in starts + loops:  # from every end first, so loops are what is left
        if (min(v, n), max(v, n), k) in used:
            continue
        chain = [v, n]
        used.add((min(v, n), max(v, n), k))
        while (chain[-1], k, chain[-2]) in link:
            nxt = link[chain[-1], k, chain[-2]]
            edge = (min(chain[-1], nxt), max(chain[-1], nxt), k)
            if edge in used:
                break
            used.add(edge)
            chain.append(nxt)
        chains.append(np.array(chain))
    return chains


def from_rails(mesh, segmentation):
    """A run of rails is sorted out by its surfaces. Each piece of the
    run a face holds proposes the standard surface fitted to it, if that curves across
    the rails as their sections do; polished on all the run's triangles lying on it, each
    surface takes those (the ones holding most first), and the faces it fits whole. Runs
    on one surface share a face. A run standard surfaces take less than half of, whose
    section radius changes steadily along it, is lofted: a B-spline surface through its rails."""
    tol = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 5e-5))
    t, areas = mesh.triangles, mesh.triangle_areas()
    labels = segmentation.labels
    by_face = np.argsort(labels, kind='stable')
    bounds = np.searchsorted(labels[by_face], np.arange(len(segmentation.surfaces) + 1))
    moved, targets, keys = np.full(len(t), -1), [], {}
    near = max(ON, segmentation.fit_tolerance(0.0))
    for tris, core, chains in _runs(mesh, _all_directions(mesh, segmentation)):
        profile = _section_radius(mesh.vertices, chains)
        found = []  # (surface, triangles of the run on it)
        for seed in [tris[labels[tris] == f] for f in np.unique(labels[tris])] + [core]:
            surface = _primitive(mesh, tris, seed, profile, near)
            if surface is not None:
                found.append((surface, tris[_off(mesh, surface, tris) <= near]))
        covered = np.unique(np.concatenate([on for _, on in found])) if found else np.zeros(0, int)
        if areas[covered].sum() < HOLD * areas[tris].sum():
            surface = _loft(mesh, tris, chains, near)
            if surface is not None:
                found = [(surface, tris)]
        free = np.ones(len(t), bool)
        for surface, on in sorted(found, key=lambda so: -areas[so[1]].sum()):
            on = on[free[on]]
            faces = np.unique(labels[on])
            if len(on) < MIN_RAILS or len(faces) < 2 and _off(mesh, segmentation.surfaces[faces[0]], on).max() <= near:
                continue  # a piece of a face that fits it: nothing to sort out
            free[on] = False
            target = keys.setdefault(_key(surface, tol), len(targets)) if surface.kind in EXACT else len(targets)
            if target == len(targets):
                targets.append(surface)
            moved[on] = target
            for f in faces:
                whole = by_face[bounds[f]:bounds[f + 1]]
                if _off(mesh, surface, whole).max() <= near:
                    moved[whole] = target
    return _moved(mesh, segmentation, moved, targets)


def _primitive(mesh, tris, seed, profile, near):
    """The standard surface fitted to the seed and polished on all the run's triangles
    lying on it (their corners are on rails: on the face but for the rounding), if it
    curves across the rails as their sections do."""
    surface = _fit(mesh, seed, near)
    if surface is None or surface.kind not in _PARAMS:
        return None
    for _ in range(3):
        on = tris[_off(mesh, surface, tris) <= near]
        if len(on) < MIN_RAILS:
            break
        surface = refine(surface, mesh.vertices[np.unique(mesh.triangles[on])])
    across = {'cylinder': 'radius', 'torus': 'minor_radius'}.get(surface.kind)
    if across and not abs(getattr(surface, across) / profile - 1) <= MATCH:
        return None
    return surface


def _loft(mesh, tris, chains, near):
    """A B-spline surface through the run's rails holding all of its triangles, where the
    run's section radius changes steadily along it (a blend of varying size)."""
    radii = [_section_radius(mesh.vertices, chains, f) for f in (0.2, 0.5, 0.8)]
    if not np.isfinite(radii).all() or abs(radii[2] / radii[0] - 1) <= MATCH or np.sign(radii[1] - radii[0]) != np.sign(radii[2] - radii[1]):
        return None
    tris = tris[mesh.triangle_areas()[tris] > 0]
    points = mesh.vertices[np.unique(np.concatenate(chains))]
    surface = fit_freeform(points, mesh.triangle_normals()[tris], mesh.vertices[mesh.triangles[tris]].mean(axis=1),
                           mesh.triangle_areas()[tris], near)
    if surface is None or _off(mesh, surface, tris).max() > near:
        return None
    return surface


def _fit(mesh, tris, tol):
    areas = mesh.triangle_areas()
    tris = tris[areas[tris] > 0]  # a sliver's normal is noise
    if len(tris) < MIN_RAILS:
        return None
    points = mesh.vertices[np.unique(mesh.triangles[tris])]
    centres = mesh.vertices[mesh.triangles[tris]].mean(axis=1)
    normals = mesh.triangle_normals()[tris]
    surface = fit_curved(points, normals, centres, areas[tris], tol)
    if surface is None:  # a fillet turning a corner
        tori = [refine(x, points) for x in fit_torus(points, normals, centres, areas[tris])[:1]]
        if tori and tori[0].distance(points).max() <= tol:
            surface = tori[0]
    return surface


def _section_radius(points, chains, fraction=0.5):
    """The radius of the circle through the run's rails where a plane square to its longest
    rail cuts them, that fraction along it (inf: fewer than three crossings)."""
    ref = max(chains, key=lambda c: np.linalg.norm(np.diff(points[c], axis=0), axis=1).sum())
    steps = np.linalg.norm(np.diff(points[ref], axis=0), axis=1)
    if steps.sum() <= 1e-12:
        return np.inf
    i = min(np.searchsorted(np.cumsum(steps), fraction * steps.sum()), len(steps) - 1)
    tangent = (points[ref[i + 1]] - points[ref[i]]) / max(steps[i], 1e-12)
    at = points[ref[i]] + (fraction * steps.sum() - steps[:i].sum()) * tangent
    found = []
    for c in chains:
        side = (points[c] - at) @ tangent
        k = np.flatnonzero(side[:-1] * side[1:] <= 0)
        if len(k):
            p = [points[c[j]] + (points[c[j + 1]] - points[c[j]]) * (side[j] / (side[j] - side[j + 1]))
                 if side[j] != side[j + 1] else points[c[j]] for j in k]
            found.append(min(p, key=lambda x: np.linalg.norm(x - at)))
    found = np.unique(np.round(found, 9), axis=0)
    if len(found) < 3:
        return np.inf
    u = np.cross(tangent, [1.0, 0, 0] if abs(tangent[0]) < 0.9 else [0, 1.0, 0])
    u /= np.linalg.norm(u)
    flat = np.c_[(found - at) @ u, (found - at) @ np.cross(tangent, u)]
    mean = flat.mean(axis=0)
    q = flat - mean
    sol = np.linalg.lstsq(np.c_[2 * q, np.ones(len(q))], (q ** 2).sum(axis=1), rcond=None)[0]
    r2 = float(sol[2] + sol[:2] @ sol[:2])
    if r2 <= 0.0:
        return np.inf
    return float(np.sqrt(r2))


def _all_directions(mesh, segmentation):
    """The part's axes and the normals of its main planes, each once."""
    found = list(np.eye(3))
    for d in _directions(mesh, segmentation):
        if np.abs(np.array(found) @ d).max() < np.cos(np.radians(1)):
            found.append(d)
    return found


def _runs(mesh, directions):
    """Per run, its triangles, its core and its rails: the strips between neighbouring smooth rails
    across which the surface curves alike (curvature: the fold across a rail over the
    strip width), and of those, the ones curving like most of the run (a run can creep
    from one radius to the next through the rails where they meet)."""
    v, t = mesh.vertices, mesh.triangles
    n = mesh.triangle_normals()
    # Per mesh edge between two triangles: its triangles, their third corners, fold, width.
    edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
    key = edges[:, 0] * len(v) + edges[:, 1]
    tri, third = np.tile(np.arange(len(t)), 3), np.concatenate([t[:, 2], t[:, 0], t[:, 1]])
    order = np.argsort(key, kind='stable')
    key, tri, third, edges = key[order], tri[order], third[order], edges[order]
    two = np.flatnonzero(key[:-1] == key[1:])
    if len(two) == 0:
        return []
    key, tri, third, edges = key[two], np.c_[tri[two], tri[two + 1]], np.c_[third[two], third[two + 1]], edges[two]
    along = v[edges[:, 1]] - v[edges[:, 0]]
    length = np.linalg.norm(along, axis=1)
    along /= np.maximum(length, 1e-12)[:, None]
    width = np.linalg.norm(np.cross(v[third] - v[edges[:, 0]][:, None], along[:, None]), axis=2).mean(axis=1)
    fold = np.arccos(np.clip((n[tri[:, 0]] * n[tri[:, 1]]).sum(axis=1), -1, 1))

    pieces = []  # (edge indices, curvature, width, vertex chain)
    for d in directions:
        for chain in rails(mesh, d):
            p = v[chain]
            step = np.diff(p, axis=0)
            if np.linalg.norm(step, axis=1).sum() < MIN_LENGTH:
                continue
            step /= np.maximum(np.linalg.norm(step, axis=1, keepdims=True), 1e-12)
            cuts = np.flatnonzero((step[:-1] * step[1:]).sum(axis=1) < np.cos(CORNER)) + 1
            for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(chain) - 1]):
                k = np.minimum(chain[a:b], chain[a + 1:b + 1]) * len(v) + np.maximum(chain[a:b], chain[a + 1:b + 1])
                at = np.clip(np.searchsorted(key, k), 0, len(key) - 1)
                e = at[key[at] == k]
                w = length[e]
                if w.sum() < MIN_LENGTH or np.average(fold[e], weights=w) > CREASE:
                    continue
                pieces.append((e, np.average(fold[e] / np.maximum(width[e], 1e-12), weights=w),
                               np.average(width[e], weights=w), chain[a:b + 1]))
    if not pieces:
        return []
    # Strips: a triangle along one piece's edge whose third corner lies on another piece.
    piece_v = np.concatenate([edges[e].ravel() for e, _, _, _ in pieces])
    piece_of_v = np.repeat(np.arange(len(pieces)), [2 * len(e) for e, _, _, _ in pieces])
    pairs = np.unique(np.c_[piece_v, piece_of_v], axis=0)
    own = np.repeat(np.arange(len(pieces)), [2 * len(e) for e, _, _, _ in pieces])
    e_all = np.concatenate([e for e, _, _, _ in pieces])
    corner, strip_tri = third[e_all].ravel(), tri[e_all].ravel()
    lo = np.searchsorted(pairs[:, 0], corner, 'left')
    hi = np.searchsorted(pairs[:, 0], corner, 'right')
    count = hi - lo
    idx = np.repeat(lo - np.cumsum(count) + count, count) + np.arange(count.sum())
    a, b, strips = np.repeat(own, count), pairs[idx, 1], np.repeat(strip_tri, count)
    keep = a != b
    a, b, strips = a[keep], b[keep], strips[keep]
    curve = np.array([c for _, c, _, _ in pieces])
    wide = np.array([w for _, _, w, _ in pieces])
    lo_k, hi_k = np.minimum(curve[a], curve[b]), np.maximum(curve[a], curve[b])
    linked = (lo_k > FLAT) & (hi_k <= lo_k * (1 + AGREE)) & ((wide[a] + wide[b]) / 2 * hi_k < NARROW)
    run = connected_labels(len(pieces), np.c_[a[linked], b[linked]].tolist())
    size = np.bincount(run)
    out = []
    order = np.argsort(run[a[linked]], kind='stable')
    grouped = run[a[linked]][order]
    tris = strips[linked][order]
    bend = np.sqrt(curve[a] * curve[b])[linked][order]
    bounds = np.searchsorted(grouped, np.arange(run.max() + 2))
    for r in np.flatnonzero(size >= MIN_RAILS):
        mine, k = tris[bounds[r]:bounds[r + 1]], bend[bounds[r]:bounds[r + 1]]
        if len(mine):
            core = mine[np.abs(k / np.median(k) - 1) <= CORE]
            chains = [pieces[i][3] for i in np.flatnonzero(run == r)]
            out.append((np.unique(mine), np.unique(core), chains))
    return out

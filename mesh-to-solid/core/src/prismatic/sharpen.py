"""The sharp part under a segmentation's fillets and chamfers.

Fusion rebuilds the fillets and chamfers as features on sharp edges, with sizes the user
can edit, so the solid is built without them. Each blend's band goes to the faces it
joins (its piece's sides), whose surfaces are extended until they meet; build_topology
then finds the sharp edges and corners where they intersect.

- Each band triangle goes to the side whose surface is nearest. A side that is itself a
  blend being removed (a chamfer along a profile fillet) stands for that blend's own
  sides. Where the band touches a third face (an end face, a hole through a chamfer, a
  chamfer turning a corner), a triangle only goes to a side that meets the faces staying
  at each of its corners in one point there.
- A part of a side cut off from the rest of it goes to the face it borders most.
- reach: every band vertex may lie up to the piece's setback (rail to sharp edge) from
  where it belongs; build_topology lets it move that far.

sharp_topology() keeps a blend as faces of its own wherever its sharp edges and corners
don't come out sound (a side that only exists under the blend, faces that don't meet in
one point), together with the blends it rides on.
"""

import numpy as np

from .check import ON, check
from .primitives import project
from .regions import connected_labels
from .segment import Segmentation
from .topology import CORNER, FITTED, TANGENT, build_topology

NEAR = 0.05  # mm: a problem this close to one the unsharpened topology has, and at most this much bigger, isn't new


def sharp_topology(mesh, segmentation, blends, kept=()):
    """(topology of the sharp part, indices of the blends kept as faces: those in `kept`
    and those that had to be). Its faces' labels are those of `segmentation`."""
    kept, before = set(kept), None
    while True:
        sharp, kept, face_of = sharpen(mesh, segmentation, blends, kept)
        topo = build_topology(mesh, sharp)
        problems = _spots(check(topo), topo, face_of)
        if problems and before is None:
            base = build_topology(mesh, segmentation)
            before = _spots(check(base), base, np.arange(len(segmentation.surfaces)))
        problems = [s for s in problems if _new(s, before)]
        # A corner off its faces drags the edges ending there along: corners first.
        corners = [s for s in problems if s[0]]
        blame = _blame(mesh, segmentation, blends, kept, [(faces, p) for _, _, faces, p, _ in corners or problems])
        if not blame:
            for face in topo.faces:
                face.label = int(face_of[face.label])  # as in `segmentation`
            return topo, kept
        kept |= blame


def sharpen(mesh, segmentation, blends, kept=()):
    """(the sharp segmentation, the blends kept, each sharp face's label in
    `segmentation`)."""
    labels, surfaces = segmentation.labels, segmentation.surfaces
    kept = _closure(blends, set(kept))
    final = _resolve(_pieces(blends, kept))
    # Fitted surfaces end at their patch: they can't be extended to an edge. Nor tori, in
    # practice: the kernel trims a torus stretched under a blend (itself mostly a fillet)
    # to the wrong side of its outline.
    stuck = {k for f, (k, faces, _) in final.items() if not faces or any(surfaces[g].kind in FITTED + ('torus',) for g in faces)}
    if stuck:
        return sharpen(mesh, segmentation, blends, kept | stuck)

    out = labels.copy()
    band = np.isin(labels, list(final))
    reach = np.zeros(len(mesh.vertices)) if segmentation.reach is None else segmentation.reach.copy()
    centres = mesh.vertices[mesh.triangles].mean(axis=1)
    # A kept blend's walled-in patches fit nothing: each triangle goes to its nearest piece.
    for k in kept:
        pieces = [p['face'] for p in blends[k]['pieces']]
        tris = np.flatnonzero(np.isin(labels, blends[k]['patches']))
        if len(tris) and pieces:
            near = np.stack([surfaces[g].distance(centres[tris]) for g in pieces], axis=1)
            out[tris] = np.asarray(pieces)[near.argmin(axis=1)]
    around = {}
    for t, row in enumerate(mesh.triangles.tolist()):
        for v in row:
            around.setdefault(v, set()).add(int(labels[t]))
    for f, (_, faces, setback) in final.items():
        faces = sorted(faces)
        tris = np.flatnonzero(labels == f)
        nearest = np.stack([surfaces[g].distance(centres[tris]) for g in faces], axis=1)
        d = nearest.copy()
        sound = {}
        for i, t in enumerate(tris):
            for v in mesh.triangles[t]:
                stay = around[v] - set(final)
                if stay - set(faces):
                    for k, g in enumerate(faces):
                        if (v, g) not in sound:
                            sound[v, g] = _meet([surfaces[c] for c in stay | {g}], mesh.vertices[v], CORNER * setback)
                        if not sound[v, g]:
                            d[i, k] = np.inf
        lost = np.isinf(d).all(axis=1)
        d[lost] = nearest[lost]  # no side makes a sound corner there: the nearest, then
        out[tris] = np.asarray(faces)[d.argmin(axis=1)]
        np.maximum.at(reach, mesh.triangles[tris].ravel(), setback)
    _reconnect(mesh, out, band)
    used, out = np.unique(out, return_inverse=True)
    return Segmentation(out, [surfaces[u] for u in used], segmentation.noise, reach, segmentation.left_sharp), kept, used


def sharp_edges(mesh, segmentation, blends):
    """For each blend, per piece, points on the edge Fusion puts the feature on: where its
    two sides meet, as they are when it is applied (blends it comes after are there)."""
    labels, surfaces = segmentation.labels, segmentation.surfaces
    out = []
    for b in blends:
        edges = []
        for p in b['pieces']:
            mine = np.unique(mesh.triangles[labels == p['face']])
            rails = [np.intersect1d(mine, mesh.triangles[np.isin(labels, side)]) for side in p['sides']]
            points = mesh.vertices[np.concatenate(rails)]
            side_a, side_b = ([surfaces[g] for g in side] for side in p['sides'])
            q = np.array([project([_nearest(side_a, x), _nearest(side_b, x)], x, TANGENT)[0] for x in points]).reshape(-1, 3)
            edges.append(q[np.linalg.norm(q - points, axis=1) <= CORNER * p['setback']])
        out.append(edges)
    return out


def _pieces(blends, kept):
    """{face: (blend, sides, setback)} for every face of the blends removed. A corner
    patch has no sides of its own: it goes to its blend's."""
    out = {}
    for k, b in enumerate(blends):
        if k not in kept:
            for f in b['faces']:
                out[f] = (k, b['sides'][0] + b['sides'][1], max(p['setback'] for p in b['pieces']))
            for p in b['pieces']:
                out[p['face']] = (k, p['sides'][0] + p['sides'][1], p['setback'])
    return out


def _closure(blends, kept):
    """A kept blend keeps the blends it rides on: its rails stay where the mesh has them."""
    todo = list(kept)
    while todo:
        for k in blends[todo.pop()]['after']:
            if k not in kept:
                kept.add(k)
                todo.append(k)
    return kept


def _resolve(pieces):
    """{face: (blend, faces that stay it goes to, setback behind it)}: a side that is a
    removed face stands for that face's own sides, and adds its setback."""
    stay = {f: {g for g in sides if g not in pieces} for f, (_, sides, _) in pieces.items()}
    deps = {f: [g for g in sides if g in pieces and g != f] for f, (_, sides, _) in pieces.items()}
    reach = {f: {f} | set(deps[f]) for f in pieces}
    changed = True
    while changed:
        changed = False
        for f, ds in deps.items():
            before_s, before_r = len(stay[f]), len(reach[f])
            for g in ds:
                stay[f] |= stay[g]
                reach[f] |= reach[g]
            if len(stay[f]) > before_s or len(reach[f]) > before_r:
                changed = True
    total = {f: pieces[f][2] for f in pieces}
    changed = True
    while changed:
        changed = False
        for f, ds in deps.items():
            behind = 0.0
            for g in ds:
                behind = max(behind, total[g] if f not in reach[g] else pieces[g][2])
            cand = pieces[f][2] + behind
            if cand > total[f]:
                total[f] = cand
                changed = True
    return {f: (pieces[f][0], stay[f], total[f]) for f in pieces}


def _meet(surfaces, p, reach):
    """Whether the surfaces meet in one point within reach of p."""
    if any(s.kind in FITTED for s in surfaces):
        return False
    try:
        q = project(surfaces, p, TANGENT)[0]
    except np.linalg.LinAlgError:
        return False
    return bool(np.isfinite(q).all() and np.linalg.norm(q - p) <= reach
                and max(s.distance(q[None])[0] for s in surfaces) <= ON)


def _nearest(surfaces, p):
    return min(surfaces, key=lambda s: s.distance(p[None])[0])


def _reconnect(mesh, labels, band, rounds=10, surfaces=None):
    """Band triangles cut off from the rest of their face go to the face they border most,
    or, given the surfaces, to the bordering face that lies closest to them (in place)."""
    pairs = mesh.adjacent_triangles()
    for _ in range(rounds):
        comp = connected_labels(len(labels), pairs[labels[pairs[:, 0]] == labels[pairs[:, 1]]])
        anchored = np.zeros(comp.max() + 1, dtype=bool)
        anchored[comp[~band]] = True
        moved = False
        for c in np.unique(comp[~anchored[comp]]):
            mine = comp == c
            cross = pairs[mine[pairs[:, 0]] != mine[pairs[:, 1]]]
            other = np.where(mine[cross[:, 0]], cross[:, 1], cross[:, 0])
            other = other[anchored[comp[other]]]
            if len(other):
                if surfaces is None:
                    labels[mine] = np.bincount(labels[other]).argmax()
                else:
                    points = mesh.vertices[mesh.triangles[mine]].mean(axis=1)
                    labels[mine] = min(np.unique(labels[other]).tolist(), key=lambda g: surfaces[g].distance(points).max())
                moved = True
        if not moved:
            return


def _spots(problems, topo, face_of):
    """[(at a corner, kind, labels of the faces there, points, size)] for each problem check() found."""
    faces_of = {}
    for face in topo.faces:
        for loop in face.loops:
            for e, _ in loop:
                faces_of.setdefault(e, set()).add(int(face_of[face.label]))
    at = {}
    for e, edge in enumerate(topo.edges):
        for v in (edge.start, edge.end):
            at.setdefault(v, set()).update(faces_of.get(e, ()))
    out = []
    for kind, items in problems.items():
        for i, size in items:
            if kind.startswith('vertex'):
                out.append((True, kind, at.get(i, set()), np.asarray(topo.vertices[i])[None], size))
            elif kind == 'loop gap':
                face = topo.faces[i]
                f_labels = {int(face_of[face.label])}
                pts = []
                for loop in face.loops:
                    for e, _ in loop:
                        f_labels.update(faces_of.get(e, ()))
                        pts.append(topo.edges[e].samples)
                if pts:
                    out.append((False, kind, f_labels, np.vstack(pts), size))
            else:
                out.append((False, kind, faces_of.get(i, set()), topo.edges[i].samples, size))
    return out


def _new(spot, before):
    """Whether a problem is new: not within NEAR of one of the same kind the unsharpened
    topology has, or NEAR bigger than that one."""
    _, kind, _, points, size = spot
    return not any(old_kind == kind and _gap(points, q) <= NEAR and size <= old + NEAR
                   for _, old_kind, _, q, old in before)


def _gap(a, b):
    return np.linalg.norm(a[:, None] - b[None], axis=2).min()


def _blame(mesh, segmentation, blends, kept, problems):
    """Per problem, the blend whose band lies nearest it, within reach, among those with a
    face going to two of the faces there (else one)."""
    final = _resolve(_pieces(blends, kept))
    bands = {f: mesh.vertices[np.unique(mesh.triangles[segmentation.labels == f])] for f in final}
    out = set()
    for faces, points in problems:
        best = None
        for f, (k, goes, setback) in final.items():
            shared = len(goes & faces)
            if shared and len(bands[f]):
                gap = _gap(points, bands[f])
                if gap <= CORNER * setback and (best is None or (-min(shared, 2), gap) < best[0]):
                    best = ((-min(shared, 2), gap), k)
        if best:
            out.add(best[1])
    return out

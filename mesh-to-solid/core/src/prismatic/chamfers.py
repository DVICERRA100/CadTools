"""Chamfer strips as single ruled faces, the way CAD makes them.

A chamfer along an edge that isn't a circle square to its axis (an edge on a slanted or
curved wall) isn't a cone, so CAD stores it as one freeform ruled strip. Segmentation
cuts such a strip into slivers of planes, cones and cylinders; this finds those strips
and replaces each with one ruled face spanning its two long sides.
"""

import heapq
from dataclasses import dataclass

import numpy as np

from .regions import connected_labels
from .topology import boundary_loops
from .ruled import ruled_between
from .segment import Segmentation
from .units import scaled_tolerance


@dataclass
class Strip:
    faces: list  # labels of the faces the strip was segmented into


SOFT = 10.0   # degrees: faces meeting flatter than this belong to one smooth region
# A chamfer cuts a corner, so it meets each neighbour at a moderate angle: 45° on a
# square edge, roughly 20-70° on others. A narrow face between parallel walls (the top
# of a rib) meets them at 90°.
CHAMFER_ANGLES = (20.0, 70.0)
CHAMFER_SHARE = 0.8  # share of a strip's border that must meet its neighbours like that


def find_strips(mesh, segmentation, max_width=None):
    """Chamfer chains: smooth regions (faces meeting almost tangentially, so a chamfer's
    flat, conical and freeform pieces join up) that are narrow and meet their
    neighbours at chamfer-like angles along almost all their border. Walls are too wide;
    fillets meet their neighbours tangentially; rib tops meet theirs square."""
    max_width = scaled_tolerance(mesh.diagonal, 2e-2) if max_width is None else max_width
    labels, surfaces = segmentation.labels, segmentation.surfaces
    n = len(surfaces)
    border, angle = _face_borders(mesh, segmentation)

    region = connected_labels(n, [k for k, a in angle.items() if a < SOFT])
    area = np.bincount(region[labels], weights=mesh.triangle_areas(), minlength=region.max() + 1)
    strips = []
    for r in range(region.max() + 1):
        faces = np.flatnonzero(region == r).tolist()
        outside = [(k, ln) for k, ln in border.items() if (region[k[0]] == r) != (region[k[1]] == r)]
        perimeter = sum(ln for _, ln in outside)
        if not outside or 2 * area[r] / perimeter > max_width:
            continue
        lo, hi = CHAMFER_ANGLES
        if sum(ln for k, ln in outside if lo <= angle[k] <= hi) < CHAMFER_SHARE * perimeter:
            continue
        strips.append(Strip(faces))
    return strips


def _face_borders(mesh, segmentation):
    """For each pair of touching faces: shared border length, and the median angle
    between their surfaces along it."""
    labels, surfaces = segmentation.labels, segmentation.surfaces
    border, angles = {}, {}
    tris = mesh.triangles
    for t, u in mesh.adjacent_triangles().tolist():
        a, b = labels[t], labels[u]
        if a == b:
            continue
        shared = mesh.vertices[np.intersect1d(tris[t], tris[u])]
        key = (min(a, b), max(a, b))
        border[key] = border.get(key, 0.0) + np.linalg.norm(shared[0] - shared[1])
        mid = shared.mean(axis=0, keepdims=True)
        cos = abs(surfaces[a].normal_at(mid)[0] @ surfaces[b].normal_at(mid)[0])
        angles.setdefault(key, []).append(np.degrees(np.arccos(min(1.0, cos))))
    return border, {k: float(np.median(v)) for k, v in angles.items()}


CONTROLS = (30, 60, 120, 240, 480)  # control points per ruled-face side, tried in turn


def rule_strips(mesh, segmentation, strips=None, tol=None):
    """The segmentation with each chamfer strip that was cut into slivers replaced by one
    ruled face spanning its two long sides, like the single chamfer face the CAD made.

    Exact flat and conical chamfer pieces join each other smoothly; slivers fitted to a
    freeform strip meet with small kinks. Only kinked strips are replaced, and only if
    the ruled face fits every one of their vertices and triangle centres within `tol`.
    """
    strips = find_strips(mesh, segmentation) if strips is None else strips
    from .freeform import intent_tolerance, standard_strip  # freeform builds on chamfers
    tol = scaled_tolerance(mesh.diagonal, 4e-4) if tol is None else tol
    _, angle = _face_borders(mesh, segmentation)
    labels = segmentation.labels.copy()
    surfaces = list(segmentation.surfaces)
    intent = intent_tolerance(mesh, segmentation)
    normals = mesh.triangle_normals()
    centres = mesh.vertices[mesh.triangles].mean(axis=1)
    areas = mesh.triangle_areas()
    for strip in strips:
        sides = strip_sides(mesh, segmentation, strip)
        if sides is None or not _kinked(strip, angle):
            continue
        tris = np.flatnonzero(np.isin(segmentation.labels, strip.faces))
        # A strip one plane, cone or cylinder fits (a chamfer round a hole on a noisy
        # export) is that shape, not a ruled face.
        exact = standard_strip(mesh.vertices[np.unique(mesh.triangles[tris])], normals[tris],
                               centres[tris], areas[tris], intent)
        if exact is not None:
            labels[tris] = len(surfaces)
            surfaces.append(exact)
            continue
        check = np.vstack([mesh.vertices[np.unique(mesh.triangles[tris])],
                           mesh.vertices[mesh.triangles[tris]].mean(axis=1)])
        # The sparsest sides that fit: interpolating hundreds of noisy side points
        # ripples them on a tiny scale, which the kernel rejects as an illegal surface.
        for control in CONTROLS:
            surface = ruled_between(*sides, control=control)
            if _well_formed(surface) and surface.distance(check).max() <= tol:
                labels[tris] = len(surfaces)
                surfaces.append(surface)
                break
    used, labels = np.unique(labels, return_inverse=True)
    return Segmentation(labels, [surfaces[u] for u in used], segmentation.noise)


def _well_formed(surface, samples=1000):
    """Whether the rulings neither cross nor vanish and the sides don't wiggle: a chamfer
    only a few triangles wide can come out with its two sides crossing or its side
    curves kinked by mesh noise, which the kernel rejects as an illegal surface."""
    a, b = surface.curves(np.linspace(0, 1, samples))
    rulings = b - a
    lengths = np.linalg.norm(rulings, axis=1)
    if lengths.min() < 0.3 * lengths.max():
        return False
    for side in (a, b):
        tangent = np.diff(side, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1, keepdims=True) + 1e-30
        if np.einsum('ij,ij->i', tangent[1:], tangent[:-1]).min() < 0.9:  # a 26 degree turn between samples
            return False
    normals = np.cross(np.gradient(a, axis=0), rulings)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True) + 1e-30
    return bool(np.einsum('ij,ij->i', normals[1:], normals[:-1]).min() > 0.5)


KINK = 0.1  # degrees: median angle between a strip's pieces above which they're slivers


def _kinked(strip, angle):
    """Whether the strip's pieces meet each other with kinks rather than smoothly
    (median of the angles along their shared borders)."""
    inside = set(strip.faces)
    joins = [a for (f, g), a in angle.items() if f in inside and g in inside]
    return bool(joins) and np.median(joins) > KINK

def strip_sides(mesh, segmentation, strip):
    """The strip's two long sides as polylines running the same way, or None.

    A ring (chamfer round a hole) has two boundary loops. An open chain has one. Its two
    ends are the boundary points farthest apart along the strip (measured across the
    mesh, so a U-shaped strip whose ends are close in space still works); each end's two
    corners are the sharpest turns of the boundary either side of it, within a few strip
    widths; the sides run between the corners.
    """
    tris = np.flatnonzero(np.isin(segmentation.labels, strip.faces))
    loops = boundary_loops(mesh, tris)
    if len(loops) == 2:
        a = mesh.vertices[np.r_[loops[0], loops[0][:1]]]
        b = mesh.vertices[loops[1]][::-1]
        b = np.roll(b, -int(np.argmin(np.linalg.norm(b - a[0], axis=1))), axis=0)
        return a, np.vstack([b, b[:1]])
    if len(loops) != 1:
        return None
    loop = loops[0]
    n = len(loop)
    points = mesh.vertices[loop]
    width = 2 * mesh.triangle_areas()[tris].sum() / _length(np.vstack([points, points[:1]]))

    # Ends: approximate diameter of the strip by two farthest-point sweeps.
    graph = _vertex_graph(mesh, tris)
    e1 = _farthest(graph, mesh.vertices, loop[0], set(loop.tolist()))
    e2 = _farthest(graph, mesh.vertices, e1, set(loop.tolist()))
    i1, i2 = int(np.flatnonzero(loop == e1)[0]), int(np.flatnonzero(loop == e2)[0])

    step = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)  # i -> i+1
    turn = np.array([_turn(points[i - 1], points[i], points[(i + 1) % n]) for i in range(n)])

    def end_corners(i):
        """The end's two corners: the two sharpest turns within 2.5 strip widths either
        side of end point i, in loop order (the end runs from the first to the second)."""
        near = {i: 0.0}
        for direction in (+1, -1):
            travelled, j = 0.0, i
            while True:
                nxt = (j + direction) % n
                travelled += step[j] if direction > 0 else step[nxt]
                if travelled > 2.5 * width or nxt in near:
                    break
                near[nxt] = direction * travelled
                j = nxt
        top = sorted(near, key=lambda k: -turn[k])[:2]
        if len(top) == 1:
            return top[0], top[0]  # a pointed end
        return tuple(sorted(top, key=lambda k: near[k]))

    p1, q1 = end_corners(i1)
    p2, q2 = end_corners(i2)
    side_a = points[[(q1 + k) % n for k in range(((p2 - q1) % n) + 1)]]
    side_b = points[[(q2 + k) % n for k in range(((p1 - q2) % n) + 1)]][::-1]
    if len(side_a) < 2 or len(side_b) < 2:
        return None
    return side_a, side_b


def _vertex_graph(mesh, tris):
    graph = {}
    for row in mesh.triangles[tris].tolist():
        for u, v in ((row[0], row[1]), (row[1], row[2]), (row[2], row[0])):
            graph.setdefault(u, set()).add(v)
            graph.setdefault(v, set()).add(u)
    return graph


def _farthest(graph, vertices, start, targets):
    """The vertex in `targets` farthest from `start` along mesh edges (Dijkstra)."""
    best = {start: 0.0}
    heap = [(0.0, start)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > best[u]:
            continue
        for v in graph[u]:
            nd = d + np.linalg.norm(vertices[u] - vertices[v])
            if nd < best.get(v, np.inf):
                best[v] = nd
                heapq.heappush(heap, (nd, v))
    return max((v for v in targets if v in best), key=lambda v: best[v])


def _turn(a, b, c):
    u, v = b - a, c - b
    return float(np.arccos(np.clip(u @ v / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-30), -1, 1)))


def _length(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())



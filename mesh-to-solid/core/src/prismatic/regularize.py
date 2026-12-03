"""Snap fitted surfaces to the values a designer would have used.

Fits from a mesh land a hair off: a 45° chamfer at 44.999°, parallel faces a few
thousandths of a degree apart, a 2.5 mm radius at 2.50004. Each step proposes a cleaner
surface and keeps it only if every vertex of the face still lies on it within `tol`, so
nothing is snapped that the mesh doesn't support:

1. directions: plane normals and axes that are nearly parallel share one direction,
   exactly an axis or diagonal when one is that close;
2. coaxial cylinders and cones share one axis line; coplanar planes share one plane;
3. radii round to 0.1, 0.05 or 0.01 mm and cone angles to whole or half degrees.

refit() polishes the final faces the same way after the merging steps, which hand faces
triangles off their surfaces.
"""

import numpy as np

from .freeform import EXACT, _refit
from .primitives import NICE, Cone, Cylinder, Plane, fit_curved, fit_plane
from .regions import connected_labels
from .segment import Segmentation
from .units import scaled_tolerance

WRONG = 3.0  # a face whose vertices lie this x the tolerance off its surface (median) has the wrong kind
PARALLEL = np.radians(0.5)  # directions closer than this are treated as meant to be equal
RADIUS_STEPS = (0.1, 0.05, 0.01)  # mm, coarsest first
ANGLE_STEPS = (1.0, 0.5)  # degrees


def regularize(mesh, segmentation, tol=None):
    # Strict: snapping must not move a face visibly, or tangent neighbours stop touching.
    tol = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 1e-5)) if tol is None else tol
    labels = segmentation.labels
    points = [mesh.vertices[np.unique(mesh.triangles[labels == i])] for i in range(len(segmentation.surfaces))]
    surfaces = list(segmentation.surfaces)

    def accept(i, candidate):
        if candidate is not None and candidate.distance(points[i]).max() <= tol:
            surfaces[i] = candidate

    _snap_directions(surfaces, points, accept)
    _share_axis_lines(surfaces, points, tol, accept)
    _share_planes(surfaces, points, tol, accept)
    _round_values(surfaces, points, accept)
    return Segmentation(labels, surfaces, segmentation.noise, segmentation.reach)


def refit(mesh, segmentation, rounds=8):
    """Each exact surface refitted to the triangles that lie on it, then regularized on
    those alone. Merging tiny faces and narrow bands into a neighbour hands it triangles
    off its surface (the 0.2 mm walls of a shallow step), and a fit through every vertex
    settles between the levels, a twentieth of a millimetre off over the whole face; the
    snapping that would square it up is refused, the walls being off it. And a patch of
    fine facets outvotes the big ones by vertex count. So each round keeps the triangles
    whose corners lie within twice the area-weighted median distance and refits to their
    corners, each weighted by its triangle's area. A face whose facets end up no closer
    (by that median) than to its old surface keeps the old one: a thin band trimmed to
    half its facets can pin a surface no better than before.

    Neighbours that end up on one surface (mirror twins meeting on the mirror plane) are
    one face: two faces on one surface share no proper edge."""
    labels, surfaces = segmentation.labels, list(segmentation.surfaces)
    areas = mesh.triangle_areas()
    faces = [np.flatnonzero(labels == f) for f in range(len(surfaces))]

    centres = mesh.vertices[mesh.triangles].mean(axis=1)
    normals = mesh.triangle_normals()

    def off(s, tris, facets=True):
        """How far each triangle strays from s (its furthest corner, or its centre: a
        sphere through a few rings of vertices misses the facets between), and the
        area-weighted median of that."""
        d = s.distance(mesh.vertices[mesh.triangles[tris].ravel()]).reshape(-1, 3).max(axis=1)
        if facets:
            d = np.maximum(d, s.distance(centres[tris]))
        order = np.argsort(d)
        cum = np.cumsum(areas[tris][order])
        return d, d[order][np.searchsorted(cum, cum[-1] / 2)]

    tol = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 1e-5))
    on = labels.copy()
    for f, s in enumerate(surfaces):
        if s.kind not in EXACT:
            continue
        tris = faces[f]
        if off(s, tris, facets=False)[1] > WRONG * tol:  # its own vertices are off it: the wrong kind
            pts = mesh.vertices[np.unique(mesh.triangles[tris])]
            curved = next(filter(None, (fit_curved(pts, normals[tris], centres[tris], areas[tris], k * tol)
                                        for k in (1, 2, 4, 8))), None)
            for c in filter(None, (curved, fit_plane(pts))):
                if off(c, tris)[1] < off(s, tris)[1] / 2:
                    s = c
        for _ in range(rounds):
            d, median = off(s, tris)
            keep = d <= max(2 * median, 2e-4)  # half the area at least
            s = _refit(s, mesh.vertices[mesh.triangles[tris[keep]].ravel()], np.repeat(areas[tris[keep]], 3))
        surfaces[f] = s
        on[tris[~keep]] = len(surfaces)  # left out of regularize's checks
    snapped = regularize(mesh, Segmentation(on, surfaces, segmentation.noise), tol).surfaces
    surfaces = [new if off(new, faces[f])[1] < off(old, faces[f])[1] else old
                for f, (new, old) in enumerate(zip(snapped, segmentation.surfaces))]

    # A triangle off its face's surface (a corner or its centre) that lies on a
    # neighbouring face's goes there, strip by strip: a sliver of a cylinder wall the
    # tiny-face rule gave the floor, or the long facets of a straight fillet that a torus
    # at its end took (their corners are on both, their middles cut inside the torus).
    labels = labels.copy()
    exact = np.array([s.kind in EXACT for s in surfaces])
    own, corners = np.zeros(len(labels)), np.zeros(len(labels))
    for f in np.flatnonzero(exact):
        own[faces[f]] = off(surfaces[f], faces[f])[0]
        corners[faces[f]] = off(surfaces[f], faces[f], facets=False)[0]
    pairs = mesh.adjacent_triangles()
    across = np.vstack([pairs, pairs[:, ::-1]])
    while True:
        t, g = across[:, 0], labels[across[:, 1]]
        loose = (labels[t] != g) & exact[labels[t]] & (own[t] > tol) & exact[g]
        best = {}
        for tri, other in set(zip(t[loose].tolist(), g[loose].tolist())):
            d = off(surfaces[other], [tri])[0][0]
            if d <= tol and d < best.get(tri, (np.inf, None))[0]:
                best[tri] = (d, other)
        if not best:
            break
        for tri, (d, other) in best.items():
            labels[tri], own[tri], corners[tri] = other, d, d
    points = [mesh.vertices[np.unique(mesh.triangles[(labels == f) & (corners <= tol)])] for f in range(len(surfaces))]

    def same(f, g):
        return (surfaces[f].kind == surfaces[g].kind and surfaces[f].kind in EXACT and len(points[f]) and len(points[g])
                and surfaces[g].distance(points[f]).max() <= tol and surfaces[f].distance(points[g]).max() <= tol)

    a, b = labels[pairs[:, 0]], labels[pairs[:, 1]]
    joins = [(f, g) for f, g in {(min(f, g), max(f, g)) for f, g in zip(a.tolist(), b.tolist()) if f != g} if same(f, g)]
    face = connected_labels(len(surfaces), joins)
    area = np.bincount(labels, areas, minlength=len(surfaces))
    keep = {}
    for f in np.argsort(-area):
        keep.setdefault(face[f], f)  # the largest face's surface
    used, labels = np.unique(np.array([keep[face[f]] for f in range(len(surfaces))])[labels], return_inverse=True)
    return Segmentation(labels, [surfaces[u] for u in used], segmentation.noise, segmentation.reach)


def _direction(s):
    return s.normal if s.kind == 'plane' else s.axis


def _snap_directions(surfaces, points, accept):
    members = [i for i, s in enumerate(surfaces) if s.kind in ('plane', 'cylinder', 'cone')]
    clusters = []  # [summed direction, [indices]]
    for i in members:
        d = _direction(surfaces[i])
        for cluster in clusters:
            mean = cluster[0] / np.linalg.norm(cluster[0])
            if np.arccos(min(1.0, abs(d @ mean))) < PARALLEL:
                cluster[0] = cluster[0] + d * np.sign(d @ mean)
                cluster[1].append(i)
                break
        else:
            clusters.append([d.copy(), [i]])
    for total, indices in clusters:
        target = total / np.linalg.norm(total)
        nice = NICE[np.argmax(NICE @ target)]
        if np.arccos(min(1.0, nice @ target)) < PARALLEL:
            target = nice
        for i in indices:
            sign = np.sign(_direction(surfaces[i]) @ target)
            accept(i, _with_direction(surfaces[i], sign * target, points[i]))


def _with_direction(s, d, pts):
    """The best surface of the same kind with direction d, refitted to the points."""
    if s.kind == 'plane':
        return Plane(pts.mean(axis=0), d)  # the centroid is on the least-squares plane
    origin = s.point if s.kind == 'cylinder' else s.apex
    # Axis position: least-squares circle centre of the points projected along d.
    u = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(d, u)
    if s.kind == 'cylinder':
        xy = np.c_[(pts - origin) @ u, (pts - origin) @ v]
        sol = np.linalg.lstsq(np.c_[2 * xy, np.ones(len(xy))], (xy ** 2).sum(axis=1), rcond=None)[0]
        centre = origin + sol[0] * u + sol[1] * v
        return Cylinder(centre, d, float(np.sqrt(sol[2] + sol[0] ** 2 + sol[1] ** 2)))
    return _cone_on_line(origin, d, pts)


def _cone_on_line(point, d, pts):
    """The cone with axis through `point` along d that best fits the points: radius is
    linear in height along the axis."""
    h = (pts - point) @ d
    rho = np.linalg.norm(pts - point - np.outer(h, d), axis=1)
    slope, intercept = np.polyfit(h, rho, 1)
    if abs(slope) < 1e-9:
        return None
    direction = d if slope > 0 else -d
    return Cone(point - d * (intercept / slope), direction, float(np.arctan(abs(slope))))


def _share_axis_lines(surfaces, points, tol, accept):
    axial = [i for i, s in enumerate(surfaces) if s.kind in ('cylinder', 'cone')]
    groups = []
    for i in axial:
        s = surfaces[i]
        p = s.point if s.kind == 'cylinder' else s.apex
        for g in groups:
            q, a = g['point'], g['axis']
            off = p - q - ((p - q) @ a) * a
            if abs(s.axis @ a) > 1 - 1e-12 and np.linalg.norm(off) <= tol:
                g['members'].append((i, p))
                break
        else:
            groups.append({'point': p, 'axis': s.axis, 'members': [(i, p)]})
    for g in groups:
        if len(g['members']) < 2:
            continue
        a = g['axis']
        line = np.mean([p - (p @ a) * a for _, p in g['members']], axis=0)
        for i, _ in g['members']:
            s = surfaces[i]
            if s.kind == 'cylinder':
                h = (points[i] - line) @ s.axis
                r = np.linalg.norm(points[i] - line - np.outer(h, s.axis), axis=1).mean()
                accept(i, Cylinder(line, s.axis, float(r)))
            else:
                accept(i, _cone_on_line(line, s.axis, points[i]))


def _share_planes(surfaces, points, tol, accept):
    planes = [i for i, s in enumerate(surfaces) if s.kind == 'plane']
    groups = []
    for i in planes:
        n = surfaces[i].normal
        offset = surfaces[i].point @ n
        for g in groups:
            sign = n @ g['normal']
            if sign * sign > 1 - 1e-12 and abs(sign * offset - g['offset']) <= tol:
                g['members'].append(i)
                break
        else:
            groups.append({'normal': n, 'offset': offset, 'members': [i]})
    for g in groups:
        if len(g['members']) < 2:
            continue
        n = g['normal']
        offset = np.mean([surfaces[i].point @ n for i in g['members']])
        for i in g['members']:
            accept(i, Plane(offset * n, surfaces[i].normal))  # same plane, own facing


def _round_values(surfaces, points, accept):
    for i, s in enumerate(surfaces):
        if s.kind == 'cylinder':
            for step in RADIUS_STEPS:
                before = surfaces[i]
                accept(i, Cylinder(s.point, s.axis, round(s.radius / step) * step))
                if surfaces[i] is not before:
                    break
        elif s.kind == 'cone':
            for step in ANGLE_STEPS:
                angle = np.radians(round(np.degrees(s.half_angle) / step) * step)
                if not 0 < angle < np.pi / 2:
                    continue  # a 0° or 90° "cone" is a cylinder or a plane
                before = surfaces[i]
                accept(i, _cone_with_angle(s, angle, points[i]))
                if surfaces[i] is not before:
                    break


def _cone_with_angle(s, angle, pts):
    """Same axis line and angle `angle`; the apex slides along the axis to fit best."""
    h = (pts - s.apex) @ s.axis
    rho = np.linalg.norm(pts - s.apex - np.outer(h, s.axis), axis=1)
    # rho = (h - shift) * tan(angle)  ->  shift = mean(h - rho / tan(angle))
    shift = np.mean(h - rho / np.tan(angle))
    return Cone(s.apex + shift * s.axis, s.axis, float(angle))

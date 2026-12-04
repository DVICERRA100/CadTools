"""Check a topology the way the kernel will, before building it: a failure found here
takes seconds instead of a Fusion build, and names the edge or vertex at fault.

- every edge is used exactly twice, once each way, and each loop joins up;
- every vertex lies on every face around it, and each curve starts and ends at its
  vertices;
- each curve lies on both of its faces, and stays near the samples it was made from
  (a cubic through uneven samples can swing far outside them);
- no edge between two corners is shorter than `on`: two corners solved onto one point.
"""

import numpy as np

ON = 1e-3  # mm: how far a vertex or curve may sit off its faces
POINTS = 9  # points checked along each curve


def check(topo, on=ON):
    """{problem: [(index, size in mm)]} for every check that fails; empty when sound."""
    problems = {}

    def report(kind, index, size=0.0):
        problems.setdefault(kind, []).append((index, float(size)))

    uses, faces_of, faces_at = {}, {}, {}
    for f, face in enumerate(topo.faces):
        for loop in face.loops:
            ends = []
            for edge, opposed in loop:
                uses.setdefault(edge, []).append(opposed)
                faces_of.setdefault(edge, []).append(f)
                e = topo.edges[edge]
                ends.append((e.end, e.start) if opposed else (e.start, e.end))
                for v in (e.start, e.end):
                    faces_at.setdefault(v, set()).add(f)
            for (_, end), (start, _) in zip(ends, ends[1:] + ends[:1]):
                if end != start:
                    report('loop gap', f)
    for edge in range(len(topo.edges)):
        u = uses.get(edge, [])
        if sorted(u) != [False, True]:
            report('edge not used once each way', edge, len(u))

    for v, faces in faces_at.items():
        p = np.asarray(topo.vertices[v])[None]
        worst = max(topo.faces[f].surface.distance(p)[0] for f in faces)
        if worst > on:
            report('vertex off face', v, worst)

    t = np.linspace(0, 1, POINTS)
    for i, e in enumerate(topo.edges):
        points = e.curve.at(t)
        gap = max(np.linalg.norm(points[0] - topo.vertices[e.start]), np.linalg.norm(points[-1] - topo.vertices[e.end]))
        if gap > on:
            report('curve end off vertex', i, gap)
        off = max((topo.faces[f].surface.distance(points).max() for f in set(faces_of.get(i, []))), default=0.0)
        if off > on:
            report('curve off face', i, off)
        if e.start != e.end and _length(e.samples) < on:
            report('edge of no length', i, _length(e.samples))
        swing = _from_polyline(points, e.samples).max()
        if swing > max(on, 0.01 * _length(e.samples)):
            report('curve swings off its samples', i, swing)
    return problems


def summary(problems):
    return ', '.join('{} {} (worst {:.3g} mm)'.format(len(v), k, max(s for _, s in v))
                     for k, v in sorted(problems.items())) or 'sound'


def _length(points):
    return np.linalg.norm(np.diff(points, axis=0), axis=1).sum()


def _from_polyline(points, polyline):
    """Distance from each point to the nearest segment of the polyline."""
    a, b = polyline[:-1], polyline[1:]
    d = b - a
    dd = np.maximum(np.einsum('ij,ij->i', d, d), 1e-30)
    out = []
    for p in points:
        s = np.clip(np.einsum('ij,ij->i', p - a, d) / dd, 0, 1)
        out.append(np.linalg.norm(a + s[:, None] * d - p, axis=1).min() if len(a) else np.linalg.norm(p - polyline[0]))
    return np.array(out)

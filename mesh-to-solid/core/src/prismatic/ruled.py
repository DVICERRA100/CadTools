"""Ruled surfaces: straight lines (rulings) joining two curves, as a CAD chamfer is made.

S(u, v) = (1 - v) A(u) + v B(u), with A and B cubic B-splines on one shared knot vector,
so the surface is a degree (3, 1) NURBS a CAD kernel takes directly.
"""

from dataclasses import dataclass

import numpy as np

from .bspline import basis as _basis, basis_many

DENSE = 1500  # rulings sampled for distance queries


@dataclass(frozen=True, eq=False)
class RuledSurface:
    control_a: np.ndarray  # (n, 3)
    control_b: np.ndarray  # (n, 3)
    knots: np.ndarray
    degree: int = 3
    kind = 'ruled'

    def curves(self, u):
        """A(u) and B(u) for an array of parameters."""
        basis = basis_many(self.knots, self.degree, np.atleast_1d(u), len(self.control_a))
        return basis @ self.control_a, basis @ self.control_b

    def _dense(self):
        if not hasattr(self, '_cache'):
            u = np.linspace(0, 1, DENSE)
            a, b = self.curves(u)
            object.__setattr__(self, '_cache', (u, a, b))
        return self._cache

    def closest(self, points):
        """(u, v, nearest point) for each point: the nearest of the dense rulings, then a
        golden-section search over u between its neighbours (v is exact for a given u)."""
        u, a, b = self._dense()
        points = np.atleast_2d(points)
        start = np.empty(len(points), dtype=int)
        for k in range(0, len(points), 64):  # in chunks: points x rulings x 3 floats
            p = points[k:k + 64, None]
            d = b - a
            v = np.clip(((p - a) * d).sum(-1) / (d * d).sum(-1), 0, 1)
            start[k:k + 64] = np.argmin(np.linalg.norm(p - (a + v[..., None] * d), axis=-1), axis=1)
        lo, hi = u[np.maximum(start - 1, 0)], u[np.minimum(start + 1, len(u) - 1)]
        for _ in range(40):
            m1, m2 = hi - (hi - lo) * 0.618034, lo + (hi - lo) * 0.618034
            nearer = self._at(points, m1)[0] < self._at(points, m2)[0]
            hi, lo = np.where(nearer, m2, hi), np.where(nearer, lo, m1)
        best = (lo + hi) / 2
        _, v, q = self._at(points, best)
        return best, v, q

    def _at(self, p, u):
        """(distance, v, point) from each point to the ruling at its u."""
        a, b = self.curves(u)
        d = b - a
        v = np.clip(((p - a) * d).sum(1) / (d * d).sum(1), 0, 1)
        q = a + v[:, None] * d
        return np.linalg.norm(p - q, axis=1), v, q

    def distance(self, points):
        return np.linalg.norm(np.atleast_2d(points) - self.closest(points)[2], axis=1)

    def signed_distance(self, points):
        u, v, q = self.closest(points)
        return np.einsum('ij,ij->i', np.atleast_2d(points) - q, self._normal(u, v))

    def normal_at(self, points):
        u, v, _ = self.closest(points)
        return self._normal(u, v)

    def _normal(self, u, v):
        """dS/du x dS/dv (the NURBS's own normal)."""
        h = 1e-5
        lo, hi = np.maximum(u - h, 0.0), np.minimum(u + h, 1.0)
        (a0, b0), (a1, b1), (am, bm) = self.curves(lo), self.curves(hi), self.curves(u)
        su = ((1 - v[:, None]) * (a1 - a0) + v[:, None] * (b1 - b0)) / (hi - lo)[:, None]
        n = np.cross(su, bm - am)
        return n / np.linalg.norm(n, axis=1, keepdims=True)


def ruled_between(side_a, side_b, samples=None, control=None):
    """The ruled surface spanning two polylines that run the same way. Rulings join each
    point of A to the closest point of B ahead of the previous match (rulings of a
    chamfer run across it, so this tracks them where the sides differ in length; moving
    only forward stops a match jumping to a far stretch where the strip curls back)."""
    # Build from the side with more vertices: the surface passes through A's vertices
    # exactly, while B is matched at points on its chords.
    if len(side_b) > len(side_a):
        side_a, side_b = side_b, side_a
    # A's own vertices lie exactly on the true edge. A long gap between two of them is a
    # straight stretch (the tessellator added no points), so fill it with points on the
    # chord, or the cubic overshoots between distant points.
    a = side_a if samples is None and len(side_a) >= 4 else _resample(side_a, samples or 8)
    a, side_b = _densify(a), _densify(side_b)
    n = len(a)
    b = _march(side_b, a)
    a[0], a[-1], b[0], b[-1] = side_a[0], side_a[-1], side_b[0], side_b[-1]
    # Shared parameters: chord length along the average of the two sides.
    mid = (a + b) / 2
    chord = np.r_[0, np.cumsum(np.linalg.norm(np.diff(mid, axis=0), axis=1))]
    u = chord / chord[-1]
    degree = 3
    if control is None or n <= control:
        knots = np.r_[np.zeros(degree + 1), [u[j:j + degree].mean() for j in range(1, n - degree)], np.ones(degree + 1)]
        basis = basis_many(knots, degree, u, n)
        return RuledSurface(np.linalg.solve(basis, a), np.linalg.solve(basis, b), knots, degree)
    # `control` control points per side, fitted through the ends exactly (rows weighted
    # heavily) and in between by least squares. Knots are spread by length and turning
    # together, so tight bends get as many as long straights.
    step = np.diff(mid, axis=0)
    tangent = step / np.maximum(np.linalg.norm(step, axis=1, keepdims=True), 1e-30)
    turn = np.r_[0, np.arccos(np.clip(np.einsum('ij,ij->i', tangent[1:], tangent[:-1]), -1, 1)), 0]
    turn = (turn[:-1] + turn[1:]) / 2  # per segment
    weight = np.diff(u) + turn / max(turn.sum(), 1e-30)
    density = np.r_[0, np.cumsum(weight)] / weight.sum()
    interior = np.interp(np.linspace(0, 1, control - degree + 1)[1:-1], density, u)
    knots = np.r_[np.zeros(degree + 1), interior, np.ones(degree + 1)]
    basis = basis_many(knots, degree, u, control)
    weight = np.ones(n)
    weight[[0, -1]] = 1e4
    fit = lambda side: np.linalg.lstsq(basis * weight[:, None], side * weight[:, None], rcond=None)[0]
    return RuledSurface(fit(a), fit(b), knots, degree)


def _densify(points, most=600):
    """Split long segments into pieces about twice as long as the short ones. A cubic
    through points overshoots where the spacing jumps, e.g. from a long straight stretch
    into a tight bend."""
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    step = max(2 * np.percentile(seg, 10), seg.sum() / most)
    out = [points[0]]
    for p, q, length in zip(points[:-1], points[1:], seg):
        pieces = max(1, int(np.ceil(length / step)))
        out.extend(p + (q - p) * k / pieces for k in range(1, pieces + 1))
    return np.array(out)


def _resample(points, n):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    t = np.linspace(0, s[-1], n)
    return np.array([np.interp(t, s, points[:, k]) for k in range(3)]).T


def _march(points, targets, window=0.15):
    """For each target in order, the closest point on the polyline at or after the
    previous match, looking no further ahead than `window` of the polyline's length."""
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    reach = window * seg.sum()
    out, at, offset = [], 0, 0.0  # current segment and position along it (0..1)
    for p in targets:
        best, best_d = (at, offset), np.inf
        travelled, j = 0.0, at
        while j < len(seg) and travelled <= reach:
            a, d = points[j], points[j + 1] - points[j]
            lo = offset if j == at else 0.0
            t = float(np.clip((p - a) @ d / max(d @ d, 1e-30), lo, 1.0))
            dist = np.linalg.norm(a + t * d - p)
            if dist < best_d:
                best, best_d = (j, t), dist
            travelled += seg[j] * (1 - lo)
            j += 1
        at, offset = best
        out.append(points[at] + offset * (points[at + 1] - points[at]))
    return np.array(out)


def _closest_on_polyline(points, p):
    a, b = points[:-1], points[1:]
    d = b - a
    t = np.clip(np.einsum('ij,ij->i', p - a, d) / np.maximum(np.einsum('ij,ij->i', d, d), 1e-30), 0, 1)
    q = a + t[:, None] * d
    return q[np.argmin(np.linalg.norm(q - p, axis=1))]

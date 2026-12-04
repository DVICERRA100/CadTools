"""Ruled surfaces: straight lines (rulings) joining two curves, as a CAD chamfer is made.

S(u, v) = (1 - v) A(u) + v B(u), with A and B cubic B-splines on one shared knot vector,
so the surface is a degree (3, 1) NURBS a CAD kernel takes directly.
"""

from dataclasses import dataclass

import numpy as np

from .bspline import basis_many

COARSE = 200  # coarse rulings sampled for 2-level distance queries
_PHI = 0.6180339887498949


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

    def _coarse(self):
        if not hasattr(self, '_cache'):
            u = np.linspace(0.0, 1.0, COARSE)
            a, b = self.curves(u)
            d = b - a
            dd = np.maximum(np.einsum('ij,ij->i', d, d), 1e-30)
            object.__setattr__(self, '_cache', (u, a, d, dd))
        return self._cache

    def closest(self, points):
        """(u, v, nearest point) for each point: 2-level coarse-to-fine ruling search
        (squared distance, no sqrt inside argmin), then golden-section search over u
        reusing the surviving interior evaluation each step."""
        u_c, a_c, d_c, dd_c = self._coarse()
        points = np.atleast_2d(np.asarray(points, dtype=np.float64))
        n_pts = len(points)
        if n_pts == 0:
            return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64), np.empty((0, 3), dtype=np.float64)

        # Level 1: coarse grid search using squared distance
        start = np.empty(n_pts, dtype=np.int64)
        for k in range(0, n_pts, 64):
            p = points[k:k + 64, None, :]
            rel = p - a_c[None, :, :]
            v = np.clip(np.einsum('ijk,jk->ij', rel, d_c) / dd_c[None, :], 0.0, 1.0)
            diff = rel - v[:, :, None] * d_c[None, :, :]
            start[k:k + 64] = np.argmin(np.einsum('ijk,ijk->ij', diff, diff), axis=1)

        # Level 2: 11-point fine bracket around each point's coarse winner
        lo_c = u_c[np.maximum(start - 1, 0)]
        hi_c = u_c[np.minimum(start + 1, len(u_c) - 1)]
        sub_t = np.linspace(0.0, 1.0, 11)
        cand_u = lo_c[:, None] + (hi_c - lo_c)[:, None] * sub_t[None, :]
        ca, cb = self.curves(cand_u.ravel())
        ca = ca.reshape(n_pts, 11, 3)
        cd = cb.reshape(n_pts, 11, 3) - ca
        cdd = np.maximum(np.einsum('ijk,ijk->ij', cd, cd), 1e-30)
        rel_f = points[:, None, :] - ca
        vf = np.clip(np.einsum('ijk,ijk->ij', rel_f, cd) / cdd, 0.0, 1.0)
        diff_f = rel_f - vf[:, :, None] * cd
        best_f = np.argmin(np.einsum('ijk,ijk->ij', diff_f, diff_f), axis=1)
        row_idx = np.arange(n_pts)
        lo = cand_u[row_idx, np.maximum(best_f - 1, 0)]
        hi = cand_u[row_idx, np.minimum(best_f + 1, 10)]

        # Level 3: golden-section reusing the surviving evaluation (1 curves() call/iter)
        m1 = hi - (hi - lo) * _PHI
        m2 = lo + (hi - lo) * _PHI
        d1 = self._dist_sq_at(points, m1)
        d2 = self._dist_sq_at(points, m2)
        for _ in range(36):
            if float((hi - lo).max()) < 1e-11:
                break
            nearer = d1 < d2
            hi_next = np.where(nearer, m2, hi)
            lo_next = np.where(nearer, lo, m1)
            m1_next = np.where(nearer, hi_next - (hi_next - lo_next) * _PHI, m2)
            m2_next = np.where(nearer, m1, lo_next + (hi_next - lo_next) * _PHI)
            u_eval = np.where(nearer, m1_next, m2_next)
            d_eval = self._dist_sq_at(points, u_eval)
            d1_next = np.where(nearer, d_eval, d2)
            d2_next = np.where(nearer, d1, d_eval)
            lo, hi, m1, m2, d1, d2 = lo_next, hi_next, m1_next, m2_next, d1_next, d2_next

        best = 0.5 * (lo + hi)
        _, v, q = self._at(points, best)
        return best, v, q

    def _dist_sq_at(self, p, u):
        """Squared distance from each point to the ruling at its u."""
        a, b = self.curves(u)
        d = b - a
        rel = p - a
        v = np.clip(np.einsum('ij,ij->i', rel, d) / np.maximum(np.einsum('ij,ij->i', d, d), 1e-30), 0.0, 1.0)
        diff = rel - v[:, None] * d
        return np.einsum('ij,ij->i', diff, diff)

    def _at(self, p, u):
        """(distance, v, point) from each point to the ruling at its u."""
        a, b = self.curves(u)
        d = b - a
        rel = p - a
        v = np.clip(np.einsum('ij,ij->i', rel, d) / np.maximum(np.einsum('ij,ij->i', d, d), 1e-30), 0.0, 1.0)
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
        su = ((1 - v[:, None]) * (a1 - a0) + v[:, None] * (b1 - b0)) / np.maximum((hi - lo)[:, None], 1e-30)
        n = np.cross(su, bm - am)
        length = np.linalg.norm(n, axis=1, keepdims=True)
        return np.divide(n, length, out=np.zeros_like(n), where=length > 0)


def _dedup(points, eps=1e-12):
    """Drop consecutive coincident points while keeping the exact first and last points."""
    points = np.asarray(points, dtype=float)
    if len(points) <= 2:
        return points
    keep = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > eps]
    keep[-1] = True
    out = points[keep]
    if len(out) >= 3 and np.linalg.norm(out[-1] - out[-2]) <= eps:
        out = np.vstack([out[:-2], out[-1:]])
    return out


def _strict_interior(interior):
    """Ensure interior knots lie strictly inside (0, 1) and are strictly increasing."""
    if len(interior) == 0:
        return np.asarray(interior, dtype=float)
    eps = 1e-9
    out = np.clip(np.asarray(interior, dtype=float), eps, 1.0 - eps)
    for i in range(1, len(out)):
        if out[i] <= out[i - 1]:
            out[i] = min(1.0 - eps * (len(out) - i), out[i - 1] + eps)
    for i in range(len(out) - 2, -1, -1):
        if out[i] >= out[i + 1]:
            out[i] = max(eps * (i + 1), out[i + 1] - eps)
    return out


def ruled_between(side_a, side_b, samples=None, control=None):
    """The ruled surface spanning two polylines that run the same way. Rulings join each
    point of A to the closest point of B ahead of the previous match (rulings of a
    chamfer run across it, so this tracks them where the sides differ in length; moving
    only forward stops a match jumping to a far stretch where the strip curls back)."""
    side_a, side_b = _dedup(side_a), _dedup(side_b)
    # Build from the side with more vertices: the surface passes through A's vertices
    # exactly, while B is matched at points on its chords.
    if len(side_b) > len(side_a):
        side_a, side_b = side_b, side_a
    # A's own vertices lie exactly on the true edge. A long gap between two of them is a
    # straight stretch (the tessellator added no points), so fill it with points on the
    # chord, or the cubic overshoots between distant points.
    a = side_a if samples is None and len(side_a) >= 4 else _resample(side_a, samples or 8)
    a, side_b = _densify(a), _densify(side_b)
    b = _march(side_b, a)
    a[0], a[-1], b[0], b[-1] = side_a[0], side_a[-1], side_b[0], side_b[-1]
    # Shared parameters: chord length along the average of the two sides.
    mid = (a + b) / 2
    step_len = np.linalg.norm(np.diff(mid, axis=0), axis=1)
    keep = np.r_[True, step_len > 1e-12]
    keep[-1] = True
    if not keep.all():
        a, b, mid = a[keep], b[keep], mid[keep]
        if len(mid) >= 3 and np.linalg.norm(mid[-1] - mid[-2]) <= 1e-12:
            a = np.vstack([a[:-2], a[-1:]])
            b = np.vstack([b[:-2], b[-1:]])
            mid = np.vstack([mid[:-2], mid[-1:]])
    n = len(a)
    chord = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(mid, axis=0), axis=1))]
    u = chord / max(chord[-1], 1e-30)
    count = n if control is None else min(n, max(2, int(control)))
    degree = min(3, max(1, count - 1))
    if control is None or n <= count:
        interior = _strict_interior([u[j:j + degree].mean() for j in range(1, n - degree)])
        knots = np.r_[np.zeros(degree + 1), interior, np.ones(degree + 1)]
        basis = basis_many(knots, degree, u, n)
        try:
            ca, cb = np.linalg.solve(basis, a), np.linalg.solve(basis, b)
        except np.linalg.LinAlgError:
            ca = np.linalg.lstsq(basis, a, rcond=None)[0]
            cb = np.linalg.lstsq(basis, b, rcond=None)[0]
        return RuledSurface(ca, cb, knots, degree)
    # `count` control points per side, with endpoints pinned explicitly (so closed rings
    # keep exact seam closure) and interior control points fitted by least squares. Knots
    # are spread by length and turning together, so tight bends get as many as long straights.
    step = np.diff(mid, axis=0)
    tangent = step / np.maximum(np.linalg.norm(step, axis=1, keepdims=True), 1e-30)
    turn = np.r_[0, np.arccos(np.clip(np.einsum('ij,ij->i', tangent[1:], tangent[:-1]), -1, 1)), 0]
    turn = (turn[:-1] + turn[1:]) / 2  # per segment
    weight = np.diff(u) + turn / max(turn.sum(), 1e-30)
    density = np.r_[0, np.cumsum(weight)] / max(weight.sum(), 1e-30)
    interior = _strict_interior(np.interp(np.linspace(0, 1, count - degree + 1)[1:-1], density, u))
    knots = np.r_[np.zeros(degree + 1), interior, np.ones(degree + 1)]
    basis = basis_many(knots, degree, u, count)

    def fit(side):
        if count <= 2:
            return np.vstack([side[:1], side[-1:]])
        rhs = side[1:-1] - np.outer(basis[1:-1, 0], side[0]) - np.outer(basis[1:-1, -1], side[-1])
        mid_c = np.linalg.lstsq(basis[1:-1, 1:-1], rhs, rcond=None)[0]
        return np.vstack([side[:1], mid_c, side[-1:]])

    return RuledSurface(fit(a), fit(b), knots, degree)


def _densify(points, most=600):
    """Split long segments into pieces about twice as long as the short ones. A cubic
    through points overshoots where the spacing jumps, e.g. from a long straight stretch
    into a tight bend."""
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    total = seg.sum()
    if total <= 0:
        return points
    step = max(2 * np.percentile(seg, 10), total / most)
    if step <= 0:
        return points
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

"""Exact surfaces and fitting them to points. Lengths in mm, directions are unit vectors."""

import itertools
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Plane:
    point: np.ndarray
    normal: np.ndarray
    kind = 'plane'

    def signed_distance(self, p):
        return (p - self.point) @ self.normal

    def distance(self, p):
        return np.abs(self.signed_distance(p))

    def normal_at(self, p):
        return np.tile(self.normal, (len(p), 1))


@dataclass(frozen=True)
class Cylinder:
    point: np.ndarray  # any point on the axis
    axis: np.ndarray
    radius: float
    kind = 'cylinder'

    def signed_distance(self, p):
        return _radial(p, self.point, self.axis)[1] - self.radius

    def distance(self, p):
        return np.abs(self.signed_distance(p))

    def normal_at(self, p):
        return _outward(p, self.point, self.axis)


@dataclass(frozen=True)
class Cone:
    apex: np.ndarray
    axis: np.ndarray  # points from the apex into the cone
    half_angle: float
    kind = 'cone'

    def signed_distance(self, p):
        h, rho = _radial(p, self.apex, self.axis)
        return rho * np.cos(self.half_angle) - h * np.sin(self.half_angle)

    def distance(self, p):
        return np.abs(self.signed_distance(p))

    def normal_at(self, p):
        return _outward(p, self.apex, self.axis) * np.cos(self.half_angle) - self.axis * np.sin(self.half_angle)


@dataclass(frozen=True)
class Sphere:
    center: np.ndarray
    radius: float
    kind = 'sphere'

    def signed_distance(self, p):
        return np.linalg.norm(p - self.center, axis=1) - self.radius

    def distance(self, p):
        return np.abs(self.signed_distance(p))

    def normal_at(self, p):
        d = p - self.center
        length = np.linalg.norm(d, axis=1, keepdims=True)
        return np.divide(d, length, out=np.zeros_like(d, dtype=float), where=length > 0)


@dataclass(frozen=True)
class Torus:
    center: np.ndarray
    axis: np.ndarray
    major_radius: float
    minor_radius: float
    kind = 'torus'

    def signed_distance(self, p):
        h, rho = _radial(p, self.center, self.axis)
        return np.hypot(rho - self.major_radius, h) - self.minor_radius

    def distance(self, p):
        return np.abs(self.signed_distance(p))

    def normal_at(self, p):
        d = p - (self.center + self.major_radius * _outward(p, self.center, self.axis))
        length = np.linalg.norm(d, axis=1, keepdims=True)
        return np.divide(d, length, out=np.zeros_like(d, dtype=float), where=length > 0)


def _radial(p, origin, axis):
    """Height along the axis and distance from it, for each point."""
    d = p - origin
    h = d @ axis
    return h, np.linalg.norm(d - np.outer(h, axis), axis=1)


def _outward(p, origin, axis):
    """Unit vectors pointing straight away from the axis, for each point."""
    d = p - origin
    r = d - np.outer(d @ axis, axis)
    length = np.linalg.norm(r, axis=1, keepdims=True)
    return np.divide(r, length, out=np.zeros_like(r, dtype=float), where=length > 0)


def _unit(v):
    v = np.asarray(v, dtype=float)
    length = np.linalg.norm(v)
    return np.divide(v, length, out=np.zeros_like(v), where=length > 0)


# --- fitting ------------------------------------------------------------------------------
# Inputs: `points` are the vertices to fit (CAD exports put these exactly on the surface);
# `normals`, `centres`, `weights` describe the flat facets the region is made of.

def fit_plane(points, weights=None):
    w = np.ones(len(points)) if weights is None else np.asarray(weights, dtype=float)
    if w.sum() <= 0:
        w = np.ones(len(points))
    centre = np.average(points, axis=0, weights=w)
    d = points - centre
    return Plane(centre, _smallest_eigvec((d * w[:, None]).T @ d))  # 3x3, so fast for any point count


def fit_sphere(points, weights=None):
    # |q|^2 = 2 c.q + k is linear in the centre c (relative to mean) and k = r^2 - |c|^2.
    w_raw = np.ones(len(points)) if weights is None else np.asarray(weights, dtype=float)
    if w_raw.sum() <= 0:
        w_raw = np.ones(len(points))
    w = np.sqrt(np.maximum(w_raw, 0.0))[:, None]
    mean = points.mean(axis=0)
    q = points - mean
    a = np.hstack([2 * q, np.ones((len(q), 1))])
    sol = np.linalg.lstsq(a * w, (q ** 2).sum(axis=1) * w[:, 0], rcond=None)[0]
    c = sol[:3]
    r2 = max(float(sol[3] + c @ c), 0.0)
    return Sphere(mean + c, float(np.sqrt(r2)))


def fit_axial(points, normals, centres, weights):
    """Candidate cylinders and cones; empty when the facets don't pin down an axis.

    Cylinder normals are all perpendicular to the axis; cone normals all make the same
    angle with it. Every facet normal also passes through the axis, which locates it.
    """
    w_1d = np.asarray(weights, dtype=float)
    if w_1d.sum() <= 0:
        w_1d = np.ones(len(normals))
    w = w_1d[:, None]
    axes = [_smallest_eigvec((normals * w).T @ normals)]  # cylinder: n . axis = 0
    if len(normals) >= 3:
        d = normals - (normals * w).sum(axis=0) / w.sum()
        axes.append(_smallest_eigvec((d * w).T @ d))  # cone: n . axis = constant
    return [f for a in axes for f in _axial_given_axis(points, normals, centres, w_1d, a)]


def _axis_point(normals, centres, weights, a):
    """The point on an axis of direction a closest to every facet's normal line, within
    the plane normal to a (every normal of a surface of revolution meets its axis); None
    if the normals don't pin it down."""
    proj = np.eye(3) - np.outer(a, a)
    m = normals @ proj
    keep = np.linalg.norm(m, axis=1) > 1e-6
    if keep.sum() < 2:
        return None
    m = m[keep] / np.linalg.norm(m[keep], axis=1, keepdims=True)
    q = proj[None] - m[:, :, None] * m[:, None, :]  # removes the normal's own direction
    wk = weights[keep]
    if wk.sum() <= 0:
        wk = np.ones(int(keep.sum()))
    wq = q * wk[:, None, None]
    return np.linalg.lstsq(wq.sum(axis=0), np.einsum('kij,kj->i', wq, centres[keep]), rcond=None)[0]


def _axial_given_axis(points, normals, centres, weights, a):
    c = _axis_point(normals, centres, weights, a)
    if c is None:
        return []
    h, rho = _radial(points, c, a)
    fits = [Cylinder(c, a, float(rho.mean()))]
    if len(h) >= 2:
        h_mean, rho_mean = float(h.mean()), float(rho.mean())
        dh = h - h_mean
        denom = float(dh @ dh)
        if denom > 1e-18 * max(1.0, rho_mean ** 2):
            slope = float(dh @ (rho - rho_mean)) / denom
            r0 = rho_mean - slope * h_mean
            if abs(slope) > 1e-9:
                direction = a if slope > 0 else -a
                apex = c - a * (r0 / slope)
                fits.append(Cone(apex, direction, float(np.arctan(abs(slope)))))
    return fits


def fit_torus(points, normals, centres, weights):
    """Candidate tori, best first: a fillet along a curved edge. Their axes run along the
    part's axes and diagonals, as on machined parts. For each, the axis line is located
    from the facet normals; in the plane through the axis the points then lie on a
    circle, the fillet's cross-section."""
    found = []
    for a in NICE[:len(NICE) // 2]:  # each direction once
        c = _axis_point(normals, centres, weights, a)
        if c is None:
            continue
        h, rho = _radial(points, c, a)
        rho_m, h_m = float(rho.mean()), float(h.mean())
        dr, dh = rho - rho_m, h - h_m
        sol = np.linalg.lstsq(np.c_[2 * dr, 2 * dh, np.ones(len(h))], dr ** 2 + dh ** 2, rcond=None)[0]
        r2 = max(float(sol[2] + sol[0] ** 2 + sol[1] ** 2), 0.0)
        minor = float(np.sqrt(r2))
        major = float(rho_m + sol[0])
        hc = float(h_m + sol[1])
        if not 0 < minor < major:
            continue  # only ring tori: the tube doesn't cross the axis
        found.append(Torus(c + hc * a, a, major, minor))
    return sorted(found, key=lambda t: t.distance(points).max())


def _smallest_eigvec(m):
    return np.linalg.eigh(m)[1][:, 0]


NEAR_MISS = 50  # fits within this many tolerances get polished
ALIGNED = np.radians(1.0)  # an axis this close to an axis or diagonal of the part is aligned
NICE = np.array([v for v in itertools.product((-1, 0, 1), repeat=3) if any(v)], float)
NICE /= np.linalg.norm(NICE, axis=1, keepdims=True)  # axes, face and body diagonals


def _effective_radius(s, points):
    if s.kind == 'cone':
        return float(np.median(_radial(points, s.apex, s.axis)[1]))
    if s.kind == 'torus':
        return float(s.major_radius)
    return float(getattr(s, 'radius', 0.0))


def _valid(s):
    if s.kind == 'cylinder':
        return s.radius > 0 and np.linalg.norm(s.axis) > 0.5
    if s.kind == 'cone':
        return 0 < s.half_angle < np.pi / 2 and np.linalg.norm(s.axis) > 0.5
    if s.kind == 'torus':
        return 0 < s.minor_radius < s.major_radius and np.linalg.norm(s.axis) > 0.5
    return True


def fit_curved(points, normals, centres, weights, tol, max_radius=np.inf):
    """The curved surface that fits every point within tol, or None. A cylinder or cone
    whose axis lies along the part's axes or diagonals wins over any other; then the
    simplest shape.
    Radii beyond max_radius are rejected: a slightly wavy flat area fits a sphere the
    size of a building, and a plane is what it is."""
    found = fit_axial(points, normals, centres, weights) + [fit_sphere(points)]
    found = [s for s in found if _effective_radius(s, points) <= max_radius]
    # Facet normals only approximate the surface normal on irregular triangulations;
    # polish near-misses on the vertices themselves. A fit far off isn't a near miss:
    # the points aren't on one such surface, and polishing it would only cost time.
    refined = []
    for s in found:
        d = float(s.distance(points).max())
        if s.kind in _PARAMS and tol < d <= NEAR_MISS * tol:
            s = refine(s, points)
            if _effective_radius(s, points) > max_radius:
                continue
            d = float(s.distance(points).max())
        refined.append((s, d))
    # Vertices on just a few rings (long strip facets along a cylinder) fit a sphere
    # through those rings as well as the cylinder; the facets between tell them apart:
    # a fit near the vertices whose facets lie far closer rules the other out.
    off = [float(np.median(s.distance(centres))) for s, _ in refined]
    best = min([o for (_, d), o in zip(refined, off) if d <= 2 * tol], default=np.inf)
    good = [(s, d) for (s, d), o in zip(refined, off) if o <= max(tol, 3 * best) and d <= tol]
    # Machined and printed parts run their axes along the part's own directions: where
    # an aligned fit exists, a skewed one that happens to fit too is a coincidence.
    aligned = [(s, d) for s, d in good if s.kind in ('cylinder', 'cone') and np.abs(NICE @ s.axis).max() > np.cos(ALIGNED)]
    order = {'cylinder': 0, 'cone': 1, 'sphere': 2, 'torus': 3}
    winner = min(aligned or good, key=lambda sd: (order[sd[0].kind], sd[1]), default=None)
    return None if winner is None else winner[0]


# How to turn a surface into a parameter vector and back, for refine().
_PARAMS = {
    'cylinder': (lambda s: np.r_[s.point, s.axis, s.radius],
                 lambda x: Cylinder(x[:3], _unit(x[3:6]), float(x[6]))),
    'cone': (lambda s: np.r_[s.apex, s.axis, s.half_angle], lambda x: _cone(x)),
    'torus': (lambda s: np.r_[s.center, s.axis, s.major_radius, s.minor_radius],
              lambda x: Torus(x[:3], _unit(x[3:6]), float(x[6]), float(x[7]))),
}


def _cone(x):
    # A negative angle is the same cone with the axis flipped.
    sign = 1.0 if x[6] >= 0 else -1.0
    return Cone(x[:3], sign * _unit(x[3:6]), float(abs(x[6])))


def _residual_and_jacobian(kind, x, points):
    """Exact signed-distance residual and analytic Jacobian d(signed_distance)/dx for
    Cylinder, Cone, and Torus, sharing (d, h, r_vec, rho) intermediates."""
    n = len(points)
    a_raw = x[3:6]
    a_len = float(np.linalg.norm(a_raw))
    if a_len <= 0.0:
        return np.full(n, np.nan), np.full((n, len(x)), np.nan)
    u = a_raw / a_len
    d = points - x[:3]
    h = d @ u
    r_vec = d - np.outer(h, u)
    rho = np.linalg.norm(r_vec, axis=1)
    r_hat = np.divide(r_vec, rho[:, None], out=np.zeros_like(r_vec), where=rho[:, None] > 0.0)

    if kind == 'cylinder':
        f = rho - x[6]
        jac = np.empty((n, 7), dtype=np.float64)
        jac[:, :3] = -r_hat
        jac[:, 3:6] = -(h / a_len)[:, None] * r_hat
        jac[:, 6] = -1.0
        return f, jac

    if kind == 'cone':
        # f = rho * cos(alpha) - h * sin(alpha) matches _cone(x).signed_distance for all alpha.
        s = float(np.sin(x[6]))
        c = float(np.cos(x[6]))
        f = rho * c - h * s
        jac = np.empty((n, 7), dtype=np.float64)
        jac[:, :3] = -c * r_hat + s * u[None, :]
        k_val = -(c * h + s * rho)
        jac[:, 3:6] = (k_val / a_len)[:, None] * r_hat
        jac[:, 6] = k_val
        return f, jac

    if kind == 'torus':
        u_r = rho - x[6]
        q = np.hypot(u_r, h)
        alpha_r = np.divide(u_r, q, out=np.zeros_like(q), where=q > 0.0)
        alpha_h = np.divide(h, q, out=np.zeros_like(q), where=q > 0.0)
        f = q - x[7]
        jac = np.empty((n, 8), dtype=np.float64)
        jac[:, :3] = -alpha_r[:, None] * r_hat - alpha_h[:, None] * u[None, :]
        # alpha_h * rho - alpha_r * h simplifies algebraically to R * h / q.
        jac[:, 3:6] = np.divide(x[6] * h, q * a_len, out=np.zeros_like(q), where=q > 0.0)[:, None] * r_hat
        jac[:, 6] = -alpha_r
        jac[:, 7] = -1.0
        return f, jac

    raise KeyError(kind)


def refine(surface, points, iterations=10, weights=None):
    """Gauss-Newton on the points' (weighted) signed distances, from a close starting fit.
    Uses closed-form analytic Jacobians and small normal-equation eigensolves (7x7 / 8x8).
    Stops once a step barely helps: Gauss-Newton converges in a few steps when it's going to."""
    if len(points) == 0:
        return surface
    kind = surface.kind
    pack, unpack = _PARAMS[kind]
    w_raw = np.ones(len(points)) if weights is None else np.asarray(weights, dtype=float)
    if w_raw.sum() <= 0:
        w_raw = np.ones(len(points))
    w = np.sqrt(np.maximum(w_raw, 0.0))
    x = pack(surface)
    f, jac_raw = _residual_and_jacobian(kind, x, points)
    r = w * f
    cost = float(r @ r)
    rcond_sq = 1e-12  # matches rcond=1e-6 on singular values of J
    for _ in range(iterations):
        jac = jac_raw * w[:, None]
        if not (np.isfinite(r).all() and np.isfinite(jac).all()):
            break
        # Solve the small 7x7 or 8x8 normal system H step = -J^T r with truncated eigensolve;
        # drops null directions (sliding along axis, axis length) like lstsq(rcond=1e-6).
        H = jac.T @ jac
        g = jac.T @ (-r)
        if not (np.isfinite(H).all() and np.isfinite(g).all()):
            break
        try:
            evals, evecs = np.linalg.eigh(H)
        except np.linalg.LinAlgError:
            break
        max_ev = float(evals[-1]) if len(evals) else 0.0
        if max_ev <= 0.0 or not np.isfinite(max_ev):
            break
        inv_ev = np.where(evals > rcond_sq * max_ev, 1.0 / np.maximum(evals, 1e-300), 0.0)
        step = evecs @ (inv_ev * (evecs.T @ g))
        if not np.isfinite(step).all():
            break
        # Halve the step until it actually helps and stays geometrically valid.
        for _ in range(8):
            cand = unpack(x + step)
            if _valid(cand):
                trial_r = w * cand.signed_distance(points)
                trial = float(trial_r @ trial_r)
                if trial < cost:
                    break
            step = step / 2
        else:
            break
        improved = cost - trial
        x = pack(cand)
        cost = trial
        if improved <= 1e-6 * cost or np.abs(step).max() < 1e-12:
            break
        f, jac_raw = _residual_and_jacobian(kind, x, points)
        r = w * f
    return unpack(x)


def project(surfaces, points, rcond=0.0, iterations=30):
    """The points nearest `points` that lie on every surface (Gauss-Newton; each surface's
    normal is the gradient of its signed distance). Used to snap corners and edge samples
    onto the surfaces that meet there. Where the surfaces' normals span less than rcond
    of a full turn (faces meeting almost tangentially, which barely pin a point down
    sideways), the point stays at the compromise nearest it instead of running off."""
    p = np.array(points, dtype=float, ndmin=2)
    if len(p) == 0 or not surfaces:
        return p
    for _ in range(iterations):
        r = np.stack([s.signed_distance(p) for s in surfaces], axis=1)
        jac = np.stack([s.normal_at(p) for s in surfaces], axis=1)
        if not (np.isfinite(r).all() and np.isfinite(jac).all()):
            break
        try:
            u, sv, vt = np.linalg.svd(jac, full_matrices=False)
        except np.linalg.LinAlgError:
            break
        inv = np.where(sv > max(rcond, 1e-12) * sv[:, :1], 1 / np.maximum(sv, 1e-300), 0.0)
        step = np.einsum('nmi,nm,nkm,nk->ni', vt, inv, u, r)
        if not np.isfinite(step).all():
            break
        p = p - step
        if np.abs(step).max() < 1e-10:
            break
    return p


def from_brep(face):
    """A surface from a part.json face, or None for freeform (NURBS) faces."""
    p, kind = face['params'], face['type']
    if kind == 'plane':
        return Plane(np.array(p['origin_mm']), _unit(np.array(p['normal'])))
    if kind == 'sphere':
        return Sphere(np.array(p['origin_mm']), p['radius_mm'])
    if kind not in ('cylinder', 'cone', 'torus'):
        return None
    origin, axis = np.array(p['origin_mm']), _unit(np.array(p['axis']))
    if kind == 'cylinder':
        return Cylinder(origin, axis, p['radius_mm'])
    if kind == 'torus':
        return Torus(origin, axis, p['majorRadius_mm'], p['minorRadius_mm'])
    # Fusion's cone: radius at origin, growing by tan(halfAngle) per unit along axis.
    k = np.tan(p['halfAngle_rad'])
    if abs(k) <= 1e-12:
        return Cylinder(origin, axis, p['radius_mm']) if p['radius_mm'] > 0 else None
    direction = axis if k > 0 else -axis
    return Cone(origin - axis * (p['radius_mm'] / k), direction, float(np.arctan(abs(k))))

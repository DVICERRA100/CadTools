"""Freeform faces: smooth areas no plane, cylinder, cone or sphere fits, as one bicubic
B-spline surface each.

Segmentation slices such an area into many small standard faces that meet with small
kinks (exact faces meeting tangentially meet at ~0 degrees). merge_freeform() finds those
kinked groups and, where one smooth surface fits a whole group, replaces it with a single
freeform face.
"""

from collections import Counter
from dataclasses import dataclass

import numpy as np

from .bspline import basis_and_deriv_many, basis_many
from .primitives import ALIGNED, fit_axial, fit_curved, fit_plane, fit_sphere, fit_torus, refine
from .regions import connected_labels, group_indices
from .units import scaled_tolerance

KINK = (0.1, 10.0)  # degrees: joins in this range are between slices of one smooth area
SLICE = 0.3  # a face fitting its surface worse than this x tol is a slice, not exact...
SMOOTH_SHARE = 0.5  # ...when less than this share of its misfit is scatter
INTENT = 4.0  # slices join into one standard surface within this x the export's scatter...
MIN_SPAN = 30.0  # ...and, if curved, only when their facets turn by this many degrees
DIVISIONS = (4, 8, 14, 22, 32, 44)  # control-point divisions along the longer side, tried in turn
MAX_GRID = 60  # control points per direction
MOST_POINTS = 4000  # points used in the least-squares solve (all are checked)
SMOOTHINGS = (1e-3, 1e-2, 1e-1)  # control-net smoothing weights, relative to the data; tried in turn
MIN_FACING = 0.15  # |cos| between facets and the base below which the base is too grazing
MAX_SPLITS = 3  # a group that won't fit as one surface is halved up to this many times
MIN_PIECE = 40  # triangles; smaller pieces stay as the slices they were


@dataclass(frozen=True, eq=False)
class FreeformSurface:
    control: np.ndarray  # (nu, nv, 3)
    knots_u: np.ndarray
    knots_v: np.ndarray
    degree: int = 3
    kind = 'freeform'

    def evaluate(self, u, v):
        nu, nv, _ = self.control.shape
        bu = basis_many(self.knots_u, self.degree, np.atleast_1d(u), nu)
        bv = basis_many(self.knots_v, self.degree, np.atleast_1d(v), nv)
        tmp_v = np.einsum('kj,ijd->kid', bv, self.control)
        return np.einsum('ki,kid->kd', bu, tmp_v)

    def evaluate_and_derivs(self, u, v):
        """Return (S, dS/du, dS/dv) each of shape (K, 3) using exact B-spline derivatives."""
        nu, nv, _ = self.control.shape
        bu, dbu = basis_and_deriv_many(self.knots_u, self.degree, np.atleast_1d(u), nu)
        bv, dbv = basis_and_deriv_many(self.knots_v, self.degree, np.atleast_1d(v), nv)
        tmp_v = np.einsum('kj,ijd->kid', bv, self.control)
        tmp_dv = np.einsum('kj,ijd->kid', dbv, self.control)
        s = np.einsum('ki,kid->kd', bu, tmp_v)
        su = np.einsum('ki,kid->kd', dbu, tmp_v)
        sv = np.einsum('ki,kid->kd', bu, tmp_dv)
        return s, su, sv

    def _closest_with_point(self, points, iterations=8):
        """(u, v, S(u, v)) of the nearest surface point using a 2-level coarse-to-fine grid
        followed by Gauss-Newton with analytic B-spline derivatives."""
        if not hasattr(self, '_coarse_grid'):
            fine_n = int(np.clip(6 * max(self.control.shape[:2]), 40, 240))
            coarse_n = min(fine_n, max(16, int(np.ceil(np.sqrt(fine_n) * 2.5))))
            g = np.linspace(0.0, 1.0, coarse_n)
            uu, vv = np.meshgrid(g, g, indexing='ij')
            gu, gv = uu.ravel(), vv.ravel()
            gp = self.evaluate(gu, gv)
            step = 1.0 / max(coarse_n - 1, 1)
            object.__setattr__(self, '_coarse_grid', (gu, gv, gp, step))
        gu, gv, gp, coarse_step = self._coarse_grid
        points = np.atleast_2d(np.asarray(points, dtype=np.float64))
        n_pts = len(points)
        if n_pts == 0:
            return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64), np.empty((0, 3), dtype=np.float64)

        # Level 1: coarse grid search (squared distance, no sqrt)
        start = np.empty(n_pts, dtype=np.int64)
        for k in range(0, n_pts, 64):
            diff = points[k:k + 64, None, :] - gp[None, :, :]
            start[k:k + 64] = np.argmin(np.einsum('ijk,ijk->ij', diff, diff), axis=1)

        # Level 2: 5x5 local fine refinement around each point's winning coarse cell
        u0 = gu[start]
        v0 = gv[start]
        offs = np.linspace(-coarse_step, coarse_step, 5)
        ou, ov = np.meshgrid(offs, offs, indexing='ij')
        ou, ov = ou.ravel(), ov.ravel()  # (25,)
        cand_u = np.clip(u0[:, None] + ou[None, :], 0.0, 1.0)
        cand_v = np.clip(v0[:, None] + ov[None, :], 0.0, 1.0)
        cand_s = self.evaluate(cand_u.ravel(), cand_v.ravel()).reshape(n_pts, 25, 3)
        diff2 = points[:, None, :] - cand_s
        best_local = np.argmin(np.einsum('ijk,ijk->ij', diff2, diff2), axis=1)
        row_idx = np.arange(n_pts)
        u = cand_u[row_idx, best_local].copy()
        v = cand_v[row_idx, best_local].copy()
        s = cand_s[row_idx, best_local].copy()
        r = points - s
        r_sq = np.einsum('ij,ij->i', r, r)

        # Level 3: Gauss-Newton polish with analytic B-spline derivatives
        for _ in range(iterations):
            s_cur, su, sv = self.evaluate_and_derivs(u, v)
            r = points - s_cur
            a11 = np.einsum('ij,ij->i', su, su)
            a12 = np.einsum('ij,ij->i', su, sv)
            a22 = np.einsum('ij,ij->i', sv, sv)
            b1 = np.einsum('ij,ij->i', su, r)
            b2 = np.einsum('ij,ij->i', sv, r)
            det = a11 * a22 - a12 * a12
            ok = np.abs(det) > 1e-30
            safe_det = np.where(ok, det, 1.0)
            du = np.where(ok, (a22 * b1 - a12 * b2) / safe_det, 0.0)
            dv = np.where(ok, (a11 * b2 - a12 * b1) / safe_det, 0.0)
            nu_p = np.clip(u + du, 0.0, 1.0)
            nv_p = np.clip(v + dv, 0.0, 1.0)
            ns = self.evaluate(nu_p, nv_p)
            nr = points - ns
            nr_sq = np.einsum('ij,ij->i', nr, nr)
            better = nr_sq < r_sq
            if not better.any():
                break
            u = np.where(better, nu_p, u)
            v = np.where(better, nv_p, v)
            s = np.where(better[:, None], ns, s_cur)
            r_sq = np.where(better, nr_sq, r_sq)
            if max(float(np.abs(du[better]).max()), float(np.abs(dv[better]).max())) < 1e-10:
                break
        return u, v, s

    def closest(self, points, iterations=8):
        """(u, v) of the nearest surface point for each point."""
        u, v, _ = self._closest_with_point(points, iterations=iterations)
        return u, v

    def distance(self, points):
        _, _, s = self._closest_with_point(points)
        return np.linalg.norm(np.atleast_2d(points) - s, axis=1)

    def signed_distance(self, points):
        u, v, s = self._closest_with_point(points)
        return np.einsum('ij,ij->i', np.atleast_2d(points) - s, self._normal(u, v))

    def normal_at(self, points):
        u, v, _ = self._closest_with_point(points)
        return self._normal(u, v)

    def _normal(self, u, v):
        """dS/du x dS/dv (the NURBS's own analytic normal)."""
        _, su, sv = self.evaluate_and_derivs(u, v)
        n = np.cross(su, sv)
        length = np.linalg.norm(n, axis=1, keepdims=True)
        return np.divide(n, length, out=np.zeros_like(n), where=length > 0)


def fit_freeform(points, normals, centres, weights, tol):
    """The sparsest bicubic surface fitting every point within tol, or None.

    The points are parametrised over a base shape: the plane, cylinder, cone or sphere
    that fits them best without the area folding over it (every facet faces the same
    side of the base). A fillet wrapping round a corner folds over any plane but not
    over the cylinder along it. Control-point spacing is the same along both directions,
    so a long thin band gets many points along it and few across.

    The facets' centres are fitted too: a long thin facet has no vertex along its
    middle, and a surface fitted to vertices alone can bulge there by millimetres.
    """
    points = np.vstack([points, centres])
    pick = np.linspace(0, len(points) - 1, min(len(points), MOST_POINTS)).astype(int)
    for base in _bases(points, normals, centres, weights):
        uv = _coordinates(base, points)
        lo, span = uv.min(axis=0), np.maximum(np.ptp(uv, axis=0), 1e-9)
        uv = (uv - lo) / span
        for divisions in DIVISIONS:
            spacing = span.max() / divisions
            nu, nv = (int(np.clip(np.ceil(span[k] / spacing) + 3, 4, MAX_GRID)) for k in (0, 1))
            if nu * nv > len(pick):
                break  # the smoothing term settles what the points leave open
            prep = _prepare_grid(points[pick], uv[pick], nu, nv)
            for smoothing in SMOOTHINGS:
                surface = _solve_grid(prep, nu, nv, smoothing)
                # The surface point at each point's own parameter is at least as far as
                # the nearest one, so this check is conservative and needs no search.
                at = surface.evaluate(uv[:, 0], uv[:, 1])
                if np.linalg.norm(at - points, axis=1).max() > tol:
                    break  # more smoothing only fits worse
                if not folds(surface):
                    return surface
                # Folds come from corners of the rectangle no points pin down; more
                # smoothing flattens them.
    return None


def folds(surface, samples=41):
    """Whether the surface's normal flips or vanishes anywhere on its full parameter
    rectangle. The kernel checks the untrimmed surface, so corners outside the face
    count too."""
    g = np.linspace(0, 1, samples)
    uu, vv = np.meshgrid(g, g, indexing='ij')
    _, su, sv = surface.evaluate_and_derivs(uu.ravel(), vv.ravel())
    n = np.cross(su, sv)
    length = np.linalg.norm(n, axis=1)
    med = float(np.median(length))
    if not np.isfinite(med) or med <= 1e-15 or length.min() < 1e-3 * med:
        return True
    n = (n / length[:, None]).reshape(samples, samples, 3)
    along_u = np.einsum('ijk,ijk->ij', n[1:], n[:-1])
    along_v = np.einsum('ijk,ijk->ij', n[:, 1:], n[:, :-1])
    return bool(along_u.min() < 0.3 or along_v.min() < 0.3)


def _bases(points, normals, centres, weights):
    """Candidate base surfaces the area doesn't fold over or graze, squarest first. How
    well a base itself fits doesn't matter: the spline does the fitting, the base only
    lays out the parameters, and a grazing base stretches them."""
    candidates = [fit_plane(points), fit_sphere(points)]
    pick = np.linspace(0, len(normals) - 1, min(len(normals), 2000)).astype(int)
    candidates += fit_axial(points, normals[pick], centres[pick], weights[pick])
    usable = []
    for base in candidates:
        if not np.isfinite(getattr(base, 'radius', 1.0)) or getattr(base, 'radius', 1.0) <= 0:
            continue
        facing = np.einsum('ij,ij->i', normals, base.normal_at(centres))
        if facing.min() * facing.max() <= 0:
            continue  # folds over this base
        squareness = np.abs(facing).min()
        if squareness >= MIN_FACING:
            usable.append((squareness, base))
    return [base for _, base in sorted(usable, key=lambda sb: -sb[0])]


def _coordinates(base, points):
    """Arc-length-like 2D coordinates of points over the base surface."""
    if base.kind == 'plane':
        e1 = np.cross(base.normal, [1.0, 0, 0] if abs(base.normal[0]) < 0.9 else [0, 1.0, 0])
        e1 /= np.linalg.norm(e1)
        return np.c_[(points - base.point) @ e1, (points - base.point) @ np.cross(base.normal, e1)]
    if base.kind == 'sphere':
        d = points - base.center
        pole = -d.mean(axis=0)
        pnorm = np.linalg.norm(pole)
        pole = pole / pnorm if pnorm > 1e-12 else np.array([0.0, 0.0, 1.0])
        e1 = np.cross(pole, [1.0, 0, 0] if abs(pole[0]) < 0.9 else [0, 1.0, 0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(pole, e1)
        lon = _unwrap(np.arctan2(d @ e2, d @ e1))
        dnorm = np.maximum(np.linalg.norm(d, axis=1), 1e-30)
        lat = np.arccos(np.clip(d @ pole / dnorm, -1, 1))
        return np.c_[lon * base.radius, lat * base.radius]
    origin = base.point if base.kind == 'cylinder' else base.center if base.kind == 'torus' else base.apex
    axis = base.axis
    e1 = np.cross(axis, [1.0, 0, 0] if abs(axis[0]) < 0.9 else [0, 1.0, 0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    d = points - origin
    h = d @ axis
    rho = np.linalg.norm(d - np.outer(h, axis), axis=1)
    theta = _unwrap(np.arctan2(d @ e2, d @ e1))
    if base.kind == 'torus':  # round the axis, and round the tube
        return np.c_[theta * base.major_radius, _unwrap(np.arctan2(h, rho - base.major_radius)) * base.minor_radius]
    return np.c_[theta * np.median(rho), h]


def _unwrap(angles):
    """Angles shifted so the patch doesn't straddle the seam: the seam goes in the
    largest gap."""
    order = np.sort(angles)
    gaps = np.diff(np.r_[order, order[0] + 2 * np.pi])
    seam = order[np.argmax(gaps)] + gaps.max() / 2
    return (angles - seam) % (2 * np.pi)


def _laplacian_matrix(nu, nv):
    """4-neighbor graph Laplacian L on a (nu, nv) control grid (only used on lstsq fallback)."""
    m = nu * nv
    idx = np.arange(m).reshape(nu, nv)
    L = np.zeros((m, m), dtype=np.float64)
    if nu > 1:
        ai, bi = idx[:-1, :].ravel(), idx[1:, :].ravel()
        L[ai, bi] = -1.0
        L[bi, ai] = -1.0
        np.add.at(L, (ai, ai), 1.0)
        np.add.at(L, (bi, bi), 1.0)
    if nv > 1:
        aj, bj = idx[:, :-1].ravel(), idx[:, 1:].ravel()
        L[aj, bj] = -1.0
        L[bj, aj] = -1.0
        np.add.at(L, (aj, aj), 1.0)
        np.add.at(L, (bj, bj), 1.0)
    return L


def _laplacian_gram(nu, nv):
    """Exact L.T @ L assembled directly in O(m) via 2D grid stencil indexing."""
    m = nu * nv
    idx = np.arange(m).reshape(nu, nv)
    deg = np.zeros((nu, nv), dtype=np.float64)
    if nu > 1:
        deg[:-1, :] += 1.0
        deg[1:, :] += 1.0
    if nv > 1:
        deg[:, :-1] += 1.0
        deg[:, 1:] += 1.0
    deg_flat = deg.ravel()
    ltl = np.zeros((m, m), dtype=np.float64)
    flat = np.arange(m)
    ltl[flat, flat] = deg_flat * (deg_flat + 1.0)
    if nu > 1:
        a, b = idx[:-1, :].ravel(), idx[1:, :].ravel()
        w = -(deg_flat[a] + deg_flat[b])
        ltl[a, b] = w
        ltl[b, a] = w
    if nv > 1:
        a, b = idx[:, :-1].ravel(), idx[:, 1:].ravel()
        w = -(deg_flat[a] + deg_flat[b])
        ltl[a, b] = w
        ltl[b, a] = w
    if nu > 1 and nv > 1:
        a, b = idx[:-1, :-1].ravel(), idx[1:, 1:].ravel()
        ltl[a, b] = 2.0
        ltl[b, a] = 2.0
        a, b = idx[1:, :-1].ravel(), idx[:-1, 1:].ravel()
        ltl[a, b] = 2.0
        ltl[b, a] = 2.0
    if nu > 2:
        a, b = idx[:-2, :].ravel(), idx[2:, :].ravel()
        ltl[a, b] = 1.0
        ltl[b, a] = 1.0
    if nv > 2:
        a, b = idx[:, :-2].ravel(), idx[:, 2:].ravel()
        ltl[a, b] = 1.0
        ltl[b, a] = 1.0
    return ltl


def _prepare_grid(points, uv, nu, nv):
    """Precompute knot vectors, normal-equation Gram matrices, and stencil L^T L once per (nu, nv)."""
    ku = np.r_[np.zeros(4), np.linspace(0, 1, nu - 2)[1:-1], np.ones(4)]
    kv = np.r_[np.zeros(4), np.linspace(0, 1, nv - 2)[1:-1], np.ones(4)]
    a = _design(ku, kv, nu, nv, uv)
    mean = points.mean(axis=0)
    q = points - mean
    ata_base = a.T @ a
    atq = a.T @ q
    ltl = _laplacian_gram(nu, nv)
    return ku, kv, a, mean, q, ata_base, atq, ltl


def _solve_grid(prep, nu, nv, smoothing):
    ku, kv, a, mean, q, ata_base, atq, ltl = prep
    m = nu * nv
    weight = smoothing * np.sqrt(len(q) / m)
    ata = ata_base + (weight * weight) * ltl
    try:
        chol = np.linalg.cholesky(ata)
        diag = np.diag(chol)
        if not np.isfinite(diag).all() or diag.max() <= 0.0 or diag.min() <= 1e-6 * diag.max():
            raise np.linalg.LinAlgError
        y = np.linalg.solve(chol, atq)
        control = mean + np.linalg.solve(chol.T, y)
        if not np.isfinite(control).all():
            raise np.linalg.LinAlgError
    except np.linalg.LinAlgError:
        L = _laplacian_matrix(nu, nv)
        system = np.vstack([a, weight * L])
        rhs = np.vstack([q, np.zeros((m, 3))])
        control = mean + np.linalg.lstsq(system, rhs, rcond=None)[0]
    return FreeformSurface(control.reshape(nu, nv, 3), ku, kv)


def _fit_grid(points, uv, nu, nv, smoothing):
    return _solve_grid(_prepare_grid(points, uv, nu, nv), nu, nv, smoothing)


def _design(ku, kv, nu, nv, uv):
    bu = basis_many(ku, 3, uv[:, 0], nu)
    bv = basis_many(kv, 3, uv[:, 1], nv)
    return (bu[:, :, None] * bv[:, None, :]).reshape(len(uv), -1)


def merge_freeform(mesh, segmentation, tol=None):
    """The segmentation with each group of kink-joined slices that no single standard
    surface fits, but one smooth surface does, replaced by one freeform face.

    A slice is a face that only just fits its standard surface: exact faces fit to the
    export's precision, but a plane or cylinder squeezed onto part of a freeform area
    sits near the tolerance. Exact faces can meet at shallow angles too (a cylinder
    running into a cone), so only slices join groups. A slice's misfit is a smooth bow;
    a noisy export scatters flat faces off their plane by as much, but not smoothly (see
    scatter), and those stay exact. A fitted piece that one standard surface would fit,
    or that covers a single face, is pointless and its faces stay as they were.

    Before any of that, a group is split into planes, cylinders, cones and spheres where
    it can be (see _primitive_pieces): two clean shapes meeting at a shallow angle (a
    chamfer running into the cone round its corner) also look like slices. Real shapes
    fit tighter than slices do, so pieces grow within the slice limit (or the export's
    scatter), or within the fit tolerance if that halves the face count, and must cover
    nearly the whole group."""
    from .chamfers import _face_borders  # shared face-angle measurement
    tol = scaled_tolerance(mesh.diagonal, 2e-4) if tol is None else tol
    fit_tol = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 5e-5))
    labels, surfaces = segmentation.labels, list(segmentation.surfaces)
    _, angle = _face_borders(mesh, segmentation)
    lo, hi = KINK
    areas = mesh.triangle_areas()
    face_tris = group_indices(labels, len(surfaces))
    slice_ = [_is_slice(mesh, face_tris[i], s, SLICE * fit_tol) for i, s in enumerate(surfaces)]
    normals = mesh.triangle_normals()
    centres = mesh.triangle_centres()
    # Segmentation already joined whatever one surface fits within fit_tol; on a noisy
    # export, slices may still join within the larger allowance its scatter calls for.
    if intent_tolerance(mesh, segmentation) > fit_tol:
        labels, surfaces, slice_, angle = _merge_into_standard(
            mesh, labels, surfaces, slice_, angle, normals, centres, areas,
            intent_tolerance(mesh, segmentation))
        face_tris = group_indices(labels, len(surfaces))
    joins = [k for k, a in angle.items() if lo < a < hi and slice_[k[0]] and slice_[k[1]]]
    group = connected_labels(len(surfaces), joins)
    _absorb_islands(group, angle, surfaces)
    out = labels.copy()
    for faces in group_indices(group):
        if len(faces) < 2:
            continue
        tris = np.concatenate([face_tris[f] for f in faces])
        points = mesh.vertices[np.unique(mesh.triangles[tris])]
        if _one_standard_surface(points, normals[tris], centres[tris], areas[tris], fit_tol):
            continue
        # Machined and printed parts are planes, cylinders, cones and spheres: split the
        # group into those first; only what none of them explains becomes freeform.
        noise = max(scatter(surfaces[f], mesh.vertices[np.unique(mesh.triangles[face_tris[f]])]) for f in faces)
        # Tight first; within the fit tolerance only if that makes far fewer faces (a
        # noisy export's blend), since slices of a curved area each fit that loosely.
        for limit, most in ((max(SLICE * fit_tol, PRIMITIVE_NOISE * noise), len(faces)), (fit_tol, len(faces) // 2)):
            pieces, rest = _primitive_pieces(mesh, labels, tris, faces, surfaces, normals, centres, areas, limit)
            if areas[rest].sum() <= (1 - COVER) * areas[tris].sum() and len(pieces) <= max(most, 2):
                break
        else:
            pieces, rest = [], tris  # slices of a curved area, not shapes that meet
        tris = rest
        for piece, surface in pieces:
            out[piece] = len(surfaces)
            surfaces.append(surface)
        if len(tris) < MIN_PIECE:
            if pieces and len(tris):
                _absorb_leftovers(mesh, out, tris, list(range(len(surfaces) - len(pieces), len(surfaces))), surfaces, tol)
            continue
        fitted, kept = [], []
        for piece, surface in _fit_pieces(mesh, tris, normals, centres, areas, tol, MAX_SPLITS):
            piece_points = mesh.vertices[np.unique(mesh.triangles[piece])]
            if (len(np.unique(labels[piece])) == 1
                    or _one_standard_surface(piece_points, normals[piece], centres[piece], areas[piece], fit_tol)):
                kept.append(piece)
                continue
            out[piece] = len(surfaces)
            fitted.append(len(surfaces))
            surfaces.append(surface)
        if fitted:
            rest = np.setdiff1d(tris, np.concatenate(kept)) if kept else tris
            _absorb_leftovers(mesh, out, rest, fitted, surfaces, tol)
    out = _split_disconnected(mesh, out, surfaces)
    used, out = np.unique(out, return_inverse=True)
    return segmentation.with_faces(out, [surfaces[u] for u in used])


MIN_PRIMITIVE = 0.02  # share of a group's area a primitive piece must explain
COVER = 0.9  # ...and the pieces together, or the group is a curved area after all
PRIMITIVE_NOISE = 3.0  # pieces grow within this x the group's scatter (or the slice limit)
THINNEST_TUBE = 2.5e-3  # tori with a thinner tube than this x part size aren't proposed: the kernel can't trim them


def _primitive_pieces(mesh, labels, tris, faces, surfaces, normals, centres, areas, tol):
    """([(triangles, surface)], triangles left over): the group's triangles split into
    standard surfaces, greedily. Each face proposes its own surface, the plane through
    it, the curved surface fitting it best and the best torus (a fillet along a curved
    edge, which the segmentation slices; the whole group proposes tori too). The
    proposal whose connected region of triangles (grown from its face, every vertex
    within tol) covers most area wins, is refitted to that region and regrown, and the
    rest of the group goes round again."""
    group_area = areas[tris].sum()
    thinnest = scaled_tolerance(mesh.diagonal, THINNEST_TUBE)
    local = {t: k for k, t in enumerate(tris.tolist())}
    pairs = np.array([(local[a], local[b]) for a, b in mesh.adjacent_triangles().tolist() if a in local and b in local]).reshape(-1, 2)
    corners = mesh.triangles[tris]
    proposals = []
    for f in faces:
        mine = labels[tris] == f
        points = mesh.vertices[np.unique(corners[mine])]
        if len(points) < 4:
            continue
        own = [surfaces[f]] if surfaces[f].kind in EXACT else []
        curved = fit_curved(points, normals[tris[mine]], centres[tris[mine]], areas[tris[mine]], tol)
        tori = [t for t in fit_torus(points, normals[tris[mine]], centres[tris[mine]], areas[tris[mine]])[:1] if t.minor_radius >= thinnest]
        proposals += [(mine, s) for s in own + [fit_plane(points)] + ([curved] if curved is not None else []) + tori]
    whole = np.ones(len(tris), dtype=bool)
    proposals += [(whole, t) for t in fit_torus(mesh.vertices[np.unique(corners)], normals[tris], centres[tris], areas[tris])[:2] if t.minor_radius >= thinnest]
    left = np.ones(len(tris), dtype=bool)
    pieces = []

    def region(surface, seed):
        fits = left & (surface.distance(mesh.vertices[corners.ravel()]).reshape(-1, 3).max(axis=1) <= tol)
        if not (fits & seed).any():
            return fits & False
        keep = pairs[fits[pairs[:, 0]] & fits[pairs[:, 1]]]
        part = connected_labels(len(tris), keep)
        return fits & np.isin(part, np.unique(part[fits & seed]))

    while left.any():
        best = None
        for seed, surface in proposals:
            r = region(surface, seed)
            a = areas[tris[r]].sum()
            if best is None or a > best[0]:
                best = (a, seed, surface, r)
        if best is None or best[0] < MIN_PRIMITIVE * group_area or best[3].sum() < 3:
            break
        _, seed, surface, r = best
        refit = _refit(surface, mesh.vertices[np.unique(corners[r])])
        grown = region(refit, r)
        if areas[tris[grown]].sum() >= best[0]:
            surface, r = refit, grown
        pieces.append((tris[r], surface))
        left &= ~r
    return pieces, tris[left]


def _refit(surface, points, weights=None):
    if surface.kind == 'plane':
        return fit_plane(points, weights)
    if surface.kind == 'sphere':
        return fit_sphere(points, weights)
    refined = refine(surface, points, weights=weights)
    # A torus is only proposed round the part's axes and diagonals; a polish that tilts
    # it off them is fitting noise in a thin band.
    if surface.kind == 'torus' and abs(refined.axis @ surface.axis) < np.cos(ALIGNED):
        return surface
    return refined


TINY = 1.5e-3  # faces smaller than (this x part size) squared are noise, not design
SLIVER = 0.03  # mm: faces narrower than this the kernel removes as slivers
ABSORB = 4.0  # a tiny face joins a neighbour it lies within this many fit tolerances of
FALLBACK = 4.0  # ...or failing that, the closest within this many times as far
NARROW = 1.5e-3  # faces narrower than this x part size are bands, not design faces
MEASURED = 3  # vertices of its own a band needs inside it to be a measured round
STEP = 0.05  # mm: a band at least this wide meeting its neighbours square is a step or text wall
WALL = 60.0  # degrees: edges turning more than this are square (a chamfer's turn 45)


def absorb_tiny_faces(mesh, segmentation, min_area=None, within=None):
    """The segmentation with faces too small to be design features merged into a
    neighbour: the one they lie on within `within`, or failing that the one they lie
    closest to (within FALLBACK x `within`, unless the face is a sliver). Exports rounded to a coordinate grid leave micro-steps whose
    risers are a hundredth of a millimetre wide; each would otherwise be a sliver face
    the kernel removes, opening the shell.

    Neighbours on one surface (a small flat face flush with the plane around it) are
    merged too: they are one face, and two faces on one surface share no proper edge.

    So are narrow bands along an edge: where faces meet at a shallow angle, grid rounding
    turns the edge into a staircase the segmentation makes a face of its own. Across a
    band that narrow its surface is a guess, and its intersections with its neighbours
    swing millimetres; it belongs to the neighbour it lies closest to, if it lies
    within about its own width of it (twice, for the neighbour's curve across it, plus
    `within` for the export's scatter). Not a curved band its points fit exactly, with
    rows of vertices of its own: that is a small round, measured (an r0.4 edge round
    turning the end of a slot). Nor a band meeting its neighbours square, at least STEP
    wide: that is a wall, of a 0.2 mm step or of lettering cut 0.4 mm deep, broken into
    short pieces; merged, it leaves its neighbour a step's height off."""
    min_area = scaled_tolerance(mesh.diagonal, TINY) ** 2 if min_area is None else min_area
    narrow = scaled_tolerance(mesh.diagonal, NARROW)
    exact = scaled_tolerance(mesh.diagonal, 1e-5)
    within = ABSORB * scaled_tolerance(mesh.diagonal, 5e-5) if within is None else within
    at_vertex = np.bincount(mesh.triangles.ravel(), minlength=len(mesh.vertices))

    def measured(tris, surface, points):
        """A round no smaller than a band its points fit exactly, with vertices of its own
        between its edges (a band with none fits any surface)."""
        radius = getattr(surface, 'minor_radius', getattr(surface, 'radius', 0)) if surface.kind in ('cylinder', 'torus') else 0
        if radius < narrow or surface.distance(points).max() > exact:
            return False
        mine = np.bincount(mesh.triangles[tris].ravel(), minlength=len(mesh.vertices))
        return np.count_nonzero((mine > 0) & (mine == at_vertex)) >= MEASURED

    normals = mesh.triangle_normals()

    def stepwall(face_id, w):
        """A band at least STEP wide whose edges are mostly square (a step or a text wall):
        not a sliver of a round, a riser of a staircase or a piece of a chamfer."""
        if w < STEP:
            return False
        edge = (labels[pairs[:, 0]] == face_id) != (labels[pairs[:, 1]] == face_id)  # its boundary
        a, b = pairs[edge, 0], pairs[edge, 1]
        turn = np.degrees(np.arccos(np.clip(np.einsum('ij,ij->i', normals[a], normals[b]), -1, 1)))
        length = edge_length[edge]
        return length[turn > WALL].sum() >= 0.8 * length.sum()

    # A face only touching itself at a vertex is two faces; a stray piece is tiny.
    surfaces = list(segmentation.surfaces)
    labels = _split_disconnected(mesh, _unpinched(mesh, segmentation.labels, surfaces), surfaces)
    area = np.bincount(labels, weights=mesh.triangle_areas(), minlength=len(surfaces))
    pairs = mesh.adjacent_triangles()
    edge_length = _shared_edge_lengths(mesh, pairs)
    for _ in range(4):  # a tiny face may border only other tiny faces at first
        face_tris = group_indices(labels, len(surfaces))
        cross = labels[pairs[:, 0]] != labels[pairs[:, 1]]
        shared, perimeter = {}, np.zeros(len(surfaces))
        for (a, b), length in zip(zip(labels[pairs[cross, 0]].tolist(), labels[pairs[cross, 1]].tolist()), edge_length[cross]):
            shared.setdefault(a, Counter())[b] += length
            shared.setdefault(b, Counter())[a] += length
            perimeter[a] += length
            perimeter[b] += length
        width = np.where(perimeter > 0, 2 * area / np.maximum(perimeter, 1e-30), np.inf)
        small = np.flatnonzero((area > 0) & ((area < min_area) | (width < SLIVER)))
        small_set = set(small.tolist())
        changed = False
        bands = np.flatnonzero((area > 0) & (width < narrow))
        for face in bands[np.argsort(width[bands])]:  # narrowest first, into wider faces
            if face in small_set or face not in shared or area[face] == 0:
                continue
            tris = face_tris[face]
            points = mesh.vertices[np.unique(mesh.triangles[tris])]
            if measured(tris, surfaces[face], points) or stepwall(face, width[face]):
                continue
            best = None
            for other in shared[face]:
                if width[other] <= width[face] or area[other] == 0:
                    continue
                gap = surfaces[other].distance(points).max()
                if gap <= within + 2 * width[face] and (best is None or gap < best[0]):
                    best = (gap, other)
            if best is not None:
                labels[tris] = best[1]
                face_tris[best[1]] = np.concatenate([face_tris[best[1]], tris])
                face_tris[face] = np.empty(0, dtype=np.int64)
                area[best[1]] += area[face]
                area[face] = 0
                changed = True
        for face in small:
            if area[face] == 0 or face not in shared:
                continue
            tris = face_tris[face]
            points = mesh.vertices[np.unique(mesh.triangles[tris])]
            target = None
            for other, _ in shared[face].most_common():
                if other in small_set or area[other] == 0 or surfaces[other].kind in ('ruled', 'freeform'):
                    continue
                if surfaces[other].distance(points).max() <= within:
                    target = other
                    break
            if target is None:  # nothing fits within `within`: the neighbour that fits best,
                # if it fits at all; a sliver the kernel would remove goes regardless
                candidates = [o for o in shared[face] if o not in small_set and area[o] > 0]
                gaps = {o: surfaces[o].distance(points).max() for o in candidates}
                target = min(gaps, key=gaps.get, default=None)
                if target is not None and gaps[target] > FALLBACK * within and width[face] >= SLIVER:
                    target = None
            if target is not None:
                labels[tris] = target
                face_tris[target] = np.concatenate([face_tris[target], tris])
                face_tris[face] = np.empty(0, dtype=np.int64)
                area[target] += area[face]
                area[face] = 0
                changed = True
        if not changed:
            break
    labels = _merge_coincident(mesh, labels, surfaces, pairs, segmentation.fit_tolerance(within))
    used, labels = np.unique(labels, return_inverse=True)
    return segmentation.with_faces(labels, [surfaces[u] for u in used])


EXACT = ('plane', 'cylinder', 'cone', 'sphere', 'torus')


def _merge_coincident(mesh, labels, surfaces, pairs, within):
    """Labels with neighbouring faces of one kind that each lie on the other's surface
    joined, keeping the larger face's surface."""
    cross = labels[pairs[:, 0]] != labels[pairs[:, 1]]
    neighbours = {tuple(sorted(k)) for k in zip(labels[pairs[cross, 0]].tolist(), labels[pairs[cross, 1]].tolist())}
    face_tris = group_indices(labels, len(surfaces))

    def lies_on(face, other):
        if surfaces[face].kind != surfaces[other].kind or surfaces[face].kind not in EXACT:
            return False
        points = mesh.vertices[np.unique(mesh.triangles[face_tris[face]])]
        return bool(surfaces[other].distance(points).max() <= within)

    joins = [(a, b) for a, b in neighbours if lies_on(a, b) and lies_on(b, a)]
    if not joins:
        return labels
    group = connected_labels(len(surfaces), joins)
    area = np.bincount(labels, weights=mesh.triangle_areas(), minlength=len(surfaces))
    keep = {}
    for face in np.flatnonzero(area > 0):
        g = group[face]
        if g not in keep or area[face] > area[keep[g]]:
            keep[g] = face
    return np.array([keep[group[l]] for l in labels])


def _unpinched(mesh, labels, surfaces, rounds=3):
    """Labels with no face touching itself at a vertex: where a face's triangles round a
    vertex fall in two separate fans (four of its border edges meet there), all but the
    largest fan go to the neighbouring face round that vertex whose surface they lie
    closest to. A B-rep face can't pinch, and the faces either side couldn't agree on
    its border there."""
    labels = labels.copy()
    tris = mesh.triangles
    if len(tris) == 0:
        return labels
    areas = mesh.triangle_areas()
    # Precompute vertex -> incident triangles CSR once (triangles never change)
    flat = tris.ravel()
    v_order = np.argsort(flat, kind='stable')
    v_starts = np.searchsorted(flat[v_order], np.arange(len(mesh.vertices) + 1))
    # Precompute sorted undirected half-edges once
    directed = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
    undir = np.sort(directed, axis=1)
    e_order = np.lexsort((undir[:, 1], undir[:, 0]))
    s_undir = undir[e_order]
    s_tri = np.tile(np.arange(len(tris), dtype=np.int64), 3)[e_order]
    same = np.all(s_undir[1:] == s_undir[:-1], axis=1)
    pair_edge = s_undir[:-1][same]
    pair_ta = s_tri[:-1][same]
    pair_tb = s_tri[1:][same]
    stride = len(surfaces) + 1

    for _ in range(rounds):
        la = labels[pair_ta]
        lb = labels[pair_tb]
        diff = la != lb
        if not diff.any():
            break
        be = pair_edge[diff]
        dla = la[diff]
        dlb = lb[diff]
        # Each border edge (u, v) between face dla and face dlb contributes 1 to
        # (u, dla), (v, dla), (u, dlb), (v, dlb).
        vs = np.concatenate([be[:, 0], be[:, 1], be[:, 0], be[:, 1]])
        ls = np.concatenate([dla, dla, dlb, dlb])
        keys = vs.astype(np.int64) * stride + ls.astype(np.int64)
        uniq, counts = np.unique(keys, return_counts=True)
        hot = uniq[counts >= 4]
        if len(hot) == 0:
            break
        pinches = [(int(k // stride), int(k % stride)) for k in hot.tolist()]
        for v, lab in pinches:
            around = v_order[v_starts[v]:v_starts[v + 1]] // 3
            rest = around[labels[around] != lab]
            if len(rest) == 0:
                continue
            mine = around[labels[around] == lab]
            if len(mine) == 0:
                continue
            other_vs = {}
            fan_pairs = []
            for idx, t in enumerate(mine.tolist()):
                for u in tris[t].tolist():
                    if u == v:
                        continue
                    if u in other_vs:
                        fan_pairs.append((other_vs[u], idx))
                    else:
                        other_vs[u] = idx
            fan = connected_labels(len(mine), fan_pairs)
            if fan.max() == 0:
                continue
            fan_areas = np.bincount(fan, weights=areas[mine])
            keep_fan = int(np.argmax(fan_areas))
            nbr_labels = set(labels[rest].tolist())
            for f_id in range(fan.max() + 1):
                if f_id == keep_fan:
                    continue
                sub = mine[fan == f_id]
                corners = mesh.vertices[np.unique(tris[sub])]
                target = min(nbr_labels, key=lambda l: surfaces[l].distance(corners).max())
                labels[sub] = target
    return labels


def _shared_edge_lengths(mesh, pairs):
    """Length of the edge each pair of adjacent triangles shares (duplicate triangles
    share all three vertices; any two of them will do)."""
    ta, tb = mesh.triangles[pairs[:, 0]], mesh.triangles[pairs[:, 1]]
    in_b = (ta[:, :, None] == tb[:, None, :]).any(axis=2)
    first_two = np.argsort(~in_b, axis=1, kind='stable')[:, :2]
    rows = np.arange(len(pairs))[:, None]
    v = mesh.vertices[ta[rows, first_two]]
    return np.linalg.norm(v[:, 0] - v[:, 1], axis=1)


SMALL_SHARE = 0.05  # of a sphere's area, below which a sphere face is rebuilt as a patch
FAR_APEX = 5.0  # cone apex farther than this x the face's extent: rebuilt as a patch
STRAY = 2e-3  # curved faces whose facets stray further than this x part size are refitted


def patch_unbounded(mesh, segmentation, tol=None):
    """Sphere faces that cover a small part of their sphere, and cone faces whose apex
    lies far away, rebuilt as NURBS patches. A sphere face can sit on its sphere's
    parametric pole and a cone face near its apex's axis; if the kernel then fails to
    trim it inside the assembly, the whole sphere or cone ends up in the body. A patch
    has no pole, no apex and nothing beyond its own control net.

    Curved faces whose facets stray far from their surface become planes where a plane
    fits vertices and facets better: where the export is coarse, a curved surface can
    pass through every vertex yet bulge millimetres off the flat facets between them.
    Otherwise the curved surface stays: a coarsely tessellated ball end is still a
    sphere."""
    tol = scaled_tolerance(mesh.diagonal, 2e-4) if tol is None else tol
    stray = scaled_tolerance(mesh.diagonal, STRAY)
    labels = segmentation.labels.copy()
    surfaces = list(segmentation.surfaces)
    normals, centres, areas = mesh.triangle_normals(), mesh.triangle_centres(), mesh.triangle_areas()
    face_tris = group_indices(segmentation.labels, len(segmentation.surfaces))
    for i, s in enumerate(segmentation.surfaces):
        if s.kind not in ('sphere', 'cone', 'cylinder'):
            continue
        tris = face_tris[i]
        if len(tris) == 0:
            continue
        points = mesh.vertices[np.unique(mesh.triangles[tris])]
        corners = mesh.vertices[mesh.triangles[tris]]
        facets = np.vstack([points, (corners + np.roll(corners, 1, axis=1)).reshape(-1, 3) / 2])
        off = s.distance(facets).max()
        if off > stray:
            plane = fit_plane(points)
            if plane.distance(facets).max() < min(off, stray):
                surfaces[i] = plane
            continue
        if s.kind == 'cylinder':
            continue
        else:
            extent = np.ptp(points, axis=0).max()
            if s.kind == 'sphere' and areas[tris].sum() >= SMALL_SHARE * 4 * np.pi * s.radius ** 2:
                continue
            if s.kind == 'cone' and np.linalg.norm(points - s.apex, axis=1).min() <= FAR_APEX * extent:
                continue
        patch = fit_freeform(points, normals[tris], centres[tris], areas[tris], tol)
        if patch is not None:
            labels[tris] = len(surfaces)
            surfaces.append(patch)
    used, labels = np.unique(labels, return_inverse=True)
    return segmentation.with_faces(labels, [surfaces[u] for u in used])


def _absorb_leftovers(mesh, labels, tris, fitted, surfaces, tol):
    """Triangles of a group that no fitted piece covers join the adjacent fitted piece
    they share the most edges with, if they lie on its surface. They're slivers a few
    triangles wide left between pieces; on their own they'd be faces too small to build.
    The rest (a piece no surface would fit) stay the slices they were."""
    leftover = tris[~np.isin(labels[tris], fitted)]
    if len(leftover) == 0:
        return
    pairs = mesh.adjacent_triangles()
    for _ in range(3):  # a leftover may only touch another leftover at first
        left = np.zeros(len(mesh.triangles), dtype=bool)
        left[leftover] = True
        touching = pairs[left[pairs[:, 0]] != left[pairs[:, 1]]]
        votes = {}
        for a, b in touching.tolist():
            t, other = (a, b) if left[a] else (b, a)
            if labels[other] in fitted:
                votes.setdefault(t, Counter())[labels[other]] += 1
        joined = []
        for t, c in votes.items():
            target = c.most_common(1)[0][0]
            if surfaces[target].distance(mesh.vertices[mesh.triangles[t]]).max() <= tol:
                labels[t] = target
                joined.append(t)
        if not joined:
            return
        leftover = leftover[~np.isin(leftover, joined)]
        if len(leftover) == 0:
            return


def _split_disconnected(mesh, labels, surfaces):
    """Give each edge-connected part of a label its own label, so every face is one
    connected region."""
    pairs = mesh.adjacent_triangles()
    same = pairs[labels[pairs[:, 0]] == labels[pairs[:, 1]]]
    component = connected_labels(len(mesh.triangles), same)
    out = labels.copy()
    for lab, tris in enumerate(group_indices(labels, len(surfaces))):
        if len(tris) == 0:
            continue
        comp_tris = component[tris]
        parts = np.unique(comp_tris)
        for part in parts[1:]:
            out[tris[comp_tris == part]] = len(surfaces)
            surfaces.append(surfaces[lab])
    return out


def _fit_pieces(mesh, tris, normals, centres, areas, tol, splits):
    """[(triangles, surface)] covering as much of tris as will fit: the whole group as
    one surface if possible, else each half (cut across its longest direction, each
    half's connected pieces separately), and so on."""
    points = mesh.vertices[np.unique(mesh.triangles[tris])]
    surface = fit_freeform(points, normals[tris], centres[tris], areas[tris], tol)
    if surface is not None:
        return [(tris, surface)]
    if splits == 0 or len(tris) < 2 * MIN_PIECE:
        return []
    c = centres[tris]
    direction = np.linalg.svd(c - c.mean(axis=0), full_matrices=False)[2][0]
    side = (c - c.mean(axis=0)) @ direction > 0
    out = []
    for half in (tris[side], tris[~side]):
        for piece in _connected_pieces(mesh, half):
            if len(piece) >= MIN_PIECE:
                out += _fit_pieces(mesh, piece, normals, centres, areas, tol, splits - 1)
    return out


def _connected_pieces(mesh, tris):
    inside = np.zeros(len(mesh.triangles), dtype=bool)
    inside[tris] = True
    pairs = mesh.adjacent_triangles()
    pairs = pairs[inside[pairs[:, 0]] & inside[pairs[:, 1]]]
    index = -np.ones(len(mesh.triangles), dtype=int)
    index[tris] = np.arange(len(tris))
    labels = connected_labels(len(tris), index[pairs])
    return [tris[labels == k] for k in np.unique(labels)]


def _absorb_islands(group, angle, surfaces, rounds=3):
    """A face all of whose neighbours are in one multi-face group joins that group: a
    tiny exact face inside a freeform area would otherwise leave a hole in it."""
    touching = {}
    for a, b in angle:
        touching.setdefault(a, set()).add(b)
        touching.setdefault(b, set()).add(a)
    size = np.bincount(group)
    for _ in range(rounds):
        changed = False
        for face, others in touching.items():
            if surfaces[face].kind not in EXACT:
                continue
            around = {group[o] for o in others}
            if len(around) == 1:
                g = around.pop()
                if g != group[face] and size[g] >= 2:
                    size[group[face]] -= 1
                    group[face] = g
                    size[g] += 1
                    changed = True
        if not changed:
            break


def _is_slice(mesh, tris, surface, threshold):
    """A standard face whose misfit is larger than threshold and mostly a smooth bow, or
    too small to show whether it fits (one or two triangles always lie exactly on some
    plane)."""
    if surface.kind not in EXACT:
        return False
    if len(tris) <= 2:
        return True
    points = mesh.vertices[np.unique(mesh.triangles[tris])]
    misfit = surface.distance(points).max()
    return misfit > threshold and scatter(surface, points) < SMOOTH_SHARE * misfit


def scatter(surface, points):
    """How far the points sit off the surface in ways no smooth bow explains (mm): the
    95th-percentile residual after fitting a cubic height field over the surface's own
    2D coordinates. Zero for an exact face and for a slice cut from a smooth area; the
    noise level for a noisy export's flat face."""
    if len(points) < 10:
        return 0.0
    uv = _coordinates(surface, points)
    uv = (uv - uv.mean(axis=0)) / max(np.ptp(uv, axis=0).max(), 1e-9)
    h = surface.signed_distance(points)
    u, v = uv[:, 0], uv[:, 1]
    bow = np.stack([u ** i * v ** j for i in range(4) for j in range(4 - i)], axis=1)
    rest = h - bow @ np.linalg.lstsq(bow, h, rcond=None)[0]
    return float(np.percentile(np.abs(rest), 95))


def intent_tolerance(mesh, segmentation):
    """How far a face may sit off its plane, cylinder, cone or sphere and still be taken
    as that shape: the fit tolerance, or INTENT x the export's scatter if larger."""
    return segmentation.fit_tolerance(max(scaled_tolerance(mesh.diagonal, 5e-5), INTENT * segmentation.noise))


def standard_strip(points, normals, centres, weights, tol):
    """The plane, cylinder, cone or sphere fitting a strip within tol, or None. A curved
    one must turn through MIN_SPAN degrees, or it's just some cone two narrow strips fit."""
    surface = _standard_surface(points, normals, centres, weights, tol)
    if surface is None or (surface.kind != 'plane' and _span(normals) < MIN_SPAN):
        return None
    return surface


def _one_standard_surface(points, normals, centres, weights, tol):
    """Whether a single plane, cylinder, cone or sphere already fits the points."""
    return _standard_surface(points, normals, centres, weights, tol) is not None


def _standard_surface(points, normals, centres, weights, tol, most=2000):
    """The plane, or else the simplest cylinder, cone or sphere, fitting the points within
    tol; None if none does."""
    plane = fit_plane(points)
    if plane.distance(points).max() <= tol:
        return plane
    pick = np.linspace(0, len(normals) - 1, min(len(normals), most)).astype(int)
    return fit_curved(points, normals[pick], centres[pick], weights[pick], tol)


def _span(normals, most=300):
    """Largest angle between any two of the normals (degrees), on a sample."""
    pick = normals[np.linspace(0, len(normals) - 1, min(len(normals), most)).astype(int)]
    return float(np.degrees(np.arccos(np.clip((pick @ pick.T).min(), -1, 1))))


def _merge_into_standard(mesh, labels, surfaces, slice_, angle, normals, centres, areas, tol):
    """Join kink-joined slices, shallowest join first, wherever one plane, cylinder, cone
    or sphere fits their union within tol: a bore the export left a few hundredths of a
    millimetre off round comes out as one cylinder, not a freeform patch. A curved
    surface must turn through MIN_SPAN degrees to count: two narrow strips of any
    smooth area fit some cone. Merged faces are standard faces, no longer slices.
    Returns (labels, surfaces, slice_, angle)."""
    lo, hi = KINK
    labels, surfaces, slice_ = labels.copy(), list(surfaces), list(slice_)
    alias = list(range(len(surfaces)))

    def find(x):
        while alias[x] != x:
            x = alias[x]
        return x

    merged = []
    for (a, b), turn in sorted(angle.items(), key=lambda kv: kv[1]):
        a, b = find(a), find(b)
        if a == b or not (lo < turn < hi and slice_[a] and slice_[b]):
            continue
        tris = np.flatnonzero((labels == a) | (labels == b))
        points = mesh.vertices[np.unique(mesh.triangles[tris])]
        surface = standard_strip(points, normals[tris], centres[tris], areas[tris], tol)
        if surface is None:
            continue
        new = len(surfaces)
        surfaces.append(surface)
        slice_.append(True)  # may take in further slices in this pass
        alias.append(new)
        alias[a] = alias[b] = new
        labels[tris] = new
        merged.append(new)
    for f in merged:
        slice_[f] = False
    remapped = {}
    for (a, b), turn in angle.items():
        a, b = find(a), find(b)
        if a != b:
            key = (min(a, b), max(a, b))
            remapped[key] = max(turn, remapped.get(key, 0.0))
    return labels, surfaces, slice_, remapped

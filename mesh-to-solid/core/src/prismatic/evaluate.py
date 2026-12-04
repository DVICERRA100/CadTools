"""Score a segmentation against the real faces of the part a fixture came from."""

from collections import Counter
from dataclasses import dataclass

import numpy as np

from .primitives import from_brep
from .regions import connected_labels
from .units import scaled_tolerance


def truth_labels(mesh, brep, tol=None):
    """Real-face label per triangle, or -1 on freeform faces, from a part.json B-rep.

    A triangle lies on a face when all three corners are on the face's surface. When
    several surfaces qualify, only those whose normal matches the triangle's stay
    candidates (this drops the cylinder for a cap triangle whose corners all sit on its
    rim). Remaining ties are geometrically real (near-coincident cones, a hole running
    tangent to a bore), so the triangle takes the candidate most of its neighbours took,
    starting from the one its centroid is closest to.

    Faces sharing one infinite surface tie exactly, so neighbouring triangles join
    whenever each one's surface fits the other exactly as well as its own.
    """
    tol = scaled_tolerance(mesh.diagonal, 5e-5) if tol is None else tol
    tris = mesh.triangles
    centres = mesh.vertices[tris].mean(axis=1)
    normals = mesh.triangle_normals()
    if not brep['faces']:
        return np.full(len(tris), -1, dtype=int)
    misfit = np.full((len(tris), len(brep['faces'])), np.inf)  # 1 - |cos| between normals
    dist = np.full_like(misfit, np.inf)                         # centroid to surface
    for j, face in enumerate(brep['faces']):
        surface = from_brep(face)
        if surface is None:
            continue
        on = (surface.distance(mesh.vertices)[tris] <= tol).all(axis=1)
        if not on.any():
            continue
        cos = np.einsum('ij,ij->i', normals[on], surface.normal_at(centres[on]))
        misfit[on, j] = 1 - np.abs(cos)
        dist[on, j] = surface.distance(centres[on])

    min_misfit = misfit.min(axis=1, keepdims=True)
    known = np.isfinite(min_misfit[:, 0])
    candidate = known[:, None] & (misfit <= min_misfit + 1e-3)
    best = np.where(candidate, dist, np.inf).argmin(axis=1)
    pairs = mesh.adjacent_triangles()
    _vote_ambiguous(best, candidate, dist, pairs, known)

    pairs = pairs[known[pairs[:, 0]] & known[pairs[:, 1]]]
    a, b = pairs[:, 0], pairs[:, 1]
    with np.errstate(invalid='ignore'):  # inf - inf where the other's face doesn't fit
        same = lambda m, t, u: np.abs(m[t, best[u]] - m[t, best[t]]) <= 1e-9
        join = same(dist, a, b) & same(dist, b, a) & same(misfit, a, b) & same(misfit, b, a)
    labels = connected_labels(len(tris), pairs[join])
    labels = np.where(known, labels, -1)
    if known.any():
        _, labels[known] = np.unique(labels[known], return_inverse=True)
    return labels


def _vote_ambiguous(best, candidate, dist, pairs, known=None):
    """Move each triangle with several candidate faces to the candidate most of its
    unambiguous neighbours have, keeping the closest-centroid choice on a tie. Ambiguous
    neighbours don't vote, so a pair of slivers can't outvote the face around them."""
    ambiguous = candidate.sum(axis=1) > 1
    can_vote = ~ambiguous if known is None else (known & ~ambiguous)
    voters = [[] for _ in best]
    for t, u in pairs.tolist():
        if can_vote[u]:
            voters[t].append(u)
        if can_vote[t]:
            voters[u].append(t)
    for t in np.flatnonzero(ambiguous):
        votes = Counter(best[u] for u in voters[t] if candidate[t, best[u]])
        votes[best[t]] += 0.5  # the closest-centroid choice wins ties
        best[t] = max(votes, key=votes.get)


@dataclass
class Score:
    correct: float  # share of real-face triangles in the right segment (ambiguous ones count as right)
    lumped: int     # triangles in a segment that belongs to another face
    split: int      # triangles split off from their face's main segment
    ambiguous: int  # misplaced triangles the geometry can't decide (see ambiguous_triangles)
    faces: int
    segments: int


def score(pred, truth, ambiguous=None):
    """Compare a segmentation with the real faces. `ambiguous` marks triangles that lie
    on their predicted face's surface as well as on the real one; a misplaced triangle
    there is counted as ambiguous, not as a mistake."""
    known = truth >= 0
    if not known.any():
        return Score(correct=1.0, lumped=0, split=0, ambiguous=0, faces=0, segments=0)
    ambiguous = np.zeros(len(truth), dtype=bool) if ambiguous is None else ambiguous
    main_face = _majority(pred[known], truth[known])
    main_segment = _majority(truth[known], pred[known])
    lumped = np.zeros(len(truth), dtype=bool)
    split = np.zeros(len(truth), dtype=bool)
    for t in np.flatnonzero(known):
        if main_face[pred[t]] != truth[t]:
            lumped[t] = True
        elif main_segment[truth[t]] != pred[t]:
            split[t] = True
    wrong = (lumped | split) & ~ambiguous
    return Score(
        correct=float((~wrong)[known].mean()),
        lumped=int((lumped & ~ambiguous).sum()),
        split=int((split & ~ambiguous).sum()),
        ambiguous=int(((lumped | split) & ambiguous).sum()),
        faces=len(np.unique(truth[known])),
        segments=len(np.unique(pred[known])),
    )


def ambiguous_triangles(mesh, segmentation, brep, truth, tol=None):
    """Triangles that lie, within tol, on the surface of the face they were given, with
    a facet normal that agrees with it at least as well as with their real face's
    surface. The real face split there isn't geometric (two coplanar faces the STEP
    keeps apart, a band where two cones meet within tolerance), so a segmenter working
    from the mesh alone cannot tell them apart."""
    tol = scaled_tolerance(mesh.diagonal, 5e-5) if tol is None else tol
    corners = mesh.vertices[mesh.triangles]
    centres = corners.mean(axis=1)
    normals = mesh.triangle_normals()
    true_surface = {}
    for f in np.unique(truth[truth >= 0]):
        mask = truth == f
        pts = mesh.vertices[np.unique(mesh.triangles[mask])]
        fc, fn = centres[mask], normals[mask]
        best_s, best_misfit = None, np.inf
        for face in brep['faces']:
            s = from_brep(face)
            if s is not None and s.distance(pts).max() <= tol:
                m = float(np.median(1.0 - np.abs(np.einsum('ij,ij->i', fn, s.normal_at(fc)))))
                if m < best_misfit:
                    best_s, best_misfit = s, m
        if best_s is not None:
            true_surface[f] = best_s
    out = np.zeros(len(truth), dtype=bool)
    for t in np.flatnonzero(truth >= 0):
        ours = segmentation.surfaces[segmentation.labels[t]]
        real = true_surface.get(truth[t])
        if real is None or ours.distance(corners[t]).max() > tol:
            continue
        agree_ours = abs(ours.normal_at(centres[t:t + 1])[0] @ normals[t])
        agree_real = abs(real.normal_at(centres[t:t + 1])[0] @ normals[t])
        out[t] = agree_ours >= agree_real - 1e-3
    return out


def _majority(keys, values):
    """For each key, its most common value."""
    counts = {}
    for k, v in zip(keys.tolist(), values.tolist()):
        counts.setdefault(k, Counter())[v] += 1
    return {k: c.most_common(1)[0][0] for k, c in counts.items()}

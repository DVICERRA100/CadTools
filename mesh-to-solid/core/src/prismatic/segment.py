"""Split a clean CAD mesh into the faces it was tessellated from.

CAD exporters place every vertex exactly on the true surface, and tessellate curved faces
into flat facets that turn by at most ~22.5 degrees from one to the next. So:

1. Join edge-connected triangles that lie in exactly one plane into flat patches.
2. Grow curved regions across patches that meet at less than `max_facet_angle`, keeping a
   patch only if every vertex of the grown region still lies on one cylinder, cone or
   sphere within `tol`. Hex flats (60 degrees) and end caps (90 degrees) never merge;
   a flat face tangent to a fillet fails the fit because its far vertices are off the
   fillet's cylinder. A curved face needs at least MIN_CURVED_PATCHES patches: two flat
   strips have three parallel edges, and three parallel lines always lie on some
   cylinder, so a pair proves nothing.
3. Patches left over are planes.
4. Join neighbouring faces that lie on one surface within that surface's own scatter.
   Some exports place vertices of flat faces up to a few hundredths of a millimetre off
   the plane; growth then leaves one face as bands and slivers.
"""

from collections import Counter, deque
from dataclasses import dataclass

import numpy as np

from .primitives import fit_curved, fit_plane, fit_sphere, refine
from .regions import group_indices
from .units import scaled_tolerance

MIN_CURVED_PATCHES = 3
NOISE_FACTOR = 2.0     # a face takes in neighbours within this x its own scatter
NOISE_PATCHES = 10     # largest flat patches the mesh's scatter is measured on
NOISE_QUANTILE = 75    # percentile over them: some faces of a noisy export are exact
MERGE_ANGLE = 3.0      # degrees: a face's facets must face like the surface it joins


@dataclass
class Segmentation:
    labels: np.ndarray  # (M,) face label per triangle
    surfaces: list      # surface per label
    noise: float = 0.0  # how far the export scatters vertices off their faces (mm)
    # Per mesh vertex: how far the true edge may lie from a face boundary there (mm). Set
    # by sharpen(): the setback of the blend removed there, 0 elsewhere. None: no blends removed.
    reach: np.ndarray = None
    left_sharp: tuple = ()  # radii of the rounds segment_strips left for the user to re-add (mm)

    def fit_tolerance(self, tol):
        """tol, or the export's scatter allowance where that is larger."""
        return max(tol, NOISE_FACTOR * self.noise)

    def with_faces(self, labels, surfaces):
        """Copy with new face labels and surfaces, preserving noise/reach/left_sharp."""
        return Segmentation(labels, surfaces, self.noise, self.reach, self.left_sharp)


def segment(mesh, tol=None, max_facet_angle=30.0, check_cancel=None):
    tol = scaled_tolerance(mesh.diagonal, 5e-5) if tol is None else tol
    max_radius = 2 * mesh.diagonal
    normals = mesh.triangle_normals()
    areas = mesh.triangle_areas()
    centres = mesh.triangle_centres()

    patch = _flat_patches(mesh, normals, tol)
    patches = _describe_patches(mesh, patch, normals, areas, centres)
    neighbours = _patch_neighbours(mesh, patch, patches, max_facet_angle)
    # Patches are cut from facets at tol; whole faces are fitted within the export's
    # own scatter, or a noisy cylinder fails its fit and is left as slices.
    measured = noise(mesh, patches)
    fit_tol = max(tol, NOISE_FACTOR * measured)

    region_of = np.full(len(patches), -1)
    surfaces = []
    # Small patches first: curved faces are made of many small facets, and starting from
    # them keeps big planes from seeding a region.
    for idx, seed in enumerate(sorted(range(len(patches)), key=lambda p: patches[p]['area'])):
        if check_cancel is not None and (idx & 31) == 0:
            check_cancel()
        if region_of[seed] >= 0:
            continue
        members, surface = _grow(mesh.vertices, seed, patches, neighbours, region_of, fit_tol, max_radius)
        if surface is None:
            members, surface = [seed], fit_plane(mesh.vertices[patches[seed]['vertices']])
        region_of[members] = len(surfaces)
        surfaces.append(surface)

    if check_cancel is not None:
        check_cancel()
    _merge_regions(mesh.vertices, patches, neighbours, region_of, surfaces, fit_tol, max_radius)
    labels = region_of[patch]
    labels = _merge_neighbours(mesh, labels, surfaces, areas, normals, centres, tol)
    used, labels = np.unique(labels, return_inverse=True)
    # Growth only needs fits within tol; polish each face by least squares on all its
    # vertices, so faces meeting at a corner agree on where it is.
    by_label = group_indices(labels, len(used))
    final = []
    for label, r in enumerate(used):
        if check_cancel is not None and (label & 31) == 0:
            check_cancel()
        s = surfaces[r]
        points = mesh.vertices[np.unique(mesh.triangles[by_label[label]])]
        if s.kind == 'plane':
            s = fit_plane(points)
        elif s.kind == 'sphere':
            s = fit_sphere(points)
        elif s.kind in ('cylinder', 'cone'):
            s = refine(s, points, iterations=50)
        final.append(s)
    return Segmentation(labels, final, measured)


def noise(mesh, patches):
    """How far a noisy export scatters vertices off flat faces (mm): over the largest flat
    patches, the NOISE_QUANTILE percentile of each one's scatter (what no smooth bow
    explains). Zero for an exact CAD export."""
    from .freeform import scatter  # freeform builds on segmentation
    largest = sorted(patches, key=lambda p: -p['area'])[:NOISE_PATCHES]
    spread = []
    for p in largest:
        points = mesh.vertices[p['vertices']]
        spread.append(scatter(fit_plane(points), points))
    return float(np.percentile(spread, NOISE_QUANTILE)) if spread else 0.0


def _merge_neighbours(mesh, labels, surfaces, areas, normals, centres, tol, rounds=6):
    """Join each face into a larger neighbour whose surface all its vertices lie on within
    tol, or within NOISE_FACTOR x the neighbour's own scatter where that is larger,
    smallest faces first. Facets of a face bigger than a sliver must also face like that
    surface, so a fillet's first strip doesn't join the flat face it meets."""
    from .freeform import scatter  # freeform builds on segmentation
    labels = labels.copy()
    noisy = {}  # face -> the distance it takes neighbours in from
    pairs = mesh.adjacent_triangles()
    cos_max = np.cos(np.radians(MERGE_ANGLE))
    n_surf = len(surfaces)
    for _ in range(rounds):
        face_tris = group_indices(labels, n_surf)
        area = np.bincount(labels, weights=areas, minlength=n_surf)
        cross = labels[pairs[:, 0]] != labels[pairs[:, 1]]
        touching = Counter(tuple(sorted(ab)) for ab in labels[pairs[cross]].tolist())
        merged = set()
        for a, b in sorted(touching, key=lambda ab: min(area[ab[0]], area[ab[1]])):
            if a in merged or b in merged:
                continue
            big, small = (a, b) if area[a] >= area[b] else (b, a)
            if big not in noisy:
                own = mesh.vertices[np.unique(mesh.triangles[face_tris[big]])]
                noisy[big] = max(tol, NOISE_FACTOR * scatter(surfaces[big], own))
            within = noisy[big]
            tris = face_tris[small]
            if len(tris) == 0 or surfaces[big].distance(mesh.vertices[np.unique(mesh.triangles[tris])]).max() > within:
                continue
            facing = np.abs(np.einsum('ij,ij->i', normals[tris], surfaces[big].normal_at(centres[tris])))
            if area[small] > within ** 2 * 100 and (facing * areas[tris]).sum() / areas[tris].sum() < cos_max:
                continue
            labels[tris] = big
            face_tris[big] = np.concatenate([face_tris[big], tris])
            face_tris[small] = np.empty(0, dtype=np.int64)
            area[big] += area[small]
            area[small] = 0.0
            merged.add(small)
        if not merged:
            break
    return labels


_KIND_ORDER = {'plane': 0, 'cylinder': 1, 'cone': 2, 'sphere': 3, 'torus': 4}


def _merge_regions(vertices, patches, neighbours, region_of, surfaces, tol, max_radius):
    """Join neighbouring regions whose union fits one curved surface.

    Growth is greedy: a short arc gives a shaky first fit, so one cylinder can end up as
    several regions, each started before the others claimed their patches.
    """
    members_of = {}
    for p in range(len(patches)):
        members_of.setdefault(int(region_of[p]), []).append(p)
    verts_of = {
        r: np.unique(np.concatenate([patches[p]['vertices'] for p in ps]))
        for r, ps in members_of.items()
    }
    adj = {r: set() for r in members_of}
    for p in range(len(patches)):
        ra = int(region_of[p])
        for q in neighbours[p]:
            rb = int(region_of[q])
            if ra != rb:
                adj[ra].add(rb)
                adj[rb].add(ra)

    failed = set()
    merged = True
    while merged:
        merged = False
        pairs = sorted((a, b) for a, nbrs in adj.items() for b in nbrs if a < b)
        for a, b in pairs:
            if (a, b) in failed or a not in members_of or b not in members_of:
                continue
            members = members_of[a] + members_of[b]
            if len(members) < MIN_CURVED_PATCHES:
                failed.add((a, b))
                continue
            # Fast-path: test whether either existing surface already fits the other's
            # vertices within tol (simpler kind first), avoiding redundant _fit() calls.
            surface = None
            sa, sb = surfaces[a], surfaces[b]
            checks = ((sa, verts_of[b]), (sb, verts_of[a]))
            if _KIND_ORDER.get(sb.kind, 9) < _KIND_ORDER.get(sa.kind, 9):
                checks = (checks[1], checks[0])
            for cand, other_verts in checks:
                if cand.distance(vertices[other_verts]).max() <= tol:
                    surface = cand
                    break
            if surface is None:
                surface = _fit(vertices, patches, members, tol, max_radius)
            if surface is not None:
                for p in members_of[b]:
                    region_of[p] = a
                members_of[a] = members
                verts_of[a] = np.union1d(verts_of[a], verts_of.pop(b))
                del members_of[b]
                surfaces[a] = surface
                for nbr in adj.pop(b):
                    adj[nbr].discard(b)
                    if nbr != a:
                        adj[a].add(nbr)
                        adj[nbr].add(a)
                adj[a].discard(b)
                failed = {pair for pair in failed if a not in pair and b not in pair}
                merged = True
            else:
                failed.add((a, b))


def _flat_patches(mesh, normals, tol, drift=3.0):
    """Label each triangle with its flat patch. Neighbours join when each one's vertices
    lie on the other's plane within tol; patches grow from the largest unclaimed
    triangle and may not stray more than `drift` x tol from its plane. Pairwise checks
    alone would let a patch wrap round curved detail made of tiny triangles, where a
    tol-sized offset is a real turn at every step."""
    around = [[] for _ in range(len(mesh.triangles))]
    for a, b in mesh.adjacent_triangles().tolist():
        around[a].append(b)
        around[b].append(a)
    corners = mesh.vertices[mesh.triangles]
    patch = np.full(len(mesh.triangles), -1)
    count = 0
    for seed in np.argsort(-mesh.triangle_areas()):
        if patch[seed] >= 0:
            continue
        normal, origin = normals[seed], corners[seed, 0]
        patch[seed] = count
        stack = [seed]
        while stack:
            t = stack.pop()
            for u in around[t]:
                if (patch[u] < 0 and normals[u] @ normals[t] > 0
                        and np.abs((corners[u] - corners[t, 0]) @ normals[t]).max() <= tol
                        and np.abs((corners[t] - corners[u, 0]) @ normals[u]).max() <= tol
                        and np.abs((corners[u] - origin) @ normal).max() <= drift * tol):
                    patch[u] = count
                    stack.append(u)
        count += 1
    return patch


def _describe_patches(mesh, patch, normals, areas, centres):
    if len(patch) == 0:
        return []
    n = int(patch.max()) + 1
    ptris = group_indices(patch, n)
    parea = np.bincount(patch, weights=areas, minlength=n)
    pnormal = np.zeros((n, 3), dtype=np.float64)
    np.add.at(pnormal, patch, normals * areas[:, None])
    nlen = np.linalg.norm(pnormal, axis=1, keepdims=True)
    pnormal = np.divide(pnormal, nlen, out=pnormal, where=nlen > 0.0)
    pcentre = np.zeros((n, 3), dtype=np.float64)
    np.add.at(pcentre, patch, centres * areas[:, None])
    pcentre = np.divide(pcentre, parea[:, None], out=pcentre, where=parea[:, None] > 0.0)
    tris_arr = mesh.triangles
    return [
        {
            'vertices': np.unique(tris_arr[ptris[p]]),
            'normal': pnormal[p],
            'centre': pcentre[p],
            'area': float(parea[p]),
        }
        for p in range(n)
    ]


def _patch_neighbours(mesh, patch, patches, max_facet_angle):
    cos_max = np.cos(np.radians(max_facet_angle))
    pairs = {tuple(sorted(pq)) for pq in patch[mesh.adjacent_triangles()].tolist() if pq[0] != pq[1]}
    neighbours = [[] for _ in patches]
    for p, q in pairs:
        if patches[p]['normal'] @ patches[q]['normal'] >= cos_max:
            neighbours[p].append(q)
            neighbours[q].append(p)
    return neighbours


def _grow(vertices, seed, patches, neighbours, region_of, tol, max_radius):
    """Breadth-first growth of one curved region from seed. Returns (members, surface),
    or ([seed], None) when it can't grow into a curved surface of enough patches."""
    members, surface = [seed], None
    queue = deque(q for q in neighbours[seed] if region_of[q] < 0)
    seen = {seed, *queue}
    next_refit = 8
    while queue:
        q = queue.popleft()
        if (surface is not None and len(members) > MIN_CURVED_PATCHES
                and surface.distance(vertices[patches[q]['vertices']]).max() <= tol):
            members.append(q)
            if len(members) >= next_refit:
                refitted = _fit(vertices, patches, members, tol, max_radius)
                if refitted is not None:
                    surface = refitted
                next_refit *= 2
        else:
            trial = _fit(vertices, patches, members + [q], tol, max_radius)
            if trial is None:
                continue
            members.append(q)
            surface = trial
        for r in neighbours[q]:
            if r not in seen and region_of[r] < 0:
                seen.add(r)
                queue.append(r)
    if len(members) < MIN_CURVED_PATCHES:
        return [seed], None
    return members, surface


def _fit(vertices, patches, members, tol, max_radius=np.inf):
    """The simplest surface all the patches' vertices lie on within tol, or None. A
    plane wins when it fits: a flat area broken into small patches by mesh noise also
    fits a sphere the size of the part, and that sphere would build as a whole ball."""
    ps = [patches[m] for m in members]
    points = vertices[np.unique(np.concatenate([p['vertices'] for p in ps]))]
    plane = fit_plane(points)
    if plane.distance(points).max() <= tol:
        return plane
    normals = np.array([p['normal'] for p in ps])
    centres = np.array([p['centre'] for p in ps])
    weights = np.array([p['area'] for p in ps])
    return fit_curved(points, normals, centres, weights, tol, max_radius)

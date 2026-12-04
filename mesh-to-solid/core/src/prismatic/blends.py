"""Fillets and chamfers in a segmented mesh, measured so they can be rebuilt as features:
the next stage removes their faces, extends the faces they join until those meet in
sharp edges, and applies Fillet and Chamfer features of the measured sizes there.

detect_blends(mesh, segmentation) -> blends, each after the blends it depends on:
    kind                 'fillet' or 'chamfer'
    radius               fillet: area-weighted median of its pieces' radii (mm)
    distance, distances  chamfer: mean setback, and the setbacks along side A and side B
    sides                ([faces of side A], [faces of side B]): the faces it joins
    faces, triangles     its faces (chain pieces and corner patches) and their triangles
    patches              its faces walled in between its others, whose surfaces fit nothing
    pieces               per chain face {face, sides, size, setback, rail_length}: the
                         feature goes on the edge between the piece's two sides, its rails
                         `setback` from that edge (fillet r tan(turn / 2), chamfer the
                         larger distance)
    convex               rounds or bevels an outside edge, removing material
    after                indices of the blends whose faces are among its sides
    profile              rail shorter than the arc: a rounded vertical corner of a plate or
                         pocket, which could also be a sketch arc
    turn_deg             angle between the supports' normals at the rails
    width, rail_length, area
    quality              {sections, spread, gap}: sections (fillet) or rail samples
                         (chamfer) measured, the size's IQR along the blend, and the worst
                         offset between the blend and its supports (mm)

A face's sides: each neighbouring face, and each group of its neighbours that join each
other tangentially (a profile wall cut into plane, arc, plane pieces is one side).

Fillet: a curved face (cylinder, torus, sphere, freeform) with two tangent sides (its
rails) between which its own normal turns by MIN_TURN..MAX_TURN degrees, compared at
matched closest points of the two rails. Radius: the median of circles fitted to
cross-sections normal to the rail. The segmentation's own fit is biased where a face
takes in pieces of whatever crosses the fillet; the sections are exact. Bands too thin
to section fall back to a trimmed refit of the surface (freeform: the circle through the
rails, chord / (2 sin(turn / 2))). In every section the rolling ball must touch both
supports: its centre r from each, within CONTACT. Setback and width follow the angle
between the supports' normals at the rails, not the face's turn: on a noisy export the
supports' fits swallow the ends of its arc.

Chamfer: a plane, cone, ruled or freeform face with two sharp sides of the same convexity,
its normal between theirs (a1 + a2 = A), a near-constant width between them, and a
setback no deeper than either support reaches back from the edge. Distances (setback along
each support) by the law of sines: d1 = w sin(a2) / sin(A), d2 = w sin(a1) / sin(A). The
extended supports must meet in an edge the rails sit d1 and d2 back from, within SETBACK
all along: a bevel with filleted edges, or a flat land between sloped faces, fails.

Both: the face must be the band between its rails (area / (width x rail length) within
FILL), and one support (a plane counted with its coplanar pieces) must be bigger than it.

Tangent: the oriented surface normals at the border's edge midpoints agree (length-weighted
median) within TANGENT, plus, on a noisy export, the arc a support's fit can swallow:
acos(1 - SWALLOW x noise / r) for the curved face's radius r. Sharp: at least SHARP.

Faces are accepted narrowest first; a fillet's rails must not be blends, a chamfer's must
not be chamfers (it may run along a fillet, and then comes after it). Accepted faces that
continue each other (tangent or soft border, same size; chamfers on a common face whatever
their measured sizes) form one chain; a chain must be a band, with rail length at least
FILLET_BAND x (chamfer: CHAMFER_BAND x) its width. A curved face touching fillet chains
tangentially, all with its radius, and otherwise tangent only to their supports (sphere and
torus corners, rail-less pieces) joins them, and they become one blend: Fusion rounds a
box's corner where three of its edge fillets meet. So does a face within two faces of a
fillet whose corners lie on the rolling ball between two bigger faces (a coarse export's
one facet across it, taken for a plane, cone or chamfer), and a group of faces walled in
by a fillet and its supports.
"""

import numpy as np

from .primitives import project, refine
from .regions import connected_labels
from .topology import facing
from .units import scaled_tolerance

TANGENT = 3.0                # deg: border at most this (+ the swallowed arc, below) is tangent
SWALLOW = 2.0                # a support's fit takes in facets within this x the export's noise
SHARP = 15.0                 # deg: border at least this is sharp
MIN_TURN, MAX_TURN = 10.0, 150.0   # deg: a fillet's own normal turn rail to rail
FILLET_BAND = 0.25           # chain rail length / arc width
CHAMFER_BAND = 2.0           # chain rail length / slant width
MAX_FACE_ANGLE = 80.0        # deg: chamfer to each support
ANGLE_SUM = 10.0             # deg: a1 + a2 = A within this
SUPPORT_ANGLE = (20.0, 140.0)  # deg between the chamfer's supports
WIDTH_SPREAD = 0.25          # chamfer: share of rail samples within this x the median width...
WIDTH_SHARE = 0.6            # ...must be at least this
SOFT = 10.0                  # deg: chamfer pieces of one chain meet flatter than this
FILL = (0.6, 1.7)            # face area / (width x rail length): the face is the band between its rails
SAME = (0.1, 0.05)           # radii / distances agree within 10% or 0.05 mm
MAX_SAMPLES = 200            # rail sample points per side, evenly spaced by length
MAX_SIDES = 6                # longest sides tried as rails
MAX_PAIRS = 45               # pairs of faces tried as the supports a fillet continues between
ON_BALL = 2.0                # x fit tolerance: corners this close to a fillet's rolling ball continue it...
BALL_SHARE = 0.95            # ...this share of a face's corners (and all within twice that)
SECTIONS, MIN_SECTIONS = 15, 3   # fillet cross-sections tried, and needed to trust their median
ALONG = 1.0                  # deg: section points lie on mesh edges this close to the rail's direction
SECTION_POINTS = 4           # a section needs this many points to show it is a circle
ROUND = 0.02                 # a section is a circle within this x r (+ 2 x the fit tolerance)
CONTACT = (3.0, 0.05)        # fillet ball to each support within max(3 x fit tolerance, 5% of r)
SETBACK = (3.0, 0.1)         # chamfer setback errors within max(3 x fit tolerance, 10% of d)
MET = 0.9                    # chamfer: share of rail samples whose extended supports must meet
TRIM = 0.1                   # chamfer: share of the edge at each end left unchecked (junctions)
CURVED = ('cylinder', 'torus', 'sphere', 'freeform')
FLAT = ('plane', 'cone', 'ruled', 'freeform')
EXACT = ('plane', 'cylinder', 'cone', 'sphere', 'torus')


def analyse(mesh, segmentation):
    """Face areas, outward normal function, face-pair borders (with tangent flags) and
    neighbour lists."""
    labels, surfaces = segmentation.labels, segmentation.surfaces
    area = np.bincount(labels, mesh.triangle_areas(), minlength=len(surfaces))
    normals = mesh.triangle_normals() * mesh.triangle_areas()[:, None]
    sign = np.array([facing(s, mesh, normals, labels == f) for f, s in enumerate(surfaces)])

    def normal(f, p):
        return sign[f] * surfaces[f].normal_at(p)

    # Smallest bending radius per face, for the noise allowance on tangency.
    bend = np.array([_radius(s) or (np.inf if s.kind == 'plane' else _curvature_radius(mesh, labels, f, normal))
                     or np.inf for f, s in enumerate(surfaces)])
    borders = _borders(mesh, labels, surfaces, sign)
    for (a, b), d in borders.items():
        d['tangent'] = d['angle'] <= _tolerance(min(bend[a], bend[b]), segmentation.noise)
    nbrs = {}
    for a, b in borders:
        nbrs.setdefault(a, []).append(b)
        nbrs.setdefault(b, []).append(a)
    # A plane split into coplanar pieces is one support: its sheet is all of them.
    planes = [k for k, d in borders.items() if d['tangent'] and surfaces[k[0]].kind == surfaces[k[1]].kind == 'plane']
    sheet = connected_labels(len(surfaces), planes)
    sheet_area = np.bincount(sheet, area)[sheet]
    return area, sheet_area, normal, borders, nbrs


def detect_blends(mesh, segmentation):
    labels, surfaces = segmentation.labels, segmentation.surfaces
    tol = segmentation.fit_tolerance(scaled_tolerance(mesh.diagonal, 5e-5))
    area, sheet_area, normal, borders, nbrs = analyse(mesh, segmentation)
    cands = []
    for f in nbrs:
        sides = _sides(f, nbrs, borders, area, sheet_area)
        if surfaces[f].kind in CURVED:
            c = _fillet(f, sides, normal, surfaces, area[f])
            c = c and _measure_fillet(c, mesh, np.flatnonzero(labels == f), surfaces, normal, tol)
            if c:
                cands.append(c)
        if surfaces[f].kind in FLAT:
            c = _chamfer(f, sides, normal, surfaces, area[f])
            c = c and _verify_chamfer(c, surfaces, tol)
            if c:
                cands.append(c)

    # Narrowest first: a fillet's rails must be primary, a chamfer's must not be chamfers.
    cands.sort(key=lambda c: c['width'])
    accepted = {}
    for c in cands:
        if c['face'] in accepted:
            continue
        if not any(g in accepted and (c['kind'] == 'fillet' or accepted[g]['kind'] == 'chamfer')
                   for g in c['sides'][0] + c['sides'][1]):
            accepted[c['face']] = c
    # A blend a chamfer runs along stays among its sides however short a stretch: the
    # chamfer comes after it, and its edge follows it round.
    for c in accepted.values():
        c['sides'] = tuple(sorted(set(side) | {int(g) for g in rail['faces'] if g in accepted})
                           for side, rail in zip(c['sides'], c['rails']))

    # A chamfer round one edge loop is one size, but where the loop runs over curved faces
    # (a hole's edge crossing a fillet) the setbacks measure short: chamfer pieces on a
    # common face join whatever their sizes, and the chain takes its median.
    def joined(x, y):
        if x['kind'] == 'fillet':
            return same(x['size'], y['size'])
        return same(x['size'], y['size']) or bool(set(sum(x['sides'], [])) & set(sum(y['sides'], [])))

    joins = [(a, b) for (a, b), d in borders.items() if a in accepted and b in accepted
             and accepted[a]['kind'] == accepted[b]['kind'] and joined(accepted[a], accepted[b])
             and (d['tangent'] if accepted[a]['kind'] == 'fillet' else d['angle'] <= SOFT)]
    chain = connected_labels(len(surfaces), joins)
    chains = {}
    for f in accepted:
        chains.setdefault(chain[f], []).append(f)

    blends, member = [], {}
    for faces in chains.values():
        cs = [accepted[f] for f in faces]
        kind = cs[0]['kind']
        rail = sum(c['rail_length'] for c in cs)
        width = float(np.median([c['width'] for c in cs]))
        if rail < (FILLET_BAND if kind == 'fillet' else CHAMFER_BAND) * width:
            continue
        cs = _aligned(cs)
        faces = [c['face'] for c in cs]
        w = area[faces]

        def median(key):
            return _weighted_median(np.array([c[key] for c in cs], float), w)

        b = dict(kind=kind, faces=[int(f) for f in faces],
                 sides=tuple(sorted({int(g) for c in cs for g in c['sides'][k]} - set(faces)) for k in (0, 1)),
                 pieces=[dict(face=int(c['face']), sides=c['sides'], size=c['size'], setback=c['setback'],
                              rail_length=c['rail_length']) for c in cs],
                 convex=bool(np.average([c['convex'] for c in cs], weights=w) > 0.5),
                 turn_deg=median('turn'), width=width, rail_length=float(rail), profile=bool(rail < width),
                 quality=dict(sections=int(sum(c['quality']['sections'] for c in cs)),
                              spread=max(c['quality']['spread'] for c in cs),
                              gap=max(c['quality']['gap'] for c in cs)))
        if kind == 'fillet':
            b['radius'] = median('size')
        else:
            b['distance'] = median('size')
            b['distances'] = [_weighted_median(np.array([c['distances'][k] for c in cs]), w) for k in (0, 1)]
        for f in faces:
            member[f] = len(blends)
        blends.append(b)

    changed = True
    while changed:
        changed = False
        for f in nbrs:
            if f in member or surfaces[f].kind not in CURVED:
                continue
            tang = [g for g in nbrs[f] if borders[_key(f, g)]['tangent']]
            hits = sorted({member[g] for g in tang if g in member and blends[member[g]]['kind'] == 'fillet'})
            supports = {g for k in hits for g in blends[k]['sides'][0] + blends[k]['sides'][1]}
            if not hits or any(g not in member and g not in supports for g in tang):
                continue
            r = _radius(surfaces[f]) or _curvature_radius(mesh, labels, f, normal)
            if r is None or not all(same(r, blends[k]['radius']) for k in hits):
                continue
            b = _merged(blends, hits)
            b['faces'].append(int(f))
            member.update((g, hits[0]) for g in b['faces'])
            changed = True

    # Where a coarse export puts one facet across a fillet, segmentation sees planes and
    # cones, and a facet from rail to rail passes for a chamfer (the round end of a slot's
    # filleted edge). A face near a fillet whose corners all lie on the rolling ball's
    # surface between two faces that stay continues it, on the edge between those; and
    # faces walled in by a fillet and its supports (where its straight run turns into
    # the round) are part of it, but not a plane closing its end. Their surfaces fit
    # nothing real: a blend running along finds its edge on the faces beside them.
    walled = set()
    changed = True
    while changed:
        changed = False
        for f in nbrs:
            if f in member and blends[member[f]]['kind'] == 'fillet':
                continue
            near = set(nbrs[f]) | {h for g in nbrs[f] for h in nbrs[g]}
            near = sorted({member[g] for g in near if g in member and blends[member[g]]['kind'] == 'fillet'})
            for hits in sorted({tuple(k for k in near if same(blends[k]['radius'], blends[j]['radius'])
                                      and blends[k]['convex'] == blends[j]['convex']) for j in near}):
                if _continues(f, list(hits), blends, mesh, labels, surfaces, nbrs, member, area, normal, tol):
                    member.update((x, hits[0]) for x in blends[hits[0]]['faces'])
                    changed = True
                    break
        for k, b in enumerate(blends):
            if b['kind'] != 'fillet' or not b['faces']:
                continue
            stop = set(member) | set(b['sides'][0]) | set(b['sides'][1])
            # A plane square to the fillet's axis closes its end: it is no patch.
            axes = [surfaces[x].axis for x in b['faces'] if surfaces[x].kind == 'cylinder']
            for f in {g for x in b['faces'] for g in nbrs[x]} - stop:
                group = _enclosed(f, nbrs, stop, area[b['faces']].sum(), area)
                if group and all(any(member.get(g) == k for g in nbrs[x]) for x in group) and not any(
                        surfaces[x].kind == 'plane' and any(abs(surfaces[x].normal @ a) > np.cos(np.radians(TANGENT)) for a in axes)
                        for x in group):
                    b['faces'] += sorted(int(x) for x in group)
                    member.update((x, k) for x in group)
                    walled |= group
                    changed = True
                    break

    blends = [b for b in blends if b['faces']]
    member = {f: k for k, b in enumerate(blends) for f in b['faces']}
    for k, b in enumerate(blends):
        b['sides'] = tuple([g for g in side if g not in b['faces']] for side in b['sides'])
        b['sides'] = _beside(b['sides'], walled)
        for p in b['pieces']:
            p['sides'] = _beside(p['sides'], walled)
        b['patches'] = sorted(int(f) for f in walled & set(b['faces']))
        b['triangles'] = np.flatnonzero(np.isin(labels, b['faces']))
        b['area'] = float(area[b['faces']].sum())
        b['after'] = sorted({member[g] for g in b['sides'][0] + b['sides'][1] if g in member} - {k})
    return _ordered(blends)


def same(x, y):
    return abs(x - y) <= max(SAME[0] * max(x, y), SAME[1])


def _merged(blends, hits):
    """Blend hits[0] with blends hits[1:] folded into it (they are left empty)."""
    b = blends[hits[0]]
    for k in hits[1:]:
        o = blends[k]
        b['sides'] = tuple(sorted(set(x) | set(y)) for x, y in zip(b['sides'], o['sides']))
        b['rail_length'] += o['rail_length']
        b['faces'] += o['faces']
        b['pieces'] += o['pieces']
        o['faces'], o['pieces'] = [], []
    return b


def _continues(f, hits, blends, mesh, labels, surfaces, nbrs, member, area, normal, tol):
    """Whether face f continues fillets `hits` (one radius) across a coarse stretch: its
    corners on the rolling ball's surface between two faces that stay. If so it joins them
    (merged into one), on the edge between those two."""
    sides = [{g for k in hits for g in blends[k]['sides'][i]} for i in (0, 1)]
    if f in sides[0] | sides[1]:
        return False
    turn = np.radians(blends[hits[0]]['turn_deg'])
    if not (np.radians(MIN_TURN) <= turn <= np.radians(MAX_TURN)):
        return False
    r, convex = blends[hits[0]]['radius'], blends[hits[0]]['convex']
    supports = sorted(g for g in {g for g in nbrs[f] if g not in member} | sides[0] | sides[1]
                      if surfaces[g].kind in EXACT and area[g] >= 2 * area[f])  # faces that stay
    piece_sides = [(set(p['sides'][0]), set(p['sides'][1])) for k in hits for p in blends[k]['pieces']]
    pairs = [(g, h) for i, g in enumerate(supports) for h in supports[i + 1:]
             if not any(({g, h} <= s0 or {g, h} <= s1) for s0, s1 in piece_sides)]
    if not pairs or len(pairs) > MAX_PAIRS:
        return False
    pts = mesh.vertices[np.unique(mesh.triangles[labels == f])]
    limit = ON_BALL * tol  # an export's vertices lie on the true surface
    for some in (pts[np.linspace(0, len(pts) - 1, 32).astype(int)], pts):  # a quick look first
        err = np.array([_off_ball(some, surfaces[g], surfaces[h], normal, g, h, r, convex) for g, h in pairs])
        fits = (np.mean(err <= limit, axis=1) >= BALL_SHARE) & (err.max(axis=1) <= 2 * limit)
        if not fits.any():
            return False
        pairs = [pair for pair, fit in zip(pairs, fits) if fit]
    g, h = pairs[0]
    if f in member:  # a chamfer it passed for
        o = blends[member[f]]
        o['faces'] = [x for x in o['faces'] if x != f]
        o['pieces'] = [p for p in o['pieces'] if p['face'] != f]
    b = _merged(blends, hits)
    if h in b['sides'][0] or g in b['sides'][1]:
        g, h = h, g
    b['sides'] = (sorted(set(b['sides'][0]) | {g}), sorted(set(b['sides'][1]) | {h}))
    b['pieces'].append(dict(face=int(f), sides=([int(g)], [int(h)]), size=r, setback=float(r * np.tan(turn / 2)),
                            rail_length=float(area[f] / (r * turn))))
    b['faces'].append(int(f))
    return True


def _beside(sides, walled):
    """Sides without walled-in faces, where that leaves them any."""
    return tuple([g for g in side if g not in walled] or side for side in sides)


def _enclosed(start, nbrs, stop, cap, area):
    """The faces reachable from start without crossing `stop`, or None if their area
    passes cap (they are not walled in)."""
    if area[start] > cap:
        return None
    group, todo = {start}, [start]
    while todo:
        for g in nbrs[todo.pop()]:
            if g not in stop and g not in group:
                group.add(g)
                todo.append(g)
                if area[list(group)].sum() > cap:
                    return None
    return group


class _Offset:
    """Face g's surface moved d along its outward normal."""

    def __init__(self, surface, normal, g, d):
        self.surface, self.normal, self.g, self.d = surface, normal, g, d

    def signed_distance(self, p):
        return self.sign(p) * self.surface.signed_distance(p) - self.d

    def normal_at(self, p):
        return self.normal(self.g, p)

    def sign(self, p):
        return np.sign(np.sum(self.normal(self.g, p) * self.surface.normal_at(p), axis=1))


def _off_ball(pts, s1, s2, normal, g1, g2, r, convex):
    """How far each point is from the surface a ball of radius r sweeps rolling between
    faces g1 and g2 (inside the material if convex): its centre runs where both faces,
    moved r, meet."""
    d = -r if convex else r
    offsets = [_Offset(s1, normal, g1, d), _Offset(s2, normal, g2, d)]
    with np.errstate(all='ignore'):
        try:
            centres = project(offsets, pts, np.tan(np.radians(MIN_TURN) / 2))
        except np.linalg.LinAlgError:
            return np.full(len(pts), np.inf)
        miss = np.max([np.abs(o.signed_distance(centres)) for o in offsets], axis=0)
        # The faces must meet at an edge there, not run on side by side.
        turn = _angle(normal(g1, centres), normal(g2, centres))
        err = np.maximum(np.abs(np.linalg.norm(pts - centres, axis=1) - r), miss)
    return np.where(turn >= MIN_TURN, np.nan_to_num(err, nan=np.inf), np.inf)


def _key(a, b):
    return (a, b) if a < b else (b, a)


def _radius(s):
    if s.kind in ('cylinder', 'sphere'):
        return float(s.radius)
    if s.kind == 'torus':
        return float(s.minor_radius)
    return None


def _sides(f, nbrs, borders, area, sheet_area):
    """Candidate rails of face f: each neighbour alone, and each group of neighbours
    joined to each other by tangent borders. Each side: faces, border segments (and their
    mesh edges) with the owning face per segment, length, length-weighted median angle to
    f, convex share, area (largest coplanar sheet among its faces) and depth (support
    area / border length with f)."""
    nb = nbrs[f]
    at = {g: i for i, g in enumerate(nb)}
    group = connected_labels(len(nb), [(at[g], at[h]) for g in nb for h in nbrs[g]
                                       if h in at and h != g and borders[_key(g, h)]['tangent']])
    groups = {}
    for g in nb:
        groups.setdefault(group[at[g]], []).append(g)
    sets = [[g] for g in nb] + [sorted(G) for G in groups.values() if len(G) > 1]
    sides = []
    for faces in sets:
        ds = [borders[_key(f, g)] for g in faces]
        ang = np.concatenate([d['angles'] for d in ds])
        w = np.concatenate([d['lengths'] for d in ds])
        cvx = np.concatenate([d['convexes'] for d in ds])
        length = float(w.sum())
        if length <= 1e-15:
            continue
        angle = _weighted_median(ang, w)
        tangent = sum(d['length'] for d in ds if d['tangent']) >= 0.5 * length
        sides.append(dict(faces=faces, segments=np.concatenate([d['segments'] for d in ds]),
                          edges=np.concatenate([d['edges'] for d in ds]),
                          owner=np.concatenate([np.full(len(d['lengths']), g) for g, d in zip(faces, ds)]),
                          length=length, angle=angle, tangent=tangent,
                          lengths={g: d['length'] for g, d in zip(faces, ds)},
                          convex=float((w * cvx).sum() / length),
                          area=float(sheet_area[faces].max()), depth=float(area[faces].sum() / length)))
    return sides


def _main(side, share=0.1):
    """The faces carrying at least `share` of a side's rail (drops corner slivers)."""
    return [int(g) for g in side['faces'] if side['lengths'][g] >= share * side['length']]


def _pairs(sides):
    sides = sorted(sides, key=lambda s: -s['length'])[:MAX_SIDES]
    for i in range(len(sides)):
        for j in range(i + 1, len(sides)):
            if not set(sides[i]['faces']) & set(sides[j]['faces']):
                yield sides[i], sides[j]


def _fillet(f, sides, normal, surfaces, area):
    r = _radius(surfaces[f])
    # A tangent neighbour of the same radius continues this blend; it is not a rail.
    tang = [s for s in sides if s['tangent'] and not any(
        r is not None and _radius(surfaces[g]) is not None and same(r, _radius(surfaces[g])) for g in s['faces'])]
    best = None
    for s1, s2 in _pairs(tang):
        if max(s1['area'], s2['area']) < area:
            continue  # a blend rounds an edge between bigger faces
        m = _across(f, s1, s2, normal, supports=True)
        if m is None or not (MIN_TURN <= m['turn'] <= MAX_TURN and MIN_TURN <= m['A'] <= MAX_TURN):
            continue
        score = min(s1['length'], s2['length'])
        if best is None or score > best[0]:
            best = (score, s1, s2, m)
    if best is None:
        return None
    _, s1, s2, m = best
    turn = np.radians(m['turn'])
    chord_r = m['chord'] / (2 * np.sin(turn / 2))
    r = chord_r if r is None else r
    rail = 0.5 * (s1['length'] + s2['length'])
    if not FILL[0] <= area / (r * turn * rail) <= FILL[1]:
        return None
    # The face bulges out (its normal turns the way it travels) where it rounds an outside edge.
    return dict(kind='fillet', face=f, rails=(s1, s2), sides=(_main(s1), _main(s2)), size=float(r), turn=m['A'],
                convex=float(m['bulge'] > 0), rail_length=rail)


def _two_plane_radius(pts, s1, s2, normal, g1, g2, convex, r0):
    """1-DOF rolling-ball radius between two plane supports: the ball centre slides along
    the angle bisector C(r) = E + r * b of the two planes."""
    u1 = normal(g1, pts[:1])[0]
    u2 = normal(g2, pts[:1])[0]
    denom = 1.0 + float(u1 @ u2)
    if denom <= 1e-9:
        return r0
    sign = -1.0 if convex else 1.0
    b = sign * (u1 + u2) / denom
    e_dir = np.cross(u1, u2)
    e_len = np.linalg.norm(e_dir)
    if e_len <= 1e-9:
        return r0
    e_dir /= e_len
    edge_pt = project([s1, s2], pts[:1])[0]
    rel = pts - edge_pt
    q = rel - np.outer(rel @ e_dir, e_dir)

    def cost(rv):
        res = np.linalg.norm(q - rv * b[None, :], axis=1) - rv
        return float(res @ res)

    r = float(r0)
    B = float(b @ b) - 1.0
    if B > 1e-12:
        qb = q @ b
        q2 = np.einsum('ij,ij->i', q, q)
        disc = np.maximum(qb * qb - B * q2, 0.0)
        cand = (qb + np.sqrt(disc)) / B
        good = cand[np.isfinite(cand) & (cand > 0.0)]
        if len(good):
            r_seed = float(np.median(good))
            if r <= 0.0 or not np.isfinite(r) or cost(r_seed) < cost(r):
                r = r_seed
    c_cur = cost(r)
    for _ in range(12):
        v = q - r * b[None, :]
        dist = np.linalg.norm(v, axis=1)
        res = dist - r
        grad = -np.divide(v @ b, dist, out=np.zeros_like(dist), where=dist > 1e-15) - 1.0
        gg = float(grad @ grad)
        if gg <= 1e-24:
            break
        step = -float(grad @ res) / gg
        accepted = False
        for _ in range(6):
            nr = r + step
            if nr > 0.0 and np.isfinite(nr):
                c_new = cost(nr)
                if c_new < c_cur:
                    r, c_cur, accepted = nr, c_new, True
                    break
            step *= 0.5
        if not accepted or abs(step) < 1e-10 * max(1.0, r):
            break
    return r if r > 0 and np.isfinite(r) else r0


def _measure_fillet(c, mesh, tris, surfaces, normal, tol):
    """The fillet with its radius from cross-sections (with fewer than MIN_SECTIONS, a
    1-DOF rolling-ball fit between two planes or a trimmed refit), or None if the ball
    misses a support by more than CONTACT: the extended supports, filleted at that radius,
    would not reproduce it."""
    s1, s2 = c['rails']
    surface, turn = surfaces[c['face']], np.radians(c['turn'])
    radii, centres = _sections(mesh, tris, max(s1, s2, key=lambda s: s['length']), 2 * c['size'] * turn, tol)
    pts = mesh.vertices[np.unique(mesh.triangles[tris])]
    if len(radii) >= MIN_SECTIONS:
        r = float(np.median(radii))
    elif (len(c['sides'][0]) == 1 and len(c['sides'][1]) == 1
          and surfaces[c['sides'][0][0]].kind == 'plane' and surfaces[c['sides'][1][0]].kind == 'plane'):
        g1, g2 = c['sides'][0][0], c['sides'][1][0]
        r = _two_plane_radius(pts, surfaces[g1], surfaces[g2], normal, g1, g2, bool(c['convex']), c['size'])
    else:
        r = _refit_radius(surface, pts, c['size'])
    gap, spread = 0.0, 0.0
    if len(radii):
        # The ball touches each side on whichever of its faces it is nearest.
        gap = max(float(np.median(np.min([np.abs(surfaces[g].distance(centres) - radii) for g in side], axis=0)))
                  for side in c['sides'])
        if gap > max(CONTACT[0] * tol, CONTACT[1] * r):
            return None
        spread = float(np.subtract(*np.percentile(radii, [75, 25])))
    else:
        pairs = [(g1, g2) for g1 in c['sides'][0] for g2 in c['sides'][1]]
        if pairs:
            errs = np.min([_off_ball(pts, surfaces[g1], surfaces[g2], normal, g1, g2, r, bool(c['convex']))
                           for g1, g2 in pairs], axis=0)
            gap = float(np.median(errs))
            if not np.isfinite(gap) or gap > max(CONTACT[0] * tol, CONTACT[1] * r):
                return None
    return dict(c, size=r, width=r * turn, setback=float(r * np.tan(turn / 2)),
                quality=dict(sections=len(radii), spread=spread, gap=gap))


def _sections(mesh, tris, rail, reach, tol):
    """Circles fitted to cross-sections of the triangles `tris`, at SECTIONS points spaced
    evenly over the middle 80% of the rail (its longest run of edges): the radii and 3D
    centres of those whose points (within `reach` of the rail point) all lie within
    ROUND x r + 2 tol of their circle. Each section is normal to the rail's chord between
    points half a spacing either side, which smooths sliver zig-zags and follows curved
    rails. Its points are where it crosses mesh edges running along the rail (within
    ALONG): those lie on the surface, while edges across a facet's diagonal sag inside it
    (0.02 mm on an r = 20 mm arc)."""
    V = mesh.vertices
    path = max((V[c] for c in _runs(rail['edges'])), key=lambda p: np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    run = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    if run[-1] <= 1e-12:
        return np.zeros(0), np.zeros((0, 3))

    def at(s):
        return np.stack([np.interp(s, run, path[:, k]) for k in range(3)], axis=-1)

    step = 0.8 * run[-1] / SECTIONS
    s = 0.1 * run[-1] + (np.arange(SECTIONS) + 0.5) * step
    t = mesh.triangles[tris]
    edges = np.unique(np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1), axis=0)
    ends = V[edges]
    e_vec = ends[:, 1] - ends[:, 0]
    e_len = np.linalg.norm(e_vec, axis=1, keepdims=True)
    direction = np.divide(e_vec, e_len, out=np.zeros_like(e_vec), where=e_len > 0)
    radii, centres = [], []
    for p, d in zip(at(s), at(s + step / 2) - at(s - step / 2)):
        d_len = np.linalg.norm(d)
        if d_len <= 1e-12:
            continue
        d = d / d_len
        x = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0])
        x /= np.linalg.norm(x)
        y = np.cross(d, x)
        h = (ends - p) @ d
        cut = ((h[:, 0] < 0) != (h[:, 1] < 0)) & (np.abs(direction @ d) >= np.cos(np.radians(ALONG)))
        if not cut.any():
            continue
        q = ends[cut, 0] + (h[cut, 0] / (h[cut, 0] - h[cut, 1]))[:, None] * (ends[cut, 1] - ends[cut, 0])
        q = q[np.linalg.norm(q - p, axis=1) <= reach]
        if len(q) < SECTION_POINTS:
            continue
        uv = (q - p) @ np.c_[x, y]
        centre, r = _circle(uv)
        if r > 0 and np.abs(np.linalg.norm(uv - centre, axis=1) - r).max() <= ROUND * r + 2 * tol:
            radii.append(r)
            centres.append(p + centre[0] * x + centre[1] * y)
    return np.array(radii), np.array(centres).reshape(-1, 3)


def _circle(uv):
    """Centre and radius of the circle through 2D points (algebraic, Kasa)."""
    mean = uv.mean(axis=0)
    q = uv - mean
    sol = np.linalg.lstsq(np.c_[2 * q, np.ones(len(q))], (q ** 2).sum(axis=1), rcond=None)[0]
    r2 = max(float(sol[2] + sol[:2] @ sol[:2]), 0.0)
    return mean + sol[:2], float(np.sqrt(r2))


def _refit_radius(surface, points, r):
    """Radius from the face's surface refitted to its points, each round dropping those
    beyond twice the median distance (pieces of whatever crosses the fillet); a freeform
    face keeps r (the circle through its rails), a sphere its own."""
    if surface.kind not in ('cylinder', 'torus'):
        return r
    for _ in range(8):
        d = surface.distance(points)
        surface = refine(surface, points[d <= max(2 * np.median(d), 2e-4)])
    return _radius(surface)


def _runs(edges):
    """Mesh edges (vertex pairs) walked into runs of vertex indices, starting from run ends."""
    at = {}
    for i, (u, v) in enumerate(edges):
        at.setdefault(u, []).append(i)
        at.setdefault(v, []).append(i)
    used = np.zeros(len(edges), bool)
    runs = []
    for start in sorted(at, key=lambda u: len(at[u]) != 1):
        while not used[at[start]].all():
            run, u = [start], start
            while True:
                i = next((i for i in at[u] if not used[i]), None)
                if i is None:
                    break
                used[i] = True
                u = edges[i][1] if edges[i][0] == u else edges[i][0]
                run.append(u)
            runs.append(run)
    return runs


def _chamfer(f, sides, normal, surfaces, area):
    sharp = [s for s in sides if s['angle'] >= SHARP]
    best = None
    for s1, s2 in _pairs(sharp):
        if (s1['convex'] > 0.5) != (s2['convex'] > 0.5) or max(s1['area'], s2['area']) < area:
            continue
        m = _across(f, s1, s2, normal, supports=True, freeform=surfaces[f].kind == 'freeform')
        if m is None:
            continue
        a1, a2, A = m['a1'], m['a2'], m['A']
        if not (SUPPORT_ANGLE[0] <= A <= SUPPORT_ANGLE[1] and max(a1, a2) < MAX_FACE_ANGLE
                and abs(a1 + a2 - A) <= ANGLE_SUM and m['width_share'] >= WIDTH_SHARE):
            continue
        sA = np.sin(np.radians(A))
        dist = [m['chord'] * np.sin(np.radians(a2)) / sA, m['chord'] * np.sin(np.radians(a1)) / sA]
        if dist[0] > s1['depth'] or dist[1] > s2['depth']:
            continue  # the setback would eat the whole support: a floor between walls
        score = min(s1['length'], s2['length'])
        if best is None or score > best[0]:
            best = (score, s1, s2, m, dist)
    if best is None:
        return None
    _, s1, s2, m, dist = best
    rail = 0.5 * (s1['length'] + s2['length'])
    if not FILL[0] <= area / (m['chord'] * rail) <= FILL[1]:
        return None
    return dict(kind='chamfer', face=f, rails=(s1, s2), sides=(_main(s1), _main(s2)), size=float(np.mean(dist)),
                distances=[float(d) for d in dist], setback=float(max(dist)), width=m['chord'], turn=m['A'],
                convex=0.5 * (s1['convex'] + s2['convex']), rail_length=rail, matched=m['matched'])


def _verify_chamfer(c, surfaces, tol):
    """The chamfer, or None unless its supports, extended, meet in an edge (for MET of the
    matched rail points) that each rail sits its setback from: over the edge's middle,
    the median setback error and the setback's IQR within SETBACK. A median error rather
    than the error of the median: a flat land between sloped faces sits the right
    distance back on average but tapers along the edge; the IQR rejects a cut tapering
    along it, which no constant-distance chamfer makes. Each pair of matched points is projected onto the two faces
    that own them, so a rail along a plane-arc-plane wall meets each piece."""
    P, Q, oP, oQ = c['matched']
    edge = np.empty((2,) + P.shape)
    met = np.zeros(len(P), bool)
    for a, b in set(zip(oP.tolist(), oQ.tolist())):
        k = (oP == a) & (oQ == b)
        pair = [surfaces[a], surfaces[b]]
        try:
            e = project(pair, np.vstack([P[k], Q[k]]))
        except np.linalg.LinAlgError:
            continue
        if not np.isfinite(e).all():
            continue
        edge[:, k] = e.reshape(2, -1, 3)
        limit = tol if any(x.kind not in EXACT for x in pair) else 1e-6
        met[k] = np.all([np.abs(x.signed_distance(e)) <= limit for x in pair], axis=0).reshape(2, -1).all(axis=0)
    if met.mean() < MET or met.sum() < 2:
        return None
    edge, P, Q = edge[:, met], P[met], Q[met]
    along = (edge[0] - edge[0].mean(axis=0)) @ np.linalg.eigh(np.cov(edge[0].T))[1][:, -1]
    lo, hi = np.percentile(along, [100 * TRIM, 100 * (1 - TRIM)])
    middle = (along >= lo) & (along <= hi)
    back = [np.linalg.norm(x - e, axis=1)[middle] for x, e in ((P, edge[0]), (Q, edge[1]))]
    off = [float(np.median(np.abs(b - d))) for b, d in zip(back, c['distances'])]
    spread = max(float(np.subtract(*np.percentile(b, [75, 25]))) for b in back)
    if any(max(o, spread) > max(SETBACK[0] * tol, SETBACK[1] * d) for o, d in zip(off, c['distances'])):
        return None
    return dict(c, quality=dict(sections=int(middle.sum()), spread=spread, gap=max(off)))


def _aligned(pieces):
    """A chain's pieces with their sides (and chamfer distances) swapped where needed so
    that side A is the same side all along it, starting from the piece sharing most."""
    pending, A, B, out = list(pieces), set(), set(), []
    while pending:
        c = max(pending, key=lambda c: len((A | B) & set(c['sides'][0] + c['sides'][1])))
        pending.remove(c)
        s0, s1 = map(set, c['sides'])
        if len(A & s1) + len(B & s0) > len(A & s0) + len(B & s1):
            c = dict(c, sides=c['sides'][::-1])
            if 'distances' in c:
                c['distances'] = c['distances'][::-1]
        A |= set(c['sides'][0])
        B |= set(c['sides'][1])
        out.append(c)
    return out


def _ordered(blends):
    """The blends, each after those in its `after` (renumbered). Two blends can rest on
    each other, each a side of the other, where segmentation split their corner between
    them: the one reached first then goes after the other, and the other's `after` drops
    it."""
    order, open_ = [], set()

    def visit(k):
        if k not in order:
            open_.add(k)
            for j in list(blends[k]['after']):
                if j in open_:
                    blends[k]['after'].remove(j)
                else:
                    visit(j)
            open_.discard(k)
            order.append(k)

    for k in range(len(blends)):
        visit(k)
    new = {k: i for i, k in enumerate(order)}
    for b in blends:
        b['after'] = sorted(new[j] for j in b['after'])
    return [blends[k] for k in order]


def _across(f, s1, s2, normal, supports=False, freeform=False):
    """Match rail-1 samples to their closest points on rail 2 and back; the face's normal
    turn, the chord (median), the share of chords near the median, how the normal turns
    along the chord (bulge: positive where the face is convex), and (supports=True) the
    angles chamfer-support 1 (a1), chamfer-support 2 (a2), support-support (A). A
    freeform face's normals tilt toward its rails: its angles to the supports are taken
    from the chord between them instead."""
    p, ip = _samples(s1['segments'])
    q, iq = _samples(s2['segments'])
    qp, jq = _closest_on_segments(p, s2['segments'])
    pq, jp = _closest_on_segments(q, s1['segments'])
    P, Q = np.vstack([p, pq]), np.vstack([qp, q])
    oP = s1['owner'][np.r_[ip, jp]]
    oQ = s2['owner'][np.r_[jq, iq]]
    chord = np.linalg.norm(P - Q, axis=1)
    med = float(np.median(chord))
    if med <= 0:
        return None
    nP, nQ = normal(f, P), normal(f, Q)
    out = dict(turn=float(np.median(_angle(nP, nQ))), chord=med,
               width_share=float(np.mean(np.abs(chord - med) <= WIDTH_SPREAD * med)),
               bulge=float(np.median(np.einsum('ij,ij->i', Q - P, nQ - nP))))
    if supports:
        out['matched'] = (P, Q, oP, oQ)
        n1, n2 = _owner_normals(normal, oP, P), _owner_normals(normal, oQ, Q)
        if freeform:
            u = (Q - P) / np.maximum(chord, 1e-30)[:, None]
            out['a1'] = float(np.median(np.abs(90 - _angle(u, n1))))
            out['a2'] = float(np.median(np.abs(90 - _angle(u, n2))))
        else:
            out['a1'] = float(np.median(_angle(nP, n1)))
            out['a2'] = float(np.median(_angle(nQ, n2)))
        out['A'] = float(np.median(_angle(n1, n2)))
    return out


def _owner_normals(normal, owner, pts):
    out = np.empty_like(pts)
    for g in np.unique(owner):
        k = owner == g
        out[k] = normal(g, pts[k])
    return out


def _angle(u, v):
    return np.degrees(np.arccos(np.clip(np.einsum('ij,ij->i', u, v), -1, 1)))


def _samples(seg):
    """MAX_SAMPLES points evenly spaced by length over the border edges, with the index
    of the edge each lies on."""
    length = np.linalg.norm(seg[:, 1] - seg[:, 0], axis=1)
    cum = np.cumsum(length)
    at = (np.arange(MAX_SAMPLES) + 0.5) / MAX_SAMPLES * cum[-1]
    idx = np.minimum(np.searchsorted(cum, at), len(seg) - 1)
    t = np.clip((at - (cum[idx] - length[idx])) / np.maximum(length[idx], 1e-30), 0, 1)
    return seg[idx, 0] + t[:, None] * (seg[idx, 1] - seg[idx, 0]), idx


def _closest_on_segments(p, seg, chunk=64):
    """Closest point on any of the segments for each point, and that segment's index."""
    a, b = seg[:, 0], seg[:, 1]
    ab = b - a
    ll = np.maximum((ab * ab).sum(1), 1e-30)
    out = np.empty_like(p)
    which = np.empty(len(p), int)
    for k in range(0, len(p), chunk):
        x = p[k:k + chunk]
        t = np.clip(np.einsum('ijk,jk->ij', x[:, None] - a[None], ab) / ll, 0, 1)
        c = a[None] + t[..., None] * ab[None]
        j = ((x[:, None] - c) ** 2).sum(-1).argmin(1)
        out[k:k + chunk] = c[np.arange(len(x)), j]
        which[k:k + chunk] = j
    return out, which


def _borders(mesh, labels, surfaces, sign):
    """Per touching face pair (a < b): border segments (k, 2, 3) and their mesh edges
    (k, 2); per edge the angle between the faces' oriented surface normals at its
    midpoint, the convexity and length; the total length and length-weighted median
    angle."""
    t = mesh.triangles
    e = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
    owner = np.tile(np.arange(len(t)), 3)
    order = np.lexsort((e[:, 1], e[:, 0]))
    e, owner = e[order], owner[order]
    same = np.all(e[1:] == e[:-1], axis=1)
    tri_a, tri_b, edge = owner[:-1][same], owner[1:][same], e[:-1][same]
    la, lb = labels[tri_a], labels[tri_b]
    cut = la != lb
    tri_a, tri_b, edge, la, lb = tri_a[cut], tri_b[cut], edge[cut], la[cut], lb[cut]
    swap = la > lb
    tri_a, tri_b = np.where(swap, tri_b, tri_a), np.where(swap, tri_a, tri_b)
    la, lb = np.minimum(la, lb), np.maximum(la, lb)

    V = mesh.vertices
    seg = V[edge]
    mid = seg.mean(axis=1)
    length = np.linalg.norm(seg[:, 1] - seg[:, 0], axis=1)
    na, nb = np.empty_like(mid), np.empty_like(mid)
    for lab, out in ((la, na), (lb, nb)):
        for f in np.unique(lab):
            k = np.flatnonzero(lab == f)
            out[k] = sign[f] * surfaces[f].normal_at(mid[k])
    ang = _angle(na, nb)
    # Convex where the normals turn along a's boundary direction (a's winding runs
    # counter-clockwise seen from outside): (na x nb) . t_a > 0. Surface normals, not
    # facets: exports run zero-height slivers along sharp edges.
    rows = t[tri_a]
    p0 = np.argmax(rows == edge[:, :1], axis=1)
    p1 = np.argmax(rows == edge[:, 1:], axis=1)
    forward = (p1 - p0) % 3 == 1
    along = np.where(forward[:, None], seg[:, 1] - seg[:, 0], seg[:, 0] - seg[:, 1])
    convex = np.einsum('ij,ij->i', np.cross(na, nb), along) > 0

    key = la.astype(np.int64) * (len(surfaces) + 1) + lb
    order = np.argsort(key, kind='stable')
    uniq, starts = np.unique(key[order], return_index=True)
    starts = np.r_[starts, len(order)]
    out = {}
    for i, k in enumerate(uniq):
        idx = order[starts[i]:starts[i + 1]]
        a, b = int(k // (len(surfaces) + 1)), int(k % (len(surfaces) + 1))
        w = length[idx]
        angle = _weighted_median(ang[idx], w)
        out[(a, b)] = dict(segments=seg[idx], edges=edge[idx], length=float(w.sum()), angle=angle,
                           angles=ang[idx], convexes=convex[idx], lengths=w)
    return out


def _tolerance(radius, noise):
    """Largest angle at which a border still counts as tangent. On a noisy export the
    support's fit swallows the end of a fillet's arc as far as the arc stays within
    SWALLOW x noise of the support, so the segmented border sits up to
    acos(1 - SWALLOW noise / r) past the true tangent line (5 deg at r = 6 mm, 11 deg at
    r = 1.6 mm with 0.015 mm noise). Kept below SHARP."""
    swallowed = np.degrees(np.arccos(max(0.0, 1 - SWALLOW * noise / radius))) if np.isfinite(radius) else 0.0
    return min(TANGENT + swallowed, SHARP - 1)


def _weighted_median(x, w):
    s = np.argsort(x)
    cw = np.cumsum(w[s])
    if cw[-1] <= 0:
        return float(np.median(x))
    return float(x[s][min(int(np.searchsorted(cw, 0.5 * cw[-1])), len(x) - 1)])


def _curvature_radius(mesh, labels, f, normal):
    """1 / largest principal curvature, from a least-squares shape operator over the
    face's mesh edges (dn = S dp)."""
    t = mesh.triangles[labels == f]
    e = np.unique(np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1), axis=0)
    if len(e) < 6:
        return None
    vid, inv = np.unique(e, return_inverse=True)
    inv = inv.reshape(e.shape)
    nv = normal(f, mesh.vertices[vid])
    dp = mesh.vertices[e[:, 1]] - mesh.vertices[e[:, 0]]
    dn = nv[inv[:, 1]] - nv[inv[:, 0]]
    S = np.linalg.lstsq(dp, dn, rcond=None)[0]
    k = np.abs(np.linalg.eigvalsh(0.5 * (S + S.T))).max()
    return float(1 / k) if k > 1e-9 else None

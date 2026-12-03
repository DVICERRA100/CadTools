"""Turn a mesh body of a CAD part into an exact solid.

1. Read the mesh (Fusion works in cm; the core works in mm).
2. Segment it into faces and fit each face's exact surface: a fine export by the
   spacing of its strips, a coarse one by fitting (core).
3. Snap surfaces to designed values where the mesh supports it (core).
4. On a coarse export, replace chamfer strips the segmentation cut into slivers with
   one ruled face, split kinked groups into planes, cylinders, cones, spheres and tori,
   and only what none of those explains into NURBS faces; give faces the exact surfaces
   the mesh's own cross-sections show (a groove's profile where the teeth cut it, the
   rings of a turned face); then prefer planes where the data can't tell, and make
   mirrored halves match; then refit each face to the triangles really on it. Faces read
   from strips need none of this (core).
5. Find the fillets and chamfers, measure them, and take their faces out: the faces
   they join are extended until they meet in sharp edges (core).
6. Work out the exact topology: corners, edges as surface intersections (core).
7. Assemble those faces, edges and vertices into a B-rep with BRepBodyDefinition, in a
   base feature.
8. Put the fillets and chamfers back as Fusion features on the sharp edges, their sizes
   user parameters. A blend Fusion refuses is built as a face of the body instead.
"""

import time
from collections import Counter

import numpy as np

import adsk.core
import adsk.fusion

from prismatic import Mesh
from prismatic.blends import detect_blends
from prismatic.chamfers import rule_strips
from prismatic.check import check, summary
from prismatic.freeform import absorb_tiny_faces, merge_freeform, patch_unbounded
from prismatic.intent import apply_intent
from prismatic.profiles import from_sections
from prismatic.regions import connected_labels
from prismatic.regularize import refit, regularize
from prismatic.segment import segment
from prismatic.sharpen import sharp_edges, sharp_topology
from prismatic.strips import fine, segment_strips
from prismatic.topology import Arc, Line, Spline, build_topology

CM = 0.1  # mm -> cm
ROUNDS = 3  # builds: each one keeps as faces the blends Fusion refused in the one before
SAME = 0.01, 0.02  # mm, share: blend sizes this close share one user parameter
ON = 1e-3  # mm: a body edge this close to both of a blend's sides is the edge it rounds


STEPS = ('Reading mesh', 'Finding faces', 'Snapping to design values', 'Chamfers and freeform areas',
         'Finding fillets and chamfers', 'Building the solid in Fusion', 'Checking accuracy')


def convert(mesh_body):
    started = time.time()
    mesh_body = mesh_body.nativeObject or mesh_body  # work in the body's own component
    comp = mesh_body.parentComponent
    progress = adsk.core.Application.get().userInterface.createProgressDialog()
    progress.isCancelButtonShown = False
    progress.show('Mesh to Solid', '%m', 0, len(STEPS))
    step = iter(STEPS)

    def advance():
        progress.message = next(step)
        progress.progressValue += 1
        adsk.doEvents()

    try:
        advance()
        mesh = _read_mesh(mesh_body)
        advance()
        strips = fine(mesh)
        seg = segment_strips(mesh) if strips else segment(mesh)
        left_sharp = seg.left_sharp
        advance()
        seg = regularize(mesh, seg)
        advance()
        if strips:  # faces read from strips are whole, their boundaries on mesh edges
            seg = patch_unbounded(mesh, seg)
        else:
            seg = merge_freeform(mesh, rule_strips(mesh, seg))
            seg = refit(mesh, patch_unbounded(mesh, apply_intent(mesh, absorb_tiny_faces(mesh, from_sections(mesh, seg)))))
        advance()
        # Features need a timeline: a direct design gets the blends as faces of the body.
        parametric = comp.parentDesign.designType == adsk.fusion.DesignTypes.ParametricDesignType
        blends = detect_blends(mesh, seg) if parametric else []
        advance()
        design = comp.parentDesign
        names, parameters = _parameters(design, blends)
        kept = set()
        for attempt in range(ROUNDS):
            topo, kept = sharp_topology(mesh, seg, blends, kept)
            definition = _definition(topo)
            body = definition.createBody()
            if body is None:
                raise RuntimeError('Fusion could not build the body:\n' + '\n'.join(definition.outcomeInfo))
            start = design.timeline.count if parametric else 0
            body = _add_body(comp, body)
            body, refused = _blends(comp, body, mesh, seg, blends, kept, names)
            if not refused or attempt == ROUNDS - 1:
                break
            _undo(design, start)
            kept |= refused
        for parameter in parameters:
            if parameter.isDeletable:  # used by no feature
                parameter.deleteMe()
        if parametric and design.timeline.count - start > 1:
            design.timeline.timelineGroups.add(start, design.timeline.count - 1).name = 'Mesh to Solid'
        advance()
        report = _report(mesh, seg, topo, body, list(definition.outcomeInfo), blends, kept, refused, names, left_sharp, started)
    finally:
        progress.hide()
    mesh_body.isLightBulbOn = False
    return report


def _report(mesh, seg, topo, body, outcome, blends, kept, refused, names, left_sharp, started):
    kinds = Counter(f.surface.kind for f in topo.faces)
    curves = Counter(type(e.curve).__name__.lower() for e in topo.edges)
    lines = [
        'Sharp body faces: {} ({})'.format(len(topo.faces), ', '.join('{} {}'.format(n, k) for k, n in kinds.most_common())),
        'Edges: {} ({})'.format(len(topo.edges), ', '.join('{} {}'.format(n, k) for k, n in curves.most_common())),
        'Fillets and chamfers: {} found, {} as features, {} kept as faces{}'.format(
            len(blends), len(blends) - len(kept) - len(refused), len(kept),
            ', {} refused by Fusion (left sharp)'.format(len(refused)) if refused else ''),
        'Sizes: ' + (', '.join('{} x{}'.format(n, c) for n, c in sorted(Counter(
            n for k, b in enumerate(blends) if k not in kept | refused for n in names[k]).items())) or 'none'),
        *(['Rounds left sharp to re-add by hand: {} ({} mm)'.format(
            len(left_sharp), ', '.join('r{:.2f}'.format(r) for r in sorted({round(r, 2) for r in left_sharp})))] if left_sharp else []),
        'Core check: ' + summary(check(topo)),
        'Result: {}, {} faces'.format('solid' if body.isSolid else 'OPEN SURFACE (not a solid)', body.faces.count),
    ]
    if body.isSolid:
        try:
            solid_mm3 = body.volume / CM ** 3
            lines.append('Volume: solid {:.1f} mm³, mesh {:.1f} mm³ ({:+.2f}%)'.format(
                solid_mm3, mesh.volume(), 100 * (solid_mm3 / mesh.volume() - 1)))
        except RuntimeError:
            lines.append('Volume: Fusion could not measure it (the body is not sound)')
    deviation = _deviation(mesh, body)
    if deviation is not None:
        lines.append('Mesh vertices to result: median {:.4f} mm, max {:.4f} mm (sample of {})'.format(*deviation))
    problems = [o for o in outcome if '"code":4' not in o and 'simplified' not in o]
    if problems:
        counts = Counter(o.split('"description":"')[1].split('"')[0] if '"description":"' in o else o for o in problems)
        lines.append('Fusion reported: ' + '; '.join('{} x{}'.format(d, n) if n > 1 else d for d, n in counts.most_common(6)))
    lines.append('Took {:.1f} s'.format(time.time() - started))
    return '\n'.join(lines)


def _deviation(mesh, body, sample=400):
    """Distance from a sample of mesh vertices to the built body (mm)."""
    measure = adsk.core.Application.get().measureManager
    pick = mesh.vertices[np.linspace(0, len(mesh.vertices) - 1, min(sample, len(mesh.vertices))).astype(int)]
    try:
        d = np.array([measure.measureMinimumDistance(_point(p), body).value for p in pick]) / CM
    except Exception:
        return None
    return float(np.median(d)), float(d.max()), len(pick)


def _read_mesh(mesh_body):
    pm = mesh_body.mesh
    if pm.quadCount or pm.polygonCount:
        raise ValueError('Only triangle meshes are supported (this one has quads or polygons).')
    vertices = np.array(pm.nodeCoordinatesAsDouble).reshape(-1, 3) / CM
    triangles = np.array(pm.triangleNodeIndices).reshape(-1, 3)
    return Mesh(vertices, triangles).welded(1e-6)


def _point(p):
    return adsk.core.Point3D.create(*(float(c) * CM for c in p))


def _vector(v):
    return adsk.core.Vector3D.create(*(float(c) for c in v))


def _definition(topo):
    definition = adsk.fusion.BRepBodyDefinition.create()
    shell = definition.lumpDefinitions.add().shellDefinitions.add()
    vertices = [definition.createVertexDefinition(_point(v)) for v in topo.vertices]
    edges = [definition.createEdgeDefinitionByCurve(vertices[e.start], vertices[e.end], _curve(e.curve))
             for e in topo.edges]
    for face in topo.faces:
        boundary = np.vstack([topo.edges[edge].samples for loop in face.loops for edge, _ in loop])
        face_def = shell.faceDefinitions.add(_surface(face.surface, boundary), face.reversed)
        for loop in face.loops:
            loop_def = face_def.loopDefinitions.add()
            for edge, opposed in loop:
                loop_def.bRepCoEdgeDefinitions.add(edges[edge], opposed)
    return definition


def _surface(s, boundary):
    if s.kind == 'plane':
        return adsk.core.Plane.create(_point(s.point), _vector(s.normal))
    if s.kind == 'cylinder':
        return adsk.core.Cylinder.create(_point(s.point), _vector(s.axis), s.radius * CM)
    if s.kind == 'cone':
        h = 1.0  # any point along the axis; Fusion wants the radius there
        return adsk.core.Cone.create(_point(s.apex + h * s.axis), _vector(s.axis),
                                     h * np.tan(s.half_angle) * CM, s.half_angle)
    if s.kind == 'sphere':
        return adsk.core.Sphere.create(_point(s.center), s.radius * CM)
    open_ = adsk.core.NurbsSurfaceProperties.OpenNurbsSurface
    if s.kind == 'torus':
        # A whole torus closes on itself both ways and the kernel can trim the wrong side
        # of it: just the part the face spans, as an exact rational patch (a circle swept
        # round a circle), has no seam to get wrong.
        e1 = np.cross(s.axis, [1.0, 0, 0] if abs(s.axis[0]) < 0.9 else [0, 1.0, 0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(s.axis, e1)
        d = boundary - s.center
        h = d @ s.axis
        round_, round_knots = _arc(np.arctan2(d @ e2, d @ e1))
        tube, tube_knots = _arc(np.arctan2(h, np.linalg.norm(d - np.outer(h, s.axis), axis=1) - s.major_radius))
        points, weights = [], []
        for x, y, w in round_:  # V (round the tube) fastest
            for c, z, v in tube:
                points.append(_point(s.center + (s.major_radius + s.minor_radius * c) * (x * e1 + y * e2)
                                     + s.minor_radius * z * s.axis))
                weights.append(float(w * v))
        rational = open_ | adsk.core.NurbsSurfaceProperties.RationalNurbsSurface
        return adsk.core.NurbsSurface.create(2, 2, len(round_), len(tube), points, round_knots, tube_knots, weights,
                                             rational, rational)
    if s.kind == 'ruled':
        # Degree (3, 1); Fusion lists control points with V varying fastest. A ring round
        # a hole ends where it starts: open there, the kernel sees it touch itself.
        points = [_point(p) for pair in zip(s.control_a, s.control_b) for p in pair]
        ring = np.allclose(s.control_a[0], s.control_a[-1]) and np.allclose(s.control_b[0], s.control_b[-1])
        closed = adsk.core.NurbsSurfaceProperties.ClosedNurbsSurface
        return adsk.core.NurbsSurface.create(s.degree, 1, len(s.control_a), 2, points,
                                             [float(k) for k in s.knots], [0.0, 0.0, 1.0, 1.0], [],
                                             closed if ring else open_, open_)
    if s.kind == 'freeform':
        nu, nv, _ = s.control.shape
        points = [_point(p) for p in s.control.reshape(-1, 3)]  # row-major: V fastest
        return adsk.core.NurbsSurface.create(s.degree, s.degree, nu, nv, points,
                                             [float(k) for k in s.knots_u], [float(k) for k in s.knots_v], [], open_, open_)
    raise TypeError(s.kind)


def _arc(angles, margin=np.radians(2)):
    """The rational quadratic control points (x, y, weight) and knots of the shortest arc
    of the unit circle covering the angles, with a margin either side."""
    angles = np.sort(np.mod(angles, 2 * np.pi))
    gaps = np.diff(np.r_[angles, angles[0] + 2 * np.pi])
    start = angles[(np.argmax(gaps) + 1) % len(angles)] - margin
    span = min(2 * np.pi - gaps.max() + 2 * margin, 2 * np.pi)
    n = int(np.ceil(span / (np.pi / 2)))
    step = span / n
    control = []
    for k in range(n):
        a = start + k * step
        control += [(np.cos(a), np.sin(a), 1.0),
                    (np.cos(a + step / 2) / np.cos(step / 2), np.sin(a + step / 2) / np.cos(step / 2), np.cos(step / 2))]
    control.append((np.cos(start + span), np.sin(start + span), 1.0))
    knots = [0.0] * 3 + [k / n for k in range(1, n) for _ in (0, 1)] + [1.0] * 3
    return control, knots


def _curve(c):
    if isinstance(c, Line):
        return adsk.core.Line3D.create(_point(c.start), _point(c.end))
    if isinstance(c, Arc):
        return adsk.core.Arc3D.createByCenter(_point(c.center), _vector(c.normal), _vector(c.start - c.center),
                                              c.radius * CM, 0.0, c.sweep)
    if isinstance(c, Spline):
        return adsk.core.NurbsCurve3D.createNonRational([_point(p) for p in c.control_points], c.degree,
                                                        [float(k) for k in c.knots], False)
    raise TypeError(type(c).__name__)


def _add_body(comp, body):
    """Add the temporary body to the design: in a base feature for parametric designs."""
    if comp.parentDesign.designType == adsk.fusion.DesignTypes.DirectDesignType:
        return comp.bRepBodies.add(body)
    base = comp.features.baseFeatures.add()
    base.startEdit()
    try:
        comp.bRepBodies.add(body, base)
    finally:
        base.finishEdit()
    return base.bodies.item(0)


def _parameters(design, blends):
    """Per blend, the names of the user parameters holding its size: its radius, or its
    distance (two when its sides are set back differently). Sizes of one kind within
    SAME share a parameter, valued at their median. Returns (names, parameters)."""
    sizes = []
    for k, b in enumerate(blends):
        if b['kind'] == 'fillet':
            sizes.append([('fillet_r', b['radius'])])
        elif abs(b['distances'][0] - b['distances'][1]) <= max(SAME[0], SAME[1] * b['distance']):
            sizes.append([('chamfer_d', b['distance'])])
        else:
            sizes.append([('chamfer_d', d) for d in b['distances']])
    names = [[None] * len(s) for s in sizes]
    parameters = []
    for prefix in ('fillet_r', 'chamfer_d'):
        found = sorted((d, k, i) for k, s in enumerate(sizes) for i, (p, d) in enumerate(s) if p == prefix)
        n = 0
        while found:
            group = [x for x in found if x[0] - found[0][0] <= max(SAME[0], SAME[1] * found[0][0])]
            found = found[len(group):]
            n += 1
            while design.userParameters.itemByName(prefix + str(n)):  # an earlier conversion's
                n += 1
            name = prefix + str(n)
            mm = float(np.median([d for d, _, _ in group]))
            parameters.append(design.userParameters.add(
                name, adsk.core.ValueInput.createByString('{:.3f} mm'.format(mm)), 'mm', 'measured from the mesh'))
            for _, k, i in group:
                names[k][i] = name
    return names, parameters


def _blends(comp, body, mesh, seg, blends, kept, names):
    """Fillet and chamfer features for the blends not kept as faces, in the order they rest
    on each other: one feature per kind and size where Fusion takes them together, else
    one per run of blends that touch, leaving out those Fusion can't take. Returns (the body
    as it ends up, the blends Fusion refused)."""
    points = sharp_edges(mesh, seg, blends)
    touching = _touching(mesh, seg.labels)
    made, refused = {}, set()

    def attempt(batch):
        nonlocal body
        feature = _feature(comp, body, seg, [blends[k] for k in batch], [points[k] for k in batch],
                           names[batch[0]], made, blends)
        if feature is not None:
            body = feature.bodies.item(0)
            made.update((k, feature) for k in batch)
        return feature is not None

    def apply(batch):
        if attempt(batch):
            return
        if len(batch) == 1:
            refused.update(batch)
            return
        # Runs that meet end to end only go as one feature: split into runs that touch,
        # then find the one blend spoiling a run.
        run = connected_labels(len(batch), [(i, j) for i, k in enumerate(batch) for j, l in enumerate(batch)
                                            if i < j and any((f, g) in touching for f in blends[k]['faces']
                                                             for g in blends[l]['faces'])])
        runs = [[k for i, k in enumerate(batch) if run[i] == r] for r in np.unique(run)]
        if len(runs) > 1:
            for r in runs:
                apply(r)
            return
        for k in batch:
            if attempt([j for j in batch if j != k]):
                apply([k])
                return
        for k in batch:
            apply([k])

    for group in _groups(blends, kept, names):
        # A blend resting on one Fusion refused has no edge to go on: it goes too.
        refused.update(k for k in group if refused & set(blends[k]['after']))
        if [k for k in group if k not in refused]:
            apply([k for k in group if k not in refused])
    return body, refused


def _touching(mesh, labels):
    """Pairs of faces (both ways) sharing a mesh edge."""
    t = mesh.triangles
    edges = np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1)
    key = edges[:, 0] * len(mesh.vertices) + edges[:, 1]
    order = np.argsort(key, kind='stable')
    key, owner = key[order], np.tile(labels, 3)[order]
    same = (key[1:] == key[:-1]) & (owner[1:] != owner[:-1])
    a, b = owner[:-1][same].tolist(), owner[1:][same].tolist()
    return set(zip(a, b)) | set(zip(b, a))


def _groups(blends, kept, names):
    """The blends not kept, in groups to apply as one feature each, in order: one per kind
    and size, after the groups whose faces they rest on. A run of one size that carries on
    past a tangent joint (a chamfer along a profile, then along its fillet) must be one
    feature: Fusion can't end a blend there. Where groups rest on each other both ways,
    one per kind, size and depth of resting instead. A two-distance chamfer goes alone:
    which side gets which distance is checked per blend."""
    todo = [k for k in range(len(blends)) if k not in kept]
    depth = {}
    for k in todo:
        depth[k] = 1 + max([depth.get(j, -1) for j in blends[k]['after']], default=-1)
    for by_depth in (False, True):
        key = {k: (depth[k] if by_depth else 0, blends[k]['kind'], tuple(names[k]), k if len(names[k]) == 2 else -1)
               for k in todo}
        needs = {g: set() for g in key.values()}
        for k in todo:
            needs[key[k]].update(key[j] for j in blends[k]['after'] if j in key and key[j] != key[k])
        order = []
        while True:
            ready = sorted(g for g in needs if g not in order and needs[g] <= set(order))
            if not ready:
                break
            order += ready
        if len(order) == len(needs):
            return [[k for k in todo if key[k] == g] for g in order]


def _feature(comp, body, seg, blends, points, names, made, every):
    """The fillet or chamfer feature on the body edges where the blends' sides meet, or
    None (leaving nothing behind) if any is missing or Fusion refuses it."""
    applied = {f: feature for k, feature in made.items() for f in every[k]['faces']}
    index = _index(body)
    edges = adsk.core.ObjectCollection.create()
    short = []
    for b, at in zip(blends, points):
        for piece, p in zip(b['pieces'], at):
            found = _edges_on(index, seg, piece, p, applied)
            if not found:
                short.append((piece, p))
            for e in found:
                if not edges.contains(e):
                    edges.add(e)
    # A short piece where the chain passes from one face to the next (a hole's edge
    # leaving a wall for a fillet) has no edge of its own: it lies along its neighbours'.
    measure = adsk.core.Application.get().measureManager
    for piece, p in short:
        if not len(p) or not edges.count or not all(
                min(measure.measureMinimumDistance(_point(q), e).value for e in edges) / CM <= piece['setback'] + ON
                for q in p):
            return None
    features, sizes = comp.features, [adsk.core.ValueInput.createByString(n) for n in names]
    if blends[0]['kind'] == 'fillet':
        inp = features.filletFeatures.createInput()
        inp.edgeSetInputs.addConstantRadiusEdgeSet(edges, sizes[0], False)
        return _added(comp.parentDesign, features.filletFeatures, inp)
    # A chamfer Fusion can't end where its edges do carries on round the tangent joints
    # there (along a wall, round its fillet): coarse meshes often lose it along the curve.
    for chain in (False, True):
        for flipped in (False, True):
            inp = features.chamferFeatures.createInput2()
            if len(sizes) == 1:
                inp.chamferEdgeSets.addEqualDistanceChamferEdgeSet(edges, sizes[0], chain)
            else:
                inp.chamferEdgeSets.addTwoDistancesChamferEdgeSet(edges, sizes[0], sizes[1], flipped, chain)
            feature = _added(comp.parentDesign, features.chamferFeatures, inp)
            if feature is None:
                break
            if len(sizes) == 1 or not _swapped(feature, seg, blends[0]):
                return feature
            feature.deleteMe()
        else:
            return None  # swapped both ways round: Fusion took it, chaining won't help
    return None


def _index(body):
    """Each body edge with points along it (mm) and its faces' ids."""
    out = []
    for edge in body.edges:
        if edge.isDegenerate:
            continue
        _, t0, t1 = edge.evaluator.getParameterExtents()
        _, at = edge.evaluator.getPointsAtParameters([t0 + (t1 - t0) * (i + 0.5) / 5 for i in range(5)])
        points = np.array([[q.x, q.y, q.z] for q in at]) / CM
        out.append((edge, points, {f.tempId for f in edge.faces}))
    return out


def _edges_on(index, seg, piece, points, applied):
    """The body edges where a piece's two sides meet, near its points (on the sharp edge).
    A side that is a blend applied already is its feature's faces; else its surfaces."""
    if not len(points):
        return []
    lo, hi = points.min(axis=0) - 3 * piece['setback'] - ON, points.max(axis=0) + 3 * piece['setback'] + ON

    def on(side, at, faces):
        mine = {t.tempId for f in side if f in applied for t in applied[f].faces}
        surfaces = [seg.surfaces[f] for f in side if f not in applied]
        return bool(faces & mine) or any(s.distance(at).max() <= ON for s in surfaces)

    return [edge for edge, at, faces in index
            if (at >= lo).all() and (at <= hi).all() and all(on(side, at, faces) for side in piece['sides'])]


def _swapped(feature, seg, blend):
    """Whether a two-distance chamfer came out with its distances on the wrong sides: the
    rail on side A should lie further from side B than the other rail from side A, in
    proportion, when side A's distance is the larger."""
    a, b = ([seg.surfaces[f] for f in side] for side in blend['sides'])
    gap = {}
    for face in feature.faces:
        for edge in face.edges:
            _, t0, t1 = edge.evaluator.getParameterExtents()
            _, at = edge.evaluator.getPointsAtParameters([t0 + (t1 - t0) * (i + 0.5) / 3 for i in range(3)])
            p = np.array([[q.x, q.y, q.z] for q in at]) / CM
            for mine, other, key in ((a, b, 0), (b, a, 1)):
                if min(s.distance(p).max() for s in mine) <= ON:
                    gap[key] = min(s.distance(p).mean() for s in other)
    if len(gap) < 2:
        return False
    return (gap[0] - gap[1]) * (blend['distances'][0] - blend['distances'][1]) < 0


def _added(design, collection, inp):
    """collection.add(inp), or None, leaving nothing behind, if Fusion refused it."""
    start = design.timeline.count
    try:
        feature = collection.add(inp)
    except RuntimeError:
        feature = None
    if feature is not None and feature.healthState != adsk.fusion.FeatureHealthStates.ErrorFeatureHealthState:
        return feature
    _undo(design, start)
    return None


def _undo(design, start):
    """Delete what was added to the timeline from position start on."""
    timeline = design.timeline
    for i in reversed(range(start, timeline.count)):
        timeline.item(i).entity.deleteMe()

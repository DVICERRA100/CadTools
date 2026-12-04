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

import json
import time
from collections import Counter

import numpy as np

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # offline / unit-test environments without Autodesk Fusion
    adsk = None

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
DEVIATION_TOL = 0.05  # mm: report body faces whose deviation to the mesh exceeds this
DO_EVENTS_INTERVAL = 0.25  # s: minimum interval between adsk.doEvents() pumps

STEPS = (
    'Reading mesh',
    'Finding faces',
    'Snapping to design values',
    'Chamfers and freeform areas',
    'Finding fillets and chamfers',
    'Building the solid in Fusion',
    'Checking accuracy',
)


class _Cancelled(Exception):
    """Raised when the user clicks Cancel on the progress dialog."""


def convert(mesh_body):
    started = time.time()
    mesh_body = mesh_body.nativeObject or mesh_body  # work in the body's own component
    comp = mesh_body.parentComponent
    app = adsk.core.Application.get()
    design = comp.parentDesign
    active = adsk.fusion.Design.cast(app.activeProduct)
    if design is None or active is None or design != active:
        raise RuntimeError(
            'The selected mesh belongs to an external or inactive design. '
            'Open its source design or break its link before converting.'
        )

    progress = app.userInterface.createProgressDialog()
    progress.isCancelButtonShown = True
    progress.show('Mesh to Solid', '%m', 0, len(STEPS))
    last_pump = [0.0]
    completed = [0]

    def check_cancel(force_events=False):
        now = time.monotonic()
        if force_events or (now - last_pump[0] >= DO_EVENTS_INTERVAL):
            adsk.doEvents()
            last_pump[0] = now
        if progress.wasCancelled:
            raise _Cancelled()

    def begin_step(message):
        check_cancel(force_events=True)
        progress.message = message
        adsk.doEvents()
        last_pump[0] = time.monotonic()

    def finish_step():
        completed[0] += 1
        progress.progressValue = completed[0]
        check_cancel(force_events=True)

    parametric = design.designType == adsk.fusion.DesignTypes.ParametricDesignType
    parameters = []
    inserted = None  # (start, before_count) for timeline rollback
    direct_body = None
    succeeded = False

    try:
        begin_step(STEPS[0])
        mesh = _read_mesh(mesh_body)
        finish_step()

        begin_step(STEPS[1])
        strips = fine(mesh)
        seg = segment_strips(mesh) if strips else segment(mesh)
        left_sharp = seg.left_sharp
        finish_step()

        begin_step(STEPS[2])
        seg = regularize(mesh, seg)
        finish_step()

        begin_step(STEPS[3])
        if strips:  # faces read from strips are whole, their boundaries on mesh edges
            seg = patch_unbounded(mesh, seg)
        else:
            seg = merge_freeform(mesh, rule_strips(mesh, seg))
            seg = refit(
                mesh,
                patch_unbounded(
                    mesh,
                    apply_intent(mesh, absorb_tiny_faces(mesh, from_sections(mesh, seg))),
                ),
            )
        finish_step()

        begin_step(STEPS[4])
        # Features need a timeline: a direct design gets the blends as faces of the body.
        blends = detect_blends(mesh, seg) if parametric else []
        finish_step()

        begin_step(STEPS[5])
        names, parameters = _parameters(design, blends)
        kept = set()
        refused = set()
        start = 0
        before_count = 0
        for attempt in range(ROUNDS):
            check_cancel(force_events=True)
            topo, kept = sharp_topology(mesh, seg, blends, kept)
            definition = _definition(topo, mesh, seg)
            body = definition.createBody()
            if body is None:
                raise RuntimeError('Fusion could not build the body:\n' + '\n'.join(definition.outcomeInfo))
            start = design.timeline.markerPosition if parametric else 0
            before_count = design.timeline.count if parametric else 0
            body = _add_body(comp, body)
            if parametric:
                inserted = (start, before_count)
            else:
                direct_body = body
            body, refused = _blends(comp, body, mesh, seg, blends, kept, names, check_cancel=check_cancel)
            if not refused or attempt == ROUNDS - 1:
                break
            if parametric:
                _undo(design, start, before_count)
                inserted = None
            kept |= refused
        added = (design.timeline.count - before_count) if parametric else 0
        if parametric and added > 1:
            try:
                group = design.timeline.timelineGroups.add(start, start + added - 1)
                if group is not None:
                    group.name = 'Mesh to Solid'
            except RuntimeError:
                pass
        finish_step()

        begin_step(STEPS[6])
        report = _report(
            mesh, seg, topo, body, list(definition.outcomeInfo),
            blends, kept, refused, names, left_sharp, started,
            on_chunk=check_cancel,
        )
        finish_step()
        succeeded = True
    except _Cancelled:
        if parametric and inserted is not None:
            _undo(design, *inserted)
        elif direct_body is not None:
            try:
                direct_body.deleteMe()
            except RuntimeError:
                pass
        return 'Conversion cancelled.'
    except Exception:
        if parametric and inserted is not None:
            _undo(design, *inserted)
        elif direct_body is not None:
            try:
                direct_body.deleteMe()
            except RuntimeError:
                pass
        raise
    finally:
        for parameter in parameters:
            try:
                if (not succeeded) or parameter.isDeletable:  # used by no feature or run aborted
                    parameter.deleteMe()
            except RuntimeError:
                pass
        progress.hide()

    mesh_body.isLightBulbOn = False
    return report


def _parse_outcome_info(outcome):
    """Parse Fusion BRepBodyDefinition outcomeInfo strings (JSON with raw-string fallback)."""
    descriptions = []
    for raw in outcome:
        try:
            obj = json.loads(raw)
        except (TypeError, ValueError):
            obj = None
        if isinstance(obj, dict):
            code = obj.get('code')
            desc = str(obj.get('description', raw))
            if code == 4 or 'simplified' in desc.lower():
                continue
            descriptions.append(desc)
        else:
            text = str(raw)
            if '"code":4' in text or 'simplified' in text.lower():
                continue
            descriptions.append(text)
    return Counter(descriptions)


def _report(mesh, seg, topo, body, outcome, blends, kept, refused, names, left_sharp, started, on_chunk=None):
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
            mesh_mm3 = mesh.volume()
            if mesh_mm3 > 1e-9:
                lines.append('Volume: solid {:.1f} mm³, mesh {:.1f} mm³ ({:+.2f}%)'.format(
                    solid_mm3, mesh_mm3, 100 * (solid_mm3 / mesh_mm3 - 1)))
            else:
                lines.append('Volume: solid {:.1f} mm³ (mesh volume unavailable: {:.1f} mm³)'.format(
                    solid_mm3, mesh_mm3))
        except RuntimeError:
            lines.append('Volume: Fusion could not measure it (the body is not sound)')
    deviation = _deviation(mesh, body, on_chunk=on_chunk)
    if deviation is not None:
        m2b = deviation.get('mesh_to_body')
        b2m = deviation.get('body_to_mesh')
        if m2b is not None:
            lines.append(
                'Mesh -> body surface: median {:.4f} mm, p95 {:.4f} mm, p99 {:.4f} mm, max {:.4f} mm ({} pts)'.format(
                    m2b['median'], m2b['p95'], m2b['p99'], m2b['max'], m2b['count']))
        if b2m is not None:
            lines.append(
                'Body -> mesh: median {:.4f} mm, p95 {:.4f} mm, p99 {:.4f} mm, max {:.4f} mm ({} pts)'.format(
                    b2m['median'], b2m['p95'], b2m['p99'], b2m['max'], b2m['count']))
        worst = deviation.get('worst_faces') or []
        if worst:
            summary_faces = ', '.join('#{} ({}, {:.4f} mm)'.format(idx, kind, err) for idx, kind, err in worst[:5])
            lines.append('Faces above {:.3f} mm: {}'.format(DEVIATION_TOL, summary_faces))
    counts = _parse_outcome_info(outcome)
    if counts:
        lines.append('Fusion reported: ' + '; '.join('{} x{}'.format(d, n) if n > 1 else d for d, n in counts.most_common(6)))
    lines.append('Took {:.1f} s'.format(time.time() - started))
    return '\n'.join(lines)


def point_to_triangle_distance(points, vertices, triangles, chunk=256, tri_chunk=2048, on_chunk=None):
    """Exact Euclidean distance from each query point to the nearest point on a triangle soup.

    Vectorized Ericson (*Real-Time Collision Detection*, Section 5.1.5) covering all 7
    Voronoi regions and degenerate zero-area triangles without RuntimeWarnings.
    """
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(pts) == 0:
        return np.empty(0, dtype=np.float64)
    verts = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
    tris = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if len(tris) == 0 or len(verts) == 0:
        return np.full(len(pts), np.inf, dtype=np.float64)

    a_all = verts[tris[:, 0]]
    b_all = verts[tris[:, 1]]
    c_all = verts[tris[:, 2]]
    ab_all = b_all - a_all
    ac_all = c_all - a_all
    bc_all = c_all - b_all
    ab_ab_all = np.einsum('ij,ij->i', ab_all, ab_all)
    ab_ac_all = np.einsum('ij,ij->i', ab_all, ac_all)
    ac_ac_all = np.einsum('ij,ij->i', ac_all, ac_all)
    bc_bc_all = np.einsum('ij,ij->i', bc_all, bc_all)
    cross_all = np.cross(ab_all, ac_all)
    area2_sq_all = np.einsum('ij,ij->i', cross_all, cross_all)
    degen_all = area2_sq_all <= 1e-24 * np.maximum(ab_ab_all, ac_ac_all) ** 2

    out = np.full(len(pts), np.inf, dtype=np.float64)
    n_pts = len(pts)
    n_tris = len(tris)
    chunk = max(1, int(chunk))
    tri_chunk = max(1, int(tri_chunk))

    for p0 in range(0, n_pts, chunk):
        p1 = min(p0 + chunk, n_pts)
        p = pts[p0:p1]
        best_sq = np.full(p1 - p0, np.inf, dtype=np.float64)

        for t0 in range(0, n_tris, tri_chunk):
            t1 = min(t0 + tri_chunk, n_tris)
            a = a_all[t0:t1]
            b = b_all[t0:t1]
            ab = ab_all[t0:t1]
            ac = ac_all[t0:t1]
            bc = bc_all[t0:t1]
            ab_ab = ab_ab_all[t0:t1][None, :]
            ab_ac = ab_ac_all[t0:t1][None, :]
            ac_ac = ac_ac_all[t0:t1][None, :]
            bc_bc = bc_bc_all[t0:t1][None, :]
            area2_sq = area2_sq_all[t0:t1][None, :]
            degen = degen_all[t0:t1][None, :]

            ap = p[:, None, :] - a[None, :, :]
            d1 = np.einsum('cmk,mk->cm', ap, ab)
            d2 = np.einsum('cmk,mk->cm', ap, ac)
            d3 = d1 - ab_ab
            d4 = d2 - ab_ac
            d5 = d1 - ab_ac
            d6 = d2 - ac_ac

            vc = d1 * d4 - d3 * d2
            vb = d5 * d2 - d1 * d6
            va = d3 * d6 - d5 * d4

            den_ab = d1 - d3
            den_ac = d2 - d6
            num_bc = d4 - d3
            den_bc = num_bc + (d5 - d6)

            r1 = (d1 <= 0.0) & (d2 <= 0.0)
            r2 = (~r1) & (d3 >= 0.0) & (d4 <= d3)
            r3 = (~r1) & (~r2) & (vc <= 0.0) & (d1 >= 0.0) & (d3 <= 0.0) & (den_ab > 0.0)
            r4 = (~r1) & (~r2) & (~r3) & (d6 >= 0.0) & (d5 <= d6)
            r5 = (~r1) & (~r2) & (~r3) & (~r4) & (vb <= 0.0) & (d2 >= 0.0) & (d6 <= 0.0) & (den_ac > 0.0)
            r6 = (~r1) & (~r2) & (~r3) & (~r4) & (~r5) & (va <= 0.0) & (num_bc >= 0.0) & ((d5 - d6) >= 0.0) & (den_bc > 0.0)
            r7 = ~(r1 | r2 | r3 | r4 | r5 | r6)

            v = np.zeros_like(d1)
            w = np.zeros_like(d1)

            v = np.where(r2, 1.0, v)

            t_ab = np.divide(d1, den_ab, out=np.zeros_like(d1), where=den_ab > 0.0)
            v = np.where(r3, t_ab, v)

            w = np.where(r4, 1.0, w)

            t_ac = np.divide(d2, den_ac, out=np.zeros_like(d2), where=den_ac > 0.0)
            w = np.where(r5, t_ac, w)

            t_bc = np.divide(num_bc, den_bc, out=np.zeros_like(num_bc), where=den_bc > 0.0)
            v = np.where(r6, 1.0 - t_bc, v)
            w = np.where(r6, t_bc, w)

            den_int = va + vb + vc
            v_int = np.divide(vb, den_int, out=np.zeros_like(vb), where=den_int > 0.0)
            w_int = np.divide(vc, den_int, out=np.zeros_like(vc), where=den_int > 0.0)
            v = np.where(r7, v_int, v)
            w = np.where(r7, w_int, w)

            diff = ap - v[:, :, None] * ab[None, :, :] - w[:, :, None] * ac[None, :, :]
            d_sq = np.einsum('cmk,cmk->cm', diff, diff)

            # On collinear or extreme sliver triangles, rounding noise in va/vb/vc can
            # fall into r7 with a near-zero or cancelled denominator. Fall back to the
            # exact minimum distance over the three clamped triangle edges (AB, AC, BC).
            fallback_mask = degen | (r7 & ((den_int <= 1e-12 * area2_sq) | (np.abs(den_int - area2_sq) > 1e-3 * area2_sq)))
            if fallback_mask.any():
                s_ab = np.clip(np.divide(d1, ab_ab, out=np.zeros_like(d1), where=ab_ab > 0.0), 0.0, 1.0)
                e_ab = ap - s_ab[:, :, None] * ab[None, :, :]
                d_ab_sq = np.einsum('cmk,cmk->cm', e_ab, e_ab)

                s_ac = np.clip(np.divide(d2, ac_ac, out=np.zeros_like(d2), where=ac_ac > 0.0), 0.0, 1.0)
                e_ac = ap - s_ac[:, :, None] * ac[None, :, :]
                d_ac_sq = np.einsum('cmk,cmk->cm', e_ac, e_ac)

                bp = p[:, None, :] - b[None, :, :]
                bp_bc = np.einsum('cmk,mk->cm', bp, bc)
                s_bc = np.clip(np.divide(bp_bc, bc_bc, out=np.zeros_like(bp_bc), where=bc_bc > 0.0), 0.0, 1.0)
                e_bc = bp - s_bc[:, :, None] * bc[None, :, :]
                d_bc_sq = np.einsum('cmk,cmk->cm', e_bc, e_bc)

                d_edges = np.minimum(np.minimum(d_ab_sq, d_ac_sq), d_bc_sq)
                d_sq = np.where(fallback_mask, d_edges, d_sq)

            best_sq = np.minimum(best_sq, d_sq.min(axis=1))

        out[p0:p1] = np.sqrt(np.maximum(best_sq, 0.0))
        if on_chunk is not None:
            on_chunk()

    return out


def _distance_stats(distances):
    d = np.asarray(distances, dtype=np.float64)
    return {
        'median': float(np.median(d)),
        'p95': float(np.percentile(d, 95)),
        'p99': float(np.percentile(d, 99)),
        'max': float(d.max()),
        'count': int(len(d)),
    }


def _subsample_points(points, limit):
    n = len(points)
    if n <= limit:
        return points
    idx = np.linspace(0, n - 1, limit).astype(int)
    return points[idx]


def bidirectional_deviation(
    mesh_vertices,
    mesh_triangles,
    body_faces,
    mesh_sample=2000,
    body_sample=4000,
    tol=DEVIATION_TOL,
    chunk=256,
    on_chunk=None,
):
    """Compute bidirectional surface-to-surface deviation between an input mesh and tessellated B-rep faces.

    body_faces: iterable of (face_index, surface_kind, face_vertices_mm, face_triangles).
    Returns a dict with 'mesh_to_body', 'body_to_mesh', and 'worst_faces', or None if empty.
    """
    m_verts = np.asarray(mesh_vertices, dtype=np.float64).reshape(-1, 3)
    m_tris = np.asarray(mesh_triangles, dtype=np.int64).reshape(-1, 3)
    if len(m_verts) == 0 or len(m_tris) == 0:
        return None

    valid_faces = []
    all_b_verts = []
    all_b_tris = []
    offset = 0
    for face_idx, kind, f_verts, f_tris in body_faces:
        fv = np.asarray(f_verts, dtype=np.float64).reshape(-1, 3)
        ft = np.asarray(f_tris, dtype=np.int64).reshape(-1, 3)
        if len(fv) == 0 or len(ft) == 0:
            continue
        valid_faces.append((face_idx, kind, fv, ft))
        all_b_verts.append(fv)
        all_b_tris.append(ft + offset)
        offset += len(fv)

    if not valid_faces:
        return None

    body_verts = np.vstack(all_b_verts)
    body_tris = np.vstack(all_b_tris)

    # Mesh -> Body Surface (boundary triangles, never treating solid interior as 0)
    mesh_pts = _subsample_points(m_verts, mesh_sample)
    d_m2b = point_to_triangle_distance(mesh_pts, body_verts, body_tris, chunk=chunk, on_chunk=on_chunk)

    # Body -> Mesh (per-face tessellation points -> input mesh triangles)
    total_face_pts = sum(len(fv) for _, _, fv, _ in valid_faces)
    scale = min(1.0, body_sample / max(total_face_pts, 1))
    b2m_chunks = []
    worst_faces = []
    for face_idx, kind, fv, ft in valid_faces:
        # Include triangle centroids when a face tessellation is sparse so interior excursions show up
        centroids = fv[ft].mean(axis=1)
        pts = np.vstack([fv, centroids]) if len(fv) < 32 else fv
        budget = max(16, int(round(len(fv) * scale))) if total_face_pts > body_sample else len(pts)
        pts = _subsample_points(pts, budget)
        d_face = point_to_triangle_distance(pts, m_verts, m_tris, chunk=chunk, on_chunk=on_chunk)
        b2m_chunks.append(d_face)
        face_max = float(d_face.max())
        if face_max > tol:
            worst_faces.append((face_idx, kind, face_max))

    worst_faces.sort(key=lambda item: item[2], reverse=True)
    d_b2m = np.concatenate(b2m_chunks)

    return {
        'mesh_to_body': _distance_stats(d_m2b),
        'body_to_mesh': _distance_stats(d_b2m),
        'worst_faces': worst_faces,
    }


def _surface_kind_name(face):
    geom = getattr(face, 'geometry', None)
    if geom is None:
        return 'surface'
    if adsk is not None:
        st = getattr(geom, 'surfaceType', None)
        names = {
            adsk.core.SurfaceTypes.PlaneSurfaceType: 'plane',
            adsk.core.SurfaceTypes.CylinderSurfaceType: 'cylinder',
            adsk.core.SurfaceTypes.ConeSurfaceType: 'cone',
            adsk.core.SurfaceTypes.SphereSurfaceType: 'sphere',
            adsk.core.SurfaceTypes.TorusSurfaceType: 'torus',
            adsk.core.SurfaceTypes.EllipticalCylinderSurfaceType: 'elliptical_cylinder',
            adsk.core.SurfaceTypes.EllipticalConeSurfaceType: 'elliptical_cone',
            adsk.core.SurfaceTypes.NurbsSurfaceType: 'nurbs',
        }
        if st in names:
            return names[st]
    obj_type = getattr(geom, 'objectType', '')
    return obj_type.split('::')[-1].lower() if obj_type else 'surface'


def _extract_mesh_arrays(tm):
    """Return (vertices_mm, triangles) from a Fusion TriangleMesh, or None if invalid/empty."""
    if tm is None:
        return None
    try:
        coords = np.asarray(tm.nodeCoordinatesAsDouble, dtype=np.float64).reshape(-1, 3) / CM
        raw_idx = getattr(tm, 'nodeIndices', None)
        if raw_idx is None:
            raw_idx = getattr(tm, 'triangleNodeIndices', ())
        tris = np.asarray(raw_idx, dtype=np.int64).reshape(-1, 3)
    except Exception:
        return None
    if len(coords) == 0 or len(tris) == 0:
        return None
    return coords, tris


def _tessellate_body_faces(body):
    """Extract (face_index, surface_kind, vertices_mm, triangles) for each BRepFace."""
    result = []
    for i in range(body.faces.count):
        face = body.faces.item(i)
        mm = getattr(face, 'meshManager', None)
        if mm is None:
            continue
        arrays = None
        try:
            dm = mm.displayMeshes
            if dm and dm.count > 0:
                tm = getattr(dm, 'bestMesh', None) or dm.item(dm.count - 1)
                arrays = _extract_mesh_arrays(tm)
        except Exception:
            arrays = None
        if arrays is None:
            tm = None
            try:
                if hasattr(mm, 'createMeshCalculator'):
                    calc = mm.createMeshCalculator()
                    if hasattr(calc, 'surfaceTolerance'):
                        calc.surfaceTolerance = 0.01 * CM
                    tm = calc.calculate()
                elif hasattr(mm, 'calculateMesh'):
                    tm = mm.calculateMesh()
            except Exception:
                tm = None
            arrays = _extract_mesh_arrays(tm)
        if arrays is not None:
            coords, tris = arrays
            result.append((i, _surface_kind_name(face), coords, tris))
    return result


def _deviation(mesh, body, sample=400, on_chunk=None):
    """Bidirectional surface-to-surface deviation (mm) between input mesh and built body."""
    if len(mesh.vertices) == 0 or len(mesh.triangles) == 0:
        return None

    body_faces = _tessellate_body_faces(body)
    if body_faces and len(body_faces) == body.faces.count:
        return bidirectional_deviation(
            mesh.vertices,
            mesh.triangles,
            body_faces,
            mesh_sample=max(sample, 2000),
            body_sample=4000,
            tol=DEVIATION_TOL,
            on_chunk=on_chunk,
        )

    # Fallback when face tessellation is unavailable: measure against each BRepFace
    # (never against the solid body as a whole, which masks interior points as 0.0 mm).
    if adsk is None or body.faces.count == 0:
        return None
    measure = adsk.core.Application.get().measureManager
    pick = _subsample_points(mesh.vertices, sample)
    faces = [body.faces.item(i) for i in range(body.faces.count)]
    try:
        dists = []
        for idx, p in enumerate(pick):
            pt = _point(p)
            dists.append(min(measure.measureMinimumDistance(pt, f).value for f in faces) / CM)
            if on_chunk is not None and (idx + 1) % 32 == 0:
                on_chunk()
    except _Cancelled:
        raise
    except Exception:
        return None
    return {'mesh_to_body': _distance_stats(dists), 'body_to_mesh': None, 'worst_faces': []}


def _split_quads(verts, q):
    """Split (Q, 4) quad index rows into (2*Q, 3) triangles, preferring the non-inverted split
    for concave dart quads and falling back to the shorter diagonal for convex quads."""
    a = verts[q[:, 0]]
    b = verts[q[:, 1]]
    c = verts[q[:, 2]]
    d = verts[q[:, 3]]
    ac = c - a
    bd = d - b
    ac_ok = np.einsum('ij,ij->i', np.cross(b - a, ac), np.cross(ac, d - a)) > 0.0
    bd_ok = np.einsum('ij,ij->i', np.cross(b - a, d - a), np.cross(c - b, bd)) > 0.0
    shorter_ac = np.einsum('ij,ij->i', ac, ac) <= np.einsum('ij,ij->i', bd, bd)
    use_ac = np.where(ac_ok != bd_ok, ac_ok, shorter_ac)
    t1 = np.where(use_ac[:, None], q[:, [0, 1, 2]], q[:, [0, 1, 3]])
    t2 = np.where(use_ac[:, None], q[:, [0, 2, 3]], q[:, [1, 2, 3]])
    return np.vstack([t1, t2])


def _triangulate_polygon(coords, poly):
    """Triangulate a single polygon index list via 2D-projected ear clipping (fan fallback)."""
    n = len(poly)
    if n < 3:
        return []
    if n == 3:
        return [(int(poly[0]), int(poly[1]), int(poly[2]))]
    if n == 4:
        q = np.asarray(poly, dtype=np.int64).reshape(1, 4)
        return [tuple(int(v) for v in row) for row in _split_quads(coords, q)]

    pts = coords[np.asarray(poly, dtype=np.int64)]
    # Newell polygon normal
    nxt = np.roll(pts, -1, axis=0)
    normal = np.cross(pts - nxt, pts + nxt).sum(axis=0)
    norm_len = float(np.linalg.norm(normal))
    if norm_len <= 1e-18:
        return [(int(poly[0]), int(poly[i]), int(poly[i + 1])) for i in range(1, n - 1)]
    normal /= norm_len
    ref = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(normal, ref)
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)
    pts2d = np.column_stack([(pts - pts[0]) @ u, (pts - pts[0]) @ v])

    # Ensure CCW orientation in 2D
    ring = list(range(n))
    signed_area = 0.5 * sum(
        pts2d[i, 0] * pts2d[(i + 1) % n, 1] - pts2d[(i + 1) % n, 0] * pts2d[i, 1]
        for i in range(n)
    )
    orient = 1.0 if signed_area >= 0.0 else -1.0

    def cross2(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def point_in_tri(p, a, b, c):
        c1 = orient * cross2(a, b, p)
        c2 = orient * cross2(b, c, p)
        c3 = orient * cross2(c, a, p)
        return c1 >= -1e-12 and c2 >= -1e-12 and c3 >= -1e-12

    tris = []
    while len(ring) > 3:
        ear_found = False
        m = len(ring)
        for i in range(m):
            i_prev = ring[(i - 1) % m]
            i_curr = ring[i]
            i_next = ring[(i + 1) % m]
            a, b, c = pts2d[i_prev], pts2d[i_curr], pts2d[i_next]
            if orient * cross2(a, b, c) <= 1e-12:
                continue
            blocked = False
            for j in ring:
                if j in (i_prev, i_curr, i_next):
                    continue
                if point_in_tri(pts2d[j], a, b, c):
                    blocked = True
                    break
            if not blocked:
                tris.append((int(poly[i_prev]), int(poly[i_curr]), int(poly[i_next])))
                ring.pop(i)
                ear_found = True
                break
        if not ear_found:
            # Degenerate / self-intersecting fallback: fan the remaining ring
            for i in range(1, len(ring) - 1):
                tris.append((int(poly[ring[0]]), int(poly[ring[i]]), int(poly[ring[i + 1]])))
            return tris
    tris.append((int(poly[ring[0]]), int(poly[ring[1]]), int(poly[ring[2]])))
    return tris


def triangulate_mesh_faces(coords, tri_idx=(), quad_idx=(), poly_idx=(), poly_counts=()):
    """Normalize triangles, quads (shorter-diagonal split), and general polygons into (vertices, triangles)."""
    verts = np.asarray(coords, dtype=np.float64).reshape(-1, 3)
    parts = []

    if len(tri_idx):
        t = np.asarray(tri_idx, dtype=np.int64).reshape(-1, 3)
        if len(t):
            parts.append(t)

    if len(quad_idx):
        q = np.asarray(quad_idx, dtype=np.int64).reshape(-1, 4)
        if len(q):
            parts.append(_split_quads(verts, q))

    if len(poly_idx) and len(poly_counts):
        p_idx = np.asarray(poly_idx, dtype=np.int64).ravel()
        p_cnt = np.asarray(poly_counts, dtype=np.int64).ravel()
        poly_tris = []
        cursor = 0
        for count in p_cnt.tolist():
            if count <= 0:
                continue
            poly = p_idx[cursor:cursor + count]
            cursor += count
            if len(poly) >= 3:
                poly_tris.extend(_triangulate_polygon(verts, poly))
        if poly_tris:
            parts.append(np.asarray(poly_tris, dtype=np.int64).reshape(-1, 3))

    if not parts:
        return verts, np.empty((0, 3), dtype=np.int64)
    return verts, np.vstack(parts)


def _read_mesh(mesh_body):
    pm = mesh_body.mesh
    if pm is None:
        raise ValueError('The selected mesh body has no polygon mesh.')
    coords = np.asarray(pm.nodeCoordinatesAsDouble, dtype=np.float64).reshape(-1, 3) / CM
    tri_idx = pm.triangleNodeIndices if getattr(pm, 'triangleCount', 0) else ()
    quad_idx = pm.quadNodeIndices if getattr(pm, 'quadCount', 0) else ()
    poly_count = getattr(pm, 'polygonCount', 0)
    poly_idx = pm.polygonNodeIndices if poly_count else ()
    poly_counts = ()
    if poly_count:
        poly_counts = getattr(pm, 'nodeCountPerPolygon', None)
        if poly_counts is None:
            poly_counts = getattr(pm, 'polygonNodeCounts', ())
    vertices, triangles = triangulate_mesh_faces(coords, tri_idx, quad_idx, poly_idx, poly_counts)
    if len(vertices) == 0 or len(triangles) == 0:
        raise ValueError('The selected mesh body contains no valid triangles.')
    welded = Mesh(vertices, triangles).welded(1e-6)
    if len(welded.triangles) == 0:
        raise ValueError('The selected mesh body has no non-degenerate triangles after welding.')
    return welded


def _point(p):
    return adsk.core.Point3D.create(*(float(c) * CM for c in p))


def _vector(v):
    return adsk.core.Vector3D.create(*(float(c) for c in v))


def group_face_shells(topo):
    """Group face indices into edge-connected shells (each shell is a sorted list of face indices)."""
    n = len(topo.faces)
    if n == 0:
        return []
    edge_faces = {}
    for fi, face in enumerate(topo.faces):
        for loop in face.loops:
            for edge_idx, _ in loop:
                edge_faces.setdefault(edge_idx, []).append(fi)
    adj = [set() for _ in range(n)]
    for fis in edge_faces.values():
        if len(fis) > 1:
            for a in fis:
                for b in fis:
                    if a != b:
                        adj[a].add(b)
    visited = [False] * n
    shells = []
    for start in range(n):
        if visited[start]:
            continue
        stack = [start]
        visited[start] = True
        comp = []
        while stack:
            u = stack.pop()
            comp.append(u)
            for v in adj[u]:
                if not visited[v]:
                    visited[v] = True
                    stack.append(v)
        shells.append(sorted(comp))
    return shells


def _definition(topo, mesh=None, seg=None):
    definition = adsk.fusion.BRepBodyDefinition.create()
    lump = definition.lumpDefinitions.add()
    vertices = [definition.createVertexDefinition(_point(v)) for v in topo.vertices]
    edges = [definition.createEdgeDefinitionByCurve(vertices[e.start], vertices[e.end], _curve(e.curve))
             for e in topo.edges]
    for shell_faces in group_face_shells(topo):
        shell = lump.shellDefinitions.add()
        for fi in shell_faces:
            face = topo.faces[fi]
            loop_samples = []
            for loop in face.loops:
                ordered = []
                for edge_idx, opposed in loop:
                    pts = topo.edges[edge_idx].samples
                    ordered.append(pts[::-1] if opposed else pts)
                if ordered:
                    loop_samples.append(np.vstack(ordered))
            boundary = np.vstack(loop_samples) if loop_samples else np.empty((0, 3), dtype=np.float64)
            interior = None
            if face.surface.kind == 'torus' and mesh is not None and seg is not None and 0 <= face.label < len(seg.surfaces):
                tris = np.flatnonzero(seg.labels == face.label)
                if len(tris):
                    interior = mesh.vertices[np.unique(mesh.triangles[tris])]
            face_def = shell.faceDefinitions.add(
                _surface(face.surface, boundary, interior=interior, loop_samples=loop_samples),
                face.reversed,
            )
            for loop in face.loops:
                loop_def = face_def.loopDefinitions.add()
                for edge, opposed in loop:
                    loop_def.bRepCoEdgeDefinitions.add(edges[edge], opposed)
    return definition


def _cone_origin_and_radius(s, boundary):
    """Origin point along the cone axis and radius there (mm), placed at the face's mean height."""
    pts = np.asarray(boundary, dtype=np.float64).reshape(-1, 3)
    h = float(np.mean((pts - s.apex) @ s.axis)) if len(pts) else 1.0
    if h <= 1e-3:
        h = 1.0
    origin = s.apex + h * s.axis
    radius = float(h * np.tan(s.half_angle))
    return origin, radius


def _loop_winding(angles):
    """Total unwrapped angular change (radians) around a closed loop of angles."""
    if len(angles) < 3:
        return 0.0
    closed = np.r_[angles, angles[0]]
    deltas = np.mod(np.diff(closed) + np.pi, 2 * np.pi) - np.pi
    return float(np.abs(deltas.sum()))


def _torus_nurbs_data(s, samples, loop_samples=None):
    """Compute rational quadratic NURBS patch data for a torus face (pure numpy, mm).

    Returns (control_points_mm, weights, nu, nv, round_knots, tube_knots, round_closed, tube_closed).
    """
    axis = np.asarray(s.axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis)
    e1 = np.cross(axis, [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)

    pts = np.asarray(samples, dtype=np.float64).reshape(-1, 3)
    d = pts - s.center
    h = d @ axis
    round_angles = np.arctan2(d @ e2, d @ e1)
    tube_angles = np.arctan2(h, np.linalg.norm(d - np.outer(h, axis), axis=1) - s.major_radius)

    round_hint = None
    tube_hint = None
    if loop_samples:
        for lp in loop_samples:
            lp_arr = np.asarray(lp, dtype=np.float64).reshape(-1, 3)
            if len(lp_arr) < 3:
                continue
            ld = lp_arr - s.center
            lh = ld @ axis
            la_round = np.arctan2(ld @ e2, ld @ e1)
            la_tube = np.arctan2(lh, np.linalg.norm(ld - np.outer(lh, axis), axis=1) - s.major_radius)
            if _loop_winding(la_round) > np.pi:
                round_hint = True
            if _loop_winding(la_tube) > np.pi:
                tube_hint = True

    round_, round_knots, round_closed = _arc(round_angles, closed=round_hint)
    tube, tube_knots, tube_closed = _arc(tube_angles, closed=tube_hint)

    points = []
    weights = []
    for x, y, w in round_:  # V (round the tube) fastest
        radial = x * e1 + y * e2
        for c, z, v in tube:
            points.append(s.center + (s.major_radius + s.minor_radius * c) * radial + s.minor_radius * z * axis)
            weights.append(float(w * v))
    return (
        np.asarray(points, dtype=np.float64),
        weights,
        len(round_),
        len(tube),
        round_knots,
        tube_knots,
        round_closed,
        tube_closed,
    )


def _surface(s, boundary, interior=None, loop_samples=None):
    if s.kind == 'plane':
        return adsk.core.Plane.create(_point(s.point), _vector(s.normal))
    if s.kind == 'cylinder':
        return adsk.core.Cylinder.create(_point(s.point), _vector(s.axis), s.radius * CM)
    if s.kind == 'cone':
        origin, radius = _cone_origin_and_radius(s, boundary)
        return adsk.core.Cone.create(_point(origin), _vector(s.axis), radius * CM, s.half_angle)
    if s.kind == 'sphere':
        return adsk.core.Sphere.create(_point(s.center), s.radius * CM)
    open_ = adsk.core.NurbsSurfaceProperties.OpenNurbsSurface
    closed_prop = adsk.core.NurbsSurfaceProperties.ClosedNurbsSurface
    if s.kind == 'torus':
        # A whole torus closes on itself both ways and the kernel can trim the wrong side
        # of it: just the part the face spans, as an exact rational patch (a circle swept
        # round a circle), has no seam to get wrong unless a direction truly closes 360 deg.
        samples = np.vstack([boundary, interior]) if interior is not None and len(interior) else boundary
        pts_mm, weights, nu, nv, round_knots, tube_knots, round_closed, tube_closed = _torus_nurbs_data(
            s, samples, loop_samples=loop_samples
        )
        points = [_point(p) for p in pts_mm]
        rational_prop = adsk.core.NurbsSurfaceProperties.RationalNurbsSurface
        u_prop = (closed_prop if round_closed else open_) | rational_prop
        v_prop = (closed_prop if tube_closed else open_) | rational_prop
        return adsk.core.NurbsSurface.create(2, 2, nu, nv, points, round_knots, tube_knots, weights, u_prop, v_prop)
    if s.kind == 'ruled':
        # Degree (3, 1); Fusion lists control points with V varying fastest. A ring round
        # a hole ends where it starts: open there, the kernel sees it touch itself.
        points = [_point(p) for pair in zip(s.control_a, s.control_b) for p in pair]
        ring = np.allclose(s.control_a[0], s.control_a[-1]) and np.allclose(s.control_b[0], s.control_b[-1])
        return adsk.core.NurbsSurface.create(s.degree, 1, len(s.control_a), 2, points,
                                             [float(k) for k in s.knots], [0.0, 0.0, 1.0, 1.0], [],
                                             closed_prop if ring else open_, open_)
    if s.kind == 'freeform':
        nu, nv, _ = s.control.shape
        points = [_point(p) for p in s.control.reshape(-1, 3)]  # row-major: V fastest
        return adsk.core.NurbsSurface.create(s.degree, s.degree, nu, nv, points,
                                             [float(k) for k in s.knots_u], [float(k) for k in s.knots_v], [], open_, open_)
    raise TypeError(s.kind)


def _arc(angles, margin=np.radians(2), closed=None):
    """Rational quadratic control points (x, y, weight), knots, and closed flag for the
    unit-circle arc covering `angles`, with a margin either side.

    Detects closed 360-degree rings (including coarse 12-89 segment circular loops where
    max gap exceeds 2 * margin) and guards empty inputs cleanly.
    """
    angles = np.asarray(angles, dtype=np.float64).ravel()
    if angles.size == 0:
        start = 0.0
        span = 2 * np.pi
        is_closed = True
    else:
        angles = np.sort(np.mod(angles, 2 * np.pi))
        gaps = np.diff(np.r_[angles, angles[0] + 2 * np.pi])
        gap_idx = int(np.argmax(gaps))
        max_gap = float(gaps[gap_idx])
        other_gaps = np.delete(gaps, gap_idx)
        nz_other = other_gaps[other_gaps > 1e-9]

        if closed is True:
            is_closed = True
        elif closed is False:
            is_closed = bool(max_gap <= 2 * margin)
        else:
            is_closed = bool(
                max_gap <= 2 * margin
                or (
                    len(nz_other) >= 3
                    and max_gap <= np.radians(60.0)
                    and max_gap <= 2.5 * float(nz_other.max())
                )
            )

        if is_closed:
            start = 0.0
            span = 2 * np.pi
        else:
            start = float(angles[(gap_idx + 1) % len(angles)] - margin)
            span = float(min(2 * np.pi - max_gap + 2 * margin, 2 * np.pi))
            if abs(span - 2 * np.pi) < 1e-9:
                is_closed = True
                start = 0.0
                span = 2 * np.pi

    n = max(1, int(np.ceil(span / (np.pi / 2))))
    step = span / n
    half_cos = float(np.cos(step / 2))
    control = []
    for k in range(n):
        a = start + k * step
        mid = a + step / 2
        control.append((float(np.cos(a)), float(np.sin(a)), 1.0))
        control.append((float(np.cos(mid) / half_cos), float(np.sin(mid) / half_cos), half_cos))
    if is_closed:
        control.append(control[0])
    else:
        control.append((float(np.cos(start + span)), float(np.sin(start + span)), 1.0))
    knots = [0.0] * 3 + [k / n for k in range(1, n) for _ in (0, 1)] + [1.0] * 3
    return control, knots, is_closed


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
        added = comp.bRepBodies.add(body)
        if added is None:
            raise RuntimeError('Fusion failed to add the body to the component.')
        return added
    base = comp.features.baseFeatures.add()
    editing = False
    try:
        if base.startEdit() is False:
            raise RuntimeError('Failed to start editing base feature.')
        editing = True
        comp.bRepBodies.add(body, base)
        base.finishEdit()
        editing = False
        if base.bodies.count == 0:
            raise RuntimeError('Base feature produced no bodies.')
        return base.bodies.item(0)
    except Exception:
        if editing:
            try:
                base.finishEdit()
            except RuntimeError:
                pass
        try:
            base.deleteMe()
        except RuntimeError:
            pass
        raise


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


def _blends(comp, body, mesh, seg, blends, kept, names, check_cancel=None):
    """Fillet and chamfer features for the blends not kept as faces, in the order they rest
    on each other: one feature per kind and size where Fusion takes them together, else
    one per run of blends that touch, leaving out those Fusion can't take. Returns (the body
    as it ends up, the blends Fusion refused)."""
    points = sharp_edges(mesh, seg, blends)
    touching = _touching(mesh, seg.labels)
    made, refused = {}, set()

    def attempt(batch):
        nonlocal body
        if check_cancel is not None:
            check_cancel()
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
        # Leave-one-out is redundant for a 2-element batch (each subset is a singleton).
        if len(batch) > 2:
            for k in batch:
                if attempt([j for j in batch if j != k]):
                    apply([k])
                    return
        for k in batch:
            apply([k])

    for group in _groups(blends, kept, names):
        if check_cancel is not None:
            check_cancel()
        # A blend resting on one Fusion refused has no edge to go on: it goes too.
        refused.update(k for k in group if refused & set(blends[k]['after']))
        remaining = [k for k in group if k not in refused]
        if remaining:
            apply(remaining)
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
    return []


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
    if not edges.count:
        return None
    features, sizes = comp.features, [adsk.core.ValueInput.createByString(n) for n in names]
    if blends[0]['kind'] == 'fillet':
        inp = features.filletFeatures.createInput()
        try:
            inp.edgeSetInputs.addConstantRadiusEdgeSet(edges, sizes[0], False)
        except RuntimeError:
            return None
        return _added(comp.parentDesign, features.filletFeatures, inp)
    # A chamfer Fusion can't end where its edges do carries on round the tangent joints
    # there (along a wall, round its fillet): coarse meshes often lose it along the curve.
    flips = (False,) if len(sizes) == 1 else (False, True)
    for chain in (False, True):
        swapped_count = 0
        for flipped in flips:
            inp = features.chamferFeatures.createInput2()
            try:
                if len(sizes) == 1:
                    inp.chamferEdgeSets.addEqualDistanceChamferEdgeSet(edges, sizes[0], chain)
                else:
                    inp.chamferEdgeSets.addTwoDistancesChamferEdgeSet(edges, sizes[0], sizes[1], flipped, chain)
            except RuntimeError:
                continue
            feature = _added(comp.parentDesign, features.chamferFeatures, inp)
            if feature is None:
                continue
            if len(sizes) == 1 or not _swapped(feature, seg, blends[0]):
                return feature
            swapped_count += 1
            feature.deleteMe()
        if len(sizes) == 2 and swapped_count == 2:
            return None  # swapped both ways round: Fusion took it, chaining won't help
    return None


def _index(body):
    """Each body edge with points along it (mm) and its faces' ids."""
    out = []
    for edge in body.edges:
        if edge.isDegenerate:
            continue
        ok_ext, t0, t1 = edge.evaluator.getParameterExtents()
        if not ok_ext:
            continue
        ok_pts, at = edge.evaluator.getPointsAtParameters([t0 + (t1 - t0) * (i + 0.5) / 5 for i in range(5)])
        if not ok_pts or not at:
            continue
        points = np.array([[q.x, q.y, q.z] for q in at], dtype=np.float64) / CM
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
    if not a or not b:
        return False
    gaps = ([], [])
    for face in feature.faces:
        for edge in face.edges:
            if edge.isDegenerate:
                continue
            ok_ext, t0, t1 = edge.evaluator.getParameterExtents()
            if not ok_ext:
                continue
            ok_pts, at = edge.evaluator.getPointsAtParameters([t0 + (t1 - t0) * (i + 0.5) / 3 for i in range(3)])
            if not ok_pts or not at:
                continue
            p = np.array([[q.x, q.y, q.z] for q in at], dtype=np.float64) / CM
            for mine, other, key in ((a, b, 0), (b, a, 1)):
                if not mine or not other:
                    continue
                if min(s.distance(p).max() for s in mine) <= ON:
                    gaps[key].append(float(min(s.distance(p).mean() for s in other)))
    if not gaps[0] or not gaps[1]:
        return False
    return (float(np.median(gaps[0])) - float(np.median(gaps[1]))) * (blend['distances'][0] - blend['distances'][1]) < 0


def _added(design, collection, inp):
    """collection.add(inp), or None, leaving nothing behind, if Fusion refused it."""
    start = design.timeline.markerPosition
    before_count = design.timeline.count
    try:
        feature = collection.add(inp)
    except RuntimeError:
        feature = None
    healthy = adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState
    if feature is not None and feature.healthState == healthy and feature.bodies.count > 0:
        return feature
    _undo(design, start, before_count)
    return None


def _undo(design, start, before_count):
    """Delete features inserted at `start` since the timeline had `before_count` items."""
    timeline = design.timeline
    added = timeline.count - before_count
    if added <= 0:
        return
    for i in reversed(range(start, start + added)):
        remaining = timeline.count - before_count
        if remaining <= 0:
            break
        idx = min(i, start + remaining - 1)
        if idx < start or idx >= timeline.count:
            continue
        item = timeline.item(idx)
        if item is not None and item.entity is not None:
            try:
                item.entity.deleteMe()
            except RuntimeError:
                pass

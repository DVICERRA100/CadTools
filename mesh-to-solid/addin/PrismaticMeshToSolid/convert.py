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

import inspect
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
from prismatic.regions import connected_labels, group_indices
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


def _same_design(design, active):
    """Check whether two Fusion Design references belong to the same document."""
    if design is None or active is None:
        return False
    d_doc = getattr(design, 'parentDocument', None)
    a_doc = getattr(active, 'parentDocument', None)
    d_cid = getattr(d_doc, 'creationId', None) if d_doc is not None else None
    a_cid = getattr(a_doc, 'creationId', None) if a_doc is not None else None
    if d_cid is not None and a_cid is not None:
        return d_cid == a_cid
    return design == active


def _call_cancellable(fn, *args, check_cancel=None):
    """Invoke `fn(*args)` passing `check_cancel` when the callable accepts it."""
    if check_cancel is not None:
        try:
            params = inspect.signature(fn).parameters
            if 'check_cancel' in params or any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values()):
                return fn(*args, check_cancel=check_cancel)
        except (TypeError, ValueError):
            pass
    return fn(*args)


def convert(mesh_body):
    started = time.time()
    mesh_body = mesh_body.nativeObject or mesh_body  # work in the body's own component
    comp = mesh_body.parentComponent
    app = adsk.core.Application.get()
    design = comp.parentDesign
    active = adsk.fusion.Design.cast(app.activeProduct)
    if not _same_design(design, active):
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
        seg = _call_cancellable(segment_strips if strips else segment, mesh, check_cancel=check_cancel)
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

    try:
        mesh_body.isLightBulbOn = False
    except RuntimeError:
        pass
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


_LEAF_SIZE = 8
_SUPER_SIZE = 16
_PAIR_BATCH = 65536


def _spread_bits_10(v):
    """Spread 10-bit uint32 coordinates to 30-bit Morton bit positions."""
    v = (v | (v << np.uint32(16))) & np.uint32(0x030000FF)
    v = (v | (v << np.uint32(8))) & np.uint32(0x0300F00F)
    v = (v | (v << np.uint32(4))) & np.uint32(0x030C30C3)
    v = (v | (v << np.uint32(2))) & np.uint32(0x09249249)
    return v


def _box_d2_matrix(p, bmin, bmax):
    """Exact squared distance from each point in `p` (C, 3) to each AABB (B, 3) -> (C, B)."""
    dx = np.maximum(0.0, np.maximum(bmin[None, :, 0] - p[:, None, 0], p[:, None, 0] - bmax[None, :, 0]))
    dy = np.maximum(0.0, np.maximum(bmin[None, :, 1] - p[:, None, 1], p[:, None, 1] - bmax[None, :, 1]))
    dz = np.maximum(0.0, np.maximum(bmin[None, :, 2] - p[:, None, 2], p[:, None, 2] - bmax[None, :, 2]))
    return dx * dx + dy * dy + dz * dz


class _TriangleIndex:
    """Precomputed triangle geometry and 2-level Morton-ordered AABB hierarchy for exact Ericson 5.1.5 queries."""

    def __init__(self, vertices, triangles):
        verts = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
        tris = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
        self.n_tris = len(tris)
        if self.n_tris == 0 or len(verts) == 0:
            self.n_tris = 0
            return

        a = verts[tris[:, 0]]
        b = verts[tris[:, 1]]
        c = verts[tris[:, 2]]
        tri_min = np.minimum(np.minimum(a, b), c)
        tri_max = np.maximum(np.maximum(a, b), c)

        if self.n_tris > 128:
            centres = 0.5 * (tri_min + tri_max)
            lo = centres.min(axis=0)
            span = centres.max(axis=0) - lo
            safe_span = np.where(span > 0.0, span, 1.0)
            scale = np.where(span > 0.0, 1023.0 / safe_span, 0.0)
            q = np.clip(((centres - lo) * scale).astype(np.uint32), 0, 1023)
            codes = _spread_bits_10(q[:, 0]) | (_spread_bits_10(q[:, 1]) << np.uint32(1)) | (_spread_bits_10(q[:, 2]) << np.uint32(2))
            ext = np.linalg.norm(tri_max - tri_min, axis=1)
            med = float(np.median(ext))
            big = (ext > 4.0 * med).astype(np.int8) if med > 0.0 else np.zeros(self.n_tris, dtype=np.int8)
            order = np.lexsort((codes, big))
            a = np.ascontiguousarray(a[order])
            b = np.ascontiguousarray(b[order])
            c = np.ascontiguousarray(c[order])
            tri_min = np.ascontiguousarray(tri_min[order])
            tri_max = np.ascontiguousarray(tri_max[order])

        ab = b - a
        ac = c - a
        bc = c - b
        ab_ab = np.einsum('ij,ij->i', ab, ab)
        ab_ac = np.einsum('ij,ij->i', ab, ac)
        ac_ac = np.einsum('ij,ij->i', ac, ac)
        bc_bc = np.einsum('ij,ij->i', bc, bc)
        cross = np.cross(ab, ac)
        area2_sq = np.einsum('ij,ij->i', cross, cross)
        degen = area2_sq <= 1e-24 * np.maximum(ab_ab, ac_ac) ** 2

        self.a = a
        self.b = b
        self.ab = ab
        self.ac = ac
        self.bc = bc
        self.ab_ab = ab_ab
        self.ab_ac = ab_ac
        self.ac_ac = ac_ac
        self.bc_bc = bc_bc
        self.area2_sq = area2_sq
        self.degen = degen
        self.tri_min = tri_min
        self.tri_max = tri_max

        if self.n_tris > 128:
            n_leaves = (self.n_tris + _LEAF_SIZE - 1) // _LEAF_SIZE
            padded = n_leaves * _LEAF_SIZE
            pmin = np.full((padded, 3), np.inf, dtype=np.float64)
            pmax = np.full((padded, 3), -np.inf, dtype=np.float64)
            pmin[:self.n_tris] = tri_min
            pmax[:self.n_tris] = tri_max
            self.leaf_min = pmin.reshape(n_leaves, _LEAF_SIZE, 3).min(axis=1)
            self.leaf_max = pmax.reshape(n_leaves, _LEAF_SIZE, 3).max(axis=1)
            self.leaf_mid = 0.5 * (self.leaf_min + self.leaf_max)
            self.n_leaves = n_leaves

            if n_leaves > 64:
                n_super = (n_leaves + _SUPER_SIZE - 1) // _SUPER_SIZE
                spad = n_super * _SUPER_SIZE
                smin = np.full((spad, 3), np.inf, dtype=np.float64)
                smax = np.full((spad, 3), -np.inf, dtype=np.float64)
                smin[:n_leaves] = self.leaf_min
                smax[:n_leaves] = self.leaf_max
                self.super_min = smin.reshape(n_super, _SUPER_SIZE, 3).min(axis=1)
                self.super_max = smax.reshape(n_super, _SUPER_SIZE, 3).max(axis=1)
                self.super_mid = 0.5 * (self.super_min + self.super_max)
                self.n_super = n_super
            else:
                self.super_min = None
                self.super_max = None
                self.super_mid = None
                self.n_super = 0
        else:
            self.n_leaves = 0
            self.n_super = 0

    def ericson_pairs_sq(self, pts, p_idx, t_idx):
        """Exact Ericson 5.1.5 squared distance for flat pair arrays (p_idx, t_idx)."""
        a = self.a[t_idx]
        ab = self.ab[t_idx]
        ac = self.ac[t_idx]
        ab_ab = self.ab_ab[t_idx]
        ab_ac = self.ab_ac[t_idx]
        ac_ac = self.ac_ac[t_idx]
        area2_sq = self.area2_sq[t_idx]
        degen = self.degen[t_idx]

        ap = pts[p_idx] - a
        d1 = np.einsum('ij,ij->i', ap, ab)
        d2 = np.einsum('ij,ij->i', ap, ac)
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

        diff = ap - v[:, None] * ab - w[:, None] * ac
        d_sq = np.einsum('ij,ij->i', diff, diff)

        fallback_mask = degen | (r7 & ((den_int <= 1e-12 * area2_sq) | (np.abs(den_int - area2_sq) > 1e-3 * area2_sq)))
        if fallback_mask.any():
            fb = np.flatnonzero(fallback_mask)
            ap_f = ap[fb]
            ab_f = ab[fb]
            ac_f = ac[fb]
            bc_f = self.bc[t_idx[fb]]
            b_f = self.b[t_idx[fb]]
            d1_f = d1[fb]
            d2_f = d2[fb]
            ab_ab_f = ab_ab[fb]
            ac_ac_f = ac_ac[fb]
            bc_bc_f = self.bc_bc[t_idx[fb]]

            s_ab = np.clip(np.divide(d1_f, ab_ab_f, out=np.zeros_like(d1_f), where=ab_ab_f > 0.0), 0.0, 1.0)
            e_ab = ap_f - s_ab[:, None] * ab_f
            d_ab_sq = np.einsum('ij,ij->i', e_ab, e_ab)

            s_ac = np.clip(np.divide(d2_f, ac_ac_f, out=np.zeros_like(d2_f), where=ac_ac_f > 0.0), 0.0, 1.0)
            e_ac = ap_f - s_ac[:, None] * ac_f
            d_ac_sq = np.einsum('ij,ij->i', e_ac, e_ac)

            bp_f = pts[p_idx[fb]] - b_f
            bp_bc_f = np.einsum('ij,ij->i', bp_f, bc_f)
            s_bc = np.clip(np.divide(bp_bc_f, bc_bc_f, out=np.zeros_like(bp_bc_f), where=bc_bc_f > 0.0), 0.0, 1.0)
            e_bc = bp_f - s_bc[:, None] * bc_f
            d_bc_sq = np.einsum('ij,ij->i', e_bc, e_bc)

            d_sq[fb] = np.minimum(np.minimum(d_ab_sq, d_ac_sq), d_bc_sq)

        return d_sq

    def _eval_leaves(self, p, best_sq, pi, li):
        """Expand (point, leaf) pairs into triangle candidates pruned by exact triangle AABBs."""
        if len(pi) == 0:
            return
        offs = np.arange(_LEAF_SIZE, dtype=np.int64)
        leaf_batch = max(1, _PAIR_BATCH // _LEAF_SIZE)
        for b0 in range(0, len(pi), leaf_batch):
            b1 = min(b0 + leaf_batch, len(pi))
            bp = pi[b0:b1]
            bl = li[b0:b1]
            thresh = best_sq * (1.0 + 1e-12) + 1e-24
            # Re-check leaf lower bound against the tightened best_sq
            d_lf = np.maximum(0.0, np.maximum(self.leaf_min[bl] - p[bp], p[bp] - self.leaf_max[bl]))
            lf_d2 = np.einsum('ij,ij->i', d_lf, d_lf)
            alive = lf_d2 <= thresh[bp]
            if not alive.any():
                continue
            bp = bp[alive]
            bl = bl[alive]
            t_idx = (bl[:, None] * _LEAF_SIZE + offs[None, :]).ravel()
            p_idx = np.repeat(bp, _LEAF_SIZE)
            valid = t_idx < self.n_tris
            t_idx = t_idx[valid]
            p_idx = p_idx[valid]
            d_tri = np.maximum(0.0, np.maximum(self.tri_min[t_idx] - p[p_idx], p[p_idx] - self.tri_max[t_idx]))
            tri_d2 = np.einsum('ij,ij->i', d_tri, d_tri)
            keep = tri_d2 <= thresh[p_idx]
            if keep.any():
                kp = p_idx[keep]
                kt = t_idx[keep]
                d_sq = self.ericson_pairs_sq(p, kp, kt)
                np.minimum.at(best_sq, kp, d_sq)

    def query_chunk(self, p, tri_chunk=2048):
        """Exact Euclidean distances for a chunk of query points `p` of shape (C, 3)."""
        c = len(p)
        best_sq = np.full(c, np.inf, dtype=np.float64)
        if self.n_tris <= 128:
            for t0 in range(0, self.n_tris, max(1, int(tri_chunk))):
                t1 = min(t0 + max(1, int(tri_chunk)), self.n_tris)
                m = t1 - t0
                p_idx = np.repeat(np.arange(c, dtype=np.int64), m)
                t_idx = np.tile(np.arange(t0, t1, dtype=np.int64), c)
                d_sq = self.ericson_pairs_sq(p, p_idx, t_idx).reshape(c, m)
                best_sq = np.minimum(best_sq, d_sq.min(axis=1))
            return np.sqrt(np.maximum(best_sq, 0.0))

        ar = np.arange(c, dtype=np.int64)
        offs = np.arange(_LEAF_SIZE, dtype=np.int64)

        if self.n_super > 0:
            super_d2 = _box_d2_matrix(p, self.super_min, self.super_max)
            # Break ties among containing super-boxes (d2 == 0) using squared distance to box centre
            s_cd2 = ((p[:, None, :] - self.super_mid[None, :, :]) ** 2).sum(axis=2)
            s0 = np.argmin(super_d2 + 1e-6 * s_cd2, axis=1)
            # Pick nearest leaf within the chosen super-box (tie-breaking by leaf centre)
            cand_l = np.minimum(s0[:, None] * _SUPER_SIZE + np.arange(_SUPER_SIZE, dtype=np.int64)[None, :], self.n_leaves - 1)
            d_lf0 = np.maximum(0.0, np.maximum(self.leaf_min[cand_l] - p[:, None, :], p[:, None, :] - self.leaf_max[cand_l]))
            lf0_d2 = np.einsum('clk,clk->cl', d_lf0, d_lf0)
            lf0_cd2 = ((p[:, None, :] - self.leaf_mid[cand_l]) ** 2).sum(axis=2)
            l0 = cand_l[ar, np.argmin(lf0_d2 + 1e-6 * lf0_cd2, axis=1)]
            # Seed exact best_sq from leaf l0
            t0 = (l0[:, None] * _LEAF_SIZE + offs[None, :]).ravel()
            p0 = np.repeat(ar, _LEAF_SIZE)
            valid = t0 < self.n_tris
            d0 = self.ericson_pairs_sq(p, p0[valid], t0[valid])
            np.minimum.at(best_sq, p0[valid], d0)

            thresh = best_sq * (1.0 + 1e-12) + 1e-24
            ps, ss = np.nonzero(super_d2 <= thresh[:, None])
            if len(ps):
                s_offs = np.arange(_SUPER_SIZE, dtype=np.int64)
                li = (ss[:, None] * _SUPER_SIZE + s_offs[None, :]).ravel()
                pi = np.repeat(ps, _SUPER_SIZE)
                ok = (li < self.n_leaves) & (li != l0[pi])
                pi = pi[ok]
                li = li[ok]
                if len(pi):
                    d_lf = np.maximum(0.0, np.maximum(self.leaf_min[li] - p[pi], p[pi] - self.leaf_max[li]))
                    lf_d2 = np.einsum('ij,ij->i', d_lf, d_lf)
                    keep_l = lf_d2 <= thresh[pi]
                    self._eval_leaves(p, best_sq, pi[keep_l], li[keep_l])
        else:
            leaf_d2 = _box_d2_matrix(p, self.leaf_min, self.leaf_max)
            l_cd2 = ((p[:, None, :] - self.leaf_mid[None, :, :]) ** 2).sum(axis=2)
            l0 = np.argmin(leaf_d2 + 1e-6 * l_cd2, axis=1)
            # Seed exact best_sq from nearest leaf l0
            t0 = (l0[:, None] * _LEAF_SIZE + offs[None, :]).ravel()
            p0 = np.repeat(ar, _LEAF_SIZE)
            valid = t0 < self.n_tris
            d0 = self.ericson_pairs_sq(p, p0[valid], t0[valid])
            np.minimum.at(best_sq, p0[valid], d0)

            leaf_d2[ar, l0] = np.inf
            thresh = best_sq * (1.0 + 1e-12) + 1e-24
            pi, li = np.nonzero(leaf_d2 <= thresh[:, None])
            if len(pi):
                self._eval_leaves(p, best_sq, pi, li)

        return np.sqrt(np.maximum(best_sq, 0.0))


def point_to_triangle_distance(points, vertices, triangles, chunk=256, tri_chunk=2048, on_chunk=None):
    """Exact Euclidean distance from each query point to the nearest point on a triangle soup.

    Vectorized Ericson (*Real-Time Collision Detection*, Section 5.1.5) accelerated by a
    Morton-ordered AABB hierarchy with exact lower-bound pruning, covering all 7 Voronoi
    regions and degenerate zero-area triangles without RuntimeWarnings.
    """
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(pts) == 0:
        return np.empty(0, dtype=np.float64)
    index = _TriangleIndex(vertices, triangles)
    if index.n_tris == 0:
        return np.full(len(pts), np.inf, dtype=np.float64)

    out = np.empty(len(pts), dtype=np.float64)
    n_pts = len(pts)
    chunk = max(1, int(chunk))

    for p0 in range(0, n_pts, chunk):
        p1 = min(p0 + chunk, n_pts)
        out[p0:p1] = index.query_chunk(pts[p0:p1], tri_chunk=tri_chunk)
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

    # Body -> Mesh (batch all per-face sample points into ONE spatial query, tracking per-face slices)
    total_face_pts = sum(len(fv) for _, _, fv, _ in valid_faces)
    scale = min(1.0, body_sample / max(total_face_pts, 1))
    face_pts_list = []
    face_slices = []
    cursor = 0
    for face_idx, kind, fv, ft in valid_faces:
        # Include triangle centroids when a face tessellation is sparse so interior excursions show up
        centroids = fv[ft].mean(axis=1)
        pts = np.vstack([fv, centroids]) if len(fv) < 32 else fv
        budget = max(16, int(round(len(fv) * scale))) if total_face_pts > body_sample else len(pts)
        pts = _subsample_points(pts, budget)
        face_pts_list.append(pts)
        nxt = cursor + len(pts)
        face_slices.append((face_idx, kind, cursor, nxt))
        cursor = nxt

    all_face_pts = np.vstack(face_pts_list)
    d_b2m = point_to_triangle_distance(all_face_pts, m_verts, m_tris, chunk=chunk, on_chunk=on_chunk)

    worst_faces = []
    for face_idx, kind, s0, s1 in face_slices:
        face_max = float(d_b2m[s0:s1].max())
        if face_max > tol:
            worst_faces.append((face_idx, kind, face_max))
    worst_faces.sort(key=lambda item: item[2], reverse=True)

    return {
        'mesh_to_body': _distance_stats(d_m2b),
        'body_to_mesh': _distance_stats(d_b2m),
        'worst_faces': worst_faces,
    }


_SURFACE_KIND_CACHE = (None, None)


def _surface_kind_name(face):
    global _SURFACE_KIND_CACHE
    geom = getattr(face, 'geometry', None)
    if geom is None:
        return 'surface'
    if adsk is not None:
        st_cls = adsk.core.SurfaceTypes
        if _SURFACE_KIND_CACHE[0] is not st_cls:
            _SURFACE_KIND_CACHE = (
                st_cls,
                {
                    st_cls.PlaneSurfaceType: 'plane',
                    st_cls.CylinderSurfaceType: 'cylinder',
                    st_cls.ConeSurfaceType: 'cone',
                    st_cls.SphereSurfaceType: 'sphere',
                    st_cls.TorusSurfaceType: 'torus',
                    st_cls.EllipticalCylinderSurfaceType: 'elliptical_cylinder',
                    st_cls.EllipticalConeSurfaceType: 'elliptical_cone',
                    st_cls.NurbsSurfaceType: 'nurbs',
                },
            )
        st = getattr(geom, 'surfaceType', None)
        if st in _SURFACE_KIND_CACHE[1]:
            return _SURFACE_KIND_CACHE[1][st]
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


def _tessellate_body_faces(body, on_chunk=None):
    """Extract (face_index, surface_kind, vertices_mm, triangles) for each BRepFace."""
    result = []
    body_faces = body.faces
    for i in range(body_faces.count):
        if on_chunk is not None and (i & 15) == 0:
            on_chunk()
        face = body_faces.item(i)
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


def _bbox_mm(entity):
    bb = getattr(entity, 'boundingBox', None)
    if bb is None:
        return None
    mn = getattr(bb, 'minPoint', None)
    mx = getattr(bb, 'maxPoint', None)
    if mn is None or mx is None:
        return None
    return (
        np.array([mn.x, mn.y, mn.z], dtype=np.float64) / CM,
        np.array([mx.x, mx.y, mx.z], dtype=np.float64) / CM,
    )


def _deviation(mesh, body, sample=400, on_chunk=None):
    """Bidirectional surface-to-surface deviation (mm) between input mesh and built body."""
    if len(mesh.vertices) == 0 or len(mesh.triangles) == 0:
        return None

    body_faces = _tessellate_body_faces(body, on_chunk=on_chunk)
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
    bboxes = [_bbox_mm(f) for f in faces]
    has_all_bb = all(bb is not None for bb in bboxes)
    if has_all_bb:
        f_mins = np.array([bb[0] for bb in bboxes], dtype=np.float64)
        f_maxs = np.array([bb[1] for bb in bboxes], dtype=np.float64)
    try:
        dists = []
        for idx, p in enumerate(pick):
            pt = _point(p)
            if has_all_bb:
                d_bb = np.maximum(0.0, np.maximum(f_mins - p, p - f_maxs))
                bb_d2 = np.einsum('ij,ij->i', d_bb, d_bb)
                best = np.inf
                for fi in np.argsort(bb_d2):
                    if bb_d2[fi] >= best * best:
                        break
                    d = measure.measureMinimumDistance(pt, faces[fi]).value / CM
                    if d < best:
                        best = d
                dists.append(best)
            else:
                best = np.inf
                for f, bb in zip(faces, bboxes):
                    if bb is not None:
                        d_bb = np.maximum(0.0, np.maximum(bb[0] - p, p - bb[1]))
                        if float(np.dot(d_bb, d_bb)) >= best * best:
                            continue
                    d = measure.measureMinimumDistance(pt, f).value / CM
                    if d < best:
                        best = d
                dists.append(best)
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
    by_label = None
    if (mesh is not None and seg is not None
            and any(f.surface.kind == 'torus' for f in topo.faces)):
        by_label = group_indices(seg.labels, len(seg.surfaces))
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
            if face.surface.kind == 'torus' and by_label is not None and 0 <= face.label < len(by_label):
                tris = by_label[face.label]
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


_active_index_cache = None  # scoped to _blends() so failed feature attempts reuse _index(body)


def _blends(comp, body, mesh, seg, blends, kept, names, check_cancel=None):
    """Fillet and chamfer features for the blends not kept as faces, in the order they rest
    on each other: one feature per kind and size where Fusion takes them together, else
    one per run of blends that touch, leaving out those Fusion can't take. Returns (the body
    as it ends up, the blends Fusion refused)."""
    global _active_index_cache
    points = sharp_edges(mesh, seg, blends)
    touching = _touching(mesh, seg.labels)
    made, refused = {}, set()
    index_cache = [None]

    def attempt(batch):
        nonlocal body
        if check_cancel is not None:
            check_cancel()
        feature = _feature(comp, body, seg, [blends[k] for k in batch], [points[k] for k in batch],
                           names[batch[0]], made, blends)
        if feature is not None:
            body = feature.bodies.item(0)
            made.update((k, feature) for k in batch)
            index_cache[0] = None  # invalidate cached edge index only when body geometry changes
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

    prev_cache = _active_index_cache
    _active_index_cache = index_cache
    try:
        for group in _groups(blends, kept, names):
            if check_cancel is not None:
                check_cancel()
            # A blend resting on one Fusion refused has no edge to go on: it goes too.
            refused.update(k for k in group if refused & set(blends[k]['after']))
            remaining = [k for k in group if k not in refused]
            if remaining:
                apply(remaining)
    finally:
        _active_index_cache = prev_cache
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


class _EdgeIndex(list):
    """Body edge list with precomputed (E, 3) NumPy AABB arrays for vectorized pruning."""

    def __init__(self, entries, mins, maxs):
        super().__init__(entries)
        self.mins = mins
        self.maxs = maxs


def _feature(comp, body, seg, blends, points, names, made, every):
    """The fillet or chamfer feature on the body edges where the blends' sides meet, or
    None (leaving nothing behind) if any is missing or Fusion refuses it."""
    feature_face_ids = {}
    for feat in made.values():
        fid = id(feat)
        if fid not in feature_face_ids:
            feature_face_ids[fid] = {t.tempId for t in feat.faces}
    applied_ids = {f: feature_face_ids[id(feat)] for k, feat in made.items() for f in every[k]['faces']}

    if _active_index_cache is not None:
        index = _active_index_cache[0]
        if index is None:
            index = _index(body)
            _active_index_cache[0] = index
    else:
        index = _index(body)

    edges = adsk.core.ObjectCollection.create()
    edge_list = []
    short = []
    for b, at in zip(blends, points):
        for piece, p in zip(b['pieces'], at):
            found = _edges_on(index, seg, piece, p, applied_ids)
            if not found:
                short.append((piece, p))
            for e in found:
                if not edges.contains(e):
                    edges.add(e)
                    edge_list.append(e)
    if not edges.count:
        return None
    # A short piece where the chain passes from one face to the next (a hole's edge
    # leaving a wall for a fillet) has no edge of its own: it lies along its neighbours'.
    if short:
        if any(not len(p) for _, p in short):
            return None
        measure = adsk.core.Application.get().measureManager
        edge_bboxes = [_bbox_mm(e) for e in edge_list]
        for piece, p in short:
            limit = piece['setback'] + ON
            limit_sq = (limit + 1e-6) ** 2
            for q in p:
                pt = _point(q)
                matched = False
                for e, bb in zip(edge_list, edge_bboxes):
                    if bb is not None:
                        d_bb = np.maximum(0.0, np.maximum(bb[0] - q, q - bb[1]))
                        if float(np.dot(d_bb, d_bb)) > limit_sq:
                            continue
                    if measure.measureMinimumDistance(pt, e).value / CM <= limit:
                        matched = True
                        break
                if not matched:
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
    entries = []
    mins = []
    maxs = []
    for edge in body.edges:
        if edge.isDegenerate:
            continue
        ev = edge.evaluator
        ok_ext, t0, t1 = ev.getParameterExtents()
        if not ok_ext:
            continue
        ok_pts, at = ev.getPointsAtParameters([t0 + (t1 - t0) * (i + 0.5) / 5 for i in range(5)])
        if not ok_pts or not at:
            continue
        points = np.array([[q.x, q.y, q.z] for q in at], dtype=np.float64) / CM
        entries.append((edge, points, {f.tempId for f in edge.faces}))
        mins.append(points.min(axis=0))
        maxs.append(points.max(axis=0))
    if entries:
        mins_arr = np.asarray(mins, dtype=np.float64)
        maxs_arr = np.asarray(maxs, dtype=np.float64)
    else:
        mins_arr = np.empty((0, 3), dtype=np.float64)
        maxs_arr = np.empty((0, 3), dtype=np.float64)
    return _EdgeIndex(entries, mins_arr, maxs_arr)


def _edges_on(index, seg, piece, points, applied):
    """The body edges where a piece's two sides meet, near its points (on the sharp edge).
    A side that is a blend applied already is its feature's faces; else its surfaces."""
    if not len(points) or not len(index):
        return []
    lo, hi = points.min(axis=0) - 3 * piece['setback'] - ON, points.max(axis=0) + 3 * piece['setback'] + ON

    # Precompute per-side face-id sets and surfaces once outside the edge loop.
    side_specs = []
    for side in piece['sides']:
        mine = set()
        surfaces = []
        for f in side:
            if f in applied:
                val = applied[f]
                if isinstance(val, (set, frozenset)):
                    mine.update(val)
                else:
                    mine.update(t.tempId for t in val.faces)
            else:
                surfaces.append(seg.surfaces[f])
        side_specs.append((mine, surfaces))

    if isinstance(index, _EdgeIndex):
        cand_idx = np.flatnonzero((index.mins >= lo).all(axis=1) & (index.maxs <= hi).all(axis=1))
        candidates = (index[i] for i in cand_idx)
    else:
        candidates = (entry for entry in index if (entry[1] >= lo).all() and (entry[1] <= hi).all())

    out = []
    for edge, at, faces in candidates:
        matched_all = True
        for mine, surfaces in side_specs:
            if not ((mine and bool(faces & mine)) or any(s.distance(at).max() <= ON for s in surfaces)):
                matched_all = False
                break
        if matched_all:
            out.append(edge)
    return out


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
            ev = edge.evaluator
            ok_ext, t0, t1 = ev.getParameterExtents()
            if not ok_ext:
                continue
            ok_pts, at = ev.getPointsAtParameters([t0 + (t1 - t0) * (i + 0.5) / 3 for i in range(3)])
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

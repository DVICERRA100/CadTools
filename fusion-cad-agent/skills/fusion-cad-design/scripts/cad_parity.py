"""Shared 7-layer CAD parity, forensic extraction, part blueprint, and CoreGraphics visual diff engine."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import os
import re
import time
from collections import OrderedDict, defaultdict
from typing import Any, Dict, List, Optional, Sequence, Tuple

from cad_blueprint import (
    attribute_xor_defects_to_blueprint as _attribute_xor_defects,
    group_coaxial_hole_stacks as _group_coaxial_hole_stacks,
    join_part_interfaces as _join_part_interfaces,
)
from _geom_math import (
    bboxes_overlap as _bboxes_overlap,
    compute_clean_fingerprint_from_records as _compute_clean_fingerprint_from_records,
    is_cots_occ as _is_cots_occ,
    is_ref_or_placeholder as _is_ref_or_placeholder,
    is_standard_fastener_name as _is_standard_fastener_name,
    iter_timeline_leaves as _iter_timeline_leaves,
    matrix_pose_delta as _matrix_delta,
    restore_ui_glyphs as _restore_ui_glyphs,
    suppress_ui_glyphs as _suppress_ui_glyphs,
    walk_custom_occs as _walk_custom_occs,
    v_cross as _v_cross,
    v_dot as _v_dot,
    v_norm as _v_norm,
)

try:
    import adsk.core
    import adsk.fusion
except Exception:
    adsk = None

REF_PREFIX_RE = re.compile(r"^(REF_|ENV_|KEEP_OUT_|SRF_)", re.IGNORECASE)

_SMT_CACHE_MAX = 4
_SMT_CACHE: "OrderedDict[Tuple[str, int, int], Tuple]" = OrderedDict()


def _load_smt_bodies_cached(tbm, smt_path: str) -> tuple:
    """Bounded LRU cache (<= 4 files) for `tbm.createFromFile`; callers must `tbm.copy(tb)` before mutating."""
    abs_path = os.path.abspath(smt_path)
    st = os.stat(abs_path)
    key = (abs_path, int(st.st_mtime_ns), int(st.st_size))
    cached = _SMT_CACHE.get(key)
    if cached is not None:
        valid = False
        try:
            valid = all(bool(getattr(tb, "isValid", True)) for tb in cached)
        except Exception:
            valid = False
        if valid:
            _SMT_CACHE.move_to_end(key)
            return cached
        _SMT_CACHE.pop(key, None)

    loaded = tbm.createFromFile(smt_path)
    if hasattr(loaded, "count") and hasattr(loaded, "item"):
        bodies = tuple(loaded.item(i) for i in range(int(loaded.count)))
    else:
        bodies = tuple(loaded)

    _SMT_CACHE[key] = bodies
    _SMT_CACHE.move_to_end(key)
    while len(_SMT_CACHE) > _SMT_CACHE_MAX:
        _SMT_CACHE.popitem(last=False)
    return bodies



from _parity_math import (
    SURFACE_TYPE_NAMES,
    _HAUSDORFF_SHELLS,
    compute_t_eff_mm,
    classify_xor_lump,
    pair_shifted_defects,
    is_defect_waived,
    _bbox_iou_mm,
    _bbox_containment_mm,
    _matmul4,
    _is_identity_matrix,
    _apply_matrix_vec,
    _transform_bbox_mm,
    _bboxes_within_mm,
    _apply_matrix_pt_mm,
    bidirectional_point_hausdorff_mm,
    _body_bbox_mm,
    _lump_centroid_mm,
    _lump_face_types,
    classify_convergence_hint,
)

from _parity_triptych import (
    _SLUG_NON_ALNUM_RE,
    _ortho_view_basis,
    compute_shared_bbox_cm,
    _project_point_to_ortho_tile,
    compose_parity_triptych,
    _slugify_part_name,
    _select_adaptive_slice_coords,
    _snap_canonical_axis,
    detect_principal_frame,
    classify_sloped_plane_angle,
    _sample_edge_points_mm,
    _json_compact_bytes,
    _blueprint_digest_path,
    _packet_base_dir,
    _part_blueprint_paths,
    _sample_endpoints,
    summarize_part_blueprint,
    _resolve_blueprint_target,
    _write_blueprint_and_digest,
)


def _body_tier1_signature(body) -> dict:
    """Extract Tier 1 surface-type area histogram + canonical cylinder holes/bosses + planar heights."""
    area_by_type = defaultdict(float)
    cylinders = []
    planes = []
    faces = body.faces
    for fi in range(faces.count):
        f = faces.item(fi)
        a_mm2 = float(getattr(f, "area", 0.0) or 0.0) * 100.0
        g = getattr(f, "geometry", None)
        if g is None:
            continue
        st = int(g.surfaceType)
        sname = SURFACE_TYPE_NAMES.get(st, str(st))
        area_by_type[sname] += a_mm2
        if st == 1:  # Cylinder
            try:
                cyl = adsk.core.Cylinder.cast(g)
                if cyl:
                    orig = cyl.origin
                    ax = cyl.axis
                    c = f.centroid
                    ok, n = f.evaluator.getNormalAtPoint(c)
                    is_concave = None
                    if ok:
                        # Radial vector from axis to centroid
                        vx, vy, vz = c.x - orig.x, c.y - orig.y, c.z - orig.z
                        proj = vx * ax.x + vy * ax.y + vz * ax.z
                        rx, ry, rz = vx - proj * ax.x, vy - proj * ax.y, vz - proj * ax.z
                        is_concave = (rx * n.x + ry * n.y + rz * n.z) < 0.0
                    cylinders.append({
                        "diameter_mm": round(cyl.radius * 20.0, 3),
                        "is_hole": is_concave,
                        "origin_mm": [round(orig.x * 10.0, 3), round(orig.y * 10.0, 3), round(orig.z * 10.0, 3)],
                        "center_mm": [round(c.x * 10.0, 3), round(c.y * 10.0, 3), round(c.z * 10.0, 3)],
                        "axis": [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)],
                        "area_mm2": round(a_mm2, 3),
                    })
            except Exception:
                pass
        elif st == 0 and a_mm2 >= 10.0:  # Significant planar faces
            try:
                pl = adsk.core.Plane.cast(g)
                if pl:
                    n = pl.normal
                    c = f.centroid
                    d_mm = (n.x * c.x + n.y * c.y + n.z * c.z) * 10.0
                    planes.append({
                        "normal": [round(n.x, 4), round(n.y, 4), round(n.z, 4)],
                        "offset_mm": round(d_mm, 3),
                        "area_mm2": round(a_mm2, 2),
                    })
            except Exception:
                pass

    return {
        "face_count": faces.count,
        "edge_count": body.edges.count,
        "vertex_count": body.vertices.count,
        "area_by_surface_type_mm2": {k: round(v, 3) for k, v in sorted(area_by_type.items())},
        "cylinders": sorted(cylinders, key=lambda c: (-c["diameter_mm"], c["center_mm"]))[:80],
        "major_planes": sorted(planes, key=lambda p: -p["area_mm2"])[:24],
    }


def _extract_body_feature_points_mm(body) -> List[Tuple[float, float, float]]:
    """Extract B-Rep vertices + dense edge samples (8 pts on curved/closed edges, midpoint on lines) in world mm."""
    pts = []
    verts = body.vertices
    for vi in range(verts.count):
        p = verts.item(vi).geometry
        pts.append((p.x * 10.0, p.y * 10.0, p.z * 10.0))
    edges = body.edges
    for ei in range(edges.count):
        e = edges.item(ei)
        try:
            geom = getattr(e, "geometry", None)
            is_line = geom is not None and getattr(geom, "curveType", -1) == 0
            if is_line:
                sv = getattr(e, "startVertex", None)
                ev_v = getattr(e, "endVertex", None)
                if sv is not None and ev_v is not None:
                    sp = sv.geometry
                    ep = ev_v.geometry
                    pts.append(((sp.x + ep.x) * 5.0, (sp.y + ep.y) * 5.0, (sp.z + ep.z) * 5.0))
                    continue
            ev = e.evaluator
            ok, p0, p1 = ev.getParameterExtents()
            if ok:
                n_samples = 1 if is_line else 8
                for s in range(1, n_samples + 1):
                    t = p0 + (p1 - p0) * (s / (n_samples + 1.0))
                    ok2, pt = ev.getPointAtParameter(t)
                    if ok2:
                        pts.append((pt.x * 10.0, pt.y * 10.0, pt.z * 10.0))
                continue
        except Exception:
            pass
        try:
            p = e.pointOnEdge
            pts.append((p.x * 10.0, p.y * 10.0, p.z * 10.0))
        except Exception:
            pass
    return pts


def _default_phys_accuracy():
    if adsk is None:
        return None
    ca = getattr(getattr(adsk, "fusion", None), "CalculationAccuracy", None)
    if ca is None:
        return None
    return getattr(ca, "MediumCalculationAccuracy", getattr(ca, "VeryHighCalculationAccuracy", None))


def _query_body_phys(body, accuracy=None) -> Tuple[Optional[float], Optional[List[float]], Optional[List[float]]]:
    """Query `(mass_g, com_mm, rog_mm)` from a live Fusion body."""
    acc = accuracy if accuracy is not None else _default_phys_accuracy()
    try:
        pp = body.getPhysicalProperties(acc) if acc is not None else body.getPhysicalProperties()
        com = pp.centerOfMass
        com_mm = [round(com.x * 10.0, 4), round(com.y * 10.0, 4), round(com.z * 10.0, 4)]
        mass_kg = float(pp.mass)
        mass_g = round(mass_kg * 1000.0, 4)
        rog_mm = None
        # CoM-relative principal radii of gyration: sqrt(I_principal / mass) * 10 mm (rigid-motion & density invariant!)
        if mass_kg > 1e-12:
            ok_pm, i1, i2, i3 = pp.getPrincipalMomentsOfInertia()
            if ok_pm and i1 >= 0.0 and i2 >= 0.0 and i3 >= 0.0:
                rog_mm = sorted([
                    round(math.sqrt(i1 / mass_kg) * 10.0, 4),
                    round(math.sqrt(i2 / mass_kg) * 10.0, 4),
                    round(math.sqrt(i3 / mass_kg) * 10.0, 4),
                ])
        return mass_g, com_mm, rog_mm
    except Exception:
        return None, None, None


def _extract_live_body_record(
    body,
    comp_name: str,
    full_path: str,
    is_visible: bool,
    is_ref: bool,
    *,
    include_phys: bool = True,
    include_tier1: bool = True,
    accuracy=None,
    fast_bbox: bool = False,
    phys_override: Optional[Tuple[Optional[float], Optional[List[float]], Optional[List[float]]]] = None,
) -> dict:
    """Capture live Tier 0 + optional Tier 1 + rigid-motion-invariant physical properties BEFORE `.smt` export."""
    vol_mm3 = round(float(body.volume) * 1000.0, 5)
    area_mm2 = round(float(body.area) * 100.0, 4)
    bbox_mm = _body_bbox_mm(body, fast=fast_bbox)
    com_mm = None
    rog_mm = None
    mass_g = None
    if phys_override is not None:
        mass_g, com_mm, rog_mm = phys_override
    elif include_phys:
        mass_g, com_mm, rog_mm = _query_body_phys(body, accuracy=accuracy)
    mat = getattr(body, "material", None)
    mat_name = mat.name if mat else "None"
    density_g_cm3 = None
    if mass_g is not None and vol_mm3 > 1e-6:
        density_g_cm3 = round(float(mass_g) / (vol_mm3 / 1000.0), 4)
    return {
        "component": comp_name,
        "full_path": full_path,
        "body_name": body.name,
        "key": f"{full_path}/{body.name}",
        "is_visible": bool(is_visible),
        "is_ref": bool(is_ref),
        "material": mat_name,
        "material_density_g_cm3": density_g_cm3,
        "volume_mm3": vol_mm3,
        "area_mm2": area_mm2,
        "mass_g": mass_g,
        "bbox_mm": bbox_mm,
        "com_mm": com_mm,
        "radius_of_gyration_mm": rog_mm,
        "tier1": _body_tier1_signature(body) if include_tier1 else {},
    }


def _collect_live_custom_and_cots(
    design,
    *,
    include_phys: bool = True,
    include_tier1: bool = True,
    collect_cots: bool = True,
):
    """Partition live assembly into `(custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest)`."""
    import audit_design as _ad

    root = design.rootComponent
    custom_visible = []
    custom_hidden_ref = []
    custom_hidden_orphan = []
    cots_manifest = []
    phys_cache: Dict[tuple, Tuple[Optional[float], Optional[List[float]], Optional[List[float]]]] = {}
    phys_acc = _default_phys_accuracy() if include_phys else None

    # O(1) linked document reference lookup by component/document name
    doc_refs = {}
    if collect_cots:
        try:
            refs = design.parentDocument.documentReferences
            for i in range(refs.count):
                dr = refs.item(i)
                df = getattr(dr, "referencedDocument", None)
                dfile = getattr(dr, "dataFile", None)
                if dfile is not None:
                    doc_refs[dfile.name] = {
                        "data_file_id": dfile.id,
                        "version": getattr(dfile, "versionNumber", None),
                        "name": dfile.name,
                    }
                if df is not None and getattr(df, "dataFile", None) is not None:
                    doc_refs[df.name] = {
                        "data_file_id": df.dataFile.id,
                        "version": getattr(df.dataFile, "versionNumber", None),
                        "name": df.dataFile.name,
                    }
        except Exception:
            pass

    def _phys_for_occ_body(occ, comp, body, mat_cache_arr):
        if not include_phys:
            return None
        comp_tok = getattr(comp, "entityToken", None)
        native = getattr(body, "nativeObject", None)
        if comp_tok and native is not None and mat_cache_arr is not None:
            mat_obj = getattr(body, "material", None)
            mat_name = mat_obj.name if mat_obj else "None"
            ckey = (comp_tok, getattr(native, "entityToken", None) or body.name, mat_name)
            cached = phys_cache.get(ckey)
            if cached is None:
                cached = _query_body_phys(native, accuracy=phys_acc)
                phys_cache[ckey] = cached
            mass_g, local_com, rog_mm = cached
            if local_com is not None:
                w_com = [round(v, 4) for v in _apply_matrix_pt_mm(local_com, mat_cache_arr)]
                return (mass_g, w_com, rog_mm)
            if mass_g is not None:
                return (mass_g, None, rog_mm)
        return None

    # Root bodies (Rule #1 stray bodies in dirty docs must still be captured for parity!)
    for bi in range(root.bRepBodies.count):
        b = root.bRepBodies.item(bi)
        if not b.isSolid:
            continue
        bmat = getattr(getattr(b, "material", None), "name", None)
        is_ref = _is_ref_or_placeholder(b.name or "", "", bmat)
        vis = bool(b.isVisible)
        is_orphan = (not vis) and (not is_ref)
        rec = _extract_live_body_record(
            b, root.name, "Root", vis, is_ref,
            include_phys=include_phys and not is_orphan,
            include_tier1=include_tier1 and not is_orphan,
            accuracy=phys_acc,
            fast_bbox=is_orphan or (not include_phys and not include_tier1),
        )
        if vis:
            custom_visible.append((b, rec))
        elif is_ref:
            custom_hidden_ref.append((b, rec))
        else:
            custom_hidden_orphan.append({
                "key": rec["key"],
                "volume_mm3": rec["volume_mm3"],
                "bbox_mm": rec["bbox_mm"],
                "reason": "hidden_non_ref_root_body",
            })

    def _collect_custom_occ_bodies(occ):
        comp = occ.component
        occ_vis = bool(occ.isVisible and occ.isLightBulbOn)
        occ_mat = None
        if include_phys and occ.bRepBodies.count > 0:
            try:
                xf = getattr(occ, "transform2", None)
                if xf is not None:
                    occ_mat = [float(v) for v in xf.asArray()]
            except Exception:
                occ_mat = None
        for bi in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(bi)
            if not b.isSolid:
                continue
            bmat = getattr(getattr(b, "material", None), "name", None)
            is_ref = _is_ref_or_placeholder(b.name or "", comp.name or "", bmat)
            vis = occ_vis and bool(b.isVisible)
            is_orphan = (not vis) and (not is_ref)
            phys_ov = _phys_for_occ_body(occ, comp, b, occ_mat) if (include_phys and not is_orphan) else None
            rec = _extract_live_body_record(
                b, comp.name, occ.fullPathName, vis, is_ref,
                include_phys=include_phys and not is_orphan,
                include_tier1=include_tier1 and not is_orphan,
                accuracy=phys_acc,
                fast_bbox=is_orphan or (not include_phys and not include_tier1),
                phys_override=phys_ov,
            )
            if vis:
                custom_visible.append((b, rec))
            elif is_ref:
                custom_hidden_ref.append((b, rec))
            else:
                custom_hidden_orphan.append({
                    "key": rec["key"],
                    "volume_mm3": rec["volume_mm3"],
                    "bbox_mm": rec["bbox_mm"],
                    "reason": "hidden_occurrence" if not occ_vis else "hidden_non_ref_body",
                })

    if not collect_cots:
        for occ in _walk_custom_occs(root):
            _collect_custom_occ_bodies(occ)
        return custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest

    def _walk(occ):
        comp = occ.component
        is_local_cots = _ad._has_comp_tag(comp, "local_cots_fallback")
        if occ.isReferencedComponent or is_local_cots:
            mat = occ.transform2.asArray()
            df_info = doc_refs.get(comp.name) or doc_refs.get(occ.name.split(":")[0])
            try:
                if df_info is None and occ.isReferencedComponent:
                    dfile = getattr(comp.parentDesign.parentDocument, "dataFile", None)
                    if dfile is not None:
                        df_info = {
                            "data_file_id": dfile.id,
                            "version": getattr(dfile, "versionNumber", None),
                            "name": dfile.name,
                        }
            except Exception:
                pass
            bb_mm = None
            try:
                bb = occ.boundingBox
                bb_mm = [
                    round(bb.minPoint.x * 10.0, 3), round(bb.minPoint.y * 10.0, 3), round(bb.minPoint.z * 10.0, 3),
                    round(bb.maxPoint.x * 10.0, 3), round(bb.maxPoint.y * 10.0, 3), round(bb.maxPoint.z * 10.0, 3),
                ]
            except Exception:
                pass
            hidden_child_paths = []
            def _walk_hidden_children(parent_occ, rel_prefix=""):
                try:
                    ch = parent_occ.childOccurrences
                    for ci in range(ch.count):
                        c_occ = ch.item(ci)
                        rel = f"{rel_prefix}/{c_occ.name}" if rel_prefix else c_occ.name
                        if not c_occ.isLightBulbOn:
                            hidden_child_paths.append(rel)
                        else:
                            _walk_hidden_children(c_occ, rel)
                except Exception:
                    pass
            _walk_hidden_children(occ)

            cots_manifest.append({
                "occurrence": occ.name,
                "full_path": occ.fullPathName,
                "component": comp.name,
                "is_linked": bool(occ.isReferencedComponent),
                "is_local_fallback": bool(is_local_cots),
                "is_visible": bool(occ.isVisible and occ.isLightBulbOn),
                "hidden_child_paths": sorted(hidden_child_paths),
                "data_file": df_info,
                "transform2_cm": [float(v) for v in mat],
                "bbox_mm": bb_mm,
            })
            return

        _collect_custom_occ_bodies(occ)
        for ci in range(occ.childOccurrences.count):
            _walk(occ.childOccurrences.item(ci))

    for oi in range(root.occurrences.count):
        _walk(root.occurrences.item(oi))

    return custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest


def _extract_thread_metadata(design, *, only_comp_ids=None) -> List[dict]:
    """Extract world-space active ThreadFeatures and tapped HoleFeatures across visible custom occurrences."""
    root = design.rootComponent
    threads = []
    allowed_ids = set(only_comp_ids) if only_comp_ids is not None else None

    def _to_world_mm(pt, xform) -> List[float]:
        p = pt.copy()
        if xform is not None:
            p.transformBy(xform)
        return [round(p.x * 10.0, 2), round(p.y * 10.0, 2), round(p.z * 10.0, 2)]

    def _is_suppressed(feat) -> bool:
        try:
            tl_obj = getattr(feat, "timelineObject", None)
            if tl_obj is not None and bool(getattr(tl_obj, "isSuppressed", False)):
                return True
        except Exception:
            pass
        return bool(getattr(feat, "isSuppressed", False))

    def _scan_comp(comp, full_path: str, xform) -> None:
        # Explicit ThreadFeatures
        try:
            tfs = comp.features.threadFeatures
            for ti in range(tfs.count):
                tf = tfs.item(ti)
                if _is_suppressed(tf):
                    continue
                ti_info = getattr(tf, "threadInfo", None)
                loc = None
                try:
                    if tf.faces.count > 0:
                        loc = _to_world_mm(tf.faces.item(0).centroid, xform)
                except Exception:
                    pass
                threads.append({
                    "kind": "ThreadFeature",
                    "component": comp.name,
                    "full_path": full_path,
                    "name": tf.name,
                    "designation": getattr(ti_info, "threadDesignation", None),
                    "thread_class": getattr(ti_info, "threadClass", None),
                    "is_internal": getattr(ti_info, "isInternal", None),
                    "is_modeled": bool(getattr(tf, "isModeled", False)),
                    "location_mm": loc,
                })
        except Exception:
            pass
        # Tapped HoleFeatures
        try:
            hfs = comp.features.holeFeatures
            for hi in range(hfs.count):
                hf = hfs.item(hi)
                if _is_suppressed(hf) or not getattr(hf, "isTapped", False):
                    continue
                ti_info = getattr(hf, "holeTapInfo", None)
                loc = None
                try:
                    loc = _to_world_mm(hf.position, xform)
                except Exception:
                    pass
                threads.append({
                    "kind": "TappedHoleFeature",
                    "component": comp.name,
                    "full_path": full_path,
                    "name": hf.name,
                    "designation": getattr(ti_info, "threadDesignation", None),
                    "thread_class": getattr(ti_info, "threadClass", None),
                    "is_internal": True,
                    "is_modeled": bool(getattr(hf, "isModeled", False)),
                    "location_mm": loc,
                })
        except Exception:
            pass

    # Root-level features (Rule #1 prototypes)
    if allowed_ids is None or getattr(root, "id", None) in allowed_ids:
        _scan_comp(root, "Root", None)

    for occ in _walk_custom_occs(root):
        if not getattr(occ, "isVisible", True) or not getattr(occ, "isLightBulbOn", True):
            continue
        comp = occ.component
        if allowed_ids is not None and getattr(comp, "id", None) not in allowed_ids:
            continue
        _scan_comp(comp, occ.fullPathName, occ.transform2)

    return threads


def _extract_kinematic_joints(design) -> List[dict]:
    """Extract all joints & as-built joints with type, occurrences, world pivot/axis, and motion limits."""
    root = design.rootComponent
    joints = []
    for coll_name, coll in (("Joint", root.joints), ("AsBuiltJoint", root.asBuiltJoints)):
        for ji in range(coll.count):
            j = coll.item(ji)
            jm = j.jointMotion
            mtype = jm.objectType.split("::")[-1] if jm else "Unknown"
            entry = {
                "kind": coll_name,
                "name": j.name,
                "motion": mtype,
                "occ_one": j.occurrenceOne.fullPathName if j.occurrenceOne else "Root",
                "occ_two": j.occurrenceTwo.fullPathName if j.occurrenceTwo else "Root",
                "is_suppressed": bool(getattr(j, "isSuppressed", False)),
            }
            try:
                geom = getattr(j, "geometryOrOriginOne", None) or getattr(j, "geometry", None)
                if geom is not None and getattr(geom, "origin", None) is not None:
                    o = geom.origin
                    entry["origin_mm"] = [round(o.x * 10.0, 3), round(o.y * 10.0, 3), round(o.z * 10.0, 3)]
            except Exception:
                pass
            try:
                if "Revolute" in mtype:
                    rm = adsk.fusion.RevoluteJointMotion.cast(jm)
                    ax = rm.rotationAxisVector
                    entry["axis"] = [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)]
                    lims = rm.rotationLimits
                    entry["limits_deg"] = {
                        "min": round(math.degrees(lims.minimumValue), 3) if lims.isMinimumValueEnabled else None,
                        "max": round(math.degrees(lims.maximumValue), 3) if lims.isMaximumValueEnabled else None,
                    }
                elif "Slider" in mtype:
                    sm = adsk.fusion.SliderJointMotion.cast(jm)
                    ax = sm.slideDirectionVector
                    entry["axis"] = [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)]
                    lims = sm.slideLimits
                    entry["limits_mm"] = {
                        "min": round(lims.minimumValue * 10.0, 3) if lims.isMinimumValueEnabled else None,
                        "max": round(lims.maximumValue * 10.0, 3) if lims.isMaximumValueEnabled else None,
                    }
            except Exception:
                pass
            joints.append(entry)
    return joints


def _extract_neighbor_clearances(design, custom_visible: list, max_dist_mm: float = 5.0) -> List[dict]:
    """Measure exact minimum distance between every nearby custom-custom body pair (AABB within 5 mm)."""
    app = adsk.core.Application.get()
    mm = app.measureManager
    edges = []
    n = len(custom_visible)
    for i in range(n):
        b_i, r_i = custom_visible[i]
        for j in range(i + 1, n):
            b_j, r_j = custom_visible[j]
            if r_i["full_path"] == r_j["full_path"] and r_i["full_path"] != "Root":
                continue
            if not _bboxes_within_mm(r_i["bbox_mm"], r_j["bbox_mm"], pad_mm=max_dist_mm):
                continue
            try:
                res = mm.measureMinimumDistance(b_i, b_j)
                d_mm = round(float(res.value) * 10.0, 4)
                if d_mm <= max_dist_mm:
                    kind = "FLUSH_CONTACT" if d_mm <= 0.02 else "CONTROLLED_GAP"
                    contact_mm = None
                    try:
                        p1 = getattr(res, "positionOne", None)
                        p2 = getattr(res, "positionTwo", None)
                        if p1 is not None and p2 is not None:
                            contact_mm = [
                                round(0.5 * (p1.x + p2.x) * 10.0, 3),
                                round(0.5 * (p1.y + p2.y) * 10.0, 3),
                                round(0.5 * (p1.z + p2.z) * 10.0, 3),
                            ]
                    except Exception:
                        pass
                    edges.append({
                        "a": r_i["key"],
                        "b": r_j["key"],
                        "distance_mm": d_mm,
                        "kind": kind,
                        "contact_mm": contact_mm,
                    })
            except Exception:
                pass
    return edges


def _extract_coaxial_stacks(custom_visible: list, tol_mm: float = 0.05) -> List[dict]:
    """Identify coaxial hole/boss alignments across distinct bodies/components (Rule #1 Root-body safe!)."""
    cyls = []
    for _, rec in custom_visible:
        part_id = rec["key"] if rec["full_path"] == "Root" else rec["full_path"]
        for c in rec.get("tier1", {}).get("cylinders", []):
            cyls.append((rec["key"], part_id, c))
    stacks = []
    used = set()
    for i in range(len(cyls)):
        if i in used:
            continue
        k_i, p_i, c_i = cyls[i]
        ax_i = c_i["axis"]
        pt_i = c_i["center_mm"]
        group = [{"body": k_i, "diameter_mm": c_i["diameter_mm"], "is_hole": c_i["is_hole"], "center_mm": pt_i}]
        seen_paths = {p_i}
        for j in range(i + 1, len(cyls)):
            if j in used:
                continue
            k_j, p_j, c_j = cyls[j]
            if p_j in seen_paths:
                continue
            ax_j = c_j["axis"]
            dot = abs(ax_i[0] * ax_j[0] + ax_i[1] * ax_j[1] + ax_i[2] * ax_j[2])
            if dot < 0.999:
                continue
            # Perpendicular distance from pt_j to line (pt_i, ax_i)
            vx, vy, vz = c_j["center_mm"][0] - pt_i[0], c_j["center_mm"][1] - pt_i[1], c_j["center_mm"][2] - pt_i[2]
            proj = vx * ax_i[0] + vy * ax_i[1] + vz * ax_i[2]
            rx, ry, rz = vx - proj * ax_i[0], vy - proj * ax_i[1], vz - proj * ax_i[2]
            perp = math.sqrt(rx * rx + ry * ry + rz * rz)
            if perp <= tol_mm:
                used.add(j)
                seen_paths.add(p_j)
                group.append({"body": k_j, "diameter_mm": c_j["diameter_mm"], "is_hole": c_j["is_hole"], "center_mm": c_j["center_mm"]})
        if len(group) >= 2:
            used.add(i)
            stacks.append({"axis": ax_i, "members": group})
    return stacks[:60]


def _compare_kinematic_joint_pair(ok_j: dict, nk_j: dict, t_global=None) -> List[dict]:
    """Compare baseline vs rebuilt kinematic joint motion, origin/axis alignment, and sign-aware limits."""
    issues = []
    has_t = t_global is not None and len(t_global) == 16 and not _is_identity_matrix(t_global)
    o_orig = _apply_matrix_pt_mm(ok_j["origin_mm"], t_global) if (has_t and ok_j.get("origin_mm")) else ok_j.get("origin_mm")
    o_ax = _apply_matrix_vec(ok_j["axis"], t_global) if (has_t and ok_j.get("axis")) else ok_j.get("axis")
    n_orig = nk_j.get("origin_mm")
    n_ax = nk_j.get("axis")
    mtype = str(ok_j.get("motion") or "")
    axis_invariant = any(k in mtype for k in ("Revolute", "Slider", "Cylindrical"))

    if o_orig and n_orig:
        vx, vy, vz = n_orig[0] - o_orig[0], n_orig[1] - o_orig[1], n_orig[2] - o_orig[2]
        if axis_invariant and o_ax:
            proj = vx * o_ax[0] + vy * o_ax[1] + vz * o_ax[2]
            rx, ry, rz = vx - proj * o_ax[0], vy - proj * o_ax[1], vz - proj * o_ax[2]
            drift_mm = math.sqrt(rx * rx + ry * ry + rz * rz)
        else:
            drift_mm = math.sqrt(vx * vx + vy * vy + vz * vz)
        if drift_mm > 0.05:
            issues.append({"kind": "kinematic_origin_drift", "name": nk_j.get("name"), "drift_mm": round(drift_mm, 4)})

    axis_flipped = False
    if o_ax and n_ax:
        dot = o_ax[0] * n_ax[0] + o_ax[1] * n_ax[1] + o_ax[2] * n_ax[2]
        if abs(dot) < 0.999:
            issues.append({"kind": "kinematic_axis_drift", "name": nk_j.get("name"), "dot": round(dot, 5)})
        elif dot < -0.999:
            axis_flipped = True

    for lim_key in ("limits_deg", "limits_mm"):
        if lim_key in ok_j or lim_key in nk_j:
            ol, nl = ok_j.get(lim_key) or {}, nk_j.get(lim_key) or {}
            nl_min = (-float(nl["max"]) if nl.get("max") is not None else None) if axis_flipped else nl.get("min")
            nl_max = (-float(nl["min"]) if nl.get("min") is not None else None) if axis_flipped else nl.get("max")
            for bound, ov, nv in (("min", ol.get("min"), nl_min), ("max", ol.get("max"), nl_max)):
                if (ov is None) != (nv is None) or (ov is not None and abs(float(ov) - float(nv)) > 0.05):
                    issues.append({
                        "kind": f"kinematic_{lim_key}_{bound}_mismatch",
                        "name": nk_j.get("name"),
                        "old": ov,
                        "new": nv,
                        "axis_flipped": axis_flipped,
                    })
    return issues


def _detect_special_features(design) -> dict:
    """Detect Fusion features requiring special user escalation (Configurations, Derives, Sheet Metal, Mesh/T-Splines)."""
    out = {
        "is_configured": False,
        "has_derives": False,
        "sheet_metal_components": [],
        "mesh_bodies": 0,
        "form_features": 0,
        "text_or_emboss_features": 0,
    }
    try:
        out["is_configured"] = bool(getattr(design, "isConfiguredDesign", False))
    except Exception:
        pass
    for ci in range(design.allComponents.count):
        comp = design.allComponents.item(ci)
        try:
            if comp.parentDesign != design:
                continue
        except Exception:
            continue
        try:
            if comp.meshBodies.count > 0:
                out["mesh_bodies"] += comp.meshBodies.count
        except Exception:
            pass
        try:
            if getattr(comp, "activeSheetMetalRule", None) is not None and comp.bRepBodies.count > 0:
                # Check for sheet metal bends/flanges
                if getattr(comp.features, "flangeFeatures", None) and comp.features.flangeFeatures.count > 0:
                    out["sheet_metal_components"].append(comp.name)
        except Exception:
            pass
        try:
            if getattr(comp.features, "formFeatures", None):
                out["form_features"] += comp.features.formFeatures.count
        except Exception:
            pass
        try:
            if getattr(comp.features, "deriveFeatures", None) and comp.features.deriveFeatures.count > 0:
                out["has_derives"] = True
        except Exception:
            pass
        try:
            if getattr(comp.features, "embossFeatures", None):
                out["text_or_emboss_features"] += comp.features.embossFeatures.count
        except Exception:
            pass
    return out




def _inspect_ui_glyph_state(design) -> dict:
    """Read-only inspection of viewport UI glyph folder visibility (joints, origin, construction, sketches)."""
    root = design.rootComponent
    joints_vis = bool(getattr(root, "isJointsFolderLightBulbOn", False)) and (
        root.joints.count > 0 or root.asBuiltJoints.count > 0
    )
    origin_vis = bool(getattr(root, "isOriginFolderLightBulbOn", False))
    construction_vis = bool(getattr(root, "isConstructionFolderLightBulbOn", False))
    sketches_vis = False
    visible_sketches = []
    visible_planes = []

    def _scan_comp(comp):
        nonlocal sketches_vis, construction_vis
        try:
            if getattr(comp, "isSketchFolderLightBulbOn", True):
                for i in range(comp.sketches.count):
                    sk = comp.sketches.item(i)
                    if getattr(sk, "isLightBulbOn", False) or getattr(sk, "isVisible", False):
                        sketches_vis = True
                        if len(visible_sketches) < 12:
                            visible_sketches.append(f"{comp.name}::{sk.name}")
        except Exception:
            pass
        try:
            if getattr(comp, "isConstructionFolderLightBulbOn", True):
                for i in range(comp.constructionPlanes.count):
                    pl = comp.constructionPlanes.item(i)
                    if getattr(pl, "isLightBulbOn", False) or getattr(pl, "isVisible", False):
                        construction_vis = True
                        if len(visible_planes) < 12:
                            visible_planes.append(f"{comp.name}::{pl.name}")
        except Exception:
            pass

    _scan_comp(root)
    seen_comp_ids = {getattr(root, "id", id(root))}
    occs_iter = _walk_custom_occs(root) if getattr(root, "occurrences", None) is not None else (
        o for o in _iter_fusion_coll(getattr(root, "allOccurrences", None)) if not _is_cots_occ(o)
    )
    for occ in occs_iter:
        if not getattr(occ, "isVisible", True):
            continue
        comp = occ.component
        cid = getattr(comp, "id", id(comp))
        if cid not in seen_comp_ids:
            seen_comp_ids.add(cid)
            _scan_comp(comp)

    any_glyphs = bool(joints_vis or origin_vis or construction_vis or sketches_vis)
    return {
        "glyph_free": not any_glyphs, "joints_visible": joints_vis, "origin_visible": origin_vis,
        "construction_visible": construction_vis, "sketches_visible": sketches_vis,
        "visible_sketches_sample": visible_sketches, "visible_planes_sample": visible_planes,
    }


def _try_temporarily_hide_ui_glyphs(design):
    """Best-effort temporary hide of non-COTS UI glyph folders; returns restore list or None."""
    return _suppress_ui_glyphs(design, best_effort_readonly=True)


def capture_locked_ortho_views(
    design,
    out_prefix: str,
    shared_bbox_cm: Sequence[float],
    up_axis: Sequence[float] = (0.0, 1.0, 0.0),
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    tile_size: int = 320,
    hide_ui_glyphs: bool = True,
    glyph_report: Optional[dict] = None,
) -> List[str]:
    """Capture pixel-locked orthographic PNG views against a shared bounding box and restore the camera."""
    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False

    b = [float(v) for v in shared_bbox_cm]
    cx, cy, cz = 0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), 0.5 * (b[2] + b[5])
    dx, dy, dz = max(1e-3, b[3] - b[0]), max(1e-3, b[4] - b[1]), max(1e-3, b[5] - b[2])
    diag = math.sqrt(dx * dx + dy * dy + dz * dz)
    dist = max(diag * 2.5, 10.0)
    extents = max(diag * 1.15, 2.0)

    restore_glyphs = None
    out_paths = []
    try:
        restore_glyphs = _try_temporarily_hide_ui_glyphs(design) if hide_ui_glyphs else None
        if glyph_report is not None:
            glyph_report.update(_inspect_ui_glyph_state(design))
            glyph_report["temporarily_hidden"] = restore_glyphs is not None
        for vname in views:
            d_vec, u_vec = _ortho_view_basis(vname, up_axis)
            cam = vp.camera
            cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
            cam.isSmoothTransition = False
            cam.isFitView = False
            cam.target = adsk.core.Point3D.create(cx, cy, cz)
            cam.eye = adsk.core.Point3D.create(cx + d_vec[0] * dist, cy + d_vec[1] * dist, cz + d_vec[2] * dist)
            cam.upVector = adsk.core.Vector3D.create(u_vec[0], u_vec[1], u_vec[2])
            cam.viewExtents = extents
            vp.camera = cam

            p = f"{out_prefix}_{vname}.png"
            opts = adsk.core.SaveImageFileOptions.create(p)
            opts.width = int(tile_size)
            opts.height = int(tile_size)
            opts.isAntiAliased = False  # Sharp deterministic edges for zero-noise pixel diff
            vp.saveAsImageFileWithOptions(opts)
            out_paths.append(p)
    finally:
        try:
            vp.camera = orig_cam
        except Exception:
            pass
        try:
            _restore_ui_glyphs(restore_glyphs)
        except Exception:
            pass
    return out_paths




def _dump_face_loops_mm(face, decimals: int = 3) -> List[dict]:
    """Dump closed `L`/`A`/`C`/`N` edge loops of a BRepFace in millimeters."""
    loops_out = []
    for li in range(face.loops.count):
        lp = face.loops.item(li)
        edges_out = []
        for ei in range(lp.edges.count):
            e = lp.edges.item(ei)
            g = e.geometry
            if isinstance(g, adsk.core.Line3D):
                edges_out.append({
                    "t": "L",
                    "s": [round(g.startPoint.x * 10.0, decimals), round(g.startPoint.y * 10.0, decimals), round(g.startPoint.z * 10.0, decimals)],
                    "e": [round(g.endPoint.x * 10.0, decimals), round(g.endPoint.y * 10.0, decimals), round(g.endPoint.z * 10.0, decimals)],
                })
            elif isinstance(g, adsk.core.Arc3D):
                mid_pt = None
                try:
                    ev = e.evaluator
                    ok, t0, t1 = ev.getParameterExtents()
                    if ok:
                        ok_m, mp = ev.getPointAtParameter(0.5 * (t0 + t1))
                        if ok_m and mp is not None:
                            mid_pt = [round(mp.x * 10.0, decimals), round(mp.y * 10.0, decimals), round(mp.z * 10.0, decimals)]
                except Exception:
                    pass
                rec = {
                    "t": "A",
                    "c": [round(g.center.x * 10.0, decimals), round(g.center.y * 10.0, decimals), round(g.center.z * 10.0, decimals)],
                    "r": round(float(g.radius) * 10.0, decimals),
                    "s": [round(g.startPoint.x * 10.0, decimals), round(g.startPoint.y * 10.0, decimals), round(g.startPoint.z * 10.0, decimals)],
                    "e": [round(g.endPoint.x * 10.0, decimals), round(g.endPoint.y * 10.0, decimals), round(g.endPoint.z * 10.0, decimals)],
                }
                if mid_pt is not None:
                    rec["m"] = mid_pt
                edges_out.append(rec)
            elif isinstance(g, adsk.core.Circle3D):
                edges_out.append({
                    "t": "C",
                    "c": [round(g.center.x * 10.0, decimals), round(g.center.y * 10.0, decimals), round(g.center.z * 10.0, decimals)],
                    "r": round(float(g.radius) * 10.0, decimals),
                })
            else:
                pts = _sample_edge_points_mm(e, n_pts=5, decimals=decimals)
                if len(pts) >= 2:
                    edges_out.append({"t": "N", "s": pts[0], "e": pts[-1], "pts": pts})
                else:
                    try:
                        sv = e.startVertex.geometry
                        ev = e.endVertex.geometry
                        s_mm = [round(sv.x * 10.0, decimals), round(sv.y * 10.0, decimals), round(sv.z * 10.0, decimals)]
                        e_mm = [round(ev.x * 10.0, decimals), round(ev.y * 10.0, decimals), round(ev.z * 10.0, decimals)]
                        edges_out.append({"t": "N", "s": s_mm, "e": e_mm, "pts": [s_mm, e_mm]})
                    except Exception:
                        pass
        loops_out.append({"outer": bool(lp.isOuter), "edges": edges_out})
    return loops_out


def slice_body_along_frame(
    tbm,
    body,
    frame: dict,
    coord_mm: float,
    slab_thick_mm: float = 0.05,
    decimals: int = 3,
) -> List[dict]:
    """Intersect a transient body copy with a thin slab along frame `u3` and return section face loops."""
    u1 = frame["u1"]
    u2 = frame["u2"]
    u3 = frame["u3"]

    bb = body.boundingBox
    corners_cm = [
        (x, y, z)
        for x in (bb.minPoint.x, bb.maxPoint.x)
        for y in (bb.minPoint.y, bb.maxPoint.y)
        for z in (bb.minPoint.z, bb.maxPoint.z)
    ]
    u1_vals = [_v_dot(p, u1) for p in corners_cm]
    u2_vals = [_v_dot(p, u2) for p in corners_cm]
    pad_cm = 4.0
    len_u1 = max(0.5, (max(u1_vals) - min(u1_vals)) + pad_cm)
    len_u2 = max(0.5, (max(u2_vals) - min(u2_vals)) + pad_cm)
    c_u1 = 0.5 * (min(u1_vals) + max(u1_vals))
    c_u2 = 0.5 * (min(u2_vals) + max(u2_vals))

    coord_cm = float(coord_mm) / 10.0
    slab_cm = max(0.002, float(slab_thick_mm) / 10.0)
    c_u3 = coord_cm + 0.5 * slab_cm

    cx = c_u1 * u1[0] + c_u2 * u2[0] + c_u3 * u3[0]
    cy = c_u1 * u1[1] + c_u2 * u2[1] + c_u3 * u3[1]
    cz = c_u1 * u1[2] + c_u2 * u2[2] + c_u3 * u3[2]

    box = tbm.createBox(
        adsk.core.OrientedBoundingBox3D.create(
            adsk.core.Point3D.create(cx, cy, cz),
            adsk.core.Vector3D.create(u1[0], u1[1], u1[2]),
            adsk.core.Vector3D.create(u2[0], u2[1], u2[2]),
            len_u1,
            len_u2,
            slab_cm,
        )
    )
    cp = tbm.copy(body)
    if not tbm.booleanOperation(cp, box, adsk.fusion.BooleanTypes.IntersectionBooleanType):
        return []

    faces_out = []
    tol_cm = slab_cm * 0.30
    for fi in range(cp.faces.count):
        f = cp.faces.item(fi)
        g = f.geometry
        if g.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType:
            continue
        nv = (float(g.normal.x), float(g.normal.y), float(g.normal.z))
        ov = (float(g.origin.x), float(g.origin.y), float(g.origin.z))
        if abs(_v_dot(nv, u3)) >= 0.999 and abs(_v_dot(ov, u3) - coord_cm) <= tol_cm:
            area_mm2 = round(float(f.area) * 100.0, 2)
            if area_mm2 > 0.05:
                faces_out.append({
                    "area_mm2": area_mm2,
                    "loops": _dump_face_loops_mm(f, decimals=decimals),
                })
    faces_out.sort(key=lambda r: -r["area_mm2"])
    return faces_out


def slice_body_along_axis(
    tbm,
    body,
    axis_idx: int,
    coord_mm: float,
    slab_thick_mm: float = 0.05,
    decimals: int = 3,
) -> List[dict]:
    """Canonical-axis convenience wrapper around `slice_body_along_frame` (0=X, 1=Y, 2=Z)."""
    frames = {
        0: {"u1": [0.0, 1.0, 0.0], "u2": [0.0, 0.0, 1.0], "u3": [1.0, 0.0, 0.0]},
        1: {"u1": [0.0, 0.0, 1.0], "u2": [1.0, 0.0, 0.0], "u3": [0.0, 1.0, 0.0]},
        2: {"u1": [1.0, 0.0, 0.0], "u2": [0.0, 1.0, 0.0], "u3": [0.0, 0.0, 1.0]},
    }
    return slice_body_along_frame(tbm, body, frames[int(axis_idx)], coord_mm, slab_thick_mm=slab_thick_mm, decimals=decimals)


def extract_part_blueprint(
    tbm,
    tb,
    rec: Optional[dict] = None,
    *,
    max_slices: int = 8,
) -> dict:
    """Extract an orientation-agnostic Part Blueprint (setup frame, levels, holes, slopes, mid-slab slices, revolve)."""
    t0 = time.perf_counter()
    rec = rec or {}
    bb_mm = rec.get("bbox_mm") or _body_bbox_mm(tb)
    vol_mm3 = round(float(tb.volume) * 1000.0, 2)
    area_mm2 = round(float(tb.area) * 100.0, 2)

    # 1. Single-pass face walk: cache face properties once for frame detection AND feature bucketing
    plane_t = adsk.core.SurfaceTypes.PlaneSurfaceType
    cyl_t = adsk.core.SurfaceTypes.CylinderSurfaceType
    cone_t = adsk.core.SurfaceTypes.ConeSurfaceType
    torus_t = adsk.core.SurfaceTypes.TorusSurfaceType

    weighted_dirs = []
    axisym_area_mm2 = 0.0
    total_face_area_mm2 = 0.0
    cached_faces = []  # (st, fa_round, dir_vec, origin_val, r_mm, half_angle_deg, bb_mm_6, loop_count)
    faces_coll = tb.faces
    for fi in range(faces_coll.count):
        f = faces_coll.item(fi)
        g = f.geometry
        st = int(g.surfaceType)
        fa_raw = float(f.area) * 100.0
        total_face_area_mm2 += fa_raw
        if st == plane_t:
            nv = (float(g.normal.x), float(g.normal.y), float(g.normal.z))
            weighted_dirs.append((nv, fa_raw))
            fa_r = round(fa_raw, 2)
            if fa_r >= 0.5:
                ov_mm = (float(g.origin.x) * 10.0, float(g.origin.y) * 10.0, float(g.origin.z) * 10.0)
                fbb = f.boundingBox
                bb_f = (
                    fbb.minPoint.x * 10.0, fbb.minPoint.y * 10.0, fbb.minPoint.z * 10.0,
                    fbb.maxPoint.x * 10.0, fbb.maxPoint.y * 10.0, fbb.maxPoint.z * 10.0,
                )
                cached_faces.append((st, fa_r, nv, ov_mm, None, None, bb_f, int(f.loops.count)))
        elif st == cyl_t or st == cone_t:
            axv = (float(g.axis.x), float(g.axis.y), float(g.axis.z))
            weighted_dirs.append((axv, 0.5 * fa_raw))
            axisym_area_mm2 += fa_raw
            fa_r = round(fa_raw, 2)
            if fa_r >= 1.0:
                r_mm = round(float(g.radius) * 10.0, 3)
                ov = [round(g.origin.x * 10.0, 3), round(g.origin.y * 10.0, 3), round(g.origin.z * 10.0, 3)]
                half_ang = round(math.degrees(float(g.halfAngle)), 2) if (st == cone_t and hasattr(g, "halfAngle")) else None
                fbb = f.boundingBox
                bb_f = (
                    fbb.minPoint.x * 10.0, fbb.minPoint.y * 10.0, fbb.minPoint.z * 10.0,
                    fbb.maxPoint.x * 10.0, fbb.maxPoint.y * 10.0, fbb.maxPoint.z * 10.0,
                )
                cached_faces.append((st, fa_r, axv, ov, r_mm, half_ang, bb_f, 0))
        elif st == torus_t:
            if hasattr(g, "axis"):
                weighted_dirs.append(((float(g.axis.x), float(g.axis.y), float(g.axis.z)), 0.5 * fa_raw))
            axisym_area_mm2 += fa_raw

    frame = detect_principal_frame(weighted_dirs, bbox_mm=bb_mm)
    u3 = frame["u3"]
    u3x, u3y, u3z = u3

    def _bbox_u3_span_mm(bb_f: Tuple[float, float, float, float, float, float]) -> List[float]:
        x0, y0, z0, x1, y1, z1 = bb_f
        mn = (x0 * u3x if u3x >= 0.0 else x1 * u3x) + (y0 * u3y if u3y >= 0.0 else y1 * u3y) + (z0 * u3z if u3z >= 0.0 else z1 * u3z)
        mx = (x1 * u3x if u3x >= 0.0 else x0 * u3x) + (y1 * u3y if u3y >= 0.0 else y0 * u3y) + (z1 * u3z if u3z >= 0.0 else z0 * u3z)
        return [round(mn, 3), round(mx, 3)]

    # 2. Bucket cached faces: planar levels, sloped/draft buckets, primary & non-primary cylinders/cones
    planar_levels_map: Dict[float, dict] = {}
    draft_walls: List[dict] = []
    chamfer_45_groups: Dict[tuple, dict] = {}
    angled_planes: List[dict] = []
    non_primary_cyls: List[dict] = []
    primary_cyls: List[dict] = []

    for st, fa, vec, ov_val, r_mm, half_ang, bb_f, loop_cnt in cached_faces:
        span = _bbox_u3_span_mm(bb_f)
        if st == plane_t:
            nv = vec
            ov_mm = ov_val
            np_abs = abs(_v_dot(nv, u3))
            if np_abs >= 0.9995 and fa >= 0.5:
                lv = round(_v_dot(ov_mm, u3), 3)
                ent = planar_levels_map.setdefault(lv, {"coord_mm": lv, "area_mm2": 0.0, "face_count": 0, "loop_count": 0})
                ent["area_mm2"] = round(ent["area_mm2"] + fa, 2)
                ent["face_count"] += 1
                ent["loop_count"] += loop_cnt
            else:
                sl = classify_sloped_plane_angle(nv, u3)
                if sl is not None and fa >= 1.0:
                    entry = {
                        "kind": sl["kind"],
                        "draft_deg": sl["draft_from_wall_deg"],
                        "area_mm2": fa,
                        "span_mm": span,
                        "normal": [round(nv[0], 4), round(nv[1], 4), round(nv[2], 4)],
                    }
                    if sl["kind"] == "draft_wall":
                        draft_walls.append(entry)
                    elif sl["kind"] == "chamfer_or_ramp_45":
                        gkey = (round(span[0], 1), round(span[1], 1), round(sl["draft_from_wall_deg"]))
                        grp = chamfer_45_groups.setdefault(gkey, {
                            "kind": "chamfer_or_ramp_45",
                            "draft_deg": sl["draft_from_wall_deg"],
                            "span_mm": span,
                            "face_count": 0,
                            "total_area_mm2": 0.0,
                            "max_face_area_mm2": 0.0,
                            "sample_normal": entry["normal"],
                        })
                        grp["face_count"] += 1
                        grp["total_area_mm2"] = round(grp["total_area_mm2"] + fa, 2)
                        if fa > grp["max_face_area_mm2"]:
                            grp["max_face_area_mm2"] = fa
                            grp["sample_normal"] = entry["normal"]
                    else:
                        angled_planes.append(entry)
        else:
            axv = vec
            rec_c = {
                "t": "Cone" if st == cone_t else "Cyl",
                "d_mm": round(2.0 * r_mm, 3),
                "r_mm": r_mm,
                "o_mm": ov_val,
                "ax": [round(axv[0], 4), round(axv[1], 4), round(axv[2], 4)],
                "area": fa,
                "span": span,
            }
            if half_ang is not None:
                rec_c["half_angle_deg"] = half_ang
            if abs(_v_dot(axv, u3)) < 0.95:
                non_primary_cyls.append(rec_c)
            else:
                primary_cyls.append(rec_c)

    planar_levels = sorted(planar_levels_map.values(), key=lambda r: r["coord_mm"])
    draft_walls.sort(key=lambda r: -r["area_mm2"])
    chamfer_45_list = sorted(chamfer_45_groups.values(), key=lambda r: -r["total_area_mm2"])
    angled_planes.sort(key=lambda r: -r["area_mm2"])
    non_primary_cyls.sort(key=lambda r: -r["area"])
    primary_cyls.sort(key=lambda r: (-r["d_mm"], -r["area"]))

    # 3. Axisymmetric revolve profile detection (>= 65% cyl/cone/torus area)
    axisym_ratio = round(axisym_area_mm2 / max(total_face_area_mm2, 1e-6), 4)
    revolve_profile = None
    if axisym_ratio >= 0.65 and primary_cyls:
        # Estimate common revolve axis origin from largest primary cylinder
        ref_o = primary_cyls[0]["o_mm"]
        stations = []
        for pc in primary_cyls:
            z0, z1 = pc["span"]
            r0 = pc["r_mm"]
            if pc["t"] == "Cone" and "half_angle_deg" in pc:
                dz = abs(z1 - z0)
                dr = dz * math.tan(math.radians(pc["half_angle_deg"]))
                stations.append({"z_span_mm": [z0, z1], "kind": "Cone", "r_ref_mm": r0, "delta_r_mm": round(dr, 3)})
            else:
                stations.append({"z_span_mm": [z0, z1], "kind": "Cyl", "r_mm": r0, "d_mm": pc["d_mm"]})
        stations.sort(key=lambda s: (s["z_span_mm"][0], -s.get("r_mm", s.get("r_ref_mm", 0.0))))
        revolve_profile = {
            "axisymmetric_area_ratio": axisym_ratio,
            "axis_origin_mm": ref_o,
            "axis_dir": list(u3),
            "axial_stations": stations[:30],
        }

    # 4. Adaptive mid-slab cross-section slicing along orthonormal frame `(u1, u2, u3)`
    slice_plan = _select_adaptive_slice_coords(
        [p["coord_mm"] for p in planar_levels],
        min_gap_mm=0.4,
        merge_tol_mm=0.15,
        max_slices=max_slices,
    )
    slices = []
    slice_errors = []
    for sc, gap_mm in slice_plan:
        slab_mm = min(0.05, 0.2 * gap_mm)
        try:
            sfaces = slice_body_along_frame(tbm, tb, frame, sc, slab_thick_mm=slab_mm, decimals=3)
            if sfaces:
                slices.append({"coord_mm": sc, "gap_mm": gap_mm, "slab_mm": round(slab_mm, 4), "faces": sfaces})
        except Exception as exc:
            slice_errors.append({"coord_mm": sc, "error": str(exc)})

    # 5. Process & modeling hints
    process_hints = []
    if revolve_profile is not None:
        process_hints.append("axisymmetric_revolve_primary")
    elif len(planar_levels) >= 3:
        process_hints.append("multi_level_stepped_prismatic")
    else:
        process_hints.append("prismatic_extrude_primary")
    if draft_walls:
        process_hints.append(f"has_draft_walls({len(draft_walls)}_faces,max_{max(w['draft_deg'] for w in draft_walls)}deg)")
    if chamfer_45_list:
        process_hints.append(f"has_45deg_chamfers_or_ramps({len(chamfer_45_list)}_groups)")
    if angled_planes:
        process_hints.append(f"has_angled_planes({len(angled_planes)}_faces)")
    if non_primary_cyls:
        process_hints.append(f"has_non_primary_axis_features({len(non_primary_cyls)}_cyl_or_cone)")
    if frame["primary_axis"] == "CUSTOM":
        process_hints.append("off_axis_orientation_use_frame_u1_u2_u3")

    return {
        "schema_version": "1.2",
        "key": rec.get("key"),
        "component": rec.get("component"),
        "body_name": rec.get("body_name"),
        "smt_index": rec.get("smt_index"),
        "material": rec.get("material"),
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "volume_mm3": vol_mm3,
        "area_mm2": area_mm2,
        "bbox_mm": bb_mm,
        "frame": frame,
        "primary_axis": frame["primary_axis"],
        "secondary_axis": frame["secondary_axis"],
        "axisymmetric_area_ratio": axisym_ratio,
        "revolve_profile": revolve_profile,
        "process_hints": process_hints,
        "planar_levels": planar_levels,
        "sloped_planes": {
            "draft_wall": draft_walls[:20],
            "chamfer_or_ramp_45": chamfer_45_list[:20],
            "angled_plane": angled_planes[:20],
        },
        "non_primary_cylinders": non_primary_cyls[:24],
        "primary_cylinders": primary_cyls[:24],
        "slices": slices,
        "slice_errors": slice_errors,
    }




def inspect_part_blueprints(
    packet_or_path,
    selectors=None,
    *,
    max_slices: int = 8,
    force_recompute: bool = False,
    compact: bool = True,
    max_json_bytes: int = 7800,
) -> dict:
    """Batch-extract/load cached part blueprints with single `.smt` load and async pure-Python post-processing."""
    packet = _load_packet(packet_or_path)
    smt_path = packet.get("smt_path")
    base_dir = _packet_base_dir(packet_or_path, smt_path)
    parts_index = packet.get("parts") or []
    cache_dir = os.path.join(base_dir, "parts" if parts_index else "part_blueprints")

    targets: List[Tuple[int, dict]] = []
    seen_idxs = set()
    if selectors is None:
        by_smt = {int(r.get("smt_index", i)): r for i, r in enumerate(packet.get("custom_bodies", []))}
        src_list = parts_index if parts_index else packet.get("custom_bodies", [])
        for i, item in enumerate(src_list):
            if not item.get("is_visible", True):
                continue
            idx = int(item.get("canonical_smt_index", item.get("smt_index", i)))
            if idx not in seen_idxs:
                seen_idxs.add(idx)
                rec = dict(by_smt.get(idx) or item)
                rec["smt_index"] = idx
                if item.get("part_id"):
                    rec["part_id"] = item["part_id"]
                if item.get("part_dir"):
                    rec["part_dir"] = item["part_dir"]
                targets.append((idx, rec))
    else:
        for sel in ([selectors] if isinstance(selectors, (str, int)) else list(selectors)):
            idx, rec = _resolve_blueprint_target(packet, sel)
            if idx not in seen_idxs:
                seen_idxs.add(idx)
                targets.append((idx, rec))

    tbm = None
    loaded_bodies = None
    threads_meta = packet.get("threads")
    cots_meta = packet.get("cots_manifest")

    def _finish_bp_entry(
        bp: dict,
        rec: dict,
        cache_path: str,
        digest_path: str,
        needs_enrich: bool,
        needs_digest_write: bool,
    ) -> dict:
        digest = None
        if needs_enrich:
            bp["material_density_g_cm3"] = rec.get("material_density_g_cm3")
            all_cyls = (bp.get("primary_cylinders") or []) + (bp.get("non_primary_cylinders") or [])
            bp["hole_stacks"] = _group_coaxial_hole_stacks(
                all_cyls,
                frame=bp.get("frame"),
                threads=threads_meta,
                cots_manifest=cots_meta,
            )
            bp["interfaces"] = _join_part_interfaces(rec, packet)
            bp["cache_hit"] = False
            digest_path, digest = _write_blueprint_and_digest(
                bp, cache_path, max_json_bytes=max_json_bytes, write_full=True
            )
        elif needs_digest_write:
            digest_path, digest = _write_blueprint_and_digest(
                bp, cache_path, max_json_bytes=max_json_bytes, write_full=False
            )
        if compact:
            if digest is None:
                bp["blueprint_path"] = bp.get("blueprint_path") or cache_path
                digest = summarize_part_blueprint(bp, max_json_bytes=max_json_bytes)
            entry = digest
            entry["cache_hit"] = bp.get("cache_hit", False)
            entry["blueprint_path"] = bp.get("blueprint_path", cache_path)
            entry["digest_path"] = digest_path
            return entry
        bp["digest_path"] = digest_path
        return bp

    os.makedirs(cache_dir, exist_ok=True)
    smt_mtime_ns: Optional[int] = None
    smt_size: Optional[int] = None
    if smt_path and os.path.exists(smt_path):
        try:
            _st_smt = os.stat(smt_path)
            smt_mtime_ns = int(_st_smt.st_mtime_ns)
            smt_size = int(_st_smt.st_size)
        except OSError:
            pass
    doc_cid = str((packet.get("meta") or {}).get("creation_id") or "")
    use_pool = len(targets) > 1
    pending: List[Tuple[int, dict, str, object]] = []
    pool = ThreadPoolExecutor(max_workers=min(4, len(targets))) if use_pool else None
    try:
        for smt_idx, rec in targets:
            slug = _slugify_part_name(rec.get("component") or rec.get("key") or f"smt_{smt_idx}")
            cache_path, digest_path = _part_blueprint_paths(base_dir, smt_idx, rec)

            bp = None
            if not force_recompute and os.path.exists(cache_path):
                try:
                    with open(cache_path, "r", encoding="utf-8") as fh:
                        cached = json.load(fh)
                    cache_valid = (
                        cached.get("schema_version") == "1.2"
                        and (smt_mtime_ns is None or cached.get("smt_mtime_ns") == smt_mtime_ns)
                        and (smt_size is None or cached.get("smt_size") == smt_size)
                        and (not doc_cid or cached.get("creation_id") == doc_cid)
                    )
                    if cache_valid:
                        bp = cached
                        bp["cache_hit"] = True
                        bp["blueprint_path"] = bp.get("blueprint_path") or cache_path
                        bp["digest_path"] = digest_path
                except Exception:
                    bp = None

            if bp is None:
                if loaded_bodies is None:
                    if not smt_path or not os.path.exists(smt_path):
                        raise RuntimeError(f"MISSING_SMT_FILE: {smt_path!r}")
                    tbm = adsk.fusion.TemporaryBRepManager.get()
                    loaded_bodies = _load_smt_bodies_cached(tbm, smt_path)
                if smt_idx < 0 or smt_idx >= len(loaded_bodies):
                    raise RuntimeError(f"SMT_INDEX_OUT_OF_RANGE: smt_index={smt_idx} (loaded={len(loaded_bodies)})")
                tb = loaded_bodies[smt_idx]
                bp = extract_part_blueprint(tbm, tb, rec, max_slices=max_slices)
                if smt_mtime_ns is not None:
                    bp["smt_mtime_ns"] = smt_mtime_ns
                if smt_size is not None:
                    bp["smt_size"] = smt_size
                if doc_cid:
                    bp["creation_id"] = doc_cid
                args = (bp, rec, cache_path, digest_path, True, False)
            else:
                args = (bp, rec, cache_path, digest_path, False, not os.path.exists(digest_path))

            res_or_fut = pool.submit(_finish_bp_entry, *args) if pool is not None else _finish_bp_entry(*args)
            pending.append((smt_idx, rec, slug, res_or_fut))

        parts_out: Dict[str, dict] = {}
        for smt_idx, rec, slug, res_or_fut in pending:
            entry = res_or_fut.result() if pool is not None else res_or_fut
            if rec.get("part_id"):
                entry["part_id"] = rec["part_id"]
            part_key = str(
                rec.get("part_id")
                if rec.get("full_path") == "Root" and rec.get("part_id")
                else (rec.get("component") or rec.get("part_id") or slug)
            )
            if part_key in parts_out:
                pid = str(rec.get("part_id") or "")
                part_key = pid if (pid and pid not in parts_out) else f"{part_key}_{smt_idx:02d}"
            parts_out[part_key] = entry
    finally:
        if pool is not None:
            pool.shutdown(wait=True)

    return {
        "count": len(parts_out),
        "smt_path": smt_path,
        "cache_dir": cache_dir,
        "parts": parts_out,
    }


_IDENT_RE = re.compile(r"\b[A-Za-z_][A-Za-z0-9_]*\b")
_NON_BUDGET_TYPES = frozenset((
    "Sketch", "ConstructionPlane", "ConstructionAxis", "ConstructionPoint", "Joint", "AsBuiltJoint",
    "RigidGroup", "TangentRelationship", "JointOrigin", "Occurrence", "Component", "Snapshot",
    "PositionFeature", "HoleFeature", "MirrorFeature", "TimelineGroup", "BaseFeature",
))
_HACK_TYPE_FLAGS = {
    "BaseFeature": "base_feature", "DeleteFaceFeature": "delete_face", "OffsetFacesFeature": "offset_faces",
    "MoveFeature": "move_feature", "SplitBodyFeature": "split_body",
    "CopyPasteBody": "copy_paste_body", "CopyPasteBodyFeature": "copy_paste_body",
}
_HARD_HACK_FLAGS = frozenset((
    "direct_modeling", "base_feature", "delete_face", "offset_faces",
    "move_feature", "split_body", "copy_paste_body", "unhealthy_feature",
))
_TRIVIAL_EXPRS = frozenset(("0 deg", "0.0 deg", "0.00 deg", "0.000 deg"))


def _safe_attr(obj, name: str, default=None):
    try:
        return getattr(obj, name, default) if obj is not None else default
    except Exception:
        return default


def _safe_tok(obj) -> Optional[str]:
    tok = _safe_attr(obj, "entityToken")
    return str(tok) if tok else None


def _iter_fusion_coll(coll):
    if coll is None:
        return
    if hasattr(coll, "count") and hasattr(coll, "item"):
        for i in range(int(_safe_attr(coll, "count", 0) or 0)):
            yield coll.item(i)
    elif isinstance(coll, (list, tuple)):
        yield from coll


def is_trivial_axisymmetric(rec: dict) -> bool:
    """Return True for simple turned/revolved parts (<=14 faces, no NURBS/Ellip/Sphere, coaxial cylinders)."""
    t1 = rec.get("tier1") if isinstance(rec.get("tier1"), dict) and rec.get("tier1") else rec
    fc, areas = int(t1.get("face_count") or 0), t1.get("area_by_surface_type_mm2") or {}
    if fc <= 0 or fc > 14 or any(float(areas.get(k, 0.0) or 0.0) > 0.0 for k in ("Nurbs", "EllipticalCylinder", "EllipticalCone", "Sphere")):
        return False
    tot = sum(float(v) for v in areas.values() if float(v) > 0.0)
    rev = sum(float(areas.get(k, 0.0) or 0.0) for k in ("Cylinder", "Cone", "Torus"))
    pln = float(areas.get("Plane", 0.0) or 0.0)
    if tot <= 1e-6 or (rev + pln) / tot < 0.995 or (rev / tot) < 0.25:
        return False
    cyls = t1.get("cylinders") or []
    if len(cyls) >= 2:
        a0, p0 = _v_norm(cyls[0].get("axis") or (0.0, 0.0, 1.0)), cyls[0].get("origin_mm") or cyls[0].get("center_mm")
        for c in cyls[1:]:
            if abs(_v_dot(a0, _v_norm(c.get("axis") or (0.0, 0.0, 1.0)))) < 0.9998:
                return False
            pi = c.get("origin_mm") or c.get("center_mm")
            if p0 and pi:
                d = tuple(float(pi[k]) - float(p0[k]) for k in range(3))
                pr = _v_dot(d, a0)
                if sum((d[k] - pr * a0[k]) ** 2 for k in range(3)) > 0.0025:
                    return False
    return True


def _build_parts_index(live_pairs: Sequence[tuple], smt_manifest: List[dict], out_dir: str):
    """Group instanced component bodies into unique `parts` records while keeping root-body soup separate."""
    groups: "OrderedDict[tuple, List[Tuple[int, object, dict]]]" = OrderedDict()
    comp_counts: Dict[str, int] = defaultdict(int)
    for idx, ((body, _orig), rec) in enumerate(zip(live_pairs, smt_manifest)):
        is_root = str(rec.get("full_path") or "") == "Root"
        gkey = ("Root", f"{_safe_tok(body) or rec.get('body_name') or 'Body'}#{idx}") if is_root else (
            "comp", _safe_tok(_safe_attr(body, "parentComponent")) or str(rec.get("component") or ""),
            _safe_tok(_safe_attr(body, "nativeObject")) or str(rec.get("body_name") or ""),
        )
        if gkey not in groups:
            groups[gkey] = []
            if not is_root:
                comp_counts[str(rec.get("component") or "")] += 1
        groups[gkey].append((idx, body, rec))

    parts_index, used_ids, btok_map, cbody_map = [], set(), {}, {}
    ctok_map, cname_map = defaultdict(list), defaultdict(list)
    for gkey, members in groups.items():
        is_root = gkey[0] == "Root"
        c_idx, _cb, crec = next((m for m in members if m[2].get("is_visible", True)), members[0])
        cname, bname = str(crec.get("component") or ""), str(crec.get("body_name") or "")
        base = _slugify_part_name(bname or f"root_body_{c_idx}") if is_root else (
            f"{_slugify_part_name(cname)}__{_slugify_part_name(bname or str(c_idx))}" if comp_counts.get(cname, 0) > 1
            else _slugify_part_name(cname or bname or f"part_{c_idx}")
        )
        pid, n = base, 2
        while pid in used_ids:
            pid, n = f"{base}_{n}", n + 1
        used_ids.add(pid)
        pdir, s_idxs = os.path.join(out_dir, "parts", pid), [m[0] for m in members]
        part_entry = {
            "part_id": pid, "component": cname, "body_name": bname, "canonical_smt_index": c_idx,
            "smt_indices": s_idxs, "instance_count": len(s_idxs),
            "is_visible": any(m[2].get("is_visible", True) for m in members),
            "is_ref": bool(crec.get("is_ref", False)), "is_root_body": is_root,
            "is_trivial_axisymmetric": is_trivial_axisymmetric(crec),
            "part_dir": pdir, "intent_path": os.path.join(pdir, "intent.json"),
            "volume_mm3": crec["volume_mm3"], "bbox_mm": crec["bbox_mm"], "material": crec.get("material"),
        }
        if _is_standard_fastener_name(cname) or _is_standard_fastener_name(bname):
            part_entry["suspected_local_fastener"] = True
        parts_index.append(part_entry)
        for _i, body, rec in members:
            rec["part_id"] = pid
            for tok in (_safe_tok(body), _safe_tok(_safe_attr(body, "nativeObject"))):
                if tok:
                    btok_map[tok] = pid
            cbody_map[(str(rec.get("component") or ""), str(rec.get("body_name") or ""))] = pid
            if not is_root:
                ctok = _safe_tok(_safe_attr(body, "parentComponent"))
                if ctok and pid not in ctok_map[ctok]:
                    ctok_map[ctok].append(pid)
                if cname and pid not in cname_map[cname]:
                    cname_map[cname].append(pid)
    return parts_index, btok_map, cbody_map, ctok_map, cname_map


def _pack_part_intent_json(intent: dict, max_bytes: int = 1536) -> dict:
    """Pack a per-part modeling-intent dict strictly within `max_bytes` UTF-8 compact JSON."""
    out = dict(intent)
    if _json_compact_bytes(out) <= max_bytes:
        return out
    ops = [dict(o) if isinstance(o, dict) else o for o in (out.get("ordered_ops") or [])]
    for cap in (2, 1, 0):
        for o in ops:
            if isinstance(o, dict) and "exprs" in o:
                o.pop("exprs", None) if cap == 0 else o.__setitem__("exprs", list(o["exprs"])[:cap])
        out["ordered_ops"] = ops
        if _json_compact_bytes(out) <= max_bytes:
            return out
    items = list((out.get("fx_expressions") or {}).items())
    for cap in (12, 6, 3, 0):
        if items:
            out["fx_expressions"] = dict(items[:cap])
            if cap < len(items):
                out["fx_truncated"] = True
            if _json_compact_bytes(out) <= max_bytes:
                return out
    if ops:
        out["ops_truncated"] = True
        for seq, ks in ((ops, (8, 5, 3, 2, 1)), ([f"{o.get('op', '')}:{str(o.get('name', ''))[:14]}" if isinstance(o, dict) else str(o)[:24] for o in ops], (6, 3, 1))):
            for k in ks:
                out["ordered_ops"] = seq[:k] + seq[-k:] if len(seq) > 2 * k else seq
                if _json_compact_bytes(out) <= max_bytes:
                    return out
        out["ordered_ops"] = []
    if _json_compact_bytes(out) > max_bytes:
        out["fx_expressions"], out["dirty_hack_flags"] = {}, list(out.get("dirty_hack_flags") or [])[:4]
    return out


def _extract_parts_intent_and_counts(design, parts_index, btok_map, cbody_map, ctok_map, cname_map) -> Tuple[Dict[str, dict], Dict[str, int]]:
    """Single timeline pass producing bounded per-part `intent.json` dicts and `part_feature_counts`."""
    pdt = getattr(getattr(adsk, "fusion", None), "DesignTypes", None)
    param_type = getattr(pdt, "ParametricDesignType", 1) if pdt is not None else 1
    tl = _safe_attr(design, "timeline")
    leaves = _iter_timeline_leaves(tl) if tl is not None else []
    if _safe_attr(design, "designType", param_type) != param_type or not leaves:
        return {p["part_id"]: _pack_part_intent_json({
            "part_id": p["part_id"], "design_type": "direct", "ordered_ops": [],
            "fx_expressions": {}, "dirty_hack_flags": ["direct_modeling"], "trust_brep_over_timeline": True,
        }) for p in parts_index}, {}

    user_names = {str(_safe_attr(u, "name", "") or "") for u in _iter_fusion_coll(_safe_attr(design, "userParameters")) if _safe_attr(u, "name")}
    params_by_creator: Dict[str, List[Tuple[str, str]]] = defaultdict(list)
    for mp in _iter_fusion_coll(_safe_attr(design, "allParameters")):
        ctok = _safe_tok(_safe_attr(mp, "createdBy"))
        pexpr = str(_safe_attr(mp, "expression", "") or "").strip()
        if ctok and pexpr:
            params_by_creator[ctok].append((str(_safe_attr(mp, "name", "") or ""), pexpr))

    root = _safe_attr(design, "rootComponent")
    root_tok, root_name = _safe_tok(root), str(_safe_attr(root, "name", "") or "")
    root_pids = [p["part_id"] for p in parts_index if p.get("is_root_body")]
    hs_enum = getattr(getattr(adsk, "fusion", None), "FeatureHealthStates", None)
    ok_health = {getattr(hs_enum, "HealthyFeatureHealthState", 0), getattr(hs_enum, "SuppressedFeatureHealthState", 3)}
    ops_by_pid, fx_by_pid = {p["part_id"]: [] for p in parts_index}, {p["part_id"]: {} for p in parts_index}
    flags_by_pid = {p["part_id"]: ({"root_body_soup"} if p.get("is_root_body") and (len(root_pids) > 1 or len(parts_index) > 1) else set()) for p in parts_index}
    raw_counts, base_comps = defaultdict(int), set()

    for tlo, _grp in leaves:
        ent = _safe_attr(tlo, "entity")
        if ent is None:
            continue
        short_type = str(_safe_attr(ent, "objectType") or type(ent).__name__).split("::")[-1]
        tlo_name = str(_safe_attr(tlo, "name") or _safe_attr(ent, "name") or short_type)[:32]
        ent_comp = _safe_attr(ent, "parentComponent")
        ec_tok, ec_name = _safe_tok(ent_comp), str(_safe_attr(ent_comp, "name", "") or "")
        is_root_c = (ent_comp is None) or (ent_comp is root) or (ec_tok and ec_tok == root_tok) or (ec_name == root_name)
        if ent_comp is not None and not is_root_c:
            if short_type == "BaseFeature":
                base_comps.add(ec_name)
            elif short_type not in _NON_BUDGET_TYPES and (short_type.endswith("Feature") or short_type in ("CopyPasteBody", "RemoveFeature")):
                raw_counts[ec_name] += 1

        pids: List[str] = []
        for b_attr in ("bodies", "participantBodies", "toolBodies", "targetBody"):
            val = _safe_attr(ent, b_attr)
            if val is None:
                continue
            b_iter = _iter_fusion_coll(val) if ((hasattr(val, "count") and hasattr(val, "item")) or isinstance(val, (list, tuple))) else (val,)
            for b in b_iter:
                pid = (
                    btok_map.get(_safe_tok(b) or "")
                    or btok_map.get(_safe_tok(_safe_attr(b, "nativeObject")) or "")
                    or cbody_map.get((str(_safe_attr(_safe_attr(b, "parentComponent"), "name") or ec_name), str(_safe_attr(b, "name", "") or "")))
                )
                if pid and pid not in pids:
                    pids.append(pid)
        if not pids:
            pids = list((ctok_map.get(ec_tok or "") or cname_map.get(ec_name) or ()) if not is_root_c else (root_pids if len(root_pids) == 1 else ()))
        if not pids:
            continue

        op_exprs, op_fx = [], []
        for pname, pexpr in (params_by_creator.get(_safe_tok(ent) or "") or params_by_creator.get(_safe_tok(tlo) or "") or ()):
            if pexpr.lower() in _TRIVIAL_EXPRS:
                continue
            op_exprs.append(pexpr)
            if any(ch in pexpr for ch in ("+", "*", "/")) or bool(re.search(r"(?<![eE])-", pexpr[1:])) or (user_names and any(t in user_names for t in _IDENT_RE.findall(pexpr))):
                op_fx.append((pname or f"p{len(op_fx)}", pexpr))
        lflags = ([_HACK_TYPE_FLAGS[short_type]] if short_type in _HACK_TYPE_FLAGS else [])
        if bool(_safe_attr(tlo, "isSuppressed", False)):
            lflags.append("suppressed_feature")
        hs = _safe_attr(tlo, "healthState")
        if hs is not None and hs not in ok_health:
            lflags.append("unhealthy_feature")
        op_rec = {"op": short_type, "name": tlo_name, **({"exprs": op_exprs[:6]} if op_exprs else {})}
        for pid in pids:
            ops_by_pid[pid].append(dict(op_rec))
            for pk, pv in op_fx:
                fx_by_pid[pid][pk] = pv
            flags_by_pid[pid].update(lflags)

    intents = {p["part_id"]: _pack_part_intent_json({
        "part_id": p["part_id"], "design_type": "parametric", "ordered_ops": ops_by_pid[p["part_id"]],
        "fx_expressions": fx_by_pid[p["part_id"]], "dirty_hack_flags": sorted(flags_by_pid[p["part_id"]]),
        "trust_brep_over_timeline": bool((not ops_by_pid[p["part_id"]]) or any(f in _HARD_HACK_FLAGS for f in flags_by_pid[p["part_id"]])),
    }) for p in parts_index}
    return intents, {c: n for c, n in raw_counts.items() if c not in base_comps and n > 0}


def render_part_reference(
    clean_design, packet_or_path, selector, *, tile_size: int = 360, force: bool = False, allow_same_document: bool = False
) -> dict:
    """On-demand Clean-doc 2x2 CustomGraphics reference sheet for a baseline part."""
    import _part_visuals as _pv

    return _pv.render_part_reference(clean_design, packet_or_path, selector, tile_size=tile_size, force=force, allow_same_document=allow_same_document)


def extract_forensic_packet(
    design,
    out_dir: str = "/tmp/cad_parity_baseline",
    include_locked_pngs: bool = True,
    up_axis: Optional[Sequence[float]] = None,
    tile_size: int = 320,
) -> dict:
    """Phase 0 read-only forensic extraction: audit, triage, baseline `.smt` snapshot & ortho tiles."""
    import audit_design as _ad

    t0 = time.perf_counter()
    os.makedirs(out_dir, exist_ok=True)
    doc = design.parentDocument
    audit_full = _ad.audit(design, detailed=True)
    triage = audit_full.get("cleanup_triage") or _ad.classify_cleanup_triage(audit_full)

    if up_axis is None:
        import cad_sdk as _sdk
        brief = _sdk.load_brief(design) or {}
        if brief.get("up_axis"):
            up_axis = tuple(float(v) for v in brief["up_axis"])
        else:
            try:
                app = adsk.core.Application.get()
                uv = app.activeViewport.camera.upVector
                up_axis = (0.0, 0.0, 1.0) if abs(uv.z) > abs(uv.y) else (0.0, 1.0, 0.0)
            except Exception:
                up_axis = (0.0, 1.0, 0.0)
    up_axis = [round(float(v), 4) for v in up_axis]

    custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest = _collect_live_custom_and_cots(design)
    threads = _extract_thread_metadata(design)
    joints = _extract_kinematic_joints(design)
    clearances = _extract_neighbor_clearances(design, custom_visible, max_dist_mm=5.0)
    coaxial_stacks = _extract_coaxial_stacks(custom_visible)
    special_features = _detect_special_features(design)

    tbm = adsk.fusion.TemporaryBRepManager.get()
    live_pairs = custom_visible + custom_hidden_ref
    export_bodies = []
    smt_manifest = []
    for idx, (body, rec) in enumerate(live_pairs):
        clone = tbm.copy(body)
        export_bodies.append(clone)
        rec_copy = dict(rec)
        rec_copy["smt_index"] = idx
        rec_copy["smt_copy_volume_mm3"] = round(float(clone.volume) * 1000.0, 5)
        smt_manifest.append(rec_copy)

    parts_index, btok_map, cbody_map, ctok_map, cname_map = _build_parts_index(live_pairs, smt_manifest, out_dir)
    suspected_local_fasteners = [
        {
            "part_id": p["part_id"],
            "component": p["component"],
            "body_name": p["body_name"],
            "instance_count": p["instance_count"],
        }
        for p in parts_index
        if p.get("suspected_local_fastener")
    ]
    triage = dict(triage or {})
    triage["suspected_local_fasteners"] = suspected_local_fasteners
    part_intents, part_feature_counts = _extract_parts_intent_and_counts(
        design, parts_index, btok_map, cbody_map, ctok_map, cname_map
    )
    parts_root = os.path.join(out_dir, "parts")
    active_part_dirs = {os.path.abspath(p["part_dir"]) for p in parts_index}
    if os.path.isdir(parts_root):
        import shutil as _shutil
        for entry_name in os.listdir(parts_root):
            epath = os.path.abspath(os.path.join(parts_root, entry_name))
            if epath not in active_part_dirs and os.path.isdir(epath):
                _shutil.rmtree(epath, ignore_errors=True)
    for p in parts_index:
        os.makedirs(p["part_dir"], exist_ok=True)
        for stale_name in ("blueprint.json", "blueprint.digest.json", "digest.json"):
            stale_p = os.path.join(p["part_dir"], stale_name)
            if os.path.isfile(stale_p):
                try:
                    os.unlink(stale_p)
                except OSError:
                    pass
        with open(p["intent_path"], "w", encoding="utf-8") as fh:
            json.dump(part_intents[p["part_id"]], fh, separators=(",", ":"))

    smt_path = os.path.join(out_dir, "baseline.smt")
    if export_bodies:
        ok = tbm.exportToFile(export_bodies, smt_path)
        if not ok:
            raise RuntimeError(f"TemporaryBRepManager.exportToFile failed for {smt_path}")
    else:
        smt_path = None

    bucket1_hard_bugs = {
        "interferences": audit_full.get("interferences", []), "fastener_crashes": audit_full.get("fastener_crash_interferences", []),
        "unhealthy_features": audit_full.get("unhealthy_features", []), "sliver_or_surface_bodies": audit_full.get("sliver_or_surface_bodies", []),
    }
    all_vis_bboxes = [r["bbox_mm"] for _, r in custom_visible] + [c["bbox_mm"] for c in cots_manifest if c.get("is_visible") and c.get("bbox_mm")]
    shared_bbox_cm, views, dirty_tiles, dirty_glyphs = compute_shared_bbox_cm(all_vis_bboxes), ("iso", "front", "top", "iso_rear_bottom"), [], {}
    if include_locked_pngs and all_vis_bboxes:
        dirty_tiles = capture_locked_ortho_views(
            design, os.path.join(out_dir, "dirty"), shared_bbox_cm=shared_bbox_cm, up_axis=up_axis,
            views=views, tile_size=tile_size, hide_ui_glyphs=False, glyph_report=dirty_glyphs,
        )

    packet = {
        "schema_version": "1.2",
        "meta": {
            "document_name": doc.name, "creation_id": doc.creationId, "saved_to_project": doc.dataFile is not None,
            "up_axis": up_axis, "extracted_epoch": round(time.time(), 2),
            "elapsed_s": round(time.perf_counter() - t0, 3), "dirty_ui_glyphs": dirty_glyphs,
        },
        "triage": triage, "smt_path": smt_path, "part_feature_counts": part_feature_counts, "parts": parts_index,
        "shared_bbox_cm": shared_bbox_cm, "locked_views": list(views), "dirty_tiles": dirty_tiles,
        "custom_bodies": smt_manifest, "hidden_orphans": custom_hidden_orphan, "cots_manifest": cots_manifest,
        "threads": threads, "kinematic_joints": joints, "neighbor_clearances": clearances,
        "coaxial_stacks": coaxial_stacks, "special_features": special_features, "bucket1_hard_bugs": bucket1_hard_bugs,
        "bucket2_dfm_advisories": audit_full.get("dfm_findings", []), "user_parameters": audit_full.get("user_parameters", []),
    }
    spec_path = os.path.join(out_dir, "spec_packet.json")
    with open(spec_path, "w", encoding="utf-8") as fh:
        json.dump(packet, fh, separators=(",", ":"))

    return {
        "spec_packet_path": spec_path, "smt_path": smt_path, "elapsed_s": packet["meta"]["elapsed_s"],
        "document_name": doc.name, "creation_id": doc.creationId, "up_axis": up_axis, "triage": triage,
        "counts": {
            "unique_parts": len(parts_index), "custom_visible_bodies": len(custom_visible),
            "custom_hidden_ref_bodies": len(custom_hidden_ref), "custom_hidden_orphans": len(custom_hidden_orphan),
            "cots_occurrences": len(cots_manifest), "linked_cots": sum(1 for c in cots_manifest if c["is_linked"]),
            "unlinked_cots": sum(1 for c in cots_manifest if not c["is_linked"]), "threads": len(threads),
            "kinematic_joints": len(joints), "neighbor_clearances": len(clearances),
            "coaxial_stacks": len(coaxial_stacks), "dirty_tiles": len(dirty_tiles),
        },
        "dirty_ui_glyphs": dirty_glyphs, "special_features": special_features,
        "suspected_local_fasteners": suspected_local_fasteners,
        "bucket1_summary": {k: len(v) for k, v in packet["bucket1_hard_bugs"].items()},
        "bucket2_dfm_count": len(packet["bucket2_dfm_advisories"]), "dirty_tiles": dirty_tiles,
    }


_PACKET_CACHE: Dict[str, Tuple[int, int, dict]] = {}


def _load_packet(packet_or_path) -> dict:
    if isinstance(packet_or_path, dict):
        return packet_or_path
    path = str(packet_or_path)
    if os.path.isdir(path):
        path = os.path.join(path, "spec_packet.json")
    apath = os.path.abspath(path)
    try:
        st = os.stat(apath)
        mtime_ns, st_size = int(st.st_mtime_ns), int(st.st_size)
    except OSError:
        mtime_ns, st_size = -1, -1
    cached = _PACKET_CACHE.get(apath)
    if cached is not None and cached[0] == mtime_ns and cached[1] == st_size and mtime_ns >= 0:
        return cached[2]
    with open(apath, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    if mtime_ns >= 0:
        _PACKET_CACHE[apath] = (mtime_ns, st_size, data)
    return data


def _match_old_to_new_bodies(old_recs: List[dict], new_recs: List[dict]) -> Tuple[List[dict], List[dict], List[dict]]:
    """Spatially match Old baseline bodies to New rebuilt bodies, returning `(groups, unmatched_old, unmatched_new)`."""
    n_old, n_new = len(old_recs), len(new_recs)
    # Build bipartite overlap graph (IoU >= 0.05 OR containment >= 0.25 for small 1:N split tabs/brackets!)
    adj_old = defaultdict(set)
    adj_new = defaultdict(set)
    for i, ro in enumerate(old_recs):
        for j, rn in enumerate(new_recs):
            if ro.get("is_ref") != rn.get("is_ref"):
                continue
            iou = _bbox_iou_mm(ro["bbox_mm"], rn["bbox_mm"])
            cont = _bbox_containment_mm(ro["bbox_mm"], rn["bbox_mm"])
            if iou >= 0.05 or cont >= 0.25:
                adj_old[i].add(j)
                adj_new[j].add(i)

    # First peel off crisp 1:1 best matches (highest IoU + volume closeness) to avoid chaining adjacent touching parts!
    used_old, used_new = set(), set()
    candidates = []
    for i, js in adj_old.items():
        vo = max(1e-6, float(old_recs[i]["volume_mm3"]))
        for j in js:
            vn = max(1e-6, float(new_recs[j]["volume_mm3"]))
            iou = _bbox_iou_mm(old_recs[i]["bbox_mm"], new_recs[j]["bbox_mm"])
            v_ratio = min(vo, vn) / max(vo, vn)
            key_bonus = 0.05 if old_recs[i]["body_name"] == new_recs[j]["body_name"] else 0.0
            score = 0.65 * iou + 0.35 * v_ratio + key_bonus
            candidates.append((score, i, j, iou, v_ratio))
    candidates.sort(key=lambda x: -x[0])

    groups = []
    for score, i, j, iou, v_ratio in candidates:
        if i in used_old or j in used_new:
            continue
        if iou >= 0.50 and v_ratio >= 0.80:
            used_old.add(i)
            used_new.add(j)
            groups.append({"old_indices": [i], "new_indices": [j]})

    # Remaining overlapping bodies -> connected components (handles 1:N splits / N:1 merges cleanly!)
    rem_old = [i for i in range(n_old) if i not in used_old]
    rem_new = [j for j in range(n_new) if j not in used_new]
    visited_o, visited_n = set(), set()
    for i in rem_old:
        if i in visited_o:
            continue
        comp_o, comp_n = [], []
        q_o = [i]
        visited_o.add(i)
        while q_o:
            cur_o = q_o.pop()
            comp_o.append(cur_o)
            for nb_n in adj_old.get(cur_o, ()):
                if nb_n in used_new or nb_n in visited_n:
                    continue
                visited_n.add(nb_n)
                comp_n.append(nb_n)
                for nb_o in adj_new.get(nb_n, ()):
                    if nb_o not in used_old and nb_o not in visited_o:
                        visited_o.add(nb_o)
                        q_o.append(nb_o)
        if comp_n:
            groups.append({"old_indices": sorted(comp_o), "new_indices": sorted(comp_n)})

    matched_o = {i for g in groups for i in g["old_indices"]}
    matched_n = {j for g in groups for j in g["new_indices"]}

    # Attach any small 1:N split pieces (or N:1 merged pieces) that are volumetrically contained (>= 50%)
    # inside an already-matched 1:1 group (adjacent touching parts have 0% volumetric containment!)
    for j in range(n_new):
        if j in matched_n:
            continue
        best_g = None
        best_c = 0.0
        for g in groups:
            for i in g["old_indices"]:
                if old_recs[i].get("is_ref") != new_recs[j].get("is_ref"):
                    continue
                c = _bbox_containment_mm(old_recs[i]["bbox_mm"], new_recs[j]["bbox_mm"])
                if c >= 0.50 and c > best_c:
                    best_c = c
                    best_g = g
        if best_g is not None:
            best_g["new_indices"].append(j)
            best_g["new_indices"].sort()
            matched_n.add(j)

    for i in range(n_old):
        if i in matched_o:
            continue
        best_g = None
        best_c = 0.0
        for g in groups:
            for j in g["new_indices"]:
                if old_recs[i].get("is_ref") != new_recs[j].get("is_ref"):
                    continue
                c = _bbox_containment_mm(old_recs[i]["bbox_mm"], new_recs[j]["bbox_mm"])
                if c >= 0.50 and c > best_c:
                    best_c = c
                    best_g = g
        if best_g is not None:
            best_g["old_indices"].append(i)
            best_g["old_indices"].sort()
            matched_o.add(i)

    unmatched_old = [old_recs[i] for i in range(n_old) if i not in matched_o]
    unmatched_new = [new_recs[j] for j in range(n_new) if j not in matched_n]
    return groups, unmatched_old, unmatched_new


def _union_transient_bodies(tbm, bodies: Sequence):
    """Union 1+ fresh transient body copies into a single transient body (checks booleanOperation return)."""
    if not bodies:
        return None
    acc = tbm.copy(bodies[0])
    for b in bodies[1:]:
        ok = tbm.booleanOperation(acc, tbm.copy(b), adsk.fusion.BooleanTypes.UnionBooleanType)
        if not ok:
            raise RuntimeError("TemporaryBRepManager.booleanOperation(Union) returned False.")
    return acc


def _inspect_xor_residual(residual_body, kind: str, waived_regions: Optional[Sequence[dict]] = None) -> Tuple[List[dict], float]:
    """Extract all lumps from a transient XOR residual body and classify each with Dual-Metric t_eff."""
    defects = []
    sliver_vol_mm3 = 0.0
    if residual_body is None or residual_body.lumps.count == 0:
        return defects, sliver_vol_mm3
    lumps = residual_body.lumps
    for li in range(lumps.count):
        lp = lumps.item(li)
        vol_mm3 = float(lp.volume) * 1000.0
        area_mm2 = float(lp.area) * 100.0
        bb = lp.boundingBox
        bbox_mm = [
            bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0,
            bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0,
        ]
        ftypes = _lump_face_types(lp)
        info = classify_xor_lump(vol_mm3, area_mm2, bbox_mm, kind=kind, face_types=ftypes)
        if info["severity"] == "IGNORE":
            continue
        ctr = _lump_centroid_mm(lp)
        info["center_mm"] = ctr
        if info["severity"] == "SLIVER_WARN":
            sliver_vol_mm3 += vol_mm3
        elif info["severity"] == "FAIL":
            try:
                lfaces = lp.faces
                f_hints = []
                for fi in range(int(lfaces.count)):
                    fh = _describe_face_hint(lfaces.item(fi))
                    if fh:
                        f_hints.append(fh)
                f_hints.sort(key=lambda h: float(h.get("area_mm2") or 0.0), reverse=True)
                if f_hints:
                    info["dominant_faces"] = f_hints[:2]
            except Exception:
                pass
        waiver = is_defect_waived(ctr, waived_regions)
        if waiver:
            info["waived"] = True
            info["waiver_reason"] = waiver
        else:
            info["waived"] = False
        defects.append(info)
    return defects, sliver_vol_mm3


def compute_clean_fingerprint(design, custom_records: Optional[Sequence[dict]] = None) -> dict:
    """Compute canonical tamper/freshness fingerprint for visible custom bodies in a Clean document."""
    tl_count = 0
    try:
        tl_count = int(design.timeline.count)
    except Exception:
        pass
    if custom_records is None:
        vis, _, _, _ = _collect_live_custom_and_cots(
            design, include_phys=False, include_tier1=False, collect_cots=False
        )
        custom_records = [r for _, r in vis]
    else:
        custom_records = [r for r in custom_records if r.get("is_visible", True)]
    doc = getattr(design, "parentDocument", None)
    return _compute_clean_fingerprint_from_records(
        getattr(doc, "name", None),
        getattr(doc, "creationId", None),
        tl_count,
        custom_records,
    )


def _collect_hausdorff_outliers_mm(
    src: Sequence[Sequence[float]],
    dst: Sequence[Sequence[float]],
    tol_mm: float,
    max_outliers: int = 48,
) -> List[Tuple[float, Tuple[float, float, float]]]:
    """Return worst `(dist_mm, (x, y, z))` points in `src` whose nearest point in `dst` exceeds `tol_mm`."""
    if not src or not dst:
        return []
    tol_sq = tol_mm * tol_mm
    dst_t = [(float(q[0]), float(q[1]), float(q[2])) for q in dst]
    grid = defaultdict(list)
    floor = math.floor
    for q in dst_t:
        grid[(floor(q[0]), floor(q[1]), floor(q[2]))].append(q)
    shells = _HAUSDORFF_SHELLS
    r2_unit_sq = shells[-1][0]
    grid_get = grid.get
    outliers: List[Tuple[float, Tuple[float, float, float]]] = []

    for p in src:
        p0, p1, p2 = float(p[0]), float(p[1]), float(p[2])
        kx, ky, kz = floor(p0), floor(p1), floor(p2)
        best_sq = float("inf")
        found = False
        for r_unit_sq, offsets in shells:
            for dx, dy, dz in offsets:
                bucket = grid_get((kx + dx, ky + dy, kz + dz))
                if bucket:
                    found = True
                    for q0, q1, q2 in bucket:
                        d2 = (p0 - q0) ** 2 + (p1 - q1) ** 2 + (p2 - q2) ** 2
                        if d2 < best_sq:
                            best_sq = d2
            if found and best_sq <= r_unit_sq:
                break
        if not found or best_sq > r2_unit_sq:
            for q0, q1, q2 in dst_t:
                d2 = (p0 - q0) ** 2 + (p1 - q1) ** 2 + (p2 - q2) ** 2
                if d2 < best_sq:
                    best_sq = d2
                    if best_sq <= tol_sq:
                        break
        if best_sq > tol_sq:
            outliers.append((math.sqrt(best_sq), (p0, p1, p2)))

    outliers.sort(key=lambda item: item[0], reverse=True)
    floor_mm = float(outliers[max_outliers][0]) if len(outliers) > max_outliers else 0.0
    return outliers[:max_outliers], floor_mm


def _min_dist_point_to_face_cm(pt_cm, face, cur_best_cm: float) -> Optional[float]:
    """Exact point-to-BRepFace surface distance in cm (works on BOTH live AND transient bodies!)."""
    try:
        bb = face.boundingBox
        dx = max(float(bb.minPoint.x) - float(pt_cm.x), 0.0, float(pt_cm.x) - float(bb.maxPoint.x))
        dy = max(float(bb.minPoint.y) - float(pt_cm.y), 0.0, float(pt_cm.y) - float(bb.maxPoint.y))
        dz = max(float(bb.minPoint.z) - float(pt_cm.z), 0.0, float(pt_cm.z) - float(bb.maxPoint.z))
        if (dx * dx + dy * dy + dz * dz) >= cur_best_cm * cur_best_cm:
            return None
    except Exception:
        pass

    best_cm: Optional[float] = None
    try:
        ev = face.evaluator
        ok, prm = ev.getParameterAtPoint(pt_cm)
        if ok and prm is not None:
            on_face = True
            if hasattr(ev, "isParameterOnFace"):
                try:
                    on_face = bool(ev.isParameterOnFace(prm))
                except Exception:
                    on_face = True
            if on_face:
                ok2, proj_pt = ev.getPointAtParameter(prm)
                if ok2 and proj_pt is not None:
                    d = float(pt_cm.distanceTo(proj_pt))
                    best_cm = d
    except Exception:
        pass

    # If projection landed outside face trim bounds (or failed), check boundary edges!
    if best_cm is None:
        edges = getattr(face, "edges", None)
        if edges is not None and hasattr(edges, "count"):
            for ei in range(int(edges.count)):
                try:
                    e = edges.item(ei)
                    eev = e.evaluator
                    ok_e, p_e = eev.getParameterAtPoint(pt_cm)
                    if ok_e:
                        ok_r, p_min, p_max = eev.getParameterExtents()
                        if ok_r:
                            p_clamped = max(float(p_min), min(float(p_max), float(p_e)))
                        else:
                            p_clamped = float(p_e)
                        ok_p, ept = eev.getPointAtParameter(p_clamped)
                        if ok_p and ept is not None:
                            d = float(pt_cm.distanceTo(ept))
                            if best_cm is None or d < best_cm:
                                best_cm = d
                except Exception:
                    continue
    return best_cm


def _min_dist_point_to_bodies_mm(pt_mm: Tuple[float, float, float], bodies: Sequence) -> Optional[float]:
    """Exact point-to-B-Rep-surface distance in mm for BOTH live AND transient TemporaryBRepManager bodies."""
    if adsk is None or not bodies:
        return None
    try:
        app = adsk.core.Application.get()
        mmgr = getattr(app, "measureManager", None)
        pt_cm = adsk.core.Point3D.create(pt_mm[0] / 10.0, pt_mm[1] / 10.0, pt_mm[2] / 10.0)
        pc_enum = getattr(getattr(adsk, "fusion", None), "PointContainment", None)
        inside_val = getattr(pc_enum, "PointInsidePointContainment", 0) if pc_enum is not None else 0
        on_val = getattr(pc_enum, "PointOnPointContainment", 1) if pc_enum is not None else 1

        best_mm: Optional[float] = None
        for b in bodies:
            is_inside = False
            if hasattr(b, "pointContainment"):
                try:
                    pc = b.pointContainment(pt_cm)
                    if pc == on_val:
                        return 0.0
                    is_inside = (pc == inside_val)
                except Exception:
                    pass

            # Only use MeasureManager on non-transient live bodies when point is strictly outside
            # (transient TemporaryBRepManager bodies raise in measureMinimumDistance, and interior
            # points can return 0.0 instead of distance to the surface boundary!).
            is_transient = bool(getattr(b, "isTransient", False))
            measured_via_mmgr = False
            if mmgr is not None and not is_transient and not is_inside:
                try:
                    res = mmgr.measureMinimumDistance(pt_cm, b)
                    val_cm = getattr(res, "value", None)
                    if val_cm is not None:
                        d_mm = abs(float(val_cm)) * 10.0
                        measured_via_mmgr = True
                        if best_mm is None or d_mm < best_mm:
                            best_mm = d_mm
                            if best_mm <= 1e-4:
                                return 0.0
                except Exception:
                    measured_via_mmgr = False

            if not measured_via_mmgr:
                # Exact SurfaceEvaluator / CurveEvaluator projection on bbox-pruned BRepFaces
                # (works cleanly for transient bodies AND interior points!)
                faces = getattr(b, "faces", None)
                if faces is not None and hasattr(faces, "count"):
                    cur_best_cm = (best_mm / 10.0) if best_mm is not None else float("inf")
                    body_best_cm: Optional[float] = None
                    for fi in range(int(faces.count)):
                        d_cm = _min_dist_point_to_face_cm(pt_cm, faces.item(fi), cur_best_cm)
                        if d_cm is not None and (body_best_cm is None or d_cm < body_best_cm):
                            body_best_cm = d_cm
                            if body_best_cm < cur_best_cm:
                                cur_best_cm = body_best_cm
                                if cur_best_cm <= 1e-5:
                                    return 0.0
                    if body_best_cm is not None:
                        d_mm = body_best_cm * 10.0
                        if best_mm is None or d_mm < best_mm:
                            best_mm = d_mm
        return best_mm
    except Exception:
        return None


def _describe_face_hint(face) -> dict:
    """Extract compact, actionable geometric descriptor for a problematic BRepFace."""
    out: Dict[str, Any] = {}
    try:
        a = getattr(face, "area", None)
        if a is not None:
            out["area_mm2"] = round(float(a) * 100.0, 3)
    except Exception:
        pass
    try:
        bb = face.boundingBox
        out["bbox_mm"] = [
            round(float(bb.minPoint.x) * 10.0, 3), round(float(bb.minPoint.y) * 10.0, 3), round(float(bb.minPoint.z) * 10.0, 3),
            round(float(bb.maxPoint.x) * 10.0, 3), round(float(bb.maxPoint.y) * 10.0, 3), round(float(bb.maxPoint.z) * 10.0, 3),
        ]
    except Exception:
        pass
    try:
        c = getattr(face, "centroid", None)
        if c is not None:
            out["center_mm"] = [round(float(c.x) * 10.0, 3), round(float(c.y) * 10.0, 3), round(float(c.z) * 10.0, 3)]
    except Exception:
        pass
    try:
        g = getattr(face, "geometry", None)
        if g is not None:
            st = int(getattr(g, "surfaceType", -1))
            out["surface_type"] = SURFACE_TYPE_NAMES.get(st, str(st))
            n = getattr(g, "normal", None)
            if n is not None:
                out["normal"] = [round(float(n.x), 4), round(float(n.y), 4), round(float(n.z), 4)]
            ax = getattr(g, "axis", None)
            if ax is not None:
                out["axis"] = [round(float(ax.x), 4), round(float(ax.y), 4), round(float(ax.z), 4)]
            rad = getattr(g, "radius", None)
            if rad is not None:
                out["radius_mm"] = round(float(rad) * 10.0, 3)
            mrad = getattr(g, "minorRadius", None)
            if mrad is not None:
                out["minor_radius_mm"] = round(float(mrad) * 10.0, 3)
    except Exception:
        pass
    return out


def _find_nearest_face_hint_on_bodies(pt_mm: Tuple[float, float, float], bodies: Sequence) -> Optional[dict]:
    """Find the owning/closest BRepFace to `pt_mm` on `bodies` and return its compact geometric descriptor."""
    px, py, pz = float(pt_mm[0]), float(pt_mm[1]), float(pt_mm[2])
    best_face = None
    best_score = float("inf")
    for b in bodies or ():
        faces = getattr(b, "faces", None)
        if faces is None or not hasattr(faces, "count"):
            continue
        for fi in range(int(faces.count)):
            f = faces.item(fi)
            try:
                bb = f.boundingBox
                mnx, mny, mnz = float(bb.minPoint.x) * 10.0, float(bb.minPoint.y) * 10.0, float(bb.minPoint.z) * 10.0
                mxx, mxy, mxz = float(bb.maxPoint.x) * 10.0, float(bb.maxPoint.y) * 10.0, float(bb.maxPoint.z) * 10.0
                dx = max(mnx - px, 0.0, px - mxx)
                dy = max(mny - py, 0.0, py - mxy)
                dz = max(mnz - pz, 0.0, pz - mxz)
                bb_d2 = dx * dx + dy * dy + dz * dz
                if bb_d2 > best_score + 1e-6:
                    continue
                c = getattr(f, "centroid", None)
                if c is not None:
                    cx, cy, cz = float(c.x) * 10.0, float(c.y) * 10.0, float(c.z) * 10.0
                    c_d2 = (px - cx) ** 2 + (py - cy) ** 2 + (pz - cz) ** 2
                else:
                    c_d2 = bb_d2
                # Primary sort by AABB distance (0 if point is inside face bbox), tie-break by centroid distance
                score = bb_d2 * 1000.0 + c_d2 * 1e-3
                if score < best_score:
                    best_score = score
                    best_face = f
            except Exception:
                continue
    return _describe_face_hint(best_face) if best_face is not None else None


def _build_hausdorff_face_defects(
    confirmed_outliers: Sequence[Tuple[float, Tuple[float, float, float], str]],
    old_bodies: Sequence,
    new_bodies: Sequence,
    waived_regions: Optional[Sequence[dict]] = None,
    *,
    cluster_radius_mm: float = 3.0,
    max_clusters: int = 12,
) -> List[dict]:
    """Cluster Hausdorff outlier points into actionable MISSING/EXTRA regions with owning face hints."""
    if not confirmed_outliers:
        return []
    r2 = cluster_radius_mm * cluster_radius_mm
    ordered = sorted(confirmed_outliers, key=lambda x: x[0], reverse=True)
    clusters: List[dict] = []
    for err_mm, pt, kind in ordered:
        px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
        placed = False
        for cl in clusters:
            if cl["kind"] != kind:
                continue
            cx, cy, cz = cl["worst_pt"]
            if (px - cx) ** 2 + (py - cy) ** 2 + (pz - cz) ** 2 <= r2:
                cl["pts"].append((px, py, pz))
                if err_mm > cl["max_err_mm"]:
                    cl["max_err_mm"] = err_mm
                    cl["worst_pt"] = (px, py, pz)
                placed = True
                break
        if not placed:
            clusters.append({
                "kind": kind,
                "max_err_mm": float(err_mm),
                "worst_pt": (px, py, pz),
                "pts": [(px, py, pz)],
            })

    clusters.sort(key=lambda c: c["max_err_mm"], reverse=True)
    defects: List[dict] = []
    for cl in clusters[:max_clusters]:
        pts = cl["pts"]
        wx, wy, wz = cl["worst_pt"]
        ctr = [round(wx, 3), round(wy, 3), round(wz, 3)]
        bb = [
            round(min(p[0] for p in pts), 3), round(min(p[1] for p in pts), 3), round(min(p[2] for p in pts), 3),
            round(max(p[0] for p in pts), 3), round(max(p[1] for p in pts), 3), round(max(p[2] for p in pts), 3),
        ]
        src_bodies = old_bodies if cl["kind"] == "MISSING" else new_bodies
        fhint = _find_nearest_face_hint_on_bodies(cl["worst_pt"], src_bodies)
        waiver = is_defect_waived(ctr, waived_regions)
        entry: Dict[str, Any] = {
            "kind": cl["kind"],
            "source": "hausdorff_fallback",
            "severity": "FAIL",
            "max_err_mm": round(cl["max_err_mm"], 4),
            "center_mm": ctr,
            "bbox_mm": bb,
            "sample_count": len(pts),
            "waived": bool(waiver),
        }
        if waiver:
            entry["waiver_reason"] = waiver
        if fhint:
            entry["face_hint"] = fhint
            entry["face_types"] = {fhint.get("surface_type", "Unknown"): 1}
        defects.append(entry)
    return defects


def _refine_hausdorff_against_bodies_mm(
    raw_hausdorff_mm: float,
    pts_o: Sequence[Sequence[float]],
    pts_n: Sequence[Sequence[float]],
    old_bodies: Sequence,
    new_bodies: Sequence,
    tol_mm: float,
) -> Tuple[float, bool, List[Tuple[float, Tuple[float, float, float], str]]]:
    """Refine Hausdorff outliers against exact B-Rep surfaces and return `(refined_mm, did_refine, confirmed_outliers)`."""
    if raw_hausdorff_mm <= tol_mm:
        return raw_hausdorff_mm, False, []

    out_o, floor_o = _collect_hausdorff_outliers_mm(pts_o, pts_n, tol_mm)
    out_n, floor_n = _collect_hausdorff_outliers_mm(pts_n, pts_o, tol_mm)
    if not out_o and not out_n:
        return raw_hausdorff_mm, False, []

    # Never drop below the largest uninspected outlier beyond the top-N cap (prevents false PASS)
    uninspected_floor = max(floor_o, floor_n)
    raw_tagged = [(d, pt, "MISSING") for d, pt in out_o] + [(d, pt, "EXTRA") for d, pt in out_n]
    refined_worst = uninspected_floor
    measured_any = False
    confirmed: List[Tuple[float, Tuple[float, float, float], str]] = []
    for pt_dist, pt in out_o:
        surf_d = _min_dist_point_to_bodies_mm(pt, new_bodies)
        if surf_d is None:
            return raw_hausdorff_mm, False, raw_tagged
        measured_any = True
        if surf_d > refined_worst:
            refined_worst = surf_d
        if surf_d > tol_mm:
            confirmed.append((surf_d, pt, "MISSING"))
    for pt_dist, pt in out_n:
        surf_d = _min_dist_point_to_bodies_mm(pt, old_bodies)
        if surf_d is None:
            return raw_hausdorff_mm, False, raw_tagged
        measured_any = True
        if surf_d > refined_worst:
            refined_worst = surf_d
        if surf_d > tol_mm:
            confirmed.append((surf_d, pt, "EXTRA"))

    if not measured_any:
        return raw_hausdorff_mm, False, raw_tagged
    return min(raw_hausdorff_mm, refined_worst), True, confirmed


def _compare_body_group_xor(
    tbm,
    old_t_bodies: Sequence,
    new_live_bodies: Sequence,
    old_vol_mm3: float,
    *,
    waived_regions: Optional[Sequence[dict]] = None,
    hausdorff_tol_mm: float = 0.05,
    always_hausdorff: bool = False,
    keep_residual_bodies: bool = False,
) -> dict:
    """Shared ASM Boolean XOR, `t_eff` sliver filter, and lazy Hausdorff comparator for a matched body group."""
    parity_method = "xor_exact"
    missing_defects, extra_defects = [], []
    sliver_total_mm3 = 0.0
    missing_vol_mm3 = 0.0
    extra_vol_mm3 = 0.0
    xor_error = None
    missing_tb = None
    extra_tb = None

    try:
        old_u = _union_transient_bodies(tbm, old_t_bodies)
        new_u = _union_transient_bodies(tbm, new_live_bodies)

        # Missing = Old \ New (copy BOTH operands so old_u and new_u stay pristine for New \ Old)
        m_res = tbm.copy(old_u)
        if not tbm.booleanOperation(m_res, tbm.copy(new_u), adsk.fusion.BooleanTypes.DifferenceBooleanType):
            raise RuntimeError("booleanOperation(Old \\ New) returned False.")
        if m_res.lumps.count > 0:
            missing_vol_mm3 = round(float(m_res.volume) * 1000.0, 5)
            missing_tb = m_res
        missing_defects, sl_m = _inspect_xor_residual(m_res, "MISSING", waived_regions)

        # Extra = New \ Old (reuse fresh transient copies new_u and old_u directly — zero extra copies!)
        if not tbm.booleanOperation(new_u, old_u, adsk.fusion.BooleanTypes.DifferenceBooleanType):
            raise RuntimeError("booleanOperation(New \\ Old) returned False.")
        if new_u.lumps.count > 0:
            extra_vol_mm3 = round(float(new_u.volume) * 1000.0, 5)
            extra_tb = new_u
        extra_defects, sl_e = _inspect_xor_residual(new_u, "EXTRA", waived_regions)
        sliver_total_mm3 = sl_m + sl_e
    except Exception as exc:
        parity_method = "hausdorff_fallback"
        xor_error = str(exc)
        missing_tb = None
        extra_tb = None

    grp_defects = missing_defects + extra_defects
    shifted_pairs = pair_shifted_defects(grp_defects)
    unwaived_fails = [d for d in grp_defects if d["severity"] == "FAIL" and not d.get("waived")]
    waived_cnt = sum(1 for d in grp_defects if d.get("waived"))
    sliver_pct = (sliver_total_mm3 / max(float(old_vol_mm3), 1e-6)) * 100.0

    hausdorff_skipped = False
    hausdorff_surface_refined = False
    hausdorff_defects: List[dict] = []
    if parity_method == "xor_exact" and not always_hausdorff and (missing_vol_mm3 + extra_vol_mm3) <= 1e-3:
        hausdorff_mm = 0.0
        hausdorff_skipped = True
    elif parity_method == "xor_exact" and not always_hausdorff and unwaived_fails:
        hausdorff_mm = None
        hausdorff_skipped = True
    else:
        pts_o = []
        for tb in old_t_bodies:
            pts_o.extend(_extract_body_feature_points_mm(tb))
        pts_n = []
        for nb in new_live_bodies:
            pts_n.extend(_extract_body_feature_points_mm(nb))
        raw_h = bidirectional_point_hausdorff_mm(pts_o, pts_n)
        confirmed_outliers: List[Tuple[float, Tuple[float, float, float], str]] = []
        if parity_method == "hausdorff_fallback" and raw_h > hausdorff_tol_mm:
            raw_h, hausdorff_surface_refined, confirmed_outliers = _refine_hausdorff_against_bodies_mm(
                raw_h, pts_o, pts_n, old_t_bodies, new_live_bodies, hausdorff_tol_mm
            )
            if confirmed_outliers:
                hausdorff_defects = _build_hausdorff_face_defects(
                    confirmed_outliers, old_t_bodies, new_live_bodies, waived_regions
                )
                grp_defects = grp_defects + hausdorff_defects
                unwaived_fails = [d for d in grp_defects if d["severity"] == "FAIL" and not d.get("waived")]
                waived_cnt = sum(1 for d in grp_defects if d.get("waived"))
        hausdorff_mm = round(raw_h, 4)

    reasons = []
    if unwaived_fails:
        label = "Hausdorff outlier cluster(s)" if parity_method == "hausdorff_fallback" else "XOR defect lump(s)"
        reasons.append(f"{len(unwaived_fails)} unwaived {label}")
    if sliver_pct > 0.01:
        reasons.append(f"cumulative sliver volume {sliver_pct:.4f}% > 0.01%")
    if parity_method == "hausdorff_fallback" and hausdorff_mm > hausdorff_tol_mm and (unwaived_fails or not hausdorff_defects):
        reasons.append(f"Hausdorff fallback {hausdorff_mm:.4f} mm > {hausdorff_tol_mm} mm (XOR err: {xor_error})")

    problem_faces = [
        {
            "kind": d.get("kind"), "center_mm": d.get("center_mm"), "bbox_mm": d.get("bbox_mm"),
            **({"max_err_mm": d["max_err_mm"]} if d.get("max_err_mm") is not None else {}),
            **(
                {"vol_mm3": d["volume_mm3"] if d.get("volume_mm3") is not None else d["vol_mm3"]}
                if (d.get("volume_mm3") is not None or d.get("vol_mm3") is not None)
                else {}
            ),
            **({"face_hint": d["face_hint"]} if d.get("face_hint") else (
                {"dominant_faces": d["dominant_faces"]} if d.get("dominant_faces") else (
                    {"face_types": d["face_types"]} if d.get("face_types") else {}
                )
            )),
        }
        for d in unwaived_fails[:12]
    ]
    res_out = {
        "status": "PASS" if not reasons else "FAIL", "parity_method": parity_method, "xor_error": xor_error,
        "missing_vol_mm3": missing_vol_mm3, "extra_vol_mm3": extra_vol_mm3, "sliver_noise_mm3": round(sliver_total_mm3, 5),
        "hausdorff_mm": hausdorff_mm, "hausdorff_skipped_exact_xor": hausdorff_skipped,
        "hausdorff_surface_refined": hausdorff_surface_refined, "unwaived_defects": len(unwaived_fails),
        "waived_defects": waived_cnt, "defects": grp_defects, "problem_faces": problem_faces,
        "shifted_pairs": shifted_pairs, "reasons": reasons,
    }
    if keep_residual_bodies:
        res_out["_missing_body"], res_out["_extra_body"] = missing_tb, extra_tb
    return res_out


def _thread_specs_match(
    expected: dict,
    actual: dict,
    *,
    check_modeled: bool = False,
    tol_mm: Optional[float] = None,
    expected_loc: Optional[Sequence[float]] = None,
) -> Tuple[bool, float]:
    """Compare thread designation/class/internal/modeled metadata and optional 3D location."""
    edes = str(expected.get("designation") or "").strip().lower().replace("×", "x")
    ades = str(actual.get("designation") or "").strip().lower().replace("×", "x")
    if edes != ades and (check_modeled or (edes and ades)):
        return False, float("inf")
    ecls = str(expected.get("thread_class") or "").strip().lower()
    acls = str(actual.get("thread_class") or "").strip().lower()
    if ecls != acls and (check_modeled or (ecls and acls)):
        return False, float("inf")
    eint, aint = expected.get("is_internal"), actual.get("is_internal")
    if eint is not None and aint is not None and bool(eint) != bool(aint):
        return False, float("inf")
    if check_modeled and bool(expected.get("is_modeled", False)) != bool(actual.get("is_modeled", False)):
        return False, float("inf")
    eloc = expected_loc if expected_loc is not None else expected.get("location_mm")
    aloc = actual.get("location_mm")
    if eloc and aloc and len(eloc) >= 3 and len(aloc) >= 3:
        dist = math.sqrt(sum((float(aloc[k]) - float(eloc[k])) ** 2 for k in range(3)))
    else:
        dist = 0.0
    if tol_mm is not None and dist > tol_mm:
        return False, dist
    return True, dist


def verify_cad_parity(
    clean_design,
    packet_or_path,
    t_global: Optional[Sequence[float]] = None,
    waived_regions: Optional[Sequence[dict]] = None,
    approved_dropped_orphans: Optional[Sequence[str]] = None,
    approved_material_changes: Optional[Sequence[str]] = None,
    approved_dropped_cots: Optional[Sequence[str]] = None,
    approved_cots_replacements: Optional[dict] = None,
    allow_same_document: bool = False,
    hausdorff_tol_mm: float = 0.05,
    build_triptych_path: Optional[str] = None,
    tile_size: int = 320,
    hide_ui_glyphs: bool = True,
    precollected: Optional[dict] = None,
) -> dict:
    """Run 7-layer read-only CAD parity gate (XOR, COTS, bodies, material/threads, clearances, coaxial, joints, triptych)."""
    t0 = time.perf_counter()
    packet = _load_packet(packet_or_path)
    meta = packet.get("meta", {})
    clean_doc = clean_design.parentDocument

    if not allow_same_document and clean_doc.creationId == meta.get("creation_id"):
        raise RuntimeError(
            "SELF_COMPARISON_REFUSED: Clean document has the exact same creationId as the Dirty baseline! "
            "Run verify_cad_parity() against the rebuilt Clean document."
        )

    tbm = adsk.fusion.TemporaryBRepManager.get()
    smt_path = packet.get("smt_path")
    has_t_global = (t_global is not None and len(t_global) == 16 and not _is_identity_matrix(t_global))
    old_recs = [dict(r) for r in packet.get("custom_bodies", [])]
    old_t_bodies = []
    if old_recs:
        if not smt_path or not os.path.exists(smt_path):
            raise RuntimeError(
                f"MISSING_BASELINE_SMT: spec_packet lists {len(old_recs)} custom body(ies) but smt_path={smt_path!r} is missing."
            )
        bodies = _load_smt_bodies_cached(tbm, smt_path)
        if len(bodies) != len(old_recs):
            raise RuntimeError(
                f"SMT_MANIFEST_MISMATCH: baseline.smt has {len(bodies)} bodies but manifest lists {len(old_recs)}."
            )
        t_mat = None
        if has_t_global:
            t_mat = adsk.core.Matrix3D.create()
            t_mat.setWithArray([float(v) for v in t_global])
        for idx, tb in enumerate(bodies):
            # Optional global rigid frame alignment — ALWAYS copy cached tb before transforming in place!
            if t_mat is not None:
                tb = tbm.copy(tb)
                tbm.transform(tb, t_mat)
                old_recs[idx]["bbox_mm"] = _body_bbox_mm(tb)
                if old_recs[idx].get("com_mm"):
                    old_recs[idx]["com_mm"] = [round(v, 4) for v in _apply_matrix_pt_mm(old_recs[idx]["com_mm"], t_global)]
            # Validate volume alignment against export manifest
            exp_v = float(old_recs[idx].get("smt_copy_volume_mm3", old_recs[idx].get("volume_mm3", 0.0)))
            got_v = float(tb.volume) * 1000.0
            if exp_v > 0.1 and abs(got_v - exp_v) / exp_v > 0.005:
                raise RuntimeError(
                    f"SMT_INDEX_ORDER_CORRUPT at index {idx} ({old_recs[idx]['key']}): expected {exp_v:.3f} mm³, got {got_v:.3f} mm³."
                )
            old_t_bodies.append(tb)

    if precollected and precollected.get("live_parity_tuple") is not None:
        new_vis, new_ref, new_orphans, new_cots = precollected["live_parity_tuple"]
    else:
        new_vis, new_ref, new_orphans, new_cots = _collect_live_custom_and_cots(clean_design)

    # Layer 3 pre-reconciliation: if the user chose to retain a baseline hidden orphan by renaming it REF_*
    # in Clean, match it to `packet["hidden_orphans"]` so it satisfies Layer 3 WITHOUT triggering a false
    # Layer 1 `extra_body` failure!
    retained_orphan_keys = set()
    retained_new_ref_indices = set()
    baseline_orphans = list(packet.get("hidden_orphans", []))
    old_ref_bboxes = [r["bbox_mm"] for r in old_recs if r.get("is_ref")]
    for nr_idx, (_, nr_rec) in enumerate(new_ref):
        # Skip REF_ bodies that already match an existing baseline REF_ body
        if any(_bbox_iou_mm(obb, nr_rec["bbox_mm"]) >= 0.25 for obb in old_ref_bboxes):
            continue
        for bo in baseline_orphans:
            if bo["key"] in retained_orphan_keys:
                continue
            bo_bb = _transform_bbox_mm(bo["bbox_mm"], t_global) if has_t_global else bo["bbox_mm"]
            iou = _bbox_iou_mm(bo_bb, nr_rec["bbox_mm"])
            vo, vn = max(1e-6, float(bo.get("volume_mm3", 0.0))), max(1e-6, float(nr_rec.get("volume_mm3", 0.0)))
            if iou >= 0.50 and (min(vo, vn) / max(vo, vn)) >= 0.85:
                retained_orphan_keys.add(bo["key"])
                retained_new_ref_indices.add(nr_idx)
                break

    filtered_new_ref = [pair for idx, pair in enumerate(new_ref) if idx not in retained_new_ref_indices]
    new_pairs = new_vis + filtered_new_ref
    new_recs = [r for _, r in new_pairs]
    new_live_bodies = [b for b, _ in new_pairs]

    # Spatial matching Old <-> New (now using t_global-transformed old_recs bboxes!)
    groups, unmatched_old, unmatched_new = _match_old_to_new_bodies(old_recs, new_recs)

    # Pre-match Layer 2 COTS pairs & parse approved_cots_replacements before Layer 1 so upgraded local fasteners
    # can be spatially verified against linked COTS entries at the exact same pose!
    old_cots = [c for c in packet.get("cots_manifest", []) if c.get("is_visible", True)]
    vis_new_cots = [c for c in new_cots if c.get("is_visible", True)]
    cots_cands = []
    for i, oc in enumerate(old_cots):
        oc_mat = _matmul4(t_global, oc["transform2_cm"]) if has_t_global else oc["transform2_cm"]
        oc_id = (oc.get("data_file") or {}).get("data_file_id")
        for j, nc in enumerate(vis_new_cots):
            nc_id = (nc.get("data_file") or {}).get("data_file_id")
            same_id = bool(oc_id and nc_id and oc_id == nc_id)
            same_name = oc["component"].lower() == nc["component"].lower()
            if not (same_id or same_name):
                continue
            t_mm, r_deg = _matrix_delta(oc_mat, nc["transform2_cm"])
            urn_mismatch = bool(oc_id and nc_id and oc_id != nc_id)
            cots_cands.append((urn_mismatch, t_mm, r_deg, i, j))
    cots_cands.sort(key=lambda x: (x[0], x[1], x[2]))
    used_oc, used_nc = set(), set()
    cots_matched_pairs = []
    for urn_mismatch, t_mm, r_deg, i, j in cots_cands:
        if i in used_oc or j in used_nc:
            continue
        used_oc.add(i)
        used_nc.add(j)
        cots_matched_pairs.append((urn_mismatch, t_mm, r_deg, i, j))

    dropped_cots_set = {str(x).strip().lower() for x in (approved_dropped_cots or []) if str(x).strip()}
    repl_old_set = set()
    repl_new_set = set()
    if isinstance(approved_cots_replacements, dict):
        for k, v in approved_cots_replacements.items():
            if str(k).strip():
                repl_old_set.add(str(k).strip().lower())
            if str(v).strip():
                repl_new_set.add(str(v).strip().lower())
    elif approved_cots_replacements:
        for item in approved_cots_replacements:
            if isinstance(item, dict):
                for fk in ("old", "old_component", "old_occurrence", "from"):
                    if item.get(fk):
                        repl_old_set.add(str(item[fk]).strip().lower())
                for tk in ("new", "new_component", "new_occurrence", "to"):
                    if item.get(tk):
                        repl_new_set.add(str(item[tk]).strip().lower())
            elif isinstance(item, (list, tuple)) and len(item) >= 2:
                repl_old_set.add(str(item[0]).strip().lower())
                repl_new_set.add(str(item[1]).strip().lower())
            elif str(item).strip():
                tok = str(item).strip().lower()
                repl_old_set.add(tok)
                repl_new_set.add(tok)

    def _cots_matches(entry: dict, name_set: set) -> bool:
        if not name_set:
            return False
        for key in ("component", "occurrence"):
            val = str(entry.get(key) or "").strip().lower()
            if val and val in name_set:
                return True
        df_id = str((entry.get("data_file") or {}).get("data_file_id") or "").strip().lower()
        return bool(df_id and df_id in name_set)

    def _custom_matches_repl(entry: dict, name_set: set) -> bool:
        if not name_set:
            return False
        for key in ("key", "component", "body_name", "part_id", "full_path"):
            val = str(entry.get(key) or "").strip().lower()
            if not val:
                continue
            if val in name_set:
                return True
            base = val.split(":", 1)[0].strip()
            if base and base in name_set:
                return True
        return False

    # Layer 1: Exact B-Rep Tier 0/1/2/3 Parity
    layer1_results = []
    all_defects = []
    layer1_failures = []
    upgraded_local_fasteners = []
    used_upgrade_nc = set()

    for u in unmatched_old:
        u_bb = u.get("bbox_mm")
        u_ctr = u.get("com_mm") or [0.5 * (u_bb[0] + u_bb[3]), 0.5 * (u_bb[1] + u_bb[4]), 0.5 * (u_bb[2] + u_bb[5])]
        if _custom_matches_repl(u, repl_old_set):
            best_match = None
            for j, nc in enumerate(vis_new_cots):
                if j in used_nc or j in used_upgrade_nc or not nc.get("is_linked"):
                    continue
                nc_bb = nc.get("bbox_mm")
                spatially_backed = False
                cdist = None
                if isinstance(nc_bb, (list, tuple)) and len(nc_bb) >= 6:
                    nc_ctr = [0.5 * (nc_bb[0] + nc_bb[3]), 0.5 * (nc_bb[1] + nc_bb[4]), 0.5 * (nc_bb[2] + nc_bb[5])]
                    cdist = math.sqrt(sum((nc_ctr[k] - u_ctr[k]) ** 2 for k in range(3)))
                    ov = bool(isinstance(u_bb, (list, tuple)) and len(u_bb) >= 6 and _bboxes_overlap(u_bb, nc_bb, pad=5.0))
                    spatially_backed = ov or (cdist <= 5.0)
                else:
                    tmat = nc.get("transform2_cm")
                    if isinstance(tmat, (list, tuple)) and len(tmat) == 16:
                        nc_ctr = [float(tmat[3]) * 10.0, float(tmat[7]) * 10.0, float(tmat[11]) * 10.0]
                        cdist = math.sqrt(sum((nc_ctr[k] - u_ctr[k]) ** 2 for k in range(3)))
                        spatially_backed = cdist <= 5.0
                if spatially_backed:
                    rank = (0 if _cots_matches(nc, repl_new_set) else 1, cdist if cdist is not None else 1e9)
                    if best_match is None or rank < best_match[0]:
                        best_match = (rank, j, nc, cdist)
            if best_match is not None:
                _, j_hit, nc_hit, cdist_hit = best_match
                used_upgrade_nc.add(j_hit)
                upgraded_local_fasteners.append({
                    "old_key": u["key"],
                    "old_component": u.get("component"),
                    "new_occurrence": nc_hit.get("occurrence"),
                    "new_component": nc_hit.get("component"),
                    "data_file_id": (nc_hit.get("data_file") or {}).get("data_file_id"),
                    "center_dist_mm": round(cdist_hit, 3) if cdist_hit is not None else None,
                })
                continue
        if not is_defect_waived(u_ctr, waived_regions):
            layer1_failures.append({"kind": "missing_body", "old_key": u["key"], "volume_mm3": u["volume_mm3"]})
    for u in unmatched_new:
        u_ctr = u.get("com_mm") or [0.5 * (u["bbox_mm"][0] + u["bbox_mm"][3]), 0.5 * (u["bbox_mm"][1] + u["bbox_mm"][4]), 0.5 * (u["bbox_mm"][2] + u["bbox_mm"][5])]
        if not is_defect_waived(u_ctr, waived_regions):
            layer1_failures.append({"kind": "extra_body", "new_key": u["key"], "volume_mm3": u["volume_mm3"]})

    # Per-group XOR cache keyed by (group_key, smt_mtime_ns, smt_size, t_global, waived_regions, tol, live vol/area/bbox/com)
    xor_cache_path = None
    xor_cache: Dict[str, Any] = {}
    xor_cache_dirty = False
    xor_cache_hits = 0
    xor_cache_misses = 0
    smt_mtime_ns = None
    smt_size = None
    if smt_path and os.path.isfile(smt_path):
        try:
            st_smt = os.stat(smt_path)
            smt_mtime_ns = int(st_smt.st_mtime_ns)
            smt_size = int(st_smt.st_size)
            xor_cache_path = os.path.join(os.path.dirname(os.path.abspath(smt_path)), ".parity_xor_cache.json")
        except Exception:
            xor_cache = {}
            xor_cache_path = None
        if xor_cache_path is not None and os.path.isfile(xor_cache_path):
            try:
                with open(xor_cache_path, "r", encoding="utf-8") as fh:
                    loaded_xc = json.load(fh)
                if isinstance(loaded_xc, dict) and loaded_xc.get("schema") == 1:
                    xor_cache = dict(loaded_xc.get("entries") or {})
                else:
                    xor_cache = {}
                    xor_cache_dirty = True
            except Exception:
                xor_cache = {}
                xor_cache_dirty = True

    for grp in groups:
        o_idxs = grp["old_indices"]
        n_idxs = grp["new_indices"]
        o_keys = [old_recs[i]["key"] for i in o_idxs]
        n_keys = [new_recs[j]["key"] for j in n_idxs]
        old_vol = sum(float(old_recs[i]["volume_mm3"]) for i in o_idxs)
        new_vol = sum(float(new_recs[j]["volume_mm3"]) for j in n_idxs)
        old_area = sum(float(old_recs[i]["area_mm2"]) for i in o_idxs)
        new_area = sum(float(new_recs[j]["area_mm2"]) for j in n_idxs)

        # Tier 0 deltas (old_recs[i]["com_mm"] already transformed by t_global if set!)
        vol_err_pct = (abs(new_vol - old_vol) / max(old_vol, 1e-6)) * 100.0
        area_err_pct = (abs(new_area - old_area) / max(old_area, 1e-6)) * 100.0
        com_err_mm = None
        rog_err_mm = None
        if len(o_idxs) == 1 and len(n_idxs) == 1:
            oc = old_recs[o_idxs[0]].get("com_mm")
            nc = new_recs[n_idxs[0]].get("com_mm")
            if oc and nc:
                com_err_mm = round(math.sqrt(sum((nc[k] - oc[k]) ** 2 for k in range(3))), 4)
            org = old_recs[o_idxs[0]].get("radius_of_gyration_mm")
            nrg = new_recs[n_idxs[0]].get("radius_of_gyration_mm")
            if org and nrg:
                rog_err_mm = round(max(abs(nrg[k] - org[k]) for k in range(3)), 4)

        # Tier 2: Shared Bidirectional ASM Boolean XOR + Dual-Metric t_eff + Hausdorff (per-group cached!)
        grp_cache_key = None
        grp_sig = None
        cmp_res = None
        if xor_cache_path is not None:
            grp_cache_key = json.dumps([sorted(o_keys), sorted(n_keys)], separators=(",", ":"))
            live_sigs = sorted(
                (
                    round(float(new_recs[j].get("volume_mm3") or 0.0), 4),
                    round(float(new_recs[j].get("area_mm2") or 0.0), 4),
                    [round(float(v), 3) for v in (new_recs[j].get("bbox_mm") or [])],
                    [round(float(v), 3) for v in (new_recs[j].get("com_mm") or [])],
                    [round(float(v), 4) for v in (new_recs[j].get("radius_of_gyration_mm") or [])],
                    int((new_recs[j].get("tier1") or {}).get("face_count") or new_recs[j].get("face_count") or 0),
                    int((new_recs[j].get("tier1") or {}).get("edge_count") or new_recs[j].get("edge_count") or 0),
                )
                for j in n_idxs
            )
            grp_sig = hashlib.sha256(
                json.dumps(
                    {
                        "smt_mtime_ns": smt_mtime_ns,
                        "smt_size": smt_size,
                        "t_global": [round(float(v), 6) for v in t_global] if has_t_global else None,
                        "hausdorff_tol_mm": round(float(hausdorff_tol_mm), 6),
                        "waived_regions": waived_regions or [],
                        "body_count": len(n_idxs),
                        "live": live_sigs,
                    },
                    sort_keys=True,
                    separators=(",", ":"),
                ).encode("utf-8")
            ).hexdigest()[:24]
            cached_entry = xor_cache.get(grp_cache_key)
            if isinstance(cached_entry, dict) and cached_entry.get("sig") == grp_sig and isinstance(cached_entry.get("result"), dict):
                cmp_res = dict(cached_entry["result"])
                cmp_res["xor_cache_hit"] = True
                xor_cache_hits += 1

        if cmp_res is None:
            xor_cache_misses += 1
            cmp_res = _compare_body_group_xor(
                tbm,
                [old_t_bodies[i] for i in o_idxs],
                [new_live_bodies[j] for j in n_idxs],
                old_vol,
                waived_regions=waived_regions,
                hausdorff_tol_mm=hausdorff_tol_mm,
            )
            cmp_res["xor_cache_hit"] = False
            if grp_cache_key is not None and grp_sig is not None:
                xor_cache[grp_cache_key] = {"sig": grp_sig, "result": {k: v for k, v in cmp_res.items() if k != "xor_cache_hit"}}
                xor_cache_dirty = True

        grp_defects = cmp_res["defects"]
        grp_reasons = cmp_res["reasons"]
        for d in grp_defects:
            d_out = dict(d)
            d_out["old_keys"] = o_keys
            d_out["new_keys"] = n_keys
            all_defects.append(d_out)

        status = cmp_res["status"]
        if status == "FAIL":
            layer1_failures.append({"old_keys": o_keys, "new_keys": n_keys, "reasons": grp_reasons})

        layer1_results.append({
            "old_keys": o_keys,
            "new_keys": n_keys,
            "status": status,
            "parity_method": cmp_res["parity_method"],
            "xor_cache_hit": bool(cmp_res.get("xor_cache_hit", False)),
            "old_vol_mm3": round(old_vol, 4),
            "new_vol_mm3": round(new_vol, 4),
            "vol_err_pct": round(vol_err_pct, 5),
            "area_err_pct": round(area_err_pct, 5),
            "com_err_mm": com_err_mm,
            "rog_err_mm": rog_err_mm,
            "missing_vol_mm3": cmp_res["missing_vol_mm3"],
            "extra_vol_mm3": cmp_res["extra_vol_mm3"],
            "sliver_noise_mm3": cmp_res["sliver_noise_mm3"],
            "hausdorff_mm": cmp_res["hausdorff_mm"],
            "unwaived_defects": cmp_res["unwaived_defects"],
            "waived_defects": cmp_res["waived_defects"],
            "shifted_pairs": cmp_res["shifted_pairs"],
            "reasons": grp_reasons,
        })

    if xor_cache_dirty and xor_cache_path is not None:
        try:
            tmp_xc = f"{xor_cache_path}.{os.getpid()}.tmp"
            with open(tmp_xc, "w", encoding="utf-8") as fh:
                json.dump({"schema": 1, "entries": xor_cache}, fh, separators=(",", ":"))
            os.replace(tmp_xc, xor_cache_path)
        except Exception:
            pass

    # Layer 2: COTS Linkage, URN & 4x4 Pose Parity (globally sorted assignment, t_global aware!)
    cots_issues = []
    for urn_mismatch, t_mm, r_deg, i, j in cots_matched_pairs:
        oc, nc = old_cots[i], vis_new_cots[j]
        if urn_mismatch and not (_cots_matches(oc, repl_old_set) or _cots_matches(nc, repl_new_set)):
            cots_issues.append({
                "kind": "cots_urn_mismatch",
                "component": oc["component"],
                "old_data_file_id": (oc.get("data_file") or {}).get("data_file_id"),
                "new_data_file_id": (nc.get("data_file") or {}).get("data_file_id"),
            })
        if t_mm > 0.01 or r_deg > 0.01:
            cots_issues.append({
                "kind": "cots_pose_drift",
                "component": oc["component"],
                "translation_err_mm": round(t_mm, 4),
                "rotation_err_deg": round(r_deg, 4),
            })
        if oc.get("is_linked") and not nc.get("is_linked"):
            cots_issues.append({"kind": "cots_link_lost", "component": oc["component"]})
    for i, oc in enumerate(old_cots):
        if i not in used_oc:
            if _cots_matches(oc, dropped_cots_set) or _cots_matches(oc, repl_old_set):
                continue
            cots_issues.append({"kind": "missing_cots", "component": oc["component"], "occurrence": oc["occurrence"]})
    for j, nc in enumerate(vis_new_cots):
        if j not in used_nc:
            if j in used_upgrade_nc or _cots_matches(nc, repl_new_set):
                continue
            cots_issues.append({"kind": "extra_cots", "component": nc["component"], "occurrence": nc["occurrence"]})

    # Layer 3: Conservation of Bodies (FAIL on any unapproved dropped orphan OR new hidden orphan!)
    approved_set = set(approved_dropped_orphans or [])
    unaccounted_orphans = [
        o["key"] for o in baseline_orphans
        if o["key"] not in approved_set and o["key"] not in retained_orphan_keys
    ]
    conservation_issues = []
    if unaccounted_orphans:
        conservation_issues.append({"kind": "unapproved_dropped_orphans", "keys": unaccounted_orphans})
    if new_orphans:
        conservation_issues.append({"kind": "new_hidden_orphans", "keys": [o["key"] for o in new_orphans]})

    # Layer 4: Materials & Thread Metadata Parity (case-insensitive, checked on both old & new names!)
    approved_mats = {str(x).lower() for x in (approved_material_changes or [])}
    material_issues = []
    for grp in groups:
        if len(grp["old_indices"]) == 1 and len(grp["new_indices"]) == 1:
            ro = old_recs[grp["old_indices"][0]]
            rn = new_recs[grp["new_indices"][0]]
            omat = str(ro.get("material") or "None").strip()
            nmat = str(rn.get("material") or "None").strip()
            if (
                omat.lower() != nmat.lower()
                and str(rn.get("component") or "").lower() not in approved_mats
                and str(ro.get("component") or "").lower() not in approved_mats
            ):
                material_issues.append({
                    "component": rn["component"],
                    "old_material": omat,
                    "new_material": nmat,
                })
    old_threads = packet.get("threads", [])
    new_threads = _extract_thread_metadata(clean_design)
    thread_issues = []
    used_nt = set()
    for ot in old_threads:
        ot_loc = _apply_matrix_pt_mm(ot["location_mm"], t_global) if (has_t_global and ot.get("location_mm")) else ot.get("location_mm")
        best_j = None
        best_d = float("inf")
        for j, nt in enumerate(new_threads):
            if j in used_nt:
                continue
            ok_t, d = _thread_specs_match(ot, nt, check_modeled=True, expected_loc=ot_loc)
            if ok_t and d < best_d:
                best_d = d
                best_j = j
        if best_j is None or best_d > 0.25:
            thread_issues.append({
                "kind": "missing_or_mismatched_thread",
                "name": ot.get("name"),
                "designation": ot.get("designation"),
                "location_mm": ot_loc,
                "nearest_match_mm": round(best_d, 3) if best_j is not None else None,
            })
        else:
            used_nt.add(best_j)
    for j, nt in enumerate(new_threads):
        if j not in used_nt:
            thread_issues.append({
                "kind": "extra_thread",
                "name": nt.get("name"),
                "designation": nt.get("designation"),
                "location_mm": nt.get("location_mm"),
            })

    # Layer 5: Cross-Part Neighbor Clearances (measure ONLY mapped (na, nb) pairs present in old_clrs!)
    old_clrs = packet.get("neighbor_clearances", [])
    old_to_new_key = {}
    for grp in groups:
        if len(grp["old_indices"]) == 1 and len(grp["new_indices"]) == 1:
            old_to_new_key[old_recs[grp["old_indices"][0]]["key"]] = new_recs[grp["new_indices"][0]]["key"]
    new_vis_by_key = {r["key"]: (b, r) for b, r in new_vis}
    new_clr_map = {}
    if old_clrs:
        app = adsk.core.Application.get()
        mm = app.measureManager
        measured_pairs = set()
        for e in old_clrs:
            na = old_to_new_key.get(e["a"])
            nb = old_to_new_key.get(e["b"])
            if not na or not nb or na == nb:
                continue
            pkey = tuple(sorted((na, nb)))
            if pkey in measured_pairs:
                continue
            measured_pairs.add(pkey)
            pair_a = new_vis_by_key.get(na)
            pair_b = new_vis_by_key.get(nb)
            if not pair_a or not pair_b:
                continue
            b_a, r_a = pair_a
            b_b, r_b = pair_b
            if not _bboxes_within_mm(r_a["bbox_mm"], r_b["bbox_mm"], pad_mm=5.0):
                continue
            try:
                res = mm.measureMinimumDistance(b_a, b_b)
                d_mm = round(float(res.value) * 10.0, 4)
                if d_mm <= 5.0:
                    new_clr_map[pkey] = d_mm
            except Exception:
                pass
    clearance_issues = []
    waived_clearances = []
    for e in old_clrs:
        na = old_to_new_key.get(e["a"])
        nb = old_to_new_key.get(e["b"])
        if not na or not nb:
            continue
        nd = new_clr_map.get(tuple(sorted((na, nb))))
        delta_fail = (nd is None) or (abs(nd - float(e["distance_mm"])) > 0.05)
        if delta_fail:
            c_pt = e.get("contact_mm")
            if c_pt and has_t_global:
                c_pt = _apply_matrix_pt_mm(c_pt, t_global)
            waiver = is_defect_waived(c_pt, waived_regions) if c_pt else None
            if waiver:
                waived_clearances.append({"pair": [na, nb], "old_mm": e["distance_mm"], "new_mm": nd if nd is not None else ">5.0", "waiver_reason": waiver})
            else:
                clearance_issues.append({"pair": [na, nb], "old_mm": e["distance_mm"], "new_mm": nd if nd is not None else ">5.0", "contact_mm": c_pt})

    # Layer 6: Spatial Coaxial Bolt/Insert Stack-Up Parity (hard gate!)
    old_stacks = packet.get("coaxial_stacks", [])
    new_stacks = _extract_coaxial_stacks(new_vis)
    coaxial_issues = []
    used_ns = set()
    for os_item in old_stacks:
        o_ax = _apply_matrix_vec(os_item["axis"], t_global) if has_t_global else os_item["axis"]
        o_pt_raw = os_item["members"][0]["center_mm"]
        o_pt = _apply_matrix_pt_mm(o_pt_raw, t_global) if has_t_global else o_pt_raw
        matched_j = None
        for j, ns_item in enumerate(new_stacks):
            if j in used_ns:
                continue
            n_ax = ns_item["axis"]
            if abs(o_ax[0] * n_ax[0] + o_ax[1] * n_ax[1] + o_ax[2] * n_ax[2]) < 0.999:
                continue
            n_pt = ns_item["members"][0]["center_mm"]
            vx, vy, vz = n_pt[0] - o_pt[0], n_pt[1] - o_pt[1], n_pt[2] - o_pt[2]
            proj = vx * o_ax[0] + vy * o_ax[1] + vz * o_ax[2]
            rx, ry, rz = vx - proj * o_ax[0], vy - proj * o_ax[1], vz - proj * o_ax[2]
            if math.sqrt(rx * rx + ry * ry + rz * rz) <= 0.10:
                matched_j = j
                break
        if matched_j is None:
            coaxial_issues.append({
                "kind": "missing_coaxial_stack",
                "axis": [round(v, 4) for v in o_ax],
                "anchor_mm": [round(v, 3) for v in o_pt],
                "member_count": len(os_item.get("members", [])),
            })
        else:
            used_ns.add(matched_j)

    # Layer 7: Kinematic Joint Topology Parity (axis-invariant origin + signed-axis limit comparison!)
    old_kin = [j for j in packet.get("kinematic_joints", []) if "Rigid" not in j.get("motion", "") and not j.get("is_suppressed")]
    new_kin = [j for j in _extract_kinematic_joints(clean_design) if "Rigid" not in j.get("motion", "") and not j.get("is_suppressed")]
    kinematic_issues = []
    used_nk = set()
    for ok_j in old_kin:
        o_orig = _apply_matrix_pt_mm(ok_j["origin_mm"], t_global) if (has_t_global and ok_j.get("origin_mm")) else ok_j.get("origin_mm")
        o_ax = _apply_matrix_vec(ok_j["axis"], t_global) if (has_t_global and ok_j.get("axis")) else ok_j.get("axis")
        axis_inv = any(k in str(ok_j.get("motion") or "") for k in ("Revolute", "Slider", "Cylindrical"))
        best_j = None
        best_d = float("inf")
        for j, nk_j in enumerate(new_kin):
            if j in used_nk or nk_j["motion"] != ok_j["motion"]:
                continue
            if o_orig and nk_j.get("origin_mm"):
                vx = nk_j["origin_mm"][0] - o_orig[0]
                vy = nk_j["origin_mm"][1] - o_orig[1]
                vz = nk_j["origin_mm"][2] - o_orig[2]
                if axis_inv and o_ax:
                    proj = vx * o_ax[0] + vy * o_ax[1] + vz * o_ax[2]
                    rx, ry, rz = vx - proj * o_ax[0], vy - proj * o_ax[1], vz - proj * o_ax[2]
                    d = math.sqrt(rx * rx + ry * ry + rz * rz)
                else:
                    d = math.sqrt(vx * vx + vy * vy + vz * vz)
            else:
                d = 0.0
            if d < best_d:
                best_d = d
                best_j = j
        if best_j is None:
            kinematic_issues.append({"kind": "missing_kinematic_joint", "name": ok_j.get("name"), "motion": ok_j.get("motion")})
            continue
        used_nk.add(best_j)
        kinematic_issues.extend(_compare_kinematic_joint_pair(ok_j, new_kin[best_j], t_global=t_global))
    for j, nk_j in enumerate(new_kin):
        if j not in used_nk:
            kinematic_issues.append({"kind": "extra_kinematic_joint", "name": nk_j.get("name"), "motion": nk_j.get("motion")})

    # Optional 30 ms Visual Diff Triptych (explicitly skipped if non-identity t_global changed world orientation/origin)
    triptych_report = None
    dirty_tiles = packet.get("dirty_tiles") or []
    if build_triptych_path:
        if has_t_global:
            triptych_report = {
                "triptych_path": None,
                "skipped_reason": "non_identity_t_global (locked orthographic Dirty PNGs are in pre-transform frame)",
                "views": [],
            }
        elif dirty_tiles and all(os.path.exists(p) for p in dirty_tiles):
            shared_bb = packet.get("shared_bbox_cm")
            up_ax = packet.get("meta", {}).get("up_axis", [0.0, 1.0, 0.0])
            views = packet.get("locked_views", ["iso", "front", "top", "iso_rear_bottom"])
            out_dir = os.path.dirname(os.path.abspath(build_triptych_path))
            os.makedirs(out_dir, exist_ok=True)
            clean_glyphs = {}
            clean_tiles = capture_locked_ortho_views(
                clean_design,
                os.path.join(out_dir, "clean_locked"),
                shared_bbox_cm=shared_bb,
                up_axis=up_ax,
                views=views,
                tile_size=tile_size,
                hide_ui_glyphs=hide_ui_glyphs,
                glyph_report=clean_glyphs if hide_ui_glyphs else None,
            )
            triptych_report = compose_parity_triptych(
                dirty_tiles,
                clean_tiles,
                out_path=build_triptych_path,
                xor_defects_mm=all_defects,
                shared_bbox_cm=shared_bb,
                up_axis=up_ax,
                views=views,
            )
            if isinstance(triptych_report, dict):
                triptych_report["clean_ui_glyphs"] = clean_glyphs
                if clean_glyphs and not clean_glyphs.get("glyph_free", True):
                    triptych_report["ui_glyphs_warning"] = (
                        "Clean document still had visible UI glyphs during locked capture "
                        "(call sdk.set_clean_viewport_state(design) before verify_cad_parity() "
                        "for glyph-free difference heatmaps)."
                    )

    dirty_glyphs = meta.get("dirty_ui_glyphs") or {}
    clean_glyphs_rep = (triptych_report or {}).get("clean_ui_glyphs") if isinstance(triptych_report, dict) else None
    caveats = []
    if has_t_global:
        caveats.append("non_identity_t_global: locked orthographic triptych skipped because Dirty PNGs are in pre-transform frame.")
    if dirty_glyphs and not dirty_glyphs.get("glyph_free", True):
        caveats.append("dirty_baseline_had_visible_ui_glyphs: red heatmap clusters on Dirty glyph icons are expected visual noise; rely on Layer-1 ASM XOR for geometry truth.")
    if clean_glyphs_rep and not clean_glyphs_rep.get("glyph_free", True):
        caveats.append("clean_document_had_visible_ui_glyphs: call sdk.set_clean_viewport_state(design) before capturing.")
    visual_diff_caveat = " | ".join(caveats) if caveats else None

    clean_fingerprint = compute_clean_fingerprint(clean_design, [r for _, r in (new_vis + new_ref)])

    hard_fails = (
        len(layer1_failures)
        + len(cots_issues)
        + len(conservation_issues)
        + len(material_issues)
        + len(thread_issues)
        + len(clearance_issues)
        + len(coaxial_issues)
        + len(kinematic_issues)
    )
    verdict = "PASS" if hard_fails == 0 else "FAIL"

    layers = {
        "1_brep_xor_hausdorff": {
            "status": "PASS" if not layer1_failures else "FAIL",
            "matched_groups": len(groups),
            "xor_cache_hits": xor_cache_hits,
            "xor_cache_misses": xor_cache_misses,
            "failures": layer1_failures,
            "groups": layer1_results,
            "defects": [d for d in all_defects if d["severity"] == "FAIL"][:30],
        },
        "2_cots_linkage_pose": {"status": "PASS" if not cots_issues else "FAIL", "issues": cots_issues},
        "3_body_conservation": {
            "status": "PASS" if not conservation_issues else "FAIL",
            "issues": conservation_issues,
            "retained_orphans_as_ref": sorted(retained_orphan_keys),
            "unapproved_baseline_orphans_dropped": unaccounted_orphans,
        },
        "4_materials_and_threads": {
            "status": "PASS" if (not thread_issues and not material_issues) else "FAIL",
            "thread_issues": thread_issues,
            "material_deltas": material_issues,
        },
        "5_neighbor_clearances": {"status": "PASS" if not clearance_issues else "FAIL", "issues": clearance_issues, "waived": waived_clearances},
        "6_coaxial_stacks": {
            "status": "PASS" if not coaxial_issues else "FAIL",
            "old_count": len(old_stacks),
            "new_count": len(new_stacks),
            "issues": coaxial_issues,
        },
        "7_kinematic_joints": {"status": "PASS" if not kinematic_issues else "FAIL", "issues": kinematic_issues},
    }
    failed_layers = [name for name, info in layers.items() if info.get("status") != "PASS"]
    triptych_path_raw = (triptych_report or {}).get("triptych_path")
    triptych_path = triptych_path_raw if (triptych_path_raw and os.path.exists(str(triptych_path_raw))) else None

    return {
        "verdict": verdict,
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "baseline_doc": meta.get("document_name"),
        "clean_doc": clean_doc.name,
        "clean_fingerprint": clean_fingerprint,
        "failed_layers": failed_layers,
        "upgraded_local_fasteners": upgraded_local_fasteners,
        "triptych_path": triptych_path,
        "visual_diff": triptych_report,
        "visual_diff_caveat": visual_diff_caveat,
        "layers": layers,
        "triptych": triptych_report,
    }


def _match_part_selector(rec: dict, selector: str) -> bool:
    target = str(selector or "").strip().lower()
    if not target:
        return False
    comp = str(rec.get("component") or "").strip().lower()
    key = str(rec.get("key") or "").strip().lower()
    bname = str(rec.get("body_name") or "").strip().lower()
    return target in (comp, key, bname) or comp.startswith(target + ":") or key.startswith(target + "::")


def _normalize_str_or_seq(val) -> List[str]:
    if val is None:
        return []
    if isinstance(val, str):
        return [val]
    return [str(v) for v in val]


def _normalize_smt_indices(smt_indices) -> List[int]:
    """Normalize `smt_indices` (int or sequence of ints) into a deduplicated ordered list of non-negative ints."""
    if isinstance(smt_indices, int) and not isinstance(smt_indices, bool):
        idxs = [int(smt_indices)]
    elif isinstance(smt_indices, (list, tuple, set)):
        idxs = [int(v) for v in smt_indices]
    else:
        raise TypeError(f"smt_indices must be int or sequence of ints, got {type(smt_indices).__name__}")
    if not idxs:
        raise ValueError("smt_indices must contain at least one baseline SMT index.")
    if any(i < 0 for i in idxs):
        raise ValueError(f"smt_indices cannot contain negative values: {idxs}")
    seen = set()
    out = []
    for i in idxs:
        if i not in seen:
            seen.add(i)
            out.append(i)
    return out


def _sketch_is_constrained_or_exempt(sk) -> Tuple[bool, bool]:
    """Return `(is_ok, is_spline_or_text_exempt)` matching `audit_design.py` sketch constraint rules."""
    try:
        if bool(sk.isFullyConstrained):
            return True, False
    except Exception:
        pass
    try:
        has_exempt = (
            sk.sketchCurves.sketchFittedSplines.count > 0
            or sk.sketchTexts.count > 0
        )
    except Exception:
        has_exempt = False
    return has_exempt, has_exempt


def _collect_target_bodies_fast(clean_design, p_selectors: Sequence[str]):
    """Fast targeted custom-body collector computing physical properties only on bodies matching `p_selectors`."""
    root = clean_design.rootComponent
    matches = []
    seen_keys = set()

    def _try_body(b, comp_name: str, full_path: str, occ_vis: bool):
        if not b.isSolid:
            return
        bmat = getattr(getattr(b, "material", None), "name", None)
        is_ref = _is_ref_or_placeholder(b.name or "", comp_name or "", bmat)
        vis = occ_vis and bool(b.isVisible)
        if not vis and not is_ref:
            return
        probe_rec = {
            "component": comp_name,
            "full_path": full_path,
            "body_name": b.name,
            "key": f"{full_path}/{b.name}",
        }
        if not any(_match_part_selector(probe_rec, sel) for sel in p_selectors):
            return
        if probe_rec["key"] in seen_keys:
            return
        seen_keys.add(probe_rec["key"])
        rec = _extract_live_body_record(b, comp_name, full_path, vis, is_ref, include_tier1=False)
        matches.append((b, rec))

    for bi in range(root.bRepBodies.count):
        _try_body(root.bRepBodies.item(bi), root.name, "Root", True)

    for occ in _walk_custom_occs(root):
        comp = occ.component
        occ_vis = bool(occ.isVisible and occ.isLightBulbOn)
        for bi in range(occ.bRepBodies.count):
            _try_body(occ.bRepBodies.item(bi), comp.name, occ.fullPathName, occ_vis)

    return matches




def verify_part_parity(
    clean_design, part_names, packet_or_path, *, baseline_keys=None, smt_indices=None,
    waived_regions: Optional[Sequence[dict]] = None, t_global: Optional[Sequence[float]] = None,
    hausdorff_tol_mm: float = 0.05, allow_same_document: bool = False,
    require_fully_constrained_sketches: bool = True, check_material: bool = True, check_threads: bool = True,
    check_neighbors: bool = True, check_dfm: bool = True, check_coaxial: bool = True,
    check_hygiene: bool = True, check_global: bool = True,
    approved_material_changes: Optional[Sequence[str]] = None, render_overlay_on_fail: bool = True,
) -> dict:
    """Shift-left atomic per-part parity gate (XOR, sketches/features, material, threads, neighbors, DFM, coaxial)."""
    import audit_design as _ad

    t0 = time.perf_counter()
    packet = _load_packet(packet_or_path)
    meta = packet.get("meta", {})
    clean_doc = clean_design.parentDocument

    if not allow_same_document and clean_doc.creationId == meta.get("creation_id"):
        raise RuntimeError(
            "SELF_COMPARISON_REFUSED: Clean document has the exact same creationId as the Dirty baseline! "
            "Run verify_part_parity() against the rebuilt Clean document."
        )

    p_selectors = _normalize_str_or_seq(part_names)
    if not p_selectors:
        raise ValueError("part_names must be a non-empty string or sequence of strings.")

    new_matches = _collect_target_bodies_fast(clean_design, p_selectors)
    if not new_matches:
        return {
            "verdict": "FAIL", "xor_overlay_path": None, "elapsed_s": round(time.perf_counter() - t0, 3),
            "part_names": p_selectors, "reasons": [f"No live visible/REF custom body matching {p_selectors!r} found in '{clean_doc.name}'."],
        }

    # Resolve baseline body(ies) from smt_indices, baseline_keys, part_names, or spatial IoU fallback
    old_recs = [dict(r) for r in packet.get("custom_bodies", [])]
    if smt_indices is not None:
        want_s = set(_normalize_smt_indices(smt_indices))
        old_idxs = [i for i, r in enumerate(old_recs) if int(r.get("smt_index", i)) in want_s]
    elif baseline_keys is not None:
        b_sels = _normalize_str_or_seq(baseline_keys)
        old_idxs = [i for i, r in enumerate(old_recs) if any(_match_part_selector(r, bs) for bs in b_sels)]
    else:
        old_idxs = [i for i, r in enumerate(old_recs) if any(_match_part_selector(r, ps) for ps in p_selectors)]
        if not old_idxs:
            n_bb = [min(r["bbox_mm"][k] for _, r in new_matches) for k in range(3)] + [max(r["bbox_mm"][k] for _, r in new_matches) for k in range(3, 6)]
            scored = sorted(((_bbox_iou_mm(r["bbox_mm"], n_bb), i) for i, r in enumerate(old_recs)), reverse=True)
            if scored and scored[0][0] >= 0.05:
                old_idxs = [scored[0][1]]

    if not old_idxs:
        return {
            "verdict": "FAIL", "xor_overlay_path": None, "elapsed_s": round(time.perf_counter() - t0, 3),
            "part_names": p_selectors, "reasons": [f"No baseline body matching {baseline_keys or smt_indices or p_selectors!r} found in spec_packet."],
        }

    smt_path = packet.get("smt_path")
    if not smt_path or not os.path.exists(smt_path):
        raise RuntimeError(f"MISSING_BASELINE_SMT: smt_path={smt_path!r} is missing.")

    tbm = adsk.fusion.TemporaryBRepManager.get()
    bodies = _load_smt_bodies_cached(tbm, smt_path)
    has_t_global = (t_global is not None and len(t_global) == 16 and not _is_identity_matrix(t_global))
    t_mat = None
    if has_t_global:
        t_mat = adsk.core.Matrix3D.create()
        t_mat.setWithArray([float(v) for v in t_global])

    old_t_sel = []
    used_smt_idxs = []
    for idx in old_idxs:
        s_idx = int(old_recs[idx].get("smt_index", idx))
        if s_idx < 0 or s_idx >= len(bodies):
            raise RuntimeError(f"SMT_INDEX_OUT_OF_RANGE for '{old_recs[idx]['key']}': {s_idx} (loaded={len(bodies)})")
        tb = bodies[s_idx]
        if t_mat is not None:
            # ALWAYS copy cached transient body before transforming in place!
            tb = tbm.copy(tb)
            tbm.transform(tb, t_mat)
            old_recs[idx]["bbox_mm"] = _body_bbox_mm(tb)
            if old_recs[idx].get("com_mm"):
                old_recs[idx]["com_mm"] = [round(v, 4) for v in _apply_matrix_pt_mm(old_recs[idx]["com_mm"], t_global)]
        exp_v = float(old_recs[idx].get("smt_copy_volume_mm3", old_recs[idx].get("volume_mm3", 0.0)))
        got_v = float(tb.volume) * 1000.0
        if exp_v > 0.1 and abs(got_v - exp_v) / exp_v > 0.005:
            raise RuntimeError(
                f"SMT_INDEX_ORDER_CORRUPT at index {s_idx} ('{old_recs[idx]['key']}'): "
                f"expected {exp_v:.2f} mm^3, got {got_v:.2f} mm^3."
            )
        old_t_sel.append(tb)
        used_smt_idxs.append(s_idx)

    o_keys = [old_recs[i]["key"] for i in old_idxs]
    n_keys = [r["key"] for _, r in new_matches]
    old_vol = sum(float(old_recs[i]["volume_mm3"]) for i in old_idxs)
    new_vol = sum(float(r["volume_mm3"]) for _, r in new_matches)
    old_area = sum(float(old_recs[i]["area_mm2"]) for i in old_idxs)
    new_area = sum(float(r["area_mm2"]) for _, r in new_matches)
    vol_err_pct = (abs(new_vol - old_vol) / max(old_vol, 1e-6)) * 100.0
    area_err_pct = (abs(new_area - old_area) / max(old_area, 1e-6)) * 100.0
    com_err_mm = None
    if len(old_idxs) == 1 and len(new_matches) == 1:
        oc = old_recs[old_idxs[0]].get("com_mm")
        nc = new_matches[0][1].get("com_mm")
        if oc and nc:
            com_err_mm = round(math.sqrt(sum((nc[k] - oc[k]) ** 2 for k in range(3))), 4)

    # 1. Shared Tier 2 XOR + t_eff + Lazy Hausdorff engine
    cmp_res = _compare_body_group_xor(
        tbm,
        old_t_sel,
        [b for b, _ in new_matches],
        old_vol,
        waived_regions=waived_regions,
        hausdorff_tol_mm=hausdorff_tol_mm,
        keep_residual_bodies=bool(render_overlay_on_fail),
    )
    missing_tb = cmp_res.pop("_missing_body", None)
    extra_tb = cmp_res.pop("_extra_body", None)

    # Enrich failing XOR defects with nearest cached blueprint hole/level hint (zero extra Fusion calls!)
    failing_defects = [d for d in cmp_res["defects"] if d["severity"] == "FAIL"][:20]
    base_dir = _packet_base_dir(packet_or_path, smt_path) if smt_path else None
    part_entry = next((p for p in (packet.get("parts") or []) if any(si in (p.get("smt_indices") or ()) for si in used_smt_idxs)), None)
    part_dir, cached_bp_frame = (part_entry or {}).get("part_dir"), None
    if (failing_defects or missing_tb is not None or extra_tb is not None) and base_dir:
        smt_mtime_ns: Optional[int] = None
        smt_size: Optional[int] = None
        if smt_path and os.path.exists(smt_path):
            try:
                _st_smt = os.stat(smt_path)
                smt_mtime_ns = int(_st_smt.st_mtime_ns)
                smt_size = int(_st_smt.st_size)
            except OSError:
                pass
        doc_cid = str((packet.get("meta") or {}).get("creation_id") or "")
        cands = ([os.path.join(part_dir, "blueprint.json")] if part_dir else []) + [
            p for s_idx, o_idx in zip(used_smt_idxs, old_idxs)
            for p in (_part_blueprint_paths(base_dir, s_idx, old_recs[o_idx])[0],
                      os.path.join(base_dir, "part_blueprints", f"{int(s_idx):02d}_{_slugify_part_name(old_recs[o_idx].get('component') or old_recs[o_idx].get('key') or f'smt_{s_idx}')}.json"))
        ]
        for bp_file in dict.fromkeys(cands):
            if os.path.exists(bp_file):
                try:
                    with open(bp_file, "r", encoding="utf-8") as fh:
                        bp_cached = json.load(fh)
                    if not isinstance(bp_cached, dict):
                        continue
                    bp_fresh = (
                        (smt_mtime_ns is None or bp_cached.get("smt_mtime_ns") == smt_mtime_ns)
                        and (smt_size is None or bp_cached.get("smt_size") == smt_size)
                        and (not doc_cid or bp_cached.get("creation_id") == doc_cid)
                    )
                    if not bp_fresh:
                        continue
                    cached_bp_frame = bp_cached.get("frame")
                    if failing_defects:
                        failing_defects = _attribute_xor_defects(failing_defects, bp_cached)
                    break
                except Exception:
                    pass

    # 2. Local sketch (spline/text-aware) & feature hygiene
    unconstrained_sketches = []
    spline_or_text_exempt = []
    unhealthy_features = []
    seen_comps = set()
    target_comp_names = set()
    for b, rec in new_matches:
        target_comp_names.add(rec["component"])
        comp = getattr(b, "parentComponent", None)
        if comp is None or comp.id in seen_comps:
            continue
        seen_comps.add(comp.id)
        if require_fully_constrained_sketches:
            for si in range(comp.sketches.count):
                sk = comp.sketches.item(si)
                ok_sk, is_exempt = _sketch_is_constrained_or_exempt(sk)
                if not ok_sk:
                    unconstrained_sketches.append(f"{comp.name}::{sk.name}")
                elif is_exempt:
                    spline_or_text_exempt.append(f"{comp.name}::{sk.name}")
        healthy_states = {adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState}
        sup_state = getattr(adsk.fusion.FeatureHealthStates, "SuppressedFeatureHealthState", 3)
        healthy_states.add(sup_state)
        for fi in range(comp.features.count):
            ft = comp.features.item(fi)
            if ft.healthState not in healthy_states:
                unhealthy_features.append({"name": f"{comp.name}::{ft.name}", "msg": ft.errorOrWarningMessage})

    reasons = list(cmp_res["reasons"])
    warnings: List[str] = []
    if require_fully_constrained_sketches and unconstrained_sketches:
        reasons.append(f"{len(unconstrained_sketches)} unconstrained sketch(es): {unconstrained_sketches[:5]}")
    if unhealthy_features:
        reasons.append(f"{len(unhealthy_features)} unhealthy feature(s)")

    # 3. Material parity vs baseline (case-insensitive, honoring approved_material_changes on old & new names)
    material_mismatches = []
    if check_material:
        approved_mc = {str(x).lower() for x in (approved_material_changes or [])}
        old_comps_l = {str(old_recs[i].get("component") or "").lower() for i in old_idxs}
        old_mats = {str(old_recs[i].get("material") or "None").strip() for i in old_idxs}
        old_mats_l = {m.lower() for m in old_mats}
        if not (old_comps_l & approved_mc):
            for _, nrec in new_matches:
                cname = str(nrec.get("component") or "")
                nmat = str(nrec.get("material") or "None").strip()
                if cname.lower() in approved_mc:
                    continue
                if old_mats_l and nmat.lower() not in old_mats_l:
                    material_mismatches.append({
                        "component": cname,
                        "expected": sorted(old_mats),
                        "actual": nmat,
                    })
        if material_mismatches:
            reasons.append(f"Material mismatch on {len(material_mismatches)} body(ies): {material_mismatches[:3]}")

    # 4. Thread parity vs baseline packet["threads"] inside part bbox (unified with verify_cad_parity: check_modeled=True, tol_mm=0.25 + extra threads)
    missing_threads = []
    extra_threads = []
    if check_threads and packet.get("threads"):
        part_bb = [
            min(old_recs[i]["bbox_mm"][0] for i in old_idxs) - 1.5,
            min(old_recs[i]["bbox_mm"][1] for i in old_idxs) - 1.5,
            min(old_recs[i]["bbox_mm"][2] for i in old_idxs) - 1.5,
            max(old_recs[i]["bbox_mm"][3] for i in old_idxs) + 1.5,
            max(old_recs[i]["bbox_mm"][4] for i in old_idxs) + 1.5,
            max(old_recs[i]["bbox_mm"][5] for i in old_idxs) + 1.5,
        ]
        expected_threads = []
        for th in packet.get("threads", []):
            loc = th.get("location_mm")
            loc_clean = (
                _apply_matrix_pt_mm(loc, t_global)
                if (has_t_global and loc and len(loc) >= 3)
                else loc
            )
            tcomp = str(th.get("component") or "").lower()
            in_comp = any(tcomp == cn.lower() for cn in target_comp_names)
            in_bb = (
                loc_clean and len(loc_clean) >= 3
                and part_bb[0] <= float(loc_clean[0]) <= part_bb[3]
                and part_bb[1] <= float(loc_clean[1]) <= part_bb[4]
                and part_bb[2] <= float(loc_clean[2]) <= part_bb[5]
            )
            if in_comp or in_bb:
                expected_threads.append((th, loc_clean))
        live_threads = _extract_thread_metadata(
            clean_design, only_comp_ids=seen_comps or None
        )
        used_lt = set()
        for eth, eloc_clean in expected_threads:
            best_j = None
            best_d = float("inf")
            for j, lth in enumerate(live_threads):
                if j in used_lt:
                    continue
                ok_m, d_mm = _thread_specs_match(eth, lth, check_modeled=True, tol_mm=0.25, expected_loc=eloc_clean)
                if ok_m and d_mm < best_d:
                    best_d = d_mm
                    best_j = j
            if best_j is not None:
                used_lt.add(best_j)
            else:
                missing_threads.append({
                    "designation": eth.get("designation"),
                    "thread_class": eth.get("thread_class"),
                    "is_modeled": eth.get("is_modeled"),
                    "location_mm": eloc_clean,
                })
        for j, lth in enumerate(live_threads):
            if j not in used_lt:
                extra_threads.append({
                    "designation": lth.get("designation"),
                    "thread_class": lth.get("thread_class"),
                    "location_mm": lth.get("location_mm"),
                })
        if missing_threads:
            reasons.append(f"{len(missing_threads)} missing baseline thread(s) on part: {missing_threads[:4]}")
        if extra_threads:
            reasons.append(f"{len(extra_threads)} extra unreferenced thread(s) on part: {extra_threads[:4]}")

    # 5. Fast scoped neighbor interference check (< 30 ms) vs already-placed Clean parts & COTS
    neighbor_interferences = []
    if check_neighbors and check_global:
        try:
            inter = _ad.check_interferences(clean_design, focus_tops=target_comp_names)
            neighbor_interferences = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
            if neighbor_interferences:
                reasons.append(f"{len(neighbor_interferences)} local neighbor interference(s)/fastener crash(es)")
        except Exception as exc:
            warnings.append(f"check_neighbors failed: {exc}")

    # 6. Per-part DFM scan (FDM air-bridged cavities / steep overhangs + CNC tool-R)
    dfm_findings = []
    if check_dfm and check_global:
        try:
            import cad_sdk as _sdk
            brief = _sdk.load_brief(clean_design)
            if brief:
                dfm_findings = _ad._static_dfm_scan(
                    clean_design.rootComponent, brief, focus_part_names=target_comp_names
                )
                hard_dfm = [f for f in dfm_findings if f.get("severity") == "FAIL"]
                if hard_dfm:
                    reasons.append(f"{len(hard_dfm)} hard FDM/DFM failure(s): {[f.get('kind') for f in hard_dfm[:3]]}")
        except Exception as exc:
            warnings.append(f"check_dfm failed: {exc}")

    # 7. Local coaxial hole alignment check vs already-placed mating parts & fasteners (scoped!)
    coaxial_misalignments = []
    if check_coaxial and check_global:
        try:
            focus_bboxes_cm = [[float(v) / 10.0 for v in rec["bbox_mm"]] for _, rec in new_matches if rec.get("bbox_mm") and len(rec["bbox_mm"]) == 6]
            try:
                c_cyls, hw_cyls = _ad._collect_live_cylinders_for_coaxial(clean_design.rootComponent, focus_bboxes_cm=focus_bboxes_cm, focus_parts=target_comp_names)
            except TypeError:
                try:
                    c_cyls, hw_cyls = _ad._collect_live_cylinders_for_coaxial(clean_design.rootComponent, focus_bboxes_cm=focus_bboxes_cm)
                except TypeError:
                    c_cyls, hw_cyls = _ad._collect_live_cylinders_for_coaxial(clean_design.rootComponent)
            try:
                coax = _ad.build_coaxial_alignment_matrix(c_cyls, cots_cylinders=hw_cyls, focus_parts=target_comp_names)
            except TypeError:
                coax = _ad.build_coaxial_alignment_matrix(c_cyls, cots_cylinders=hw_cyls)
            for pair in coax.get("misaligned_pairs", []):
                if pair.get("part_a") in target_comp_names or pair.get("part_b") in target_comp_names:
                    coaxial_misalignments.append(pair)
            if coaxial_misalignments:
                reasons.append(f"{len(coaxial_misalignments)} local coaxial hole misalignment(s)")
        except Exception as exc:
            warnings.append(f"check_coaxial failed: {exc}")

    # 8. Timeline & modeling hygiene gate (global orphans/expanded groups + per-part consolidation/holes/planes/mirrors)
    timeline_hygiene = None
    if check_hygiene:
        try:
            hyg_full = _ad.audit_timeline_hygiene(
                clean_design,
                part_names=target_comp_names,
                packet=packet,
                check_global=check_global,
            )
            if hyg_full.get("verdict") != "PASS":
                reasons.extend(hyg_full.get("reasons", []))
                timeline_hygiene = hyg_full
            else:
                timeline_hygiene = {"verdict": "PASS"}
        except Exception as exc:
            reasons.append(f"TIMELINE_HYGIENE_ERROR: {exc}")
            timeline_hygiene = {"verdict": "FAIL", "error": str(exc)}

    verdict = "PASS" if not reasons else "FAIL"
    # Lazily compute Hausdorff when exact XOR failed on a tiny (<0.05%) volumetric residual so
    # COSMETIC_RESIDUAL_ONLY escalation can fire on xor_exact residuals (not just hausdorff_fallback!).
    eff_hausdorff_mm = cmp_res["hausdorff_mm"]
    if (
        verdict == "FAIL"
        and eff_hausdorff_mm is None
        and float(vol_err_pct) <= 0.05
        and (com_err_mm is None or float(com_err_mm) <= 0.05)
        and not unconstrained_sketches
        and not unhealthy_features
        and not material_mismatches
        and not missing_threads
        and not neighbor_interferences
        and not (isinstance(timeline_hygiene, dict) and timeline_hygiene.get("verdict") == "FAIL")
    ):
        try:
            pts_o_h: List[List[float]] = []
            for tb in old_t_sel:
                pts_o_h.extend(_extract_body_feature_points_mm(tb))
            pts_n_h: List[List[float]] = []
            for nb, _ in new_matches:
                pts_n_h.extend(_extract_body_feature_points_mm(nb))
            if pts_o_h and pts_n_h:
                raw_h_cos = bidirectional_point_hausdorff_mm(pts_o_h, pts_n_h)
                if raw_h_cos > hausdorff_tol_mm:
                    raw_h_cos, _, _ = _refine_hausdorff_against_bodies_mm(
                        raw_h_cos, pts_o_h, pts_n_h, old_t_sel, [nb for nb, _ in new_matches], hausdorff_tol_mm
                    )
                eff_hausdorff_mm = round(raw_h_cos, 4)
        except Exception:
            eff_hausdorff_mm = None

    convergence_hint = classify_convergence_hint(
        verdict=verdict,
        vol_err_pct=vol_err_pct,
        com_err_mm=com_err_mm,
        hausdorff_mm=eff_hausdorff_mm,
        unconstrained_sketches=unconstrained_sketches,
        unhealthy_features=unhealthy_features,
        material_mismatches=material_mismatches,
        missing_threads=missing_threads,
        neighbor_interferences=neighbor_interferences,
        timeline_hygiene=timeline_hygiene,
    )

    xor_overlay_path = None
    if verdict == "FAIL" and render_overlay_on_fail and (missing_tb is not None or extra_tb is not None):
        try:
            import _part_visuals as _pv
            ov_path = os.path.join(part_dir, "xor_overlay.jpg") if part_dir else os.path.join(
                base_dir or _packet_base_dir(packet_or_path, smt_path), f"xor_overlay_{_slugify_part_name(p_selectors[0])}.jpg"
            )
            xor_overlay_path = _pv.render_xor_overlay(
                clean_design, [b for b, _ in new_matches], missing_tb, extra_tb, ov_path,
                frame=cached_bp_frame, dirty_creation_id=meta.get("creation_id"), allow_same_document=allow_same_document,
            )
        except Exception as exc:
            warnings.append(f"render_xor_overlay skipped: {exc}")

    return {
        "verdict": verdict, "convergence_hint": convergence_hint, "xor_overlay_path": xor_overlay_path,
        "elapsed_s": round(time.perf_counter() - t0, 3), "part_names": p_selectors, "smt_indices": used_smt_idxs,
        "mapping_kind": f"{len(old_idxs)}:{len(new_matches)}", "old_keys": o_keys, "new_keys": n_keys,
        "parity_method": cmp_res["parity_method"], "old_vol_mm3": round(old_vol, 4), "new_vol_mm3": round(new_vol, 4),
        "vol_err_pct": round(vol_err_pct, 5), "area_err_pct": round(area_err_pct, 5), "com_err_mm": com_err_mm,
        "missing_vol_mm3": cmp_res["missing_vol_mm3"], "extra_vol_mm3": cmp_res["extra_vol_mm3"],
        "sliver_noise_mm3": cmp_res["sliver_noise_mm3"], "hausdorff_mm": eff_hausdorff_mm,
        "hausdorff_skipped_exact_xor": cmp_res.get("hausdorff_skipped_exact_xor", False) and eff_hausdorff_mm is None,
        "hausdorff_surface_refined": cmp_res.get("hausdorff_surface_refined", False),
        "unwaived_defects": cmp_res["unwaived_defects"], "waived_defects": cmp_res["waived_defects"],
        "unconstrained_sketches": unconstrained_sketches, "spline_or_text_exempt": spline_or_text_exempt,
        "unhealthy_features": unhealthy_features, "material_mismatches": material_mismatches,
        "missing_threads": missing_threads, "neighbor_interferences": neighbor_interferences[:10],
        "dfm_findings": dfm_findings[:10], "coaxial_misalignments": coaxial_misalignments[:10],
        "timeline_hygiene": timeline_hygiene, "reasons": reasons, "warnings": warnings,
        "defects": failing_defects, "problem_faces": cmp_res.get("problem_faces", []), "shifted_pairs": cmp_res["shifted_pairs"],
    }

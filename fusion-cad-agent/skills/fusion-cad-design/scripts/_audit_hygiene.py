"""Timeline & parametric hygiene checks (internal module for audit_design)."""

from __future__ import annotations

import json
import math
import re
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

from _geom_math import (
    _STRUCTURAL_EXCLUSION_RE,
    is_cots_occ as _is_cots_occ,
    is_standard_fastener_name,
)


def _ad_mod():
    return sys.modules["audit_design"]


ATTR_GROUP = "fusion_cad_design"
ATTR_BRIEF = "design_brief_v1"
_IDENT_RE = re.compile(r"\b[A-Za-z_][A-Za-z0-9_]*\b")
_FUSION_COMP_INSERT_NAME_RE = re.compile(r"^ [^ ].*:\d+$")
_OCC_INSERT_ETYPES = frozenset({"Occurrence", "OccurrenceInsert", "ComponentInsert", "Unknown", ""})


def _parse_baseline_scope(brief: Optional[dict]) -> Tuple[int, set]:
    """Extract `(baseline_tl_end, baseline_occurrences)` from an optional DesignBrief dict."""
    if not isinstance(brief, dict):
        return 0, set()
    try:
        tl_end = max(0, int(brief.get("baseline_tl_end") or 0))
    except Exception:
        tl_end = 0
    raw_occs = brief.get("baseline_occurrences") or ()
    occs = set()
    if isinstance(raw_occs, (list, tuple, set)):
        for item in raw_occs:
            s = str(item or "").strip()
            if s:
                occs.add(s)
    return tl_end, occs


def _matches_baseline_occ(name: str, baseline_occurrences: Optional[set]) -> bool:
    """Return True when `name` matches `baseline_occurrences` by exact name or base name before `:`."""
    if not baseline_occurrences or not name:
        return False
    s = str(name).strip()
    if not s:
        return False
    if s in baseline_occurrences:
        return True
    base = s.split(":", 1)[0]
    if base in baseline_occurrences:
        return True
    if ":" not in s:
        for b in baseline_occurrences:
            if str(b).strip().split(":", 1)[0] == s:
                return True
    return False


def _rec_is_baseline(rec: dict, baseline_occurrences: Optional[set]) -> bool:
    """Return True when a solid/keepout record belongs to an occurrence in `baseline_occurrences`."""
    if not baseline_occurrences or not isinstance(rec, dict):
        return False
    top = str(rec.get("top") or "")
    occ_name = str(rec.get("occ_name") or "")
    gk = str(rec.get("group_key") or "")
    path = str(rec.get("path") or "")
    candidates = [top, occ_name, gk]
    if "+" in top:
        candidates.append(top.split("+", 1)[0])
        candidates.append(top.rsplit("+", 1)[-1])
    if "+" in gk:
        candidates.append(gk.split("+", 1)[0])
    if "/" in path:
        occ_path = path.split("/", 1)[0]
        candidates.append(occ_path)
        if "+" in occ_path:
            candidates.append(occ_path.split("+", 1)[0])
            candidates.append(occ_path.rsplit("+", 1)[-1])
    for cand in candidates:
        if cand and _matches_baseline_occ(cand, baseline_occurrences):
            return True
    comp = str(rec.get("comp") or "")
    if comp and _matches_baseline_occ(comp, baseline_occurrences):
        return True
    return False


def _is_fusion_native_comp_insert_name(iname: str, etype: str = "") -> bool:
    """True for Fusion's auto-generated component-insert timeline label `' PartName:1'` on Occurrence-insert items."""
    if not isinstance(iname, str) or not _FUSION_COMP_INSERT_NAME_RE.match(iname):
        return False
    return str(etype or "") in _OCC_INSERT_ETYPES


def _safe_entity_token(ent) -> str:
    return _ad_mod()._safe_entity_token(ent)


def _has_comp_tag(comp, tag: str) -> bool:
    return _ad_mod()._has_comp_tag(comp, tag)


def _imported_group_names(*args, **kwargs):
    return _ad_mod()._imported_group_names(*args, **kwargs)



_NON_FASTENER_HOLE_PREFIXES = (
    "VENT_", "DRAIN_", "PORT_", "OPTIC_", "SENSOR_", "LIGHTENING_",
    "BOSS_", "BORE_", "BEARING_", "SHAFT_", "CABLE_", "SWITCH_", "BUTTON_", "GROMMET_",
)
_NON_FASTENER_NAME_TOKENS = (
    "BOSS", "BORE", "BEARING", "SHAFT", "CABLE", "SWITCH", "BUTTON",
    "GROMMET", "VENT", "DRAIN", "PORT", "OPTIC", "LENS", "SENSOR", "LIGHTENING", "POCKET", "RECESS",
)
_FASTENER_HOLE_NAME_TOKENS = (
    "HOLE", "CB", "COUNTERBORE", "CSK", "COUNTERSINK", "FASTEN", "SCREW", "BOLT",
    "HEATSET", "THREAD", "TAP", "SHCS", "FHCS", "BHCS", "M1", "M2", "M3", "M4", "M5", "M6",
)
_LIP_COMBINE_PREFIXES = ("LIP", "LIP_", "CB_LIP")
_AUX_BODY_PREFIXES = ("REF_", "KEEP_OUT_", "SRF_")


def _canonical_plane_sig_with_sign(normal_xyz, origin_cm) -> Tuple[Tuple[float, float, float], float, str, float]:
    """Canonicalize a 3D plane to `(unit_normal_3tuple, signed_offset_mm, label, flip_sign)`."""
    nx, ny, nz = float(normal_xyz[0]), float(normal_xyz[1]), float(normal_xyz[2])
    mag = math.sqrt(nx * nx + ny * ny + nz * nz)
    if mag < 1e-9:
        return ((0.0, 0.0, 1.0), 0.0, "n=(0,0,1)@0.00mm", 1.0)
    ux, uy, uz = nx / mag, ny / mag, nz / mag
    sign = 1.0
    for c in (ux, uy, uz):
        if abs(c) > 1e-4:
            if c < 0.0:
                ux, uy, uz = -ux, -uy, -uz
                sign = -1.0
            break
    ox, oy, oz = float(origin_cm[0]), float(origin_cm[1]), float(origin_cm[2])
    off_mm = (ox * ux + oy * uy + oz * uz) * 10.0
    n_key = (round(ux, 3), round(uy, 3), round(uz, 3))
    o_key = round(off_mm, 2)
    return n_key, o_key, f"n=({n_key[0]:.2f},{n_key[1]:.2f},{n_key[2]:.2f})@{o_key:.2f}mm", sign


def _canonical_plane_sig(normal_xyz, origin_cm) -> Tuple[Tuple[float, float, float], float, str]:
    """Canonicalize a 3D plane to `(unit_normal_3tuple, signed_offset_mm, label)`."""
    n_key, o_key, label, _ = _canonical_plane_sig_with_sign(normal_xyz, origin_cm)
    return n_key, o_key, label


def _sketch_plane_sig_with_sign(sk) -> Optional[Tuple[Tuple[float, float, float], float, str, float]]:
    """Extract canonical plane signature + normal flip sign from a Sketch without throwing on `referencePlane`."""
    try:
        xd = getattr(sk, "xDirection", None)
        yd = getattr(sk, "yDirection", None)
        org = getattr(sk, "origin", None)
        if xd is not None and yd is not None and org is not None:
            nx = xd.y * yd.z - xd.z * yd.y
            ny = xd.z * yd.x - xd.x * yd.z
            nz = xd.x * yd.y - xd.y * yd.x
            return _canonical_plane_sig_with_sign((nx, ny, nz), (org.x, org.y, org.z))
    except Exception:
        pass
    try:
        rp = getattr(sk, "referencePlane", None)
        geom = getattr(rp, "geometry", None) if rp is not None else None
        if geom is not None and hasattr(geom, "normal") and hasattr(geom, "origin"):
            n, o = geom.normal, geom.origin
            return _canonical_plane_sig_with_sign((n.x, n.y, n.z), (o.x, o.y, o.z))
    except Exception:
        pass
    ps = getattr(sk, "plane_sig", None)
    if isinstance(ps, tuple) and len(ps) == 3:
        return (ps[0], ps[1], ps[2], 1.0)
    return None


def _sketch_plane_sig(sk) -> Optional[Tuple[Tuple[float, float, float], float, str]]:
    """Extract canonical plane signature from a Sketch without calling throwing `referencePlane`."""
    res = _sketch_plane_sig_with_sign(sk)
    return (res[0], res[1], res[2]) if res is not None else None


def _iter_extrude_profiles(feat) -> list:
    """Return list of Profile objects attached to an ExtrudeFeature (handles Profile or ObjectCollection)."""
    try:
        prof = getattr(feat, "profile", None)
    except Exception:
        return []
    if prof is None:
        return []
    if hasattr(prof, "count") and hasattr(prof, "item"):
        out = []
        for i in range(prof.count):
            try:
                p = prof.item(i)
                if p is not None:
                    out.append(p)
            except Exception:
                pass
        return out
    return [prof]


def _extrude_extent_sig(feat) -> Tuple:
    """Extract a canonical `(op_int, start_mm, start_ent_tok, ext_type, ext1_sig, ext2_sig, taper_deg, part_bodies)` tuple."""
    try:
        op_raw = getattr(feat, "operation", -1)
    except (RuntimeError, AttributeError):
        op_raw = -1
    try:
        op_int = int(op_raw)
    except Exception:
        op_map = {"join": 0, "cut": 1, "intersect": 2, "new": 3, "newbody": 3, "newcomponent": 4}
        op_int = op_map.get(str(op_raw).lower(), -1)

    start_mm = 0.0
    start_ent_tok = ""
    try:
        sd = getattr(feat, "startExtent", None)
        if sd is not None:
            if hasattr(sd, "offset") and sd.offset is not None:
                start_mm = round(float(sd.offset.value) * 10.0, 2)
            sent = getattr(sd, "entity", None)
            if sent is not None:
                start_ent_tok = str(_safe_entity_token(sent) or id(sent))
    except Exception:
        pass

    ext_type = -1
    try:
        et_raw = getattr(feat, "extentType", -1)
        if et_raw is not None:
            ext_type = int(et_raw)
    except Exception:
        ext_type = -1

    def _side_sig(ed, fallback_mm=None):
        if ed is None:
            if fallback_mm is not None:
                return ("dist", round(float(fallback_mm), 2), 0, "")
            return ("none", 0.0, 0, "")
        try:
            et_name = getattr(ed, "objectType", "") or ""
        except Exception:
            et_name = ""
        dir_val = 0
        try:
            d_raw = getattr(ed, "direction", None)
            if d_raw is not None:
                dir_val = int(d_raw)
        except Exception:
            dir_val = 0
        try:
            dobj = getattr(ed, "distance", None)
        except (RuntimeError, AttributeError):
            dobj = None
        if et_name.endswith("DistanceExtentDefinition") or dobj is not None:
            try:
                d_mm = round(float(dobj.value) * 10.0, 2) if dobj is not None else (
                    round(float(fallback_mm), 2) if fallback_mm is not None else 0.0
                )
            except Exception:
                d_mm = round(float(fallback_mm), 2) if fallback_mm is not None else 0.0
            return ("dist", d_mm, dir_val, "")
        if et_name.endswith("ThroughAllExtentDefinition"):
            return ("through_all", 0.0, dir_val, "")
        if et_name.endswith("ToEntityExtentDefinition"):
            try:
                ent = getattr(ed, "entity", None)
            except (RuntimeError, AttributeError):
                ent = None
            tok = str(_safe_entity_token(ent) or (id(ent) if ent is not None else ""))
            return ("to_entity", 0.0, dir_val, tok)
        if fallback_mm is not None:
            return ("dist", round(float(fallback_mm), 2), dir_val, "")
        return ("unknown", 0.0, dir_val, "")

    ext1_sig = ("unknown", 0.0, 0, "")
    ext2_sig = ("none", 0.0, 0, "")
    taper_deg = 0.0
    try:
        fb = getattr(feat, "extent_mm", None)
    except Exception:
        fb = None
    try:
        ext1_sig = _side_sig(getattr(feat, "extentOne", None), fallback_mm=fb)
    except Exception:
        ext1_sig = ("unknown", 0.0, 0, "")
    try:
        has_two = ext_type == 1 or bool(getattr(feat, "hasTwoSides", False))
    except Exception:
        has_two = ext_type == 1
    try:
        e2 = getattr(feat, "extentTwo", None)
        if has_two or e2 is not None:
            ext2_sig = _side_sig(e2)
    except Exception:
        pass
    try:
        ta = getattr(feat, "taperAngleOne", None)
        if ta is not None and hasattr(ta, "value"):
            taper_deg = round(math.degrees(float(ta.value)), 2)
    except Exception:
        pass

    pb_tokens = ()
    try:
        pbs = getattr(feat, "participantBodies", None)
        if pbs is not None:
            toks = []
            for b in pbs:
                toks.append(str(_safe_entity_token(b) or getattr(b, "name", None) or id(b)))
            pb_tokens = tuple(sorted(toks))
    except Exception:
        pass

    return (op_int, start_mm, start_ent_tok, ext_type, ext1_sig, ext2_sig, taper_deg, pb_tokens)


def _extrude_fastener_circle_diameters_mm(feat) -> Optional[List[float]]:
    """If ALL profiles of a Cut ExtrudeFeature are pure single-loop circles in ISO fastener/CB bore range (1.4..11.5 mm), return sorted diameters."""
    fname = str(getattr(feat, "name", "") or "").upper()
    if any(fname.startswith(pfx) for pfx in _NON_FASTENER_HOLE_PREFIXES):
        return None
    has_non_fastener_tok = any(tok in fname for tok in _NON_FASTENER_NAME_TOKENS)
    has_fastener_tok = any(tok in fname for tok in _FASTENER_HOLE_NAME_TOKENS)
    profs = _iter_extrude_profiles(feat)
    if not profs:
        return None
    diams: List[float] = []
    circle_type = getattr(getattr(getattr(_ad_mod().adsk, "core", None), "Curve3DTypes", None), "Circle3DCurveType", 2)
    for prof in profs:
        loops = getattr(prof, "profileLoops", None)
        if loops is None or loops.count == 0:
            mock_d = getattr(prof, "circle_diameter_mm", None)
            if mock_d is not None and 1.4 <= float(mock_d) <= 11.5:
                diams.append(round(float(mock_d), 3))
                continue
            return None
        # Exclude annular profiles (O-ring grooves / retaining rings have >=2 loops: outer + inner).
        if loops.count != 1:
            return None
        lp = loops.item(0)
        if not getattr(lp, "isOuter", False):
            return None
        curves = getattr(lp, "profileCurves", None)
        if curves is None or curves.count != 1:
            return None
        geom = getattr(curves.item(0), "geometry", None)
        if geom is None:
            return None
        ctype = getattr(geom, "curveType", None)
        is_circ = (ctype == circle_type) or (getattr(geom, "objectType", "").endswith("Circle3D"))
        if not is_circ or not hasattr(geom, "radius"):
            return None
        d_mm = float(geom.radius) * 20.0
        if not (1.4 <= d_mm <= 11.5):
            return None
        diams.append(round(d_mm, 3))
    if not diams:
        return None
    # Larger single-circle cuts (>6.5 mm) named after bosses/bores/switches/etc. are functional bores, not M2-M5 fastener holes.
    if max(diams) > 6.5 and has_non_fastener_tok and not has_fastener_tok:
        return None
    return sorted(diams)


def _feature_faces_metrics(feat) -> Optional[Tuple[Tuple[float, float, float, float, float, float], int, float]]:
    """Single-pass union 3D bbox (mm), face count, and total face area (cm²) of a feature's live B-Rep faces."""
    faces = getattr(feat, "faces", None)
    if faces is None or getattr(faces, "count", 0) == 0:
        bb = getattr(feat, "bbox_mm", None)
        if isinstance(bb, (list, tuple)) and len(bb) == 6:
            fc = int(getattr(feat, "face_count", 0) or 0)
            fa = float(getattr(feat, "face_area_cm2", 0.0) or 0.0)
            return (tuple(float(v) for v in bb), fc, fa)
        return None
    xs0, ys0, zs0, xs1, ys1, zs1 = [], [], [], [], [], []
    fcount = 0
    area_cm2 = 0.0
    for i in range(faces.count):
        try:
            f = faces.item(i)
            bb = f.boundingBox
            xs0.append(bb.minPoint.x * 10.0)
            ys0.append(bb.minPoint.y * 10.0)
            zs0.append(bb.minPoint.z * 10.0)
            xs1.append(bb.maxPoint.x * 10.0)
            ys1.append(bb.maxPoint.y * 10.0)
            zs1.append(bb.maxPoint.z * 10.0)
            fcount += 1
            a = getattr(f, "area", None)
            if a is not None:
                area_cm2 += float(a)
        except Exception:
            pass
    if not xs0:
        return None
    return ((min(xs0), min(ys0), min(zs0), max(xs1), max(ys1), max(zs1)), fcount, area_cm2)


def _collect_custom_components_recursive(
    root,
    target_set: Optional[set] = None,
    *,
    baseline_occurrences: Optional[set] = None,
) -> list:
    """Walk all custom occurrences recursively (sub-assemblies included) plus Root when single-part or holding custom bodies."""
    inspected: list = []
    seen_ids = set()

    def _maybe_add(comp, occ_name: str = ""):
        if comp is None:
            return
        cname = str(getattr(comp, "name", "") or "")
        oname = str(occ_name or cname)
        if baseline_occurrences and (
            _matches_baseline_occ(oname, baseline_occurrences)
            or _matches_baseline_occ(cname, baseline_occurrences)
        ):
            return
        if target_set is not None and (
            cname not in target_set
            and oname not in target_set
            and oname.split(":")[0] not in target_set
        ):
            return
        cid = _safe_entity_token(comp) or id(comp)
        if cid in seen_ids:
            return
        seen_ids.add(cid)
        inspected.append(comp)

    def _walk(occs):
        if occs is None:
            return
        for oi in range(occs.count):
            occ = occs.item(oi)
            if _is_cots_occ(occ):
                continue
            oname = str(getattr(occ, "name", "") or "")
            if baseline_occurrences and _matches_baseline_occ(oname, baseline_occurrences):
                continue
            comp = getattr(occ, "component", None)
            if comp is not None and comp is not root:
                _maybe_add(comp, oname)
            kids = getattr(occ, "childOccurrences", None)
            if kids is not None and getattr(kids, "count", 0) > 0:
                _walk(kids)

    if root is not None:
        occs = getattr(root, "occurrences", None)
        if occs is not None and getattr(occs, "count", 0) > 0:
            _walk(occs)
        # Also include Root when single-part (no occurrences) OR Root itself owns custom solid bodies.
        root_has_bodies = False
        rb = getattr(root, "bRepBodies", None)
        if rb is not None and getattr(rb, "count", 0) > 0:
            for bi in range(rb.count):
                b = rb.item(bi)
                bname = str(getattr(b, "name", "") or "").upper()
                if getattr(b, "isSolid", False) and not bname.startswith(_AUX_BODY_PREFIXES):
                    root_has_bodies = True
                    break
        if (occs is None or getattr(occs, "count", 0) == 0) or root_has_bodies:
            _maybe_add(root, getattr(root, "name", "Root") or "Root")
    return inspected


def _count_budget_features(feats) -> int:
    """Count custom modeling features excluding HoleFeature & MirrorFeature so native holes/mirrors never penalize budget."""
    if feats is None:
        return 0
    total = int(getattr(feats, "count", 0) or 0)
    for exempt_attr in ("holeFeatures", "mirrorFeatures"):
        coll = getattr(feats, exempt_attr, None)
        if coll is not None:
            total -= int(getattr(coll, "count", 0) or 0)
    return max(0, total)


_PIN_UNPIN_RE = re.compile(r"^(Pin|Unpin)\d*$")
_BLUEPRINT_FACE_ID_RE = re.compile(r"(?:^|_)F\d+(?:_|$)")
_SUSPICIOUS_SHIM_RE = re.compile(
    r"(?:[+-]\s*\d+\.\d{3,}\b|\b\d+\.\d{3,}\s*(?:mm|cm|in|deg)?\s*[+-])",
    re.IGNORECASE,
)
_LATE_ASSEMBLY_GROUP_TOKENS = (
    "purchased hardware",
    "hardware & cots",
    "assembly fasteners",
    "assembly joints",
    "assembly rig",
)
_EARLY_INFRA_GROUP_TOKENS = (
    "master datums",
    "sub-assemblies",
    "subassemblies",
    "skeleton",
    "datums",
    "reference",
)


def _is_late_assembly_group(gname: str) -> bool:
    norm = re.sub(r"^grp_\d+_", "", str(gname or "").strip().lower()).replace("_", " ").strip()
    return any(tok == norm or tok in norm for tok in _LATE_ASSEMBLY_GROUP_TOKENS)


def _is_early_infra_group(gname: str) -> bool:
    norm = re.sub(r"^grp_\d+_", "", str(gname or "").strip().lower()).replace("_", " ").strip()
    return any(tok == norm or tok in norm for tok in _EARLY_INFRA_GROUP_TOKENS)


def _is_non_canonical_assembly_rig(gname: str) -> bool:
    norm = re.sub(r"^grp_\d+_", "", str(gname or "").strip().lower()).replace("_", " ").strip()
    return norm == "assembly rig"


def audit_parameter_bindings(
    design,
    custom_occs: Optional[Sequence[Any]] = None,
    *,
    baseline_occurrences: Optional[set] = None,
) -> dict:
    """Audit per-part `fx` user-parameter bindings, semantic role alignment, and >=3-decimal shim expressions."""
    ups = getattr(design, "userParameters", None)
    up_count = int(getattr(ups, "count", 0) or 0) if ups is not None else 0
    if up_count == 0:
        return {
            "fx_bound_by_component": {},
            "zero_fx_components": [],
            "semantic_param_mismatches": [],
            "suspicious_param_shims": [],
        }

    user_param_names = set()
    for i in range(up_count):
        p = ups.item(i)
        pname = str(getattr(p, "name", "") or "").strip()
        if pname:
            user_param_names.add(pname)

    comps: List[Any] = []
    seen_cids = set()
    if custom_occs is not None:
        for occ in custom_occs:
            oname = str(getattr(occ, "name", "") or "")
            comp = getattr(occ, "component", None) if hasattr(occ, "component") else occ
            if comp is None:
                continue
            if baseline_occurrences and (
                _matches_baseline_occ(oname, baseline_occurrences)
                or _matches_baseline_occ(str(getattr(comp, "name", "") or ""), baseline_occurrences)
            ):
                continue
            cid = _safe_entity_token(comp) or id(comp)
            if cid in seen_cids:
                continue
            seen_cids.add(cid)
            comps.append(comp)
    else:
        root = getattr(design, "rootComponent", None)
        for comp in _collect_custom_components_recursive(root, baseline_occurrences=baseline_occurrences):
            cid = _safe_entity_token(comp) or id(comp)
            if cid in seen_cids:
                continue
            seen_cids.add(cid)
            # Skip pure empty organizational containers (0 bodies, 0 modelParameters, no features)
            bodies = getattr(comp, "bRepBodies", None)
            b_cnt = int(getattr(bodies, "count", 0) or 0) if bodies is not None else 0
            mps = getattr(comp, "modelParameters", None)
            mp_cnt = int(getattr(mps, "count", 0) or 0) if mps is not None else 0
            feats = getattr(comp, "features", None)
            f_cnt = int(getattr(feats, "count", 0) or 0) if feats is not None else 0
            if b_cnt == 0 and mp_cnt == 0 and f_cnt == 0:
                continue
            comps.append(comp)

    fx_bound_by_component: Dict[str, int] = {}
    zero_fx_components: List[str] = []
    semantic_param_mismatches: List[dict] = []
    suspicious_param_shims: List[dict] = []

    for comp in comps:
        cname = str(getattr(comp, "name", "") or "")
        fx_count = 0
        mps = getattr(comp, "modelParameters", None)
        mp_count = int(getattr(mps, "count", 0) or 0) if mps is not None else 0
        for mi in range(mp_count):
            try:
                mp = mps.item(mi)
                expr = str(getattr(mp, "expression", "") or "")
            except Exception:
                continue
            idents = [tok for tok in _IDENT_RE.findall(expr) if tok in user_param_names]
            if not idents:
                continue
            fx_count += 1
            mp_name = str(getattr(mp, "name", "") or "")
            role = str(getattr(mp, "role", "") or "")
            role_low = role.lower()
            cb = getattr(mp, "createdBy", None)
            cb_type = str(getattr(cb, "objectType", "") or "").split("::")[-1] if cb is not None else ""
            cb_name = str(getattr(cb, "name", "") or "") if cb is not None else ""

            # Semantic role lint
            for ident in idents:
                ilow = ident.lower()
                mismatch_reason = None
                if "fillet" in ilow:
                    if cb_type in ("ExtrudeFeature", "HoleFeature") or (
                        role_low and "radius" not in role_low and "fillet" not in role_low
                    ):
                        mismatch_reason = (
                            f"Fillet parameter '{ident}' drives {cb_type or 'feature'} (role='{role}')."
                        )
                elif "chamfer" in ilow:
                    if (
                        cb_type == "HoleFeature"
                        or role_low in ("cbdepth", "holedepth", "counterboredepth", "countersinkdepth")
                        or "cbdepth" in role_low
                        or "holedepth" in role_low
                    ):
                        mismatch_reason = (
                            f"Chamfer parameter '{ident}' drives {cb_type or 'feature'} (role='{role}')."
                        )
                elif "wall_t" in ilow:
                    if (
                        cb_type in ("FilletFeature", "ChamferFeature")
                        or "fillet" in role_low
                        or "chamfer" in role_low
                    ):
                        mismatch_reason = (
                            f"Wall-thickness parameter '{ident}' drives {cb_type or 'feature'} (role='{role}')."
                        )
                if mismatch_reason:
                    semantic_param_mismatches.append({
                        "component": cname,
                        "parameter": mp_name,
                        "user_param": ident,
                        "expression": expr,
                        "role": role,
                        "created_by_type": cb_type,
                        "created_by_name": cb_name,
                        "reason": mismatch_reason,
                    })
                    break

            # >=3-decimal +/- shim lint
            if _SUSPICIOUS_SHIM_RE.search(expr):
                suspicious_param_shims.append({
                    "component": cname,
                    "parameter": mp_name,
                    "expression": expr,
                    "role": role,
                    "created_by_type": cb_type,
                    "created_by_name": cb_name,
                })

        fx_bound_by_component[cname] = fx_count
        if fx_count == 0:
            zero_fx_components.append(cname)

    return {
        "fx_bound_by_component": fx_bound_by_component,
        "zero_fx_components": zero_fx_components,
        "semantic_param_mismatches": semantic_param_mismatches,
        "suspicious_param_shims": suspicious_param_shims,
    }


def _find_unused_master_datums(design, master_datum_toks: Optional[set] = None, master_datum_names: Optional[set] = None) -> List[dict]:
    """Identify root ConstructionPlanes (especially in `Master Datums`) with 0 dependent sketches/features/planes."""
    root = getattr(design, "rootComponent", None)
    root_cps = getattr(root, "constructionPlanes", None) if root is not None else None
    if root_cps is None or int(getattr(root_cps, "count", 0) or 0) == 0:
        return []

    used_toks = set()
    used_ids = set()
    used_names = set()

    def _record_ref(obj):
        if obj is None:
            return
        used_ids.add(id(obj))
        t = _safe_entity_token(obj)
        if t:
            used_toks.add(t)
        n = str(getattr(obj, "name", "") or "")
        if n:
            used_names.add(n)

    # Gather all components to scan sketch referencePlanes, derived construction planes, and plane-referencing features
    comps: List[Any] = []
    all_comps = getattr(design, "allComponents", None)
    if all_comps is not None and int(getattr(all_comps, "count", 0) or 0) > 0:
        for ci in range(all_comps.count):
            comps.append(all_comps.item(ci))
    else:
        if root is not None:
            comps.append(root)
        comps.extend(_collect_custom_components_recursive(root))

    seen_cids = set()
    for comp in comps:
        if comp is None or id(comp) in seen_cids:
            continue
        seen_cids.add(id(comp))
        sks = getattr(comp, "sketches", None)
        if sks is not None:
            for si in range(int(getattr(sks, "count", 0) or 0)):
                try:
                    _record_ref(getattr(sks.item(si), "referencePlane", None))
                except Exception:
                    pass
        cps = getattr(comp, "constructionPlanes", None)
        if cps is not None:
            for pi in range(int(getattr(cps, "count", 0) or 0)):
                try:
                    cp2 = cps.item(pi)
                    defn = getattr(cp2, "definition", None)
                    if defn is not None:
                        for attr in ("planarEntity", "planeOne", "planeTwo", "entity"):
                            _record_ref(getattr(defn, attr, None))
                except Exception:
                    pass
        feats = getattr(comp, "features", None)
        if feats is not None:
            for attr, ref_attrs in (
                ("mirrorFeatures", ("mirrorPlane",)),
                ("splitBodyFeatures", ("splittingTool",)),
                ("extrudeFeatures", ("startExtent", "extentOne", "extentTwo")),
            ):
                coll = getattr(feats, attr, None)
                if coll is None:
                    continue
                for fi in range(int(getattr(coll, "count", 0) or 0)):
                    try:
                        feat = coll.item(fi)
                        for ra in ref_attrs:
                            rv = getattr(feat, ra, None)
                            if rv is not None:
                                _record_ref(rv)
                                _record_ref(getattr(rv, "entity", None))
                    except Exception:
                        pass

    md_toks = master_datum_toks or set()
    md_names = master_datum_names or set()
    unused: List[dict] = []
    for pi in range(root_cps.count):
        cp = root_cps.item(pi)
        cp_name = str(getattr(cp, "name", f"Plane{pi}") or "")
        if cp_name in ("XY", "XZ", "YZ") or getattr(cp, "isOrigin", False):
            continue
        has_deps = False
        try:
            deps = getattr(cp, "dependentEntities", None)
            if deps is not None:
                if hasattr(deps, "count"):
                    has_deps = int(deps.count) > 0
                elif isinstance(deps, (list, tuple, set)):
                    has_deps = len(deps) > 0
        except Exception:
            has_deps = False
        if has_deps:
            continue
        tok = _safe_entity_token(cp)
        if (tok and tok in used_toks) or (id(cp) in used_ids) or (cp_name in used_names):
            continue
        in_md = bool((tok and tok in md_toks) or (cp_name in md_names))
        unused.append({
            "name": cp_name,
            "in_master_datums": in_md,
            "reason": f"Root ConstructionPlane '{cp_name}' has 0 dependent sketches, features, or planes.",
        })
    return unused


def _check_body_appearance_override(body, comp) -> Optional[dict]:
    """Flag a custom body whose body-level `.appearance` differs from its `.material.appearance`."""
    try:
        body_app = getattr(body, "appearance", None)
    except Exception:
        return None
    if body_app is None:
        return None
    try:
        mat = getattr(body, "material", None) or getattr(comp, "material", None)
        mat_app = getattr(mat, "appearance", None) if mat is not None else None
    except Exception:
        return None
    if mat_app is None:
        return None
    b_id = getattr(body_app, "id", None)
    m_id = getattr(mat_app, "id", None)
    b_name = str(getattr(body_app, "name", "") or "").strip()
    m_name = str(getattr(mat_app, "name", "") or "").strip()
    if b_id and m_id:
        differs = (b_id != m_id)
    elif b_name and m_name:
        differs = (b_name.lower() != m_name.lower())
    else:
        differs = (body_app is not mat_app)
    if not differs:
        return None
    return {
        "component": str(getattr(comp, "name", "") or ""),
        "body": str(getattr(body, "name", "") or ""),
        "body_appearance": b_name or str(b_id or ""),
        "material_appearance": m_name or str(m_id or ""),
        "material": str(getattr(mat, "name", "") or ""),
    }


TIMELINE_HYGIENE_LIST_KEYS = (
    "expanded_groups",
    "global_unhealthy",
    "ungrouped_items",
    "timeline_group_order_violations",
    "multiple_grounded_occurrences",
    "pin_unpin_transients",
    "untrimmed_timeline_names",
    "non_canonical_group_names",
    "coplanar_duplicate_cuts",
    "extruded_fastener_holes",
    "hand_modeled_fasteners",
    "duplicate_construction_planes",
    "high_plane_ratio_components",
    "mirror_duplicate_features",
    "aux_cutter_combines",
    "feature_budget_exceeded",
    "blueprint_face_id_names",
    "feature_name_type_mismatches",
    "body_appearance_overrides",
    "unused_master_datums",
)


def audit_timeline_hygiene(
    design,
    part_names: Optional[Sequence[str]] = None,
    *,
    packet: Optional[dict] = None,
    check_global: bool = True,
    timeline_cache: Optional[dict] = None,
    max_planes_per_part: int = 3,
    max_features_per_part: int = 60,
) -> dict:
    """Single source of truth for timeline & modeling economy invariants (fail-closed across all CAD skills)."""
    root = getattr(design, "rootComponent", None)
    tl = getattr(design, "timeline", None)

    target_set = None
    if part_names is not None:
        target_set = {part_names} if isinstance(part_names, str) else {str(p) for p in part_names}

    # Read optional DesignBrief up_axis, per-part waivers, and brownfield baseline scope
    # (preferring canonical senior_cad/design_brief).
    up_axis: Optional[str] = None
    brief_parts: Dict[str, Any] = {}
    baseline_tl_end: int = 0
    baseline_occurrences: set = set()
    try:
        attrs = getattr(design, "attributes", None)
        battr = None
        if attrs is not None:
            battr = attrs.itemByName("senior_cad", "design_brief") or attrs.itemByName(ATTR_GROUP, ATTR_BRIEF)
        if battr and getattr(battr, "value", None):
            bdata = json.loads(battr.value)
            if isinstance(bdata, dict):
                if bdata.get("up_axis"):
                    up_axis = str(bdata["up_axis"]).strip().upper()
                if isinstance(bdata.get("parts"), dict):
                    brief_parts = bdata["parts"]
                baseline_tl_end, baseline_occurrences = _parse_baseline_scope(bdata)
    except Exception:
        up_axis = None
        brief_parts = {}
        baseline_tl_end = 0
        baseline_occurrences = set()

    if timeline_cache is not None:
        if "baseline_tl_end" in timeline_cache and baseline_tl_end == 0:
            baseline_tl_end = max(0, int(timeline_cache.get("baseline_tl_end") or 0))
        if timeline_cache.get("baseline_occurrences") and not baseline_occurrences:
            baseline_occurrences = set(timeline_cache["baseline_occurrences"])

    inspected_comps = _collect_custom_components_recursive(
        root,
        target_set=target_set,
        baseline_occurrences=baseline_occurrences,
    )
    dirty_feat_budget = packet.get("part_feature_counts") or {} if isinstance(packet, dict) else {}

    expanded_groups: List[dict] = []
    global_unhealthy: List[dict] = []
    ungrouped_items: List[dict] = []
    coplanar_duplicate_cuts: List[dict] = []
    extruded_fastener_holes: List[dict] = []
    hand_modeled_fasteners: List[dict] = []
    duplicate_construction_planes: List[dict] = []
    high_plane_ratio_components: List[dict] = []
    mirror_duplicate_features: List[dict] = []
    aux_cutter_combines: List[dict] = []
    feature_budget_exceeded: List[dict] = []
    timeline_group_order_violations: List[dict] = []
    multiple_grounded_occurrences: List[str] = []
    pin_unpin_transients: List[dict] = []
    untrimmed_timeline_names: List[dict] = []
    non_canonical_group_names: List[dict] = []
    blueprint_face_id_names: List[dict] = []
    feature_name_type_mismatches: List[dict] = []
    body_appearance_overrides: List[dict] = []
    unused_master_datums: List[dict] = []

    tl_index_by_tok: Dict[str, int] = {}
    tl_leaf_count = 0
    custom_tl_items: List[Tuple[str, str, Optional[str], str, bool, Optional[str]]] = []
    group_first_leaf_idx: Dict[str, int] = {}
    group_last_leaf_idx: Dict[str, int] = {}
    master_datum_toks: set = set()
    master_datum_names: set = set()
    imported: Dict[str, int] = {}

    def _comps_need_divider_order() -> bool:
        for comp in inspected_comps:
            feats = getattr(comp, "features", None)
            if feats is None:
                continue
            for coll_attr in ("shellFeatures", "splitBodyFeatures", "combineFeatures"):
                coll = getattr(feats, coll_attr, None)
                if coll is not None and int(getattr(coll, "count", 0) or 0) > 0:
                    return True
        return False

    def _is_baseline_group(gname: str) -> bool:
        return (
            baseline_tl_end > 0
            and gname in group_last_leaf_idx
            and group_last_leaf_idx[gname] < baseline_tl_end
        )

    if timeline_cache is not None:
        imported = timeline_cache.get("imported") or {}
        tl_index_by_tok = dict(timeline_cache.get("tl_index_by_tok") or {})
        tl_leaf_count = int(timeline_cache.get("tl_leaf_count", 0) or 0)
        custom_tl_items = list(timeline_cache.get("custom_tl_items") or [])
        group_first_leaf_idx = dict(timeline_cache.get("group_first_leaf_idx") or {})
        group_last_leaf_idx = dict(timeline_cache.get("group_last_leaf_idx") or {})
        master_datum_toks = set(timeline_cache.get("master_datum_toks") or ())
        master_datum_names = set(timeline_cache.get("master_datum_names") or ())
        if check_global:
            if "expanded_groups" in timeline_cache:
                expanded_groups = list(timeline_cache["expanded_groups"])
            elif tl is not None:
                tgs = getattr(tl, "timelineGroups", None)
                if tgs is not None:
                    for gi in range(tgs.count):
                        grp = tgs.item(gi)
                        gname = str(getattr(grp, "name", "") or "")
                        if gname in imported or _is_baseline_group(gname):
                            continue
                        if getattr(grp, "isCollapsed", True) is False:
                            expanded_groups.append({"name": gname, "count": int(getattr(grp, "count", 0) or 0)})
            global_unhealthy = list(timeline_cache.get("global_unhealthy") or [])
            ungrouped_items = list(timeline_cache.get("ungrouped_items") or [])
            if tl_leaf_count < 6:
                ungrouped_items = []
    elif tl is not None and (check_global or _comps_need_divider_order()):
        imported = _imported_group_names(tl, design=design) if check_global else {}

        for loc, item, grp_name in _ad_mod()._iter_timeline(tl):
            tl_idx = tl_leaf_count  # 0-based leaf index matching int(loc)
            tl_leaf_count += 1
            if grp_name is not None:
                if grp_name not in group_first_leaf_idx:
                    group_first_leaf_idx[grp_name] = tl_leaf_count
                group_last_leaf_idx[grp_name] = tl_idx
            in_custom_scope = grp_name not in imported
            try:
                ent = item.entity
            except Exception:
                ent = None
            tok = _safe_entity_token(ent)
            if tok:
                tl_index_by_tok[tok] = tl_leaf_count
            if not check_global or not in_custom_scope:
                continue
            if baseline_tl_end > 0 and tl_idx < baseline_tl_end:
                continue
            etype = ent.objectType.split("::")[-1] if (ent is not None and hasattr(ent, "objectType")) else "Unknown"
            iname = str(getattr(item, "name", "") or "")
            pg_is_none = (grp_name is None and getattr(item, "parentGroup", None) is None)
            custom_tl_items.append((loc, iname, grp_name, etype, pg_is_none, tok))
            if grp_name and "master" in str(grp_name).lower() and "datum" in str(grp_name).lower():
                if tok:
                    master_datum_toks.add(tok)
                if iname.strip():
                    master_datum_names.add(iname.strip())
            hs = int(getattr(item, "healthState", 0) or 0)
            if hs not in (0, 3):
                global_unhealthy.append({
                    "loc": loc,
                    "group": grp_name,
                    "name": iname,
                    "type": etype,
                    "health": hs,
                    "message": getattr(item, "errorOrWarningMessage", ""),
                })
            if pg_is_none:
                ungrouped_items.append({"loc": loc, "name": iname, "type": etype})

        tgs = getattr(tl, "timelineGroups", None)
        if check_global and tgs is not None:
            for gi in range(tgs.count):
                grp = tgs.item(gi)
                gname = str(getattr(grp, "name", "") or "")
                if gname in imported or _is_baseline_group(gname):
                    continue
                if getattr(grp, "isCollapsed", True) is False:
                    expanded_groups.append({"name": gname, "count": int(getattr(grp, "count", 0) or 0)})

        if tl_leaf_count < 6:
            ungrouped_items = []

    seen_bp_ids = set()

    if check_global:
        # R8: Flag >1 visible grounded root occurrence (excluding pre-existing baseline_occurrences)
        root_occs = getattr(root, "occurrences", None) if root is not None else None
        if root_occs is not None:
            grounded_names = []
            for oi in range(root_occs.count):
                occ = root_occs.item(oi)
                if not getattr(occ, "isLightBulbOn", True) or not getattr(occ, "isVisible", True):
                    continue
                oname = str(getattr(occ, "name", f"Occ{oi}") or "")
                if baseline_occurrences and _matches_baseline_occ(oname, baseline_occurrences):
                    continue
                if bool(getattr(occ, "isGrounded", False)):
                    grounded_names.append(oname)
            if len(grounded_names) > 1:
                multiple_grounded_occurrences = grounded_names

        # R20 + R22: Timeline group order, non-canonical "Assembly Rig", untrimmed group names
        tgs = getattr(tl, "timelineGroups", None) if tl is not None else None
        if tgs is not None:
            ordered_groups: List[Tuple[int, int, str]] = []
            for gi in range(tgs.count):
                grp = tgs.item(gi)
                gname = str(getattr(grp, "name", "") or "")
                if gname in imported or _is_baseline_group(gname):
                    continue
                if gname != gname.strip():
                    untrimmed_timeline_names.append({"kind": "group", "name": gname})
                if _is_non_canonical_assembly_rig(gname):
                    non_canonical_group_names.append({
                        "name": gname,
                        "expected": "Assembly Joints",
                        "reason": f"Use canonical 'Assembly Joints' instead of '{gname}'.",
                    })
                pos = group_first_leaf_idx.get(gname, gi + 1)
                ordered_groups.append((pos, gi, gname))
            ordered_groups.sort(key=lambda t: (t[0], t[1]))
            first_late_group: Optional[str] = None
            for _pos, _gi, gname in ordered_groups:
                if _is_late_assembly_group(gname):
                    if first_late_group is None:
                        first_late_group = gname
                elif not _is_early_infra_group(gname) and first_late_group is not None:
                    timeline_group_order_violations.append({
                        "group": gname,
                        "appears_after": first_late_group,
                        "reason": f"Custom-part timeline group '{gname}' appears after '{first_late_group}'.",
                    })

        # R22 + R30: Pin/Unpin transients, untrimmed item names, blueprint face-ID timeline names
        grouped_pin_count = 0
        for loc, iname, grp_name, etype, pg_is_none, _tok in custom_tl_items:
            if iname != iname.strip() and not _is_fusion_native_comp_insert_name(iname, etype):
                untrimmed_timeline_names.append({"kind": "item", "loc": loc, "group": grp_name, "name": iname})
            trimmed = iname.strip()
            if _PIN_UNPIN_RE.match(trimmed):
                if trimmed.startswith("Unpin"):
                    pin_unpin_transients.append({
                        "loc": loc, "group": grp_name, "name": trimmed,
                        "reason": "Transient Unpin timeline item banned.",
                    })
                elif pg_is_none:
                    pin_unpin_transients.append({
                        "loc": loc, "group": grp_name, "name": trimmed,
                        "reason": "Orphan ungrouped Pin timeline item banned.",
                    })
                else:
                    grouped_pin_count += 1
                    if grouped_pin_count > 1:
                        pin_unpin_transients.append({
                            "loc": loc, "group": grp_name, "name": trimmed,
                            "reason": "Multiple Pin ground-state items (only 1 base ground pin allowed).",
                        })
            if _BLUEPRINT_FACE_ID_RE.search(trimmed):
                bp_key = ("tl", trimmed)
                if bp_key not in seen_bp_ids:
                    seen_bp_ids.add(bp_key)
                    blueprint_face_id_names.append({"loc": loc, "group": grp_name, "name": trimmed})

        # R26: Unused Master Datums (root construction planes with 0 dependents)
        unused_master_datums = _find_unused_master_datums(
            design,
            master_datum_toks=master_datum_toks,
            master_datum_names=master_datum_names,
        )

    # Mirror axes to inspect: horizontal symmetry axes (skip declared vertical up_axis when known).
    mirror_axes = [
        (ax_idx, ax_lbl)
        for ax_idx, ax_lbl in ((0, "X"), (1, "Y"), (2, "Z"))
        if (up_axis is None and ax_lbl in ("X", "Z")) or (up_axis is not None and ax_lbl != up_axis)
    ]

    for comp in inspected_comps:
        cname = str(getattr(comp, "name", "") or "")
        feats = getattr(comp, "features", None)

        divider_locs: List[int] = []
        if feats is not None:
            for coll_attr in ("shellFeatures", "splitBodyFeatures", "combineFeatures"):
                coll = getattr(feats, coll_attr, None)
                if coll is not None:
                    for i in range(coll.count):
                        tok = _safe_entity_token(coll.item(i))
                        if tok in tl_index_by_tok:
                            divider_locs.append(tl_index_by_tok[tok])

        cplanes = getattr(comp, "constructionPlanes", None)
        local_cp_tokens = set()
        local_cp_names = set()
        local_cp_sigs = set()
        n_cp = int(getattr(cplanes, "count", 0) or 0) if cplanes is not None else 0
        if cplanes is not None and n_cp > 0:
            plane_buckets: Dict[Tuple, List[str]] = {}
            for pi in range(n_cp):
                cp = cplanes.item(pi)
                tok = _safe_entity_token(cp)
                if tok:
                    local_cp_tokens.add(tok)
                cp_name = str(getattr(cp, "name", f"Plane{pi}"))
                local_cp_names.add(cp_name)
                try:
                    geom = getattr(cp, "geometry", None)
                    if geom is not None and hasattr(geom, "normal") and hasattr(geom, "origin"):
                        n, o = geom.normal, geom.origin
                        n_key, o_key, _ = _canonical_plane_sig((n.x, n.y, n.z), (o.x, o.y, o.z))
                        b_key = (n_key, round(o_key * 50.0) / 50.0)
                        plane_buckets.setdefault(b_key, []).append(cp_name)
                        if abs(o_key) >= 0.01:
                            local_cp_sigs.add(b_key)
                except Exception:
                    pass
            for (n_key, o_mm), pnames in plane_buckets.items():
                if len(pnames) >= 2:
                    duplicate_construction_planes.append({
                        "component": cname,
                        "planes": pnames[:6],
                        "normal": list(n_key),
                        "offset_mm": o_mm,
                    })

        sketches = getattr(comp, "sketches", None)
        n_sk = int(getattr(sketches, "count", 0) or 0) if sketches is not None else 0
        local_cp_sk_count = 0
        if sketches is not None and n_sk > 0 and (local_cp_tokens or local_cp_names or local_cp_sigs):
            for si in range(n_sk):
                sk = sketches.item(si)
                matched_local_cp = False
                try:
                    rp = getattr(sk, "referencePlane", None)
                    if rp is not None:
                        rtok = _safe_entity_token(rp)
                        rname = str(getattr(rp, "name", "") or "")
                        rcomp = getattr(rp, "component", None)
                        if (rtok and rtok in local_cp_tokens) or (
                            rname in local_cp_names and (rcomp is None or getattr(rcomp, "name", None) == cname)
                        ):
                            matched_local_cp = True
                except Exception:
                    pass
                if not matched_local_cp and local_cp_sigs:
                    ps = _sketch_plane_sig(sk)
                    if ps is not None:
                        b_key = (ps[0], round(ps[1] * 50.0) / 50.0)
                        if b_key in local_cp_sigs:
                            matched_local_cp = True
                if matched_local_cp:
                    local_cp_sk_count += 1
        # R30: Fixed hard cap on local construction planes per part (no longer inflated by loft_count)
        cp_limit = int(max_planes_per_part)
        if n_cp > cp_limit or (n_sk >= 4 and n_cp >= 3 and (local_cp_sk_count / max(n_sk, 1)) > 0.35):
            high_plane_ratio_components.append({
                "component": cname,
                "construction_planes": n_cp,
                "plane_limit": cp_limit,
                "local_cp_sketches": local_cp_sk_count,
                "sketches": n_sk,
                "ratio": round(local_cp_sk_count / max(n_sk, 1), 3),
            })

        mirrored_tokens = set()
        if feats is not None:
            mf = getattr(feats, "mirrorFeatures", None)
            if mf is not None:
                for mi in range(mf.count):
                    try:
                        ents = getattr(mf.item(mi), "inputEntities", None)
                        if ents is not None and hasattr(ents, "count"):
                            for ei in range(ents.count):
                                et = _safe_entity_token(ents.item(ei))
                                if et:
                                    mirrored_tokens.add(et)
                    except Exception:
                        pass

        exts = getattr(feats, "extrudeFeatures", None) if feats is not None else None
        if exts is not None and exts.count > 0:
            coplanar_groups: Dict[Tuple, List[dict]] = {}
            mirror_candidates: List[dict] = []
            for ei in range(exts.count):
                ef = exts.item(ei)
                try:
                    if getattr(ef, "isSuppressed", False):
                        continue
                except Exception:
                    continue
                fname = str(getattr(ef, "name", f"Extrude{ei + 1}") or "")
                # R30: Feature name vs type mismatch lint (ExtrudeFeature named Chamfer/Fillet without Emul/Cut)
                if re.search(r"(chamfer|fillet)", fname, re.IGNORECASE) and not re.search(r"(emul|cut)", fname, re.IGNORECASE):
                    feature_name_type_mismatches.append({
                        "component": cname,
                        "feature": fname,
                        "feature_type": "ExtrudeFeature",
                        "reason": (
                            f"ExtrudeFeature '{fname}' implies Chamfer/Fillet without 'Emul'/'Cut' exemption "
                            "— use native ChamferFeature/FilletFeature or clarify name."
                        ),
                    })
                esig = _extrude_extent_sig(ef)
                op_int = esig[0]
                start_mm = esig[1]
                profs = _iter_extrude_profiles(ef)
                sk = getattr(profs[0], "parentSketch", None) if profs else None
                sk_id = (_safe_entity_token(sk) or id(sk)) if sk is not None else f"nosk:{ei}"
                psig_s = _sketch_plane_sig_with_sign(sk) if sk is not None else None
                ftok = _safe_entity_token(ef)
                floc = tl_index_by_tok.get(ftok, ei) if ftok else ei

                if op_int == 1:
                    diams = _extrude_fastener_circle_diameters_mm(ef)
                    if diams:
                        extruded_fastener_holes.append({
                            "component": cname,
                            "feature": fname,
                            "diameters_mm": diams[:8],
                        })

                if op_int in (0, 1) and psig_s is not None:
                    n_key, o_key, _plabel, raw_sign = psig_s
                    o_eff = round(o_key + start_mm * raw_sign, 2)
                    plabel = f"n=({n_key[0]:.2f},{n_key[1]:.2f},{n_key[2]:.2f})@{o_eff:.2f}mm"
                    ckey = (op_int, n_key, o_eff, esig[2:])
                    coplanar_groups.setdefault(ckey, []).append({
                        "feature": fname,
                        "sk_id": sk_id,
                        "loc": floc,
                        "plane_label": plabel,
                        "op": "Cut" if op_int == 1 else "Join",
                    })

                if op_int in (0, 1) and (ftok is None or ftok not in mirrored_tokens):
                    fm = _feature_faces_metrics(ef)
                    if fm is not None:
                        bb, fcount, farea = fm
                        mirror_candidates.append({
                            "feature": fname,
                            "op": op_int,
                            "sk_id": sk_id,
                            "esig_shape": (esig[3], esig[4][0], esig[4][1], esig[5][0], esig[5][1], esig[6]),
                            "fcount": fcount,
                            "farea": farea,
                            "dims": (bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]),
                            "ctr": (0.5 * (bb[0] + bb[3]), 0.5 * (bb[1] + bb[4]), 0.5 * (bb[2] + bb[5])),
                        })

            for entries in coplanar_groups.values():
                if len({e["sk_id"] for e in entries}) < 2:
                    continue
                epochs: Dict[int, List[dict]] = {}
                for e in entries:
                    ep = sum(1 for dl in divider_locs if dl < e["loc"])
                    epochs.setdefault(ep, []).append(e)
                for ep_entries in epochs.values():
                    if len({e["sk_id"] for e in ep_entries}) >= 2:
                        coplanar_duplicate_cuts.append({
                            "component": cname,
                            "op": ep_entries[0]["op"],
                            "plane_key": ep_entries[0]["plane_label"],
                            "features": [e["feature"] for e in ep_entries[:8]],
                            "count": len(ep_entries),
                        })

            seen_mirror_pairs = set()
            for i in range(len(mirror_candidates)):
                a = mirror_candidates[i]
                for j in range(i + 1, len(mirror_candidates)):
                    b = mirror_candidates[j]
                    if a["op"] != b["op"] or a["sk_id"] == b["sk_id"]:
                        continue
                    if a["esig_shape"] != b["esig_shape"]:
                        continue
                    if a["fcount"] > 0 and b["fcount"] > 0 and a["fcount"] != b["fcount"]:
                        continue
                    if a["farea"] > 1e-4 and b["farea"] > 1e-4:
                        if abs(a["farea"] - b["farea"]) / max(a["farea"], b["farea"]) > 0.02:
                            continue
                    if any(abs(a["dims"][k] - b["dims"][k]) > 0.15 for k in range(3)):
                        continue
                    ca, cb = a["ctr"], b["ctr"]
                    matched_axis = None
                    for ax_idx, ax_lbl in mirror_axes:
                        others = [k for k in (0, 1, 2) if k != ax_idx]
                        if (
                            abs(ca[ax_idx]) >= 2.0
                            and abs(ca[ax_idx] + cb[ax_idx]) <= 0.15
                            and all(abs(ca[k] - cb[k]) <= 0.15 for k in others)
                        ):
                            matched_axis = ax_lbl
                            break
                    if matched_axis is not None:
                        pk = tuple(sorted((a["feature"], b["feature"])))
                        if pk not in seen_mirror_pairs:
                            seen_mirror_pairs.add(pk)
                            mirror_duplicate_features.append({
                                "component": cname,
                                "features": list(pk),
                                "axis": matched_axis,
                            })

        # R30: Scan component feature collections for raw blueprint face-ID names & fillet/chamfer type mismatches
        if feats is not None:
            for coll_attr, ftype_lbl in (
                ("extrudeFeatures", "ExtrudeFeature"),
                ("revolveFeatures", "RevolveFeature"),
                ("sweepFeatures", "SweepFeature"),
                ("loftFeatures", "LoftFeature"),
                ("filletFeatures", "FilletFeature"),
                ("chamferFeatures", "ChamferFeature"),
                ("holeFeatures", "HoleFeature"),
                ("shellFeatures", "ShellFeature"),
                ("combineFeatures", "CombineFeature"),
                ("splitBodyFeatures", "SplitBodyFeature"),
                ("mirrorFeatures", "MirrorFeature"),
            ):
                coll = getattr(feats, coll_attr, None)
                if coll is None or not hasattr(coll, "count") or not hasattr(coll, "item"):
                    continue
                for fi in range(int(getattr(coll, "count", 0) or 0)):
                    try:
                        fobj = coll.item(fi)
                        if getattr(fobj, "isSuppressed", False):
                            continue
                        fname = str(getattr(fobj, "name", "") or "").strip()
                    except Exception:
                        continue
                    if not fname:
                        continue
                    if _BLUEPRINT_FACE_ID_RE.search(fname):
                        bp_key = (cname, fname)
                        if bp_key not in seen_bp_ids and ("tl", fname) not in seen_bp_ids:
                            seen_bp_ids.add(bp_key)
                            blueprint_face_id_names.append({
                                "component": cname,
                                "feature_type": ftype_lbl,
                                "name": fname,
                            })
                    if ftype_lbl == "FilletFeature" and "chamfer" in fname.lower() and "fillet" not in fname.lower():
                        feature_name_type_mismatches.append({
                            "component": cname,
                            "feature": fname,
                            "feature_type": ftype_lbl,
                            "reason": f"FilletFeature '{fname}' is named Chamfer.",
                        })
                    elif ftype_lbl == "ChamferFeature" and "fillet" in fname.lower() and "chamfer" not in fname.lower():
                        feature_name_type_mismatches.append({
                            "component": cname,
                            "feature": fname,
                            "feature_type": ftype_lbl,
                            "reason": f"ChamferFeature '{fname}' is named Fillet.",
                        })

        bodies = getattr(comp, "bRepBodies", None)
        vis_solids = 0
        vis_solid_names: List[str] = []
        if bodies is not None:
            for bi in range(bodies.count):
                b = bodies.item(bi)
                raw_bname = str(getattr(b, "name", "") or "")
                bname = raw_bname.upper()
                if bname.startswith(_AUX_BODY_PREFIXES):
                    continue
                if getattr(b, "isSolid", False) and getattr(b, "isVisible", True):
                    vis_solids += 1
                    vis_solid_names.append(raw_bname)
                    # R23: Body-level appearance override check
                    app_ov = _check_body_appearance_override(b, comp)
                    if app_ov is not None:
                        body_appearance_overrides.append(app_ov)

        if vis_solids >= 1 and not _has_comp_tag(comp, "custom_fastener"):
            part_cfg = brief_parts.get(cname) or brief_parts.get(cname.split(":", 1)[0])
            raw_cf = part_cfg.get("custom_fastener") if isinstance(part_cfg, dict) else None
            brief_waived = isinstance(raw_cf, str) and bool(raw_cf.strip())
            if not brief_waived:
                cname_has_struct = bool(_STRUCTURAL_EXCLUSION_RE.search(cname))
                name_hit = is_standard_fastener_name(cname) or (
                    bool(vis_solid_names)
                    and all(is_standard_fastener_name(bn) for bn in vis_solid_names)
                    and not cname_has_struct
                )
                ext_threads: List[str] = []
                if not cname_has_struct and feats is not None:
                    tfs = getattr(feats, "threadFeatures", None)
                    if tfs is not None and hasattr(tfs, "count") and hasattr(tfs, "item"):
                        for ti in range(int(getattr(tfs, "count", 0) or 0)):
                            try:
                                tf = tfs.item(ti)
                                if getattr(tf, "isSuppressed", False):
                                    continue
                                ti_info = getattr(tf, "threadInfo", None)
                                is_int = (
                                    getattr(ti_info, "isInternal", None)
                                    if ti_info is not None
                                    else getattr(tf, "isInternal", None)
                                )
                                if is_int is not False:
                                    continue
                                raw_desig = str(
                                    (getattr(ti_info, "threadDesignation", None) if ti_info is not None else None)
                                    or (getattr(ti_info, "threadSize", None) if ti_info is not None else None)
                                    or getattr(tf, "designation", None)
                                    or ""
                                ).strip()
                                nom_d = None
                                m_d = re.match(r"^M(\d+(?:\.\d+)?)(?![0-9.])", raw_desig, re.IGNORECASE)
                                if m_d:
                                    nom_d = float(m_d.group(1))
                                elif ti_info is not None and "metric" in str(getattr(ti_info, "threadType", "") or "").lower():
                                    m_num = re.match(r"^(\d+(?:\.\d+)?)$", str(getattr(ti_info, "threadSize", "") or "").strip())
                                    if m_num:
                                        nom_d = float(m_num.group(1))
                                if nom_d is not None and nom_d <= 12.0:
                                    ext_threads.append(raw_desig or f"M{nom_d:g}")
                            except Exception:
                                continue
                if name_hit or ext_threads:
                    why = []
                    if name_hit:
                        why.append("matches standard catalog fastener naming")
                    if ext_threads:
                        why.append(f"owns external metric thread <= M12 ({ext_threads[:4]})")
                    hand_modeled_fasteners.append({
                        "component": cname,
                        "bodies": vis_solid_names[:6],
                        "external_threads": ext_threads[:4],
                        "reason": "; ".join(why),
                    })
        combines = getattr(feats, "combineFeatures", None) if feats is not None else None
        if (
            combines is not None
            and combines.count > 0
            and vis_solids == 1
            and not _has_comp_tag(comp, "allow_combine_boolean")
        ):
            for ci in range(combines.count):
                cf = combines.item(ci)
                if getattr(cf, "isSuppressed", False):
                    continue
                cop = getattr(cf, "operation", -1)
                try:
                    is_cutter_op = int(cop) in (1, 2)
                except Exception:
                    is_cutter_op = str(cop).lower() in ("cut", "intersect")
                cfname = str(getattr(cf, "name", "") or "")
                cf_up = cfname.upper()
                is_lip = any(cf_up.startswith(p) for p in _LIP_COMBINE_PREFIXES) or ("_LIP_" in cf_up)
                if is_cutter_op and not is_lip:
                    aux_cutter_combines.append({
                        "component": cname,
                        "feature": cfname,
                        "reason": "Cut/Intersect CombineFeature inside single-body component — use chamfer/draft/direct sketch profile instead of auxiliary cutter body.",
                    })

        if feats is not None:
            dirty_n = int(dirty_feat_budget[cname]) if cname in dirty_feat_budget else 0
            clean_n = _count_budget_features(feats)
            if dirty_n > 0:
                limit_n = max(12, int(dirty_n * 0.85)) if dirty_n > 25 else max(dirty_n, 8)
                if clean_n > limit_n:
                    feature_budget_exceeded.append({
                        "component": cname,
                        "clean_features": clean_n,
                        "dirty_features": dirty_n,
                        "limit": limit_n,
                    })
            else:
                # R30: Absolute fallback cap when Dirty had no parametric baseline (e.g. BaseFeatures)
                fallback_limit = int(max_features_per_part)
                if clean_n > fallback_limit:
                    feature_budget_exceeded.append({
                        "component": cname,
                        "clean_features": clean_n,
                        "dirty_features": None,
                        "limit": fallback_limit,
                        "reason": "absolute_fallback_cap",
                    })

    reasons: List[str] = []
    if expanded_groups:
        reasons.append(f"{len(expanded_groups)} expanded TimelineGroup(s): {[g['name'] for g in expanded_groups[:6]]}")
    if global_unhealthy:
        reasons.append(f"{len(global_unhealthy)} unhealthy timeline item(s): {[u['name'] for u in global_unhealthy[:5]]}")
    if ungrouped_items:
        reasons.append(f"{len(ungrouped_items)} ungrouped custom timeline item(s): {[u['name'] for u in ungrouped_items[:5]]}")
    if timeline_group_order_violations:
        reasons.append(f"{len(timeline_group_order_violations)} timeline group order violation(s): {[(v['group'], v['appears_after']) for v in timeline_group_order_violations[:4]]}")
    if multiple_grounded_occurrences:
        reasons.append(f"{len(multiple_grounded_occurrences)} grounded root occurrence(s) (max 1): {multiple_grounded_occurrences[:5]}")
    if pin_unpin_transients:
        reasons.append(f"{len(pin_unpin_transients)} Pin/Unpin transient timeline item(s): {[p['name'] for p in pin_unpin_transients[:5]]}")
    if untrimmed_timeline_names:
        reasons.append(f"{len(untrimmed_timeline_names)} untrimmed timeline/group name(s) with leading/trailing whitespace: {[u['name'] for u in untrimmed_timeline_names[:5]]}")
    if non_canonical_group_names:
        reasons.append(f"{len(non_canonical_group_names)} non-canonical timeline group name(s): {[g['name'] for g in non_canonical_group_names[:4]]}")
    if coplanar_duplicate_cuts:
        reasons.append(f"{len(coplanar_duplicate_cuts)} redundant coplanar sketch+extrude group(s): {[(c['component'], c['features'][:3]) for c in coplanar_duplicate_cuts[:4]]}")
    if extruded_fastener_holes:
        h_sample = [h["component"] + "/" + h["feature"] for h in extruded_fastener_holes[:5]]
        reasons.append(f"{len(extruded_fastener_holes)} extruded circular fastener/CB hole feature(s) (use HoleFeature): {h_sample}")
    if hand_modeled_fasteners:
        hm_sample = [h["component"] for h in hand_modeled_fasteners[:5]]
        reasons.append(f"{len(hand_modeled_fasteners)} hand-modeled standard fastener component(s) (use sdk.insert_standard_fastener()): {hm_sample}")
    if duplicate_construction_planes:
        reasons.append(f"{len(duplicate_construction_planes)} duplicate coplanar ConstructionPlane set(s): {[(d['component'], d['planes'][:3]) for d in duplicate_construction_planes[:4]]}")
    if high_plane_ratio_components:
        reasons.append(f"{len(high_plane_ratio_components)} component(s) with local ConstructionPlane spam: {[(h['component'], h['construction_planes'], h['plane_limit']) for h in high_plane_ratio_components[:4]]}")
    if mirror_duplicate_features:
        reasons.append(f"{len(mirror_duplicate_features)} asymmetric mirror-duplicate feature pair(s) (use MirrorFeature): {[(m['component'], m['features']) for m in mirror_duplicate_features[:4]]}")
    if aux_cutter_combines:
        a_sample = [a["component"] + "/" + a["feature"] for a in aux_cutter_combines[:4]]
        reasons.append(f"{len(aux_cutter_combines)} single-body auxiliary-cutter CombineFeature(s): {a_sample}")
    if feature_budget_exceeded:
        reasons.append(f"{len(feature_budget_exceeded)} component(s) exceed feature budget: {feature_budget_exceeded[:4]}")
    if blueprint_face_id_names:
        reasons.append(f"{len(blueprint_face_id_names)} feature/timeline name(s) contain raw blueprint face IDs: {[b['name'] for b in blueprint_face_id_names[:5]]}")
    if feature_name_type_mismatches:
        reasons.append(f"{len(feature_name_type_mismatches)} feature name vs type mismatch(es): {[(m['component'], m['feature']) for m in feature_name_type_mismatches[:4]]}")
    if body_appearance_overrides:
        reasons.append(f"{len(body_appearance_overrides)} body-level appearance override(s): {[(a['component'], a['body']) for a in body_appearance_overrides[:4]]}")

    return {
        "verdict": "PASS" if not reasons else "FAIL",
        "expanded_groups": expanded_groups,
        "global_unhealthy": global_unhealthy,
        "ungrouped_items": ungrouped_items,
        "timeline_group_order_violations": timeline_group_order_violations,
        "multiple_grounded_occurrences": multiple_grounded_occurrences,
        "pin_unpin_transients": pin_unpin_transients,
        "untrimmed_timeline_names": untrimmed_timeline_names,
        "non_canonical_group_names": non_canonical_group_names,
        "coplanar_duplicate_cuts": coplanar_duplicate_cuts,
        "extruded_fastener_holes": extruded_fastener_holes,
        "hand_modeled_fasteners": hand_modeled_fasteners,
        "duplicate_construction_planes": duplicate_construction_planes,
        "high_plane_ratio_components": high_plane_ratio_components,
        "mirror_duplicate_features": mirror_duplicate_features,
        "aux_cutter_combines": aux_cutter_combines,
        "feature_budget_exceeded": feature_budget_exceeded,
        "blueprint_face_id_names": blueprint_face_id_names,
        "feature_name_type_mismatches": feature_name_type_mismatches,
        "body_appearance_overrides": body_appearance_overrides,
        "unused_master_datums": unused_master_datums,
        "reasons": reasons,
    }

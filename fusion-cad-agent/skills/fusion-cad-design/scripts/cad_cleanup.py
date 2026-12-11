"""Universal, fast (<5 min) in-place native Autodesk Fusion cleanup engine.

Preserves 100% of the user's native Fusion timeline and B-Rep geometry (sheet metal,
lofts, sweeps, T-splines, surfaces, imported STEP/mesh solids, multi-level assemblies)
by operating on a `Save As` copy rather than re-authoring B-Reps from scratch.

Workflow:
  1. `inspect_for_cleanup(design)`     — read-only triage audit + lightweight before-fingerprint
  2. `clone_document_for_cleanup(app)` — Save As `<Name> Clean` (keeps original untouched)
  3. `apply_in_place_cleanup(design, plan)` — deterministic in-place hygiene passes
     (unhide fasteners, ground base + AsBuiltJoint floating occs, safe fx param promotion,
      calibrated material assignment, timeline grouping & collapse)
  4. `verify_cleanup_delta(design, before)` — fast Before vs. After delta & geometry invariance
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import time
from collections import defaultdict
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

try:
    import adsk.core
    import adsk.fusion
except Exception:  # pragma: no cover - unit-test host without Fusion runtime
    adsk = None  # type: ignore[assignment]

DEFAULT_OUT_DIR = "/tmp/cad_cleanup"
DEFAULT_BEFORE_PATH = os.path.join(DEFAULT_OUT_DIR, "audit_before.json")
DEFAULT_REPORT_PATH = os.path.join(DEFAULT_OUT_DIR, "cleanup_report.json")
DEFAULT_SHEET_PATH = os.path.join(DEFAULT_OUT_DIR, "clean_sheet.jpg")

_KEEPOUT_OR_REF_RE = re.compile(
    r"(?:keep[\s_-]?out|no[\s_-]?go|cut[\s_-]?away|envelope|^ref[\s_-]|mockup|clearance[\s_-]?zone|sweep[\s_-]?vol)",
    re.I,
)
_NUMERIC_LITERAL_RE = re.compile(r"^\s*([+-]?(?:\d+(?:\.\d+)?|\.\d+))\s*(mm|cm|in|deg)?\s*$", re.I)
_SAFE_PARAM_IDENT_RE = re.compile(r"[^a-zA-Z0-9_]+")
_DEFAULT_FEAT_NAME_RE = re.compile(
    r"^(Sketch|Extrude|Fillet|Chamfer|Hole|Revolve|Loft|Sweep|Mirror|Shell|Combine|SplitBody|OffsetPlane|Plane|Pattern|Thread)\s*\d+$",
    re.I,
)
_FEAT_PREFIX_MAP = {
    "sketch": "SK",
    "extrude": "EXT",
    "fillet": "FIL",
    "chamfer": "CHM",
    "hole": "HOL",
    "revolve": "REV",
    "loft": "LOFT",
    "sweep": "SWP",
    "mirror": "MIR",
    "shell": "SHL",
    "combine": "CMB",
    "splitbody": "SPL",
    "offsetplane": "PLN",
    "plane": "PLN",
    "pattern": "PAT",
    "thread": "THD",
}

# Default tolerances for fast geometry invariance on untouched bodies (NO ASM Boolean XOR!)
DEFAULT_VOL_TOL_PCT = 0.10     # 0.10% volume drift
DEFAULT_BBOX_TOL_MM = 0.05     # 0.05 mm bounding-box delta
DEFAULT_COM_TOL_MM = 0.05      # 0.05 mm center-of-mass delta


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _iter_coll(coll) -> Iterable[Any]:
    if coll is None:
        return ()
    if hasattr(coll, "count") and hasattr(coll, "item"):
        return (coll.item(i) for i in range(int(coll.count)))
    return iter(coll)


def _safe_str(obj: Any, attr: str, default: str = "") -> str:
    try:
        val = getattr(obj, attr, None)
        return str(val) if val is not None else default
    except Exception:
        return default


def _is_keepout_or_ref_name(name: str) -> bool:
    return bool(_KEEPOUT_OR_REF_RE.search(name or ""))


def _is_cots_or_fastener_occ(occ: Any, audit_mod: Any) -> bool:
    """Classify whether an occurrence is COTS / linked external / standard fastener."""
    try:
        if getattr(occ, "isReferencedComponent", False):
            return True
    except Exception:
        pass
    name = _safe_str(occ, "name")
    comp_name = _safe_str(getattr(occ, "component", None), "name")
    if hasattr(audit_mod, "_is_hardware_leaf"):
        try:
            if audit_mod._is_hardware_leaf(comp_name, name, name):
                return True
        except Exception:
            pass
    low = f"{name} {comp_name}".lower()
    for tok in (
        "mcmaster", "iso ", "din ", "ansi ", "shcs", "bhcs", "fhcs",
        "screw", "bolt", "nut", "washer", "insert", "standoff", "bearing",
        "pcb", "connector", "switch", "motor", "battery", "cell", "18650",
        "21700", "cots", "fastener",
    ):
        if tok in low:
            return True
    return False


def _body_metrics(body: Any) -> Optional[dict]:
    """Extract fast scalar physical metrics (volume, bbox, CoM) for a BRepBody."""
    try:
        bb = body.boundingBox
        min_p = bb.minPoint
        max_p = bb.maxPoint
        bbox_mm = [
            round(float(min_p.x) * 10.0, 4),
            round(float(min_p.y) * 10.0, 4),
            round(float(min_p.z) * 10.0, 4),
            round(float(max_p.x) * 10.0, 4),
            round(float(max_p.y) * 10.0, 4),
            round(float(max_p.z) * 10.0, 4),
        ]
    except Exception:
        bbox_mm = None

    vol_cm3 = None
    com_mm = None
    try:
        pp = body.physicalProperties
        if pp is not None:
            vol_cm3 = round(float(pp.volume), 6)
            com = getattr(pp, "centerOfMass", None)
            if com is not None:
                com_mm = [
                    round(float(com.x) * 10.0, 4),
                    round(float(com.y) * 10.0, 4),
                    round(float(com.z) * 10.0, 4),
                ]
    except Exception:
        pass
    if vol_cm3 is None:
        try:
            vol_cm3 = round(float(getattr(body, "volume", 0.0)), 6)
        except Exception:
            vol_cm3 = 0.0

    mat_name = ""
    try:
        m = getattr(body, "material", None)
        if m is not None:
            mat_name = str(getattr(m, "name", "") or "")
    except Exception:
        pass

    return {
        "name": _safe_str(body, "name"),
        "is_solid": bool(getattr(body, "isSolid", True)),
        "is_visible": bool(getattr(body, "isVisible", True)),
        "volume_cm3": vol_cm3,
        "bbox_mm": bbox_mm,
        "com_mm": com_mm,
        "material": mat_name,
    }


def _collect_body_fingerprint(design: Any) -> dict:
    """Walk root & all occurrences to build a fast (<1s) scalar body fingerprint."""
    root = design.rootComponent
    bodies: Dict[str, dict] = {}
    visible_count = 0
    hidden_count = 0
    total_vol_cm3 = 0.0

    # Root-level bodies (Rule-1 violations if any solid exists on root)
    root_name = _safe_str(root, "name") or "root"
    root_bodies = []
    for idx, b in enumerate(_iter_coll(getattr(root, "bRepBodies", None))):
        m = _body_metrics(b)
        if m is None:
            continue
        bname = m["name"] or f"Body{idx}"
        m["effective_visible"] = bool(m["is_visible"])
        m["occ_path"] = "root"
        m["component"] = root_name
        key = f"root::{bname}"
        bodies[key] = m
        root_bodies.append(bname)
        if m["is_visible"] and m["is_solid"]:
            visible_count += 1
            total_vol_cm3 += float(m["volume_cm3"] or 0.0)
        else:
            hidden_count += 1

    # Occurrence bodies
    all_occs = getattr(root, "allOccurrences", None)
    if all_occs is None:
        all_occs = getattr(root, "occurrences", None)
    for occ in _iter_coll(all_occs):
        occ_path = _safe_str(occ, "fullPathName") or _safe_str(occ, "name")
        occ_vis = bool(getattr(occ, "isLightBulbOn", True)) and bool(getattr(occ, "isVisible", True))
        comp = getattr(occ, "component", None)
        occ_bodies = getattr(occ, "bRepBodies", None) or (getattr(comp, "bRepBodies", None) if comp is not None else None)
        for idx, b in enumerate(_iter_coll(occ_bodies)):
            m = _body_metrics(b)
            if m is None:
                continue
            eff_vis = occ_vis and bool(m["is_visible"])
            m["effective_visible"] = eff_vis
            m["occ_path"] = occ_path
            m["component"] = _safe_str(comp, "name") if comp is not None else ""
            key = f"{occ_path}::{m['name'] or f'Body{idx}'}"
            if key in bodies:
                key = f"{key}#{idx}"
            bodies[key] = m
            if eff_vis and m["is_solid"]:
                visible_count += 1
                total_vol_cm3 += float(m["volume_cm3"] or 0.0)
            else:
                hidden_count += 1

    return {
        "body_count_total": len(bodies),
        "visible_solid_count": visible_count,
        "hidden_or_surface_count": hidden_count,
        "root_body_names": root_bodies,
        "total_visible_volume_cm3": round(total_vol_cm3, 6),
        "bodies": bodies,
    }


def _safe_getattr(obj: Any, attr: str, default: Any = None) -> Any:
    """Fusion SWIG-safe getattr that also catches RuntimeError on invalid/collapsed objects."""
    try:
        return getattr(obj, attr, default)
    except Exception:
        return default


def _normalize_up_axis(up_axis: Any) -> Tuple[float, float, float]:
    if isinstance(up_axis, str):
        _map = {
            "x": (1.0, 0.0, 0.0), "+x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0),
            "y": (0.0, 1.0, 0.0), "+y": (0.0, 1.0, 0.0), "-y": (0.0, -1.0, 0.0),
            "z": (0.0, 0.0, 1.0), "+z": (0.0, 0.0, 1.0), "-z": (0.0, 0.0, -1.0),
        }
        return _map.get(up_axis.strip().lower(), (0.0, 0.0, 1.0))
    if isinstance(up_axis, (tuple, list)) and len(up_axis) == 3:
        return (float(up_axis[0]), float(up_axis[1]), float(up_axis[2]))
    return (0.0, 0.0, 1.0)


def _is_parametric_design(design: Any) -> bool:
    """Return False for Fusion Direct-Modeling designs where `design.timeline` raises RuntimeError."""
    dtype = _safe_getattr(design, "designType", None)
    if dtype is None:
        return _safe_getattr(design, "timeline", None) is not None
    if adsk is not None:
        dt_enum = getattr(getattr(adsk, "fusion", None), "DesignTypes", None)
        if dt_enum is not None:
            param_dt = getattr(dt_enum, "ParametricDesignType", None)
            if param_dt is not None:
                return dtype == param_dt
    # Fallback for offline fakes: DirectDesignType == 0, ParametricDesignType == 1
    return dtype != 0


def _get_timeline_safe(design: Any) -> Any:
    if not _is_parametric_design(design):
        return None
    return _safe_getattr(design, "timeline", None)


def _is_warning_or_error_health(health: Any) -> bool:
    """Return True strictly for Fusion Warning/Error health states (NOT Suppressed/RolledBack/Unknown)."""
    if not isinstance(health, int):
        return False
    if adsk is not None:
        fhs = getattr(getattr(adsk, "fusion", None), "FeatureHealthStates", None)
        if fhs is not None:
            bad_vals = {
                int(getattr(fhs, "WarningFeatureHealthState", 1)),
                int(getattr(fhs, "ErrorFeatureHealthState", 2)),
            }
            return health in bad_vals
    return health in (1, 2)


def _iter_timeline_leaf_items(tl: Any) -> List[Tuple[Any, Any]]:
    """Delegate timeline leaf traversal to the canonical `_geom_math.iter_timeline_leaves`."""
    import _geom_math as _gm
    return list(_gm.iter_timeline_leaves(tl))


def _scan_timeline_state(design: Any) -> dict:
    """Summarize timeline items, ungrouped root items, groups, unhealthy features, and BaseFeatures."""
    is_param = _is_parametric_design(design)
    tl = _get_timeline_safe(design)
    if tl is None:
        return {
            "is_parametric": is_param,
            "total_items": 0,
            "ungrouped_root_items": 0,
            "group_count": 0,
            "group_names": [],
            "unhealthy_count": 0,
            "unhealthy_items": [],
            "base_feature_count": 0,
        }

    total = int(_safe_getattr(tl, "count", 0) or 0)
    ungrouped = 0
    groups: List[str] = []
    for i in range(total):
        try:
            it = tl.item(i)
        except Exception:
            continue
        if bool(_safe_getattr(it, "isGroup", False)):
            groups.append(_safe_str(it, "name") or f"Group_{i}")
            continue
        if _safe_getattr(it, "parentGroup", None) is None:
            ungrouped += 1

    # Traverse ALL leaves including inside collapsed TimelineGroups so health & BaseFeatures are never blind
    unhealthy: List[dict] = []
    base_features = 0
    for idx_pos, (leaf, _pgrp) in enumerate(_iter_timeline_leaf_items(tl)):
        health = _safe_getattr(leaf, "healthState", 0)
        if _is_warning_or_error_health(health):
            leaf_idx = _safe_getattr(leaf, "index", idx_pos)
            unhealthy.append({
                "index": int(leaf_idx) if isinstance(leaf_idx, int) else idx_pos,
                "name": _safe_str(leaf, "name") or f"Item_{idx_pos}",
                "health_state": health,
                "error": _safe_str(leaf, "errorOrWarningMessage"),
            })
        ent = _safe_getattr(leaf, "entity", None)
        if ent is not None and "BaseFeature" in _safe_str(ent, "objectType"):
            base_features += 1

    return {
        "is_parametric": True,
        "total_items": total,
        "ungrouped_root_items": ungrouped,
        "group_count": len(groups),
        "group_names": groups,
        "unhealthy_count": len(unhealthy),
        "unhealthy_items": unhealthy[:25],
        "base_feature_count": base_features,
    }


def _classify_param_role(param_name: str, created_by_name: str, unit: str) -> str:
    low = f"{param_name} {created_by_name}".lower()
    if "deg" in (unit or "").lower():
        return "angle"
    if "fillet" in low:
        return "fillet_r"
    if "chamfer" in low:
        return "chamfer"
    if "hole" in low or "diam" in low or "bore" in low:
        return "hole_d"
    if "shell" in low or "wall" in low or "thick" in low:
        return "wall_t"
    if "extrude" in low or "depth" in low or "height" in low:
        return "extrude"
    return "dim"


def _scan_parameter_promotion_candidates(design: Any, *, min_occurrences: int = 2) -> List[dict]:
    """Find repeated bare numeric native ModelParameters safe to promote to fx UserParameters."""
    all_params = getattr(design, "allParameters", None)
    if all_params is None:
        return []

    existing_user_names = set()
    for up in _iter_coll(getattr(design, "userParameters", None)):
        n = _safe_str(up, "name")
        if n:
            existing_user_names.add(n)

    buckets: Dict[Tuple[str, str, float], List[dict]] = defaultdict(list)
    for p in _iter_coll(all_params):
        # Skip UserParameters themselves — we only promote ModelParameters
        ptype = _safe_str(p, "objectType")
        if "UserParameter" in ptype or _safe_str(p, "name") in existing_user_names:
            continue
        expr = _safe_str(p, "expression").strip()
        m = _NUMERIC_LITERAL_RE.match(expr)
        if not m:
            continue
        try:
            raw_num = float(m.group(1))
        except ValueError:
            continue
        unit_raw = (m.group(2) or _safe_str(p, "unit") or "").strip().lower()
        if not unit_raw:
            # Skip unitless parameters (e.g. pattern counts) so they are never mislabeled as mm
            continue
        unit = unit_raw
        if abs(raw_num) < 1e-6:
            continue
        if unit == "cm":
            val_norm = round(raw_num * 10.0, 3)
            norm_unit = "mm"
        elif unit in ("mm", "deg", "in"):
            val_norm = round(raw_num, 3)
            norm_unit = unit
        else:
            continue

        pname = _safe_str(p, "name")
        created_by = _safe_str(getattr(p, "createdBy", None), "name")
        role = _classify_param_role(pname, created_by, norm_unit)
        buckets[(role, norm_unit, val_norm)].append({
            "param_name": pname,
            "expression": expr,
            "created_by": created_by,
            "value_internal": float(getattr(p, "value", 0.0) or 0.0),
        })

    candidates: List[dict] = []
    for (role, unit, val_norm), items in sorted(
        buckets.items(), key=lambda kv: (-len(kv[1]), kv[0][0], kv[0][2])
    ):
        if len(items) < min_occurrences:
            continue
        # Only suggest if it spans at least 2 distinct features/sketches or >= 3 dimensions
        distinct_owners = {it["created_by"] or it["param_name"] for it in items}
        if len(distinct_owners) < 2 and len(items) < 3:
            continue
        val_tag = str(val_norm).replace(".", "_").replace("-", "neg_")
        base_name = _SAFE_PARAM_IDENT_RE.sub("_", f"clean_{role}_{val_tag}{unit}").strip("_")
        # Guarantee unique identifier
        cand_name = base_name
        suffix_n = 2
        while cand_name in existing_user_names:
            cand_name = f"{base_name}_{suffix_n}"
            suffix_n += 1
        candidates.append({
            "user_param_name": cand_name,
            "expression": f"{val_norm} {unit}",
            "role": role,
            "unit": unit,
            "value": val_norm,
            "count": len(items),
            "distinct_features": len(distinct_owners),
            "targets": [it["param_name"] for it in items],
            "sample_owners": sorted(distinct_owners)[:6],
        })

    return candidates[:25]


def _occ_subtree_volume_cm3(occ: Any) -> float:
    """Compute total solid body volume under an occurrence, including sub-assembly child occurrences."""
    vol = 0.0
    comp = _safe_getattr(occ, "component", None)
    occ_bodies = _safe_getattr(occ, "bRepBodies", None) or (_safe_getattr(comp, "bRepBodies", None) if comp is not None else None)
    for b in _iter_coll(occ_bodies):
        try:
            pp = _safe_getattr(b, "physicalProperties", None)
            vol += float(pp.volume if pp is not None else _safe_getattr(b, "volume", 0.0))
        except Exception:
            pass
    for ch in _iter_coll(_safe_getattr(occ, "childOccurrences", None)):
        vol += _occ_subtree_volume_cm3(ch)
    return vol


def _root_occ_key(occ: Any, audit_mod: Any) -> Any:
    """Canonical top-level occurrence key shared across joint graph, hygiene scan, and Pass B."""
    if occ is None:
        return None
    top = occ
    if hasattr(audit_mod, "_top_level_occ"):
        try:
            top = audit_mod._top_level_occ(occ) or occ
        except Exception:
            top = occ
    tok = audit_mod._safe_entity_token(top) if hasattr(audit_mod, "_safe_entity_token") else None
    return tok or id(top)


def _scan_root_joint_graph(root: Any, audit_mod: Any) -> Tuple[Dict[Any, set], set]:
    """Return `(adj, non_rigid_keys)` among top-level occurrences connected by root joints/rigidGroups."""
    adj: Dict[Any, set] = defaultdict(set)
    non_rigid_keys: set = set()

    def _top_key(o: Any) -> Any:
        return _root_occ_key(o, audit_mod)

    rigid_type_val = 0
    if adsk is not None:
        jm = getattr(getattr(adsk, "fusion", None), "JointTypes", None)
        if jm is not None:
            rigid_type_val = int(getattr(jm, "RigidJointType", 0))

    for coll_name in ("joints", "asBuiltJoints"):
        for j in _iter_coll(_safe_getattr(root, coll_name, None)):
            if bool(_safe_getattr(j, "isSuppressed", False)):
                continue
            k1 = _top_key(_safe_getattr(j, "occurrenceOne", None))
            k2 = _top_key(_safe_getattr(j, "occurrenceTwo", None))
            if k1 is not None and k2 is not None and k1 != k2:
                adj[k1].add(k2)
                adj[k2].add(k1)
            jm = _safe_getattr(j, "jointMotion", None)
            jtype = _safe_getattr(jm, "jointType", None) if jm is not None else None
            if jtype is not None and jtype != rigid_type_val:
                if k1 is not None:
                    non_rigid_keys.add(k1)
                if k2 is not None:
                    non_rigid_keys.add(k2)

    for rg in _iter_coll(_safe_getattr(root, "rigidGroups", None)):
        if bool(_safe_getattr(rg, "isSuppressed", False)):
            continue
        occs = list(_iter_coll(_safe_getattr(rg, "occurrences", None)))
        keys = [_top_key(o) for o in occs if o is not None]
        for k in keys[1:]:
            if keys[0] is not None and k is not None and keys[0] != k:
                adj[keys[0]].add(k)
                adj[k].add(keys[0])

    return adj, non_rigid_keys


def _scan_assembly_hygiene(design: Any, audit_mod: Any) -> dict:
    """Identify grounded bases, floating top-level occurrences, hidden items, and default materials."""
    root = design.rootComponent
    anchored = set()
    if hasattr(audit_mod, "_anchored_top_occs"):
        try:
            anchored = set(audit_mod._anchored_top_occs(root))
        except Exception:
            anchored = set()

    grounded: List[str] = []
    floating: List[dict] = []
    hidden_cots_fasteners: List[str] = []
    hidden_keepouts_refs: List[str] = []
    hidden_custom_orphans: List[str] = []
    default_material_custom: List[str] = []

    top_occs = list(_iter_coll(_safe_getattr(root, "occurrences", None)))
    for occ in top_occs:
        name = _safe_str(occ, "name")
        comp = _safe_getattr(occ, "component", None)
        comp_name = _safe_str(comp, "name")
        key = _root_occ_key(occ, audit_mod)

        is_grounded = bool(_safe_getattr(occ, "isGrounded", False))
        if is_grounded:
            grounded.append(name)

        is_vis = bool(_safe_getattr(occ, "isLightBulbOn", True)) and bool(_safe_getattr(occ, "isVisible", True))
        is_keepout = _is_keepout_or_ref_name(name) or _is_keepout_or_ref_name(comp_name)
        is_cots = _is_cots_or_fastener_occ(occ, audit_mod)

        if not is_vis:
            if is_keepout:
                hidden_keepouts_refs.append(name)
            elif is_cots:
                hidden_cots_fasteners.append(name)
            else:
                hidden_custom_orphans.append(name)

        if not is_grounded and key not in anchored and not is_keepout:
            vol = _occ_subtree_volume_cm3(occ)
            floating.append({
                "name": name,
                "component": comp_name,
                "is_cots": is_cots,
                "is_visible": is_vis,
                "volume_cm3": round(vol, 4),
                "_key": key,
            })

        if not is_cots and not is_keepout and comp is not None:
            mat_name = ""
            try:
                m = getattr(comp, "material", None)
                if m is not None:
                    mat_name = _safe_str(m, "name")
            except Exception:
                pass
            if not mat_name or mat_name.strip().lower() == "steel":
                if comp_name and comp_name not in default_material_custom:
                    default_material_custom.append(comp_name)

    # Also catch nested hidden fasteners inside sub-assemblies
    all_occs = getattr(root, "allOccurrences", None)
    if all_occs is not None:
        top_names = {_safe_str(o, "name") for o in top_occs}
        for occ in _iter_coll(all_occs):
            oname = _safe_str(occ, "name")
            if oname in top_names:
                continue
            is_vis = bool(getattr(occ, "isLightBulbOn", True))
            if not is_vis:
                full_p = _safe_str(occ, "fullPathName") or oname
                comp_n = _safe_str(getattr(occ, "component", None), "name")
                if _is_keepout_or_ref_name(oname) or _is_keepout_or_ref_name(comp_n):
                    if full_p not in hidden_keepouts_refs:
                        hidden_keepouts_refs.append(full_p)
                elif _is_cots_or_fastener_occ(occ, audit_mod):
                    if full_p not in hidden_cots_fasteners:
                        hidden_cots_fasteners.append(full_p)

    # Suggest a ground base if none is grounded
    suggested_ground = grounded[0] if grounded else None
    if suggested_ground is None and floating:
        custom_vis = [f for f in floating if not f["is_cots"] and f["is_visible"]]
        pool = custom_vis or floating
        suggested_ground = max(pool, key=lambda x: x["volume_cm3"])["name"]

    return {
        "top_level_occurrence_count": len(top_occs),
        "grounded_occurrences": grounded,
        "suggested_ground_base": suggested_ground,
        "floating_occurrences": floating,
        "floating_count": len(floating),
        "hidden_cots_fasteners": hidden_cots_fasteners,
        "hidden_keepouts_refs": hidden_keepouts_refs,
        "hidden_custom_orphans": hidden_custom_orphans,
        "default_material_custom_components": default_material_custom,
    }


def _atomic_write_json(path: str, payload: dict) -> str:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = f"{path}.tmp.{os.getpid()}"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2, default=str)
    os.replace(tmp, path)
    return path


def _iter_doc_references(doc: Any, *, direct_only: bool = False) -> List[Any]:
    """Safely collect DocumentReference objects from a Fusion Document."""
    if doc is None:
        return []
    attrs = ("documentReferences",) if direct_only else ("allDocumentReferences", "documentReferences")
    for attr_name in attrs:
        coll = _safe_getattr(doc, attr_name, None)
        if coll is not None:
            return list(_iter_coll(coll))
    return []


def _ref_metadata(ref: Any, default_parent_name: str = "") -> dict:
    """Extract normalized metadata for a Fusion DocumentReference."""
    ref_doc = _safe_getattr(ref, "referencedDocument", None)
    df = _safe_getattr(ref, "dataFile", None)
    parent_doc = _safe_getattr(ref, "parentDocument", None)

    ref_name = _safe_str(ref_doc, "name") or _safe_str(df, "name") or "<unnamed>"
    parent_name = _safe_str(parent_doc, "name") or default_parent_name
    ver = _safe_getattr(ref, "version", None)
    latest_ver = _safe_getattr(df, "latestVersionNumber", None) if df is not None else None
    df_id = _safe_str(df, "id") or None
    is_out_of_date = bool(_safe_getattr(ref, "isOutOfDate", False))
    is_direct = (not default_parent_name) or (parent_name == default_parent_name)
    return {
        "referenced_document": ref_name,
        "parent_document": parent_name,
        "is_direct": is_direct,
        "is_out_of_date": is_out_of_date,
        "version": int(ver) if isinstance(ver, int) else ver,
        "latest_version": int(latest_ver) if isinstance(latest_ver, int) else latest_ver,
        "data_file_id": df_id,
    }


def _find_matching_remove_items(design: Any, ref_name: str) -> List[Any]:
    """Find non-suppressed RemoveInstance / RemoveFeature timeline items matching `ref_name`."""
    tl = _get_timeline_safe(design)
    if tl is None or not ref_name:
        return []
    target_low = ref_name.strip().lower()
    if not target_low:
        return []
    matches: List[Any] = []
    for leaf, _pgrp in _iter_timeline_leaf_items(tl):
        if bool(_safe_getattr(leaf, "isSuppressed", False)):
            continue
        lname = _safe_str(leaf, "name")
        ent = _safe_getattr(leaf, "entity", None)
        etype = _safe_str(ent, "objectType")
        is_remove = ("RemoveFeature" in etype) or ("removeinstance" in lname.lower())
        if is_remove and target_low in lname.lower():
            matches.append(leaf)
    return matches


def scan_out_of_date_references(design: Any) -> dict:
    """Read-only scan of direct & nested `isOutOfDate` X-Refs, flagging `RemoveInstance`-hidden items."""
    doc = _safe_getattr(design, "parentDocument", None)
    doc_name = _safe_str(doc, "name")
    all_refs = _iter_doc_references(doc, direct_only=False)

    seen = set()
    direct_stale: List[dict] = []
    nested_stale: List[dict] = []
    for ref in all_refs:
        meta = _ref_metadata(ref, default_parent_name=doc_name)
        if not meta["is_out_of_date"]:
            continue
        dedup_key = (meta["parent_document"], meta["referenced_document"], meta["version"])
        if dedup_key in seen:
            continue
        seen.add(dedup_key)

        matching_rm = (
            [_safe_str(it, "name") for it in _find_matching_remove_items(design, meta["referenced_document"])]
            if meta["is_direct"]
            else []
        )
        entry = {
            "referenced_document": meta["referenced_document"],
            "parent_document": meta["parent_document"],
            "is_direct": meta["is_direct"],
            "version": meta["version"],
            "latest_version": meta["latest_version"],
            "data_file_id": meta["data_file_id"],
            "hidden_by_remove_feature": bool(matching_rm),
            "matching_remove_items": matching_rm,
        }
        if meta["is_direct"]:
            direct_stale.append(entry)
        else:
            nested_stale.append(entry)

    return {
        "total_references": len(all_refs),
        "out_of_date_count": len(direct_stale) + len(nested_stale),
        "direct_out_of_date": direct_stale,
        "nested_out_of_date": nested_stale,
        "remove_hidden_out_of_date": [r for r in direct_stale if r["hidden_by_remove_feature"]],
    }


def _collect_unhealthy_snapshot(design: Any) -> List[dict]:
    tl = _get_timeline_safe(design)
    if tl is None:
        return []
    out: List[dict] = []
    for idx_pos, (leaf, _pgrp) in enumerate(_iter_timeline_leaf_items(tl)):
        h = _safe_getattr(leaf, "healthState", 0)
        if _is_warning_or_error_health(h):
            out.append({
                "index": int(_safe_getattr(leaf, "index", idx_pos)),
                "name": _safe_str(leaf, "name") or f"Item_{idx_pos}",
                "health_state": h,
                "error": _safe_str(leaf, "errorOrWarningMessage"),
            })
    return out


def _execute_get_all_latest_cmd(app: Any) -> bool:
    """Fallback trigger for Fusion's `GetAllLatestCmd` when `ref.getLatestVersion()` is unavailable."""
    if app is None:
        return False
    try:
        ui = _safe_getattr(app, "userInterface", None)
        defs = _safe_getattr(ui, "commandDefinitions", None)
        cmd = (
            defs.itemById("GetAllLatestCmd")
            if (defs is not None and hasattr(defs, "itemById"))
            else (defs.itemByName("GetAllLatestCmd") if (defs is not None and hasattr(defs, "itemByName")) else None)
        )
        if cmd is not None:
            return bool(cmd.execute())
    except Exception:
        pass
    return False


def _update_direct_refs_for_design(
    design: Any,
    *,
    allow_suppress_remove_features: bool = True,
    app: Any = None,
) -> Tuple[List[dict], List[str]]:
    """Update all direct `isOutOfDate` references in `design`, safely handling `RemoveInstance`-hidden refs."""
    doc = _safe_getattr(design, "parentDocument", None)
    doc_name = _safe_str(doc, "name")
    updated: List[dict] = []
    warnings: List[str] = []

    direct_refs = _iter_doc_references(doc, direct_only=True)
    if not direct_refs:
        direct_refs = [
            r for r in _iter_doc_references(doc, direct_only=False)
            if _ref_metadata(r, default_parent_name=doc_name)["is_direct"]
        ]

    for ref in direct_refs:
        meta = _ref_metadata(ref, default_parent_name=doc_name)
        if not meta["is_out_of_date"]:
            continue
        rname = meta["referenced_document"]
        old_ver = meta["version"]
        via_remove = False
        ok = False
        last_exc: Optional[Exception] = None

        # Attempt 1: direct getLatestVersion()
        try:
            res = ref.getLatestVersion()
            ok = bool(res) or (not bool(_safe_getattr(ref, "isOutOfDate", True)))
        except Exception as exc:
            last_exc = exc
            ok = False

        # Attempt 2: Fusion throws InternalValidationError when all occurrences of a linked X-Ref
        # are hidden by RemoveInstance-* features. Temporarily suppress matching RemoveInstance
        # item(s), pull latest, and unconditionally restore them in `finally:`.
        if not ok and allow_suppress_remove_features:
            rm_items = _find_matching_remove_items(design, rname)
            if rm_items:
                suppressed_now: List[Any] = []
                try:
                    # Try suppressing only the last RemoveInstance first (minimal timeline churn),
                    # then all remaining matches if needed.
                    batches = [[rm_items[-1]]] + ([rm_items[:-1]] if len(rm_items) > 1 else [])
                    for batch in batches:
                        for it in batch:
                            it.isSuppressed = True
                            suppressed_now.append(it)
                        try:
                            res = ref.getLatestVersion()
                            ok = bool(res) or (not bool(_safe_getattr(ref, "isOutOfDate", True)))
                            if ok:
                                via_remove = True
                                break
                        except Exception as exc2:
                            last_exc = exc2
                            ok = False
                    if not ok and app is not None:
                        if _execute_get_all_latest_cmd(app) or (not bool(_safe_getattr(ref, "isOutOfDate", True))):
                            ok = not bool(_safe_getattr(ref, "isOutOfDate", True))
                            via_remove = ok
                finally:
                    for it in reversed(suppressed_now):
                        try:
                            it.isSuppressed = False
                        except Exception as restore_exc:
                            warnings.append(
                                f"Failed to restore RemoveInstance '{_safe_str(it, 'name')}': {restore_exc}"
                            )

        new_ver = _safe_getattr(ref, "version", old_ver)
        still_stale = bool(_safe_getattr(ref, "isOutOfDate", False))
        if ok and not still_stale:
            updated.append({
                "referenced_document": rname,
                "parent_document": doc_name,
                "version_before": old_ver,
                "version_after": new_ver,
                "via_remove_suppress": via_remove,
            })
        else:
            detail = f": {last_exc}" if last_exc is not None else ""
            warnings.append(
                f"Could not update direct X-Ref '{rname}' (v{old_ver}) in '{doc_name}'{detail}"
            )

    return updated, warnings


def update_out_of_date_references(
    design: Any,
    *,
    allow_suppress_remove_features: bool = True,
    update_nested_docs: bool = False,
    save_nested_docs: bool = False,
    app: Any = None,
) -> dict:
    """Update stale `isOutOfDate` X-Refs (including `RemoveInstance`-hidden ones) without silent child saves.

    - Direct stale X-Refs in `design` are updated via `ref.getLatestVersion()`, automatically
      using a suppress -> update -> unsuppress guard around matching `RemoveInstance-*` features
      when Fusion raises `InternalValidationError` on removed linked components.
    - Nested stale X-Refs (e.g. a sub-assembly child doc whose own X-Ref is out of date) are
      reported in `nested_pending` unless `update_nested_docs=True` (and saved only when
      `save_nested_docs=True` with explicit user approval).
    """
    if app is None and adsk is not None:
        try:
            app = adsk.core.Application.get()
        except Exception:
            app = None

    before_scan = scan_out_of_date_references(design)
    unhealthy_before_list = _collect_unhealthy_snapshot(design)
    unhealthy_before_names = {(u["name"], u["error"]) for u in unhealthy_before_list}

    updated_direct, warnings = _update_direct_refs_for_design(
        design,
        allow_suppress_remove_features=allow_suppress_remove_features,
        app=app,
    )

    updated_nested_docs: List[dict] = []
    after_direct_scan = scan_out_of_date_references(design)
    nested_stale = list(after_direct_scan["nested_out_of_date"])

    if update_nested_docs and nested_stale and app is not None:
        parent_doc = _safe_getattr(design, "parentDocument", None)
        # Map direct child document names to their DataFile so we can open & update them cleanly
        direct_ref_by_name: Dict[str, Any] = {}
        for ref in _iter_doc_references(parent_doc, direct_only=True):
            m = _ref_metadata(ref, default_parent_name=_safe_str(parent_doc, "name"))
            direct_ref_by_name[m["referenced_document"]] = ref

        # Preserve order of unique parent child documents that host stale nested X-Refs
        nested_hosts: List[str] = []
        for item in nested_stale:
            host = item.get("parent_document") or ""
            if host and host not in nested_hosts:
                nested_hosts.append(host)

        docs_coll = _safe_getattr(app, "documents", None)
        try:
            for host_name in nested_hosts:
                host_ref = direct_ref_by_name.get(host_name)
                if host_ref is None:
                    warnings.append(
                        f"Nested stale host '{host_name}' is not a direct reference of '{_safe_str(parent_doc, 'name')}'; update it manually first."
                    )
                    continue
                host_df = _safe_getattr(host_ref, "dataFile", None)
                child_doc = None
                for open_d in _iter_coll(docs_coll):
                    if _safe_str(open_d, "name") == host_name:
                        child_doc = open_d
                        break
                if child_doc is None and host_df is not None and docs_coll is not None:
                    try:
                        child_doc = docs_coll.open(host_df, True)
                    except Exception as exc:
                        warnings.append(f"Could not open nested X-Ref doc '{host_name}': {exc}")
                        continue
                if child_doc is None:
                    warnings.append(f"Nested X-Ref doc '{host_name}' unavailable to open.")
                    continue

                try:
                    if hasattr(child_doc, "activate"):
                        child_doc.activate()
                    prods = _safe_getattr(child_doc, "products", None)
                    child_design = (
                        prods.itemByProductType("DesignProductType")
                        if prods is not None and hasattr(prods, "itemByProductType")
                        else _safe_getattr(child_doc, "design", None)
                    )
                    if child_design is None:
                        warnings.append(f"No Design product in nested X-Ref doc '{host_name}'.")
                        continue

                    child_before = scan_out_of_date_references(child_design)
                    child_upd, child_warns = _update_direct_refs_for_design(
                        child_design,
                        allow_suppress_remove_features=allow_suppress_remove_features,
                        app=app,
                    )
                    warnings.extend(child_warns)
                    child_after = scan_out_of_date_references(child_design)
                    saved_ok = False
                    if save_nested_docs and (
                        child_upd or child_after["out_of_date_count"] < child_before["out_of_date_count"]
                    ):
                        try:
                            saved_ok = bool(child_doc.save("Update out-of-date linked X-Refs (fusion-cad-cleanup)"))
                        except Exception as exc:
                            warnings.append(f"Failed saving nested X-Ref doc '{host_name}': {exc}")

                    updated_nested_docs.append({
                        "document": host_name,
                        "out_of_date_before": child_before["out_of_date_count"],
                        "out_of_date_after": child_after["out_of_date_count"],
                        "updated_refs": child_upd,
                        "saved": saved_ok,
                    })
                except Exception as exc:
                    warnings.append(f"Error updating nested X-Ref doc '{host_name}': {exc}")
        finally:
            if parent_doc is not None and hasattr(parent_doc, "activate"):
                try:
                    parent_doc.activate()
                except Exception:
                    pass

        # Pull newly saved nested child docs into parent
        if any(d.get("saved") for d in updated_nested_docs):
            pulled_after_nested, pull_warns = _update_direct_refs_for_design(
                design,
                allow_suppress_remove_features=allow_suppress_remove_features,
                app=app,
            )
            updated_direct.extend(pulled_after_nested)
            warnings.extend(pull_warns)

    after_scan = scan_out_of_date_references(design)
    unhealthy_after_list = _collect_unhealthy_snapshot(design)
    new_unhealthy = [
        u for u in unhealthy_after_list
        if (u["name"], u["error"]) not in unhealthy_before_names
    ]

    return {
        "out_of_date_before": before_scan["out_of_date_count"],
        "out_of_date_after": after_scan["out_of_date_count"],
        "updated_direct": updated_direct,
        "updated_nested_docs": updated_nested_docs,
        "nested_pending": after_scan["nested_out_of_date"],
        "unhealthy_before": len(unhealthy_before_list),
        "unhealthy_after": len(unhealthy_after_list),
        "new_unhealthy_items": new_unhealthy,
        "warnings": warnings,
    }


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def inspect_for_cleanup(
    design: Any,
    *,
    out_dir: str = DEFAULT_OUT_DIR,
    output_filename: str = "audit_before.json",
    screenshot_path: Optional[str] = None,
    up_axis: Any = (0.0, 0.0, 1.0),
    include_screenshot: bool = True,
) -> dict:
    """Step 1 (read-only): Fast (<30 s) triage audit & lightweight before-fingerprint.

    Writes `<out_dir>/audit_before.json` and optionally captures `<out_dir>/before_sheet.jpg`.
    Does NOT mutate the document.
    """
    import audit_design as _ad

    t0 = time.perf_counter()
    os.makedirs(out_dir, exist_ok=True)

    parent_doc = _safe_getattr(design, "parentDocument", None)
    doc_name = _safe_str(parent_doc, "name") or "Untitled"
    doc_cid = _safe_str(parent_doc, "creationId") or None
    audit_full = _ad.audit(design)
    audit_concise = (
        _ad.build_concise_report(audit_full)
        if isinstance(audit_full, dict) and "top_level_occurrences" in audit_full
        else audit_full
    )
    triage = (
        audit_full.get("cleanup_triage")
        if isinstance(audit_full, dict) and audit_full.get("cleanup_triage")
        else (_ad.classify_cleanup_triage(audit_full) if hasattr(_ad, "classify_cleanup_triage") else {})
    )

    fingerprint = _collect_body_fingerprint(design)
    timeline_summary = _scan_timeline_state(design)
    xref_summary = scan_out_of_date_references(design)
    assembly_hygiene = _scan_assembly_hygiene(design, _ad)
    # Strip internal _key helper before JSON serialization
    clean_floating = [{k: v for k, v in f.items() if k != "_key"} for f in assembly_hygiene["floating_occurrences"]]
    assembly_hygiene = dict(assembly_hygiene, floating_occurrences=clean_floating)
    param_candidates = _scan_parameter_promotion_candidates(design)

    user_param_count = int(_safe_getattr(_safe_getattr(design, "userParameters", None), "count", 0) or 0)

    # Extract Bucket-1 hard defects concisely + compute UNCAPPED totals (never from 15-item concise slices!)
    def _extract_list(keys: Tuple[str, ...]) -> list:
        for src in (audit_full, audit_concise):
            if not isinstance(src, dict):
                continue
            for k in keys:
                val = src.get(k)
                if isinstance(val, list) and val:
                    return list(val)
        return []

    def _uncapped_count(
        list_keys: Tuple[str, ...],
        total_keys: Tuple[str, ...],
        *,
        counts_key: Optional[str] = None,
        fallback_list: Optional[list] = None,
    ) -> int:
        best = len(fallback_list) if fallback_list is not None else 0
        for src in (audit_full, audit_concise):
            if not isinstance(src, dict):
                continue
            for tk in total_keys:
                v = src.get(tk)
                if isinstance(v, int) and not isinstance(v, bool):
                    best = max(best, v)
            if counts_key:
                cdict = src.get("counts")
                if isinstance(cdict, dict):
                    cv = cdict.get(counts_key)
                    if isinstance(cv, int) and not isinstance(cv, bool):
                        best = max(best, cv)
            for lk in list_keys:
                lv = src.get(lk)
                if isinstance(lv, list):
                    best = max(best, len(lv))
        return best

    interferences = _extract_list(("interferences", "solid_interferences"))
    fastener_crashes = _extract_list(("fastener_crash_interferences", "fastener_crashes"))
    keepout_violations = _extract_list(("keepout_violations", "keep_out_violations"))
    audit_failures = _extract_list(("failures",))
    audit_dfm = _extract_list(("dfm_findings",))
    audit_check_errors = _extract_list(("check_errors",))

    interferences_total = _uncapped_count(
        ("interferences", "solid_interferences"),
        ("interferences_total_count", "solid_interferences_total_count"),
        fallback_list=interferences,
    )
    fastener_crashes_total = _uncapped_count(
        ("fastener_crash_interferences", "fastener_crashes"),
        ("fastener_crash_interferences_total_count", "fastener_crashes_total_count"),
        fallback_list=fastener_crashes,
    )
    keepout_violations_total = _uncapped_count(
        ("keepout_violations", "keep_out_violations"),
        ("keepout_violations_total_count", "keep_out_violations_total_count"),
        fallback_list=keepout_violations,
    )
    unhealthy_total = max(
        int(timeline_summary["unhealthy_count"]),
        _uncapped_count(
            ("unhealthy_features",),
            ("unhealthy_features_total_count",),
            counts_key="unhealthy_features",
        ),
    )
    ungrouped_total = max(
        int(timeline_summary["ungrouped_root_items"]),
        _uncapped_count(
            ("ungrouped_timeline_items",),
            ("ungrouped_timeline_items_total_count",),
            counts_key="ungrouped_timeline_items",
        ),
    )
    failures_total = _uncapped_count(
        ("failures",),
        ("failures_total_count",),
        fallback_list=audit_failures,
    )
    dfm_findings_total = _uncapped_count(
        ("dfm_findings",),
        ("dfm_findings_total_count",),
        fallback_list=audit_dfm,
    )
    clean_fp = None
    for src in (audit_full, audit_concise):
        if isinstance(src, dict) and src.get("clean_fingerprint"):
            clean_fp = str(src["clean_fingerprint"])
            break

    coax_obj = (audit_full.get("coaxial_alignment") if isinstance(audit_full, dict) else None) or (
        audit_concise.get("coaxial_alignment") if isinstance(audit_concise, dict) else None
    )
    if isinstance(coax_obj, dict):
        coaxial_issues = list(coax_obj.get("misaligned_pairs") or [])
    else:
        coaxial_issues = _extract_list(("coaxial_misalignments",))

    saved_sheet = None
    screenshot_error = None
    norm_up = _normalize_up_axis(up_axis)
    if include_screenshot:
        target_shot = screenshot_path or os.path.join(out_dir, "before_sheet.jpg")
        try:
            import cad_sdk as _sdk
            if hasattr(_sdk, "capture_composite_sheet"):
                saved_sheet = _sdk.capture_composite_sheet(design, target_shot, up_axis=norm_up)
        except Exception as exc:
            saved_sheet = None
            screenshot_error = str(exc)

    packet = {
        "schema_version": 2,
        "mode": "in_place_native_cleanup",
        "document_name": doc_name,
        "creation_id": doc_cid,
        "clean_fingerprint": clean_fp,
        "is_parametric": timeline_summary.get("is_parametric", True),
        "timestamp": round(time.time(), 2),
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "summary": {
            "body_count_total": fingerprint["body_count_total"],
            "visible_solid_count": fingerprint["visible_solid_count"],
            "root_body_count": len(fingerprint["root_body_names"]),
            "total_visible_volume_cm3": fingerprint["total_visible_volume_cm3"],
            "timeline_total_items": timeline_summary["total_items"],
            "ungrouped_root_items": ungrouped_total,
            "ungrouped_timeline_items": ungrouped_total,
            "timeline_group_count": timeline_summary["group_count"],
            "unhealthy_features": unhealthy_total,
            "base_feature_count": timeline_summary["base_feature_count"],
            "user_parameter_count": user_param_count,
            "grounded_count": len(assembly_hygiene["grounded_occurrences"]),
            "floating_occurrences": assembly_hygiene["floating_count"],
            "hidden_cots_fasteners": len(assembly_hygiene["hidden_cots_fasteners"]),
            "hidden_keepouts_refs": len(assembly_hygiene["hidden_keepouts_refs"]),
            "hidden_custom_orphans": len(assembly_hygiene["hidden_custom_orphans"]),
            "default_material_custom_count": len(assembly_hygiene["default_material_custom_components"]),
            "param_promotion_groups": len(param_candidates),
            "solid_interferences": interferences_total,
            "fastener_crashes": fastener_crashes_total,
            "keepout_violations": keepout_violations_total,
            "coaxial_misalignments": len(coaxial_issues),
            "failures": failures_total,
            "dfm_findings": dfm_findings_total,
            "check_errors": len(audit_check_errors),
            "out_of_date_references": xref_summary["out_of_date_count"],
            "direct_out_of_date_references": len(xref_summary["direct_out_of_date"]),
            "nested_out_of_date_references": len(xref_summary["nested_out_of_date"]),
        },
        "check_errors": audit_check_errors,
        "timeline": timeline_summary,
        "xrefs": xref_summary,
        "assembly": assembly_hygiene,
        "parameter_promotion_candidates": param_candidates,
        "bucket1_defects": {
            "solid_interferences": interferences[:20],
            "fastener_crashes": fastener_crashes[:20],
            "keepout_violations": keepout_violations[:20],
            "coaxial_misalignments": coaxial_issues[:20],
            "unhealthy_features": timeline_summary["unhealthy_items"],
            "out_of_date_references": (
                xref_summary["direct_out_of_date"] + xref_summary["nested_out_of_date"]
            )[:25],
        },
        "triage": triage,
        "before_fingerprint": fingerprint,
        "artifacts": {
            "before_json_path": os.path.join(out_dir, output_filename),
            "before_sheet_path": saved_sheet,
            "screenshot_error": screenshot_error,
        },
    }

    _atomic_write_json(packet["artifacts"]["before_json_path"], packet)
    return packet


def clone_document_for_cleanup(
    app: Any,
    *,
    target_name: Optional[str] = None,
    suffix: str = " Clean",
    allow_in_place_overwrite: bool = False,
) -> dict:
    """Step 3a: Clone the active document via `saveAs` so the original stays untouched."""
    doc = app.activeDocument
    orig_name = _safe_str(doc, "name") or "Untitled"
    pre_cid = _safe_str(doc, "creationId") or None
    was_modified = bool(_safe_getattr(doc, "isModified", False))
    new_name = (target_name or f"{orig_name}{suffix}").strip()

    if new_name == orig_name and not allow_in_place_overwrite:
        raise ValueError(
            f"Refusing to overwrite original document '{orig_name}' without allow_in_place_overwrite=True. "
            f"Provide a distinct target_name (e.g. '{orig_name}{suffix}')."
        )

    folder = None
    try:
        df = _safe_getattr(doc, "dataFile", None)
        if df is not None:
            folder = _safe_getattr(df, "parentFolder", None)
    except Exception:
        folder = None

    if folder is None:
        try:
            proj = app.data.activeProject
            if proj is not None:
                folder = proj.rootFolder
        except Exception:
            folder = None

    if folder is None:
        raise RuntimeError(
            "Cannot determine destination Fusion DataFolder for saveAs(). "
            "Save the document once to a project first, or set allow_in_place_overwrite=True."
        )

    # Refuse accidental overwrite of an existing file with the same name in folder
    if not allow_in_place_overwrite:
        dfs = _safe_getattr(folder, "dataFiles", None)
        if dfs is not None:
            target_low = new_name.lower()
            for existing in _iter_coll(dfs):
                if _safe_str(existing, "name").strip().lower() == target_low:
                    raise ValueError(
                        f"Refusing to overwrite existing file '{_safe_str(existing, 'name')}' in target folder. "
                        "Provide a unique target_name or set allow_in_place_overwrite=True."
                    )

    ok = doc.saveAs(new_name, folder, "In-place native cleanup copy", "")
    if not ok:
        raise RuntimeError(f"Fusion doc.saveAs('{new_name}') returned False.")

    active_doc = _safe_getattr(app, "activeDocument", None) or doc
    post_cid = _safe_str(active_doc, "creationId") or _safe_str(doc, "creationId") or pre_cid
    post_df = _safe_getattr(active_doc, "dataFile", None) or _safe_getattr(doc, "dataFile", None)
    data_file_id = _safe_str(post_df, "id") or None
    warnings: List[str] = []
    if was_modified:
        warnings.append(
            f"Source document '{orig_name}' had unsaved edits prior to saveAs(); those edits were captured in '{new_name}'."
        )

    return {
        "cloned": True,
        "original_name": orig_name,
        "new_name": new_name,
        "active_document_name": _safe_str(active_doc, "name") or new_name,
        "previous_creation_id": pre_cid,
        "creation_id": post_cid,
        "creation_id_changed": bool(pre_cid and post_cid and post_cid != pre_cid),
        "data_file_id": data_file_id,
        "source_was_modified": was_modified,
        "warnings": warnings,
    }


def _find_occurrence_by_name_or_path(root: Any, target: str) -> Any:
    for occ in _iter_coll(_safe_getattr(root, "occurrences", None)):
        if _safe_str(occ, "name") == target or _safe_str(occ, "fullPathName") == target:
            return occ
    for occ in _iter_coll(_safe_getattr(root, "allOccurrences", None)):
        if _safe_str(occ, "fullPathName") == target or _safe_str(occ, "name") == target:
            return occ
    return None


def _count_unhealthy(design: Any) -> int:
    tl = _get_timeline_safe(design)
    if tl is None:
        return 0
    bad = 0
    for leaf, _pgrp in _iter_timeline_leaf_items(tl):
        h = _safe_getattr(leaf, "healthState", 0)
        if _is_warning_or_error_health(h):
            bad += 1
    return bad


def _pass_update_xrefs(design: Any, cfg: dict, receipt: dict) -> dict:
    """Pass 0: Idempotently update out-of-date linked X-Refs."""
    delta = {"updated_direct": 0, "updated_nested": 0, "pending_nested": 0}
    try:
        xref_res = update_out_of_date_references(
            design,
            allow_suppress_remove_features=bool(cfg.get("allow_suppress_remove_features", True)),
            update_nested_docs=bool(cfg.get("update_nested_xref_docs", False)),
            save_nested_docs=bool(cfg.get("save_nested_xref_docs", False)),
            app=cfg.get("app"),
        )
        receipt["xrefs_updated"] = list(xref_res.get("updated_direct") or [])
        receipt["nested_xrefs_updated"] = list(xref_res.get("updated_nested_docs") or [])
        receipt["nested_xrefs_pending"] = list(xref_res.get("nested_pending") or [])
        delta["updated_direct"] = len(receipt["xrefs_updated"])
        delta["updated_nested"] = len(receipt["nested_xrefs_updated"])
        delta["pending_nested"] = len(receipt["nested_xrefs_pending"])
        for nw in (xref_res.get("warnings") or []):
            receipt["warnings"].append(nw)
        for nu in (xref_res.get("new_unhealthy_items") or []):
            receipt["warnings"].append(
                f"X-Ref update introduced timeline warning/error on '{nu.get('name')}': {nu.get('error')}"
            )
    except Exception as exc:
        receipt["warnings"].append(f"update_out_of_date_refs failed: {exc}")
    return delta


def _pass_visibility_and_orphans(root: Any, hyg: dict, cfg: dict, receipt: dict) -> dict:
    """Pass A: Idempotently unhide COTS/custom targets and delete approved orphans."""
    unhidden_before = len(receipt["unhidden_items"])
    deleted_before = len(receipt["deleted_orphans"])

    def _unhide_if_hidden(target: str, *, warn_missing: bool) -> None:
        occ = _find_occurrence_by_name_or_path(root, target)
        if occ is None:
            if warn_missing:
                receipt["warnings"].append(f"unhide_custom_names: '{target}' not found")
            return
        if bool(_safe_getattr(occ, "isLightBulbOn", True)):
            return
        try:
            occ.isLightBulbOn = True
            receipt["unhidden_items"].append(target)
        except Exception as exc:
            receipt["warnings"].append(f"unhide '{target}' failed: {exc}")

    if cfg.get("unhide_cots_fasteners", True):
        receipt["passes_applied"].append("unhide_cots_fasteners")
        for target in hyg["hidden_cots_fasteners"]:
            _unhide_if_hidden(target, warn_missing=False)

    for target in (cfg.get("unhide_custom_names") or []):
        _unhide_if_hidden(target, warn_missing=True)

    already_absent_here = 0
    for target in (cfg.get("delete_orphan_names") or []):
        occ = _find_occurrence_by_name_or_path(root, target)
        if occ is None:
            receipt.setdefault("already_absent_orphans", []).append(target)
            already_absent_here += 1
            continue
        try:
            occ.deleteMe()
            receipt["deleted_orphans"].append(target)
        except Exception as exc:
            receipt["warnings"].append(f"delete orphan '{target}' failed: {exc}")

    return {
        "unhidden": len(receipt["unhidden_items"]) - unhidden_before,
        "deleted_orphans": len(receipt["deleted_orphans"]) - deleted_before,
        "already_absent": already_absent_here,
    }


def _pass_grounding_and_joints(design: Any, root: Any, tl: Any, cfg: dict, receipt: dict, _ad: Any, _sdk: Any) -> dict:
    """Pass B: Idempotently ground the base occurrence and add rigid AsBuiltJoints for floating clusters."""
    hyg = _scan_assembly_hygiene(design, _ad)
    explicit_base = cfg.get("ground_base")
    base_name = explicit_base or hyg["suggested_ground_base"]
    base_occ = _find_occurrence_by_name_or_path(root, base_name) if base_name else None
    if explicit_base and base_occ is None:
        receipt["warnings"].append(f"ground_base '{explicit_base}' not found; skipping grounding/joints.")
        return {"grounded_changed": False, "joints_added": 0, "group_created": False}
    if base_occ is None:
        return {"grounded_changed": False, "joints_added": 0, "group_created": False}

    was_grounded = bool(_safe_getattr(base_occ, "isGrounded", False))
    grounded_changed = False
    if not was_grounded:
        try:
            base_occ.isGrounded = True
            grounded_changed = True
        except Exception as exc:
            receipt["warnings"].append(f"ground '{base_name}' failed: {exc}")
    receipt["grounded_base"] = _safe_str(base_occ, "name")

    if grounded_changed:
        hyg = _scan_assembly_hygiene(design, _ad)

    skip_set = set(cfg.get("skip_joint_names") or [])
    joint_adj, non_rigid_keys = _scan_root_joint_graph(root, _ad)
    abj_coll = _safe_getattr(root, "asBuiltJoints", None)
    existing_jnames = {_safe_str(j, "name") for j in _iter_coll(abj_coll) if _safe_str(j, "name")}
    base_key = _root_occ_key(base_occ, _ad)
    existing_pairs = set()
    for a_k, nbs in joint_adj.items():
        for b_k in nbs:
            existing_pairs.add(frozenset((a_k, b_k)))
    joints_start_idx = int(_safe_getattr(tl, "markerPosition", 0) or 0) if tl is not None else 0

    fl_by_key = {fl.get("_key", fl["name"]): fl for fl in hyg["floating_occurrences"] if fl["name"] != receipt["grounded_base"]}
    visited_keys: set = set()
    anchor_candidates: List[dict] = []
    for k in fl_by_key:
        if k in visited_keys:
            continue
        cluster_keys: set = set()
        stack = [k]
        while stack:
            cur = stack.pop()
            if cur in cluster_keys:
                continue
            cluster_keys.add(cur)
            for nb in joint_adj.get(cur, ()):
                if nb in fl_by_key and nb not in cluster_keys:
                    stack.append(nb)
        visited_keys.update(cluster_keys)
        members = [fl_by_key[ck] for ck in cluster_keys if fl_by_key[ck]["name"] not in skip_set]
        if not members:
            continue
        non_kin = [m for m in members if m.get("_key") not in non_rigid_keys]
        anchor = max(non_kin or members, key=lambda x: (not x["is_cots"], x["volume_cm3"], x["name"]))
        anchor_candidates.append(anchor)

    added_here = 0
    for fl in anchor_candidates:
        fname = fl["name"]
        focc = _find_occurrence_by_name_or_path(root, fname)
        if focc is None or focc is base_occ:
            continue
        f_key = fl.get("_key") or _root_occ_key(focc, _ad)
        pair_key = frozenset((f_key, base_key))
        if pair_key in existing_pairs:
            continue
        raw_clean = _SAFE_PARAM_IDENT_RE.sub("_", fname).strip("_")
        if len(raw_clean) > 40:
            h6 = hashlib.sha1(fname.encode("utf-8", errors="ignore")).hexdigest()[:6]
            short_clean = f"{raw_clean[:33].rstrip('_')}_{h6}"
        else:
            short_clean = raw_clean
        jname = f"Clean_Anchor_{short_clean}"
        if jname in existing_jnames:
            continue
        pre_j_count = int(_safe_getattr(abj_coll, "count", 0) or 0) if abj_coll is not None else 0
        try:
            _sdk.add_as_built_joint(root, focc, base_occ, "rigid", jname)
            receipt["joints_added"].append(jname)
            existing_jnames.add(jname)
            existing_pairs.add(pair_key)
            added_here += 1
        except Exception as exc:
            if abj_coll is not None:
                try:
                    post_j_count = int(_safe_getattr(abj_coll, "count", 0) or 0)
                    if post_j_count > pre_j_count:
                        abj_coll.item(post_j_count - 1).deleteMe()
                except Exception:
                    pass
            receipt["warnings"].append(f"AsBuiltJoint '{jname}' failed: {exc}")

    group_created = False
    if added_here and tl is not None and cfg.get("group_timeline", True):
        joints_end_idx = int(_safe_getattr(tl, "markerPosition", 0) or 0) - 1
        if joints_end_idx >= joints_start_idx:
            try:
                grp = _sdk.safe_group_timeline(
                    design, joints_start_idx, joints_end_idx, "Clean_Assembly_Joints", collapse=True, merge_existing=True
                )
                if grp is not None:
                    receipt["timeline_groups_created"].append("Clean_Assembly_Joints")
                    group_created = True
            except Exception as exc:
                receipt["warnings"].append(f"Group 'Clean_Assembly_Joints' failed: {exc}")

    return {"grounded_changed": grounded_changed, "joints_added": added_here, "group_created": group_created}


_KNOWN_CLEAN_PARAM_ROLES = ("fillet_r", "chamfer", "extrude", "hole_d", "wall_t", "angle", "dim")


def _infer_clean_param_role(uname: str) -> Optional[str]:
    """Infer semantic role from a `clean_<role>_<val><unit>` parameter name."""
    low = (uname or "").strip().lower()
    if not low.startswith("clean_"):
        return None
    for role in _KNOWN_CLEAN_PARAM_ROLES:
        if low.startswith(f"clean_{role}_"):
            return role
    m = re.match(r"^clean_([a-z][a-z_]*?)_(?:neg_)?\d", low)
    return m.group(1) if m else None


def _canonical_expr_key(expr: str) -> str:
    """Normalize numeric literal expressions so e.g. '3 mm' and '3.0 mm' share one canonical key."""
    s = (expr or "").strip().lower()
    m = _NUMERIC_LITERAL_RE.match(s)
    if m:
        try:
            val = round(float(m.group(1)), 3)
            unit = (m.group(2) or "").strip().lower()
            return f"{val} {unit}".strip()
        except ValueError:
            pass
    return s


def _pass_promote_parameters(design: Any, promote_cfg: Any, receipt: dict, _sdk: Any) -> dict:
    """Pass C: Idempotently promote repeated dimensions to UserParameters with zero-drift rollback."""
    candidates = (
        _scan_parameter_promotion_candidates(design)
        if promote_cfg is True
        else list(promote_cfg)
    )
    all_params_by_name = {
        _safe_str(p, "name"): p
        for p in _iter_coll(_safe_getattr(design, "allParameters", None))
        if _safe_str(p, "name")
    }
    existing_up_objs = {
        _safe_str(up, "name"): up
        for up in _iter_coll(_safe_getattr(design, "userParameters", None))
        if _safe_str(up, "name")
    }
    existing_up_names = set(existing_up_objs)
    # Index existing `clean_*` user parameters by `(role, canonical_expr)` so re-runs reuse
    # same-role params without cross-binding e.g. a 3.0 mm hole to `clean_fillet_r_3_0mm`.
    existing_clean_by_role_expr: Dict[Tuple[str, str], str] = {}
    for uname, uobj in existing_up_objs.items():
        if uname.startswith("clean_"):
            urole = _infer_clean_param_role(uname)
            uexpr = _canonical_expr_key(_safe_str(uobj, "expression"))
            if urole and uexpr and (urole, uexpr) not in existing_clean_by_role_expr:
                existing_clean_by_role_expr[(urole, uexpr)] = uname
    unhealthy_before = _count_unhealthy(design)
    promoted_here = 0
    rolled_back_here = 0

    for cand in candidates:
        up_name = str(cand.get("user_param_name") or "").strip()
        expr = str(cand.get("expression") or "").strip()
        targets = list(cand.get("targets") or [])
        if not up_name or not expr or not targets:
            continue
        cand_role = str(cand.get("role") or _infer_clean_param_role(up_name) or "").strip().lower()
        cand_expr_key = _canonical_expr_key(expr)
        if promote_cfg is True and up_name.startswith("clean_") and up_name not in existing_up_names and cand_role:
            reused = existing_clean_by_role_expr.get((cand_role, cand_expr_key))
            if reused:
                up_name = reused
        pending_targets = [
            tname for tname in targets
            if tname in all_params_by_name and _safe_str(all_params_by_name[tname], "expression").strip() != up_name
        ]
        if not pending_targets:
            continue

        was_preexisting_up = up_name in existing_up_names
        try:
            _sdk.ensure_user_params(design, {up_name: (expr, None, "Promoted by fusion-cad-cleanup")})
        except Exception as exc:
            receipt["warnings"].append(f"create UserParameter '{up_name}' failed: {exc}")
            continue

        bound_targets: List[str] = []
        for tname in pending_targets:
            mp = all_params_by_name[tname]
            old_expr = _safe_str(mp, "expression")
            old_val = float(_safe_getattr(mp, "value", 0.0) or 0.0)
            try:
                mp.expression = up_name
                new_val = float(_safe_getattr(mp, "value", 0.0) or 0.0)
                new_unhealthy = _count_unhealthy(design)
                if abs(new_val - old_val) > 1e-5 or new_unhealthy > unhealthy_before:
                    mp.expression = old_expr
                    rolled_back_here += 1
                    receipt["params_rolled_back"].append({
                        "param": tname,
                        "user_param": up_name,
                        "reason": (
                            f"value drift {old_val:.6f}->{new_val:.6f}"
                            if abs(new_val - old_val) > 1e-5
                            else f"unhealthy features increased {unhealthy_before}->{new_unhealthy}"
                        ),
                    })
                else:
                    bound_targets.append(tname)
            except Exception as exc:
                try:
                    mp.expression = old_expr
                except Exception:
                    pass
                rolled_back_here += 1
                receipt["params_rolled_back"].append({
                    "param": tname,
                    "user_param": up_name,
                    "reason": str(exc),
                })

        if bound_targets:
            promoted_here += len(bound_targets)
            existing_up_names.add(up_name)
            receipt["params_promoted"].append({
                "user_param_name": up_name,
                "expression": expr,
                "bound_count": len(bound_targets),
                "targets": bound_targets,
            })
        elif not was_preexisting_up:
            try:
                ups = _safe_getattr(design, "userParameters", None)
                up_obj = ups.itemByName(up_name) if ups is not None and hasattr(ups, "itemByName") else None
                if up_obj is not None and hasattr(up_obj, "deleteMe"):
                    up_obj.deleteMe()
            except Exception:
                pass

    return {"params_bound": promoted_here, "params_rolled_back": rolled_back_here}


def _pass_assign_materials(design: Any, mat_map: dict, receipt: dict, _sdk: Any) -> dict:
    """Pass D: Idempotently assign calibrated materials only when not already matched."""
    all_comps = getattr(design, "allComponents", None)
    comp_by_name = {_safe_str(c, "name"): c for c in _iter_coll(all_comps)}
    assigned_here = 0
    for comp_name, mat_name in mat_map.items():
        comp = comp_by_name.get(comp_name)
        if comp is None:
            receipt["warnings"].append(f"assign_materials: component '{comp_name}' not found")
            continue
        cur_mat = _safe_str(_safe_getattr(comp, "material", None), "name").strip()
        if cur_mat and cur_mat.lower() == str(mat_name).strip().lower():
            continue
        try:
            _sdk.assign_material(comp, mat_name)
            receipt["materials_assigned"].append({"component": comp_name, "material": mat_name})
            assigned_here += 1
        except Exception as exc:
            receipt["warnings"].append(f"material '{mat_name}' on '{comp_name}' failed: {exc}")
    return {"materials_assigned": assigned_here}


def _pass_rename_default_features(tl: Any, receipt: dict) -> dict:
    """Pass E: Idempotently rename default Fusion features/sketches to semantic names (leaf-safe + seeded counters)."""
    seq_counters: Dict[Tuple[str, str], int] = defaultdict(int)
    leaf_pairs = _iter_timeline_leaf_items(tl)
    # Seed counters from already-renamed `{PREFIX}_{COMP}_{NN}` entities so re-runs never collide or reset
    seeded_pat = re.compile(r"^([A-Z]{2,8})_(.+)_(\d{2,})$")
    for it, _ in leaf_pairs:
        try:
            ent = getattr(it, "entity", None)
            if ent is None:
                continue
            cur_name = _safe_str(ent, "name").strip()
            sm = seeded_pat.match(cur_name)
            if sm:
                p_tag, c_tag, num = sm.group(1), sm.group(2), int(sm.group(3))
                if num > seq_counters[(c_tag, p_tag)]:
                    seq_counters[(c_tag, p_tag)] = num
        except Exception:
            continue

    renamed_here = 0
    for it, _ in leaf_pairs:
        try:
            ent = getattr(it, "entity", None)
            if ent is None:
                continue
            cur_name = _safe_str(ent, "name").strip()
            m = _DEFAULT_FEAT_NAME_RE.match(cur_name)
            if not m:
                continue
            prefix = _FEAT_PREFIX_MAP.get(m.group(1).lower(), "FEAT")
            pcomp = getattr(ent, "parentComponent", None)
            comp_tag = _SAFE_PARAM_IDENT_RE.sub("_", _safe_str(pcomp, "name") or "Root").strip("_")[:24] or "Root"
            seq_counters[(comp_tag, prefix)] += 1
            new_name = f"{prefix}_{comp_tag}_{seq_counters[(comp_tag, prefix)]:02d}"
            if cur_name != new_name:
                ent.name = new_name
                receipt["features_renamed"] += 1
                renamed_here += 1
        except Exception:
            continue
    return {"features_renamed": renamed_here}


def _pass_group_timeline(design: Any, tl: Any, receipt: dict, _sdk: Any) -> dict:
    """Pass F: Idempotently group & collapse contiguous ungrouped root timeline runs."""
    total = int(getattr(tl, "count", 0) or 0)
    existing_group_names = set()
    runs: List[Tuple[int, int]] = []
    run_start: Optional[int] = None
    for i in range(total):
        try:
            it = tl.item(i)
        except Exception:
            continue
        is_grp = bool(getattr(it, "isGroup", False))
        if is_grp:
            g_existing = _safe_str(it, "name").strip()
            if g_existing:
                existing_group_names.add(g_existing)
        parent_grp = getattr(it, "parentGroup", None)
        if not is_grp and parent_grp is None:
            if run_start is None:
                run_start = i
        else:
            if run_start is not None:
                if i - 1 > run_start:
                    runs.append((run_start, i - 1))
                run_start = None
    if run_start is not None and total - 1 > run_start:
        runs.append((run_start, total - 1))

    created_here = 0
    for run_idx, (s_idx, e_idx) in enumerate(reversed(runs), start=1):
        seq = len(runs) - run_idx + 1
        gname = _infer_timeline_run_name(tl, s_idx, e_idx, seq)
        while gname in existing_group_names:
            seq += 1
            gname = _infer_timeline_run_name(tl, s_idx, e_idx, seq)
        try:
            grp = _sdk.safe_group_timeline(design, s_idx, e_idx, gname, collapse=True)
            if grp is not None:
                receipt["timeline_groups_created"].append(gname)
                existing_group_names.add(gname)
                created_here += 1
        except Exception as exc:
            receipt["warnings"].append(f"group [{s_idx}..{e_idx}] '{gname}' failed: {exc}")
    return {"groups_created": created_here}


def apply_in_place_cleanup(design: Any, plan: Optional[dict] = None) -> dict:
    """Step 3b: Execute deterministic, idempotent in-place native cleanup passes with structured pass deltas."""
    import audit_design as _ad
    import cad_sdk as _sdk

    t0 = time.perf_counter()
    cfg = dict(plan or {})
    root = design.rootComponent

    receipt: Dict[str, Any] = {
        "passes_applied": [],
        "pass_deltas": {},
        "xrefs_updated": [],
        "nested_xrefs_updated": [],
        "nested_xrefs_pending": [],
        "unhidden_items": [],
        "deleted_orphans": [],
        "already_absent_orphans": [],
        "grounded_base": None,
        "joints_added": [],
        "params_promoted": [],
        "params_rolled_back": [],
        "materials_assigned": [],
        "features_renamed": 0,
        "timeline_groups_created": [],
        "warnings": [],
    }

    if cfg.get("update_out_of_date_refs", True):
        receipt["passes_applied"].append("update_out_of_date_refs")
        receipt["pass_deltas"]["update_out_of_date_refs"] = _pass_update_xrefs(design, cfg, receipt)

    hyg = _scan_assembly_hygiene(design, _ad)
    receipt["pass_deltas"]["visibility_and_orphans"] = _pass_visibility_and_orphans(root, hyg, cfg, receipt)

    tl = _get_timeline_safe(design)
    if cfg.get("fix_grounding_and_joints", True):
        receipt["passes_applied"].append("fix_grounding_and_joints")
        receipt["pass_deltas"]["fix_grounding_and_joints"] = _pass_grounding_and_joints(design, root, tl, cfg, receipt, _ad, _sdk)

    promote_cfg = cfg.get("promote_parameters", False)
    if promote_cfg:
        receipt["passes_applied"].append("promote_parameters")
        receipt["pass_deltas"]["promote_parameters"] = _pass_promote_parameters(design, promote_cfg, receipt, _sdk)

    mat_map = cfg.get("assign_materials") or {}
    if isinstance(mat_map, dict) and mat_map:
        receipt["passes_applied"].append("assign_materials")
        receipt["pass_deltas"]["assign_materials"] = _pass_assign_materials(design, mat_map, receipt, _sdk)

    if cfg.get("rename_default_features", True) and tl is not None:
        receipt["passes_applied"].append("rename_default_features")
        receipt["pass_deltas"]["rename_default_features"] = _pass_rename_default_features(tl, receipt)

    if cfg.get("group_timeline", True) and tl is not None:
        receipt["passes_applied"].append("group_timeline")
        receipt["pass_deltas"]["group_timeline"] = _pass_group_timeline(design, tl, receipt, _sdk)

    receipt["verdict"] = "FAIL" if (receipt.get("warnings") or receipt.get("nested_xrefs_pending")) else "PASS"
    receipt["elapsed_s"] = round(time.perf_counter() - t0, 3)
    return receipt


def _infer_timeline_run_name(tl: Any, start_idx: int, end_idx: int, seq_num: int) -> str:
    """Pick a clean human-readable group name for a contiguous timeline run."""
    comp_counts: Dict[str, int] = defaultdict(int)
    for i in range(start_idx, end_idx + 1):
        try:
            it = tl.item(i)
            ent = getattr(it, "entity", None)
            pcomp = getattr(ent, "parentComponent", None)
            cname = _safe_str(pcomp, "name")
            if cname:
                comp_counts[cname] += 1
        except Exception:
            pass
    if comp_counts:
        dominant, cnt = max(comp_counts.items(), key=lambda kv: kv[1])
        if cnt >= max(1, (end_idx - start_idx + 1) // 2):
            safe = _SAFE_PARAM_IDENT_RE.sub("_", dominant).strip("_")[:36]
            if safe:
                return f"Clean_{safe}_{seq_num}"
    return f"Clean_Group_{seq_num}"


def _matches_edited_component(
    comp_low: str,
    occ_low: str,
    edited_set: set,
    *,
    body_name_low: str = "",
) -> bool:
    """Exact component/occurrence-segment/root-body match so e.g. 'Arm' never exempts 'AlarmMount'."""
    if not edited_set:
        return False
    if comp_low in edited_set or occ_low in edited_set or (body_name_low and body_name_low in edited_set):
        return True
    if occ_low:
        for seg in re.split(r"[+/]", occ_low):
            seg_s = seg.strip()
            if seg_s and (seg_s in edited_set or seg_s.split(":")[0].strip() in edited_set):
                return True
    return False


def _compare_fingerprints(
    before_fp: dict,
    after_fp: dict,
    *,
    edited_components: Optional[Sequence[str]] = None,
    deleted_orphans: Optional[Sequence[str]] = None,
    vol_tol_pct: float = DEFAULT_VOL_TOL_PCT,
    bbox_tol_mm: float = DEFAULT_BBOX_TOL_MM,
    com_tol_mm: float = DEFAULT_COM_TOL_MM,
) -> dict:
    """Fast (<0.1s) geometry invariance verification on untouched bodies (ZERO ASM XOR)."""
    edited_set = {str(c).strip().lower() for c in (edited_components or []) if str(c).strip()}
    deleted_set = {str(c).strip().lower() for c in (deleted_orphans or []) if str(c).strip()}
    b_bodies = before_fp.get("bodies") or {}
    a_bodies = after_fp.get("bodies") or {}

    checked = 0
    max_vol_pct = 0.0
    max_bbox_mm = 0.0
    max_com_mm = 0.0
    drifted: List[dict] = []
    missing: List[str] = []
    accounted_deleted: List[str] = []

    for key, bm in b_bodies.items():
        if not bm.get("is_solid", True):
            continue
        if not bm.get("effective_visible", bm.get("is_visible", True)):
            continue
        comp_low = str(bm.get("component") or "").lower()
        occ_low = str(bm.get("occ_path") or "").lower()
        is_root_body = key.lower().startswith("root::") or occ_low in ("", "root")
        root_bname_low = (
            str(bm.get("name") or key.split("::", 1)[-1]).strip().lower()
            if is_root_body
            else ""
        )
        if _matches_edited_component(comp_low, occ_low, edited_set, body_name_low=root_bname_low):
            continue

        am = a_bodies.get(key)
        if am is None:
            if key.lower() in deleted_set or _matches_edited_component(
                comp_low, occ_low, deleted_set, body_name_low=root_bname_low
            ):
                accounted_deleted.append(key)
            else:
                missing.append(key)
            continue

        checked += 1
        bv = float(bm.get("volume_cm3") or 0.0)
        av = float(am.get("volume_cm3") or 0.0)
        vol_pct = (abs(av - bv) / max(abs(bv), 1e-9)) * 100.0 if bv > 1e-9 else 0.0
        max_vol_pct = max(max_vol_pct, vol_pct)

        bb_delta = 0.0
        if bm.get("bbox_mm") and am.get("bbox_mm"):
            bb_delta = max(abs(a - b) for a, b in zip(am["bbox_mm"], bm["bbox_mm"]))
            max_bbox_mm = max(max_bbox_mm, bb_delta)

        com_delta = 0.0
        if bm.get("com_mm") and am.get("com_mm"):
            com_delta = math.sqrt(sum((a - b) ** 2 for a, b in zip(am["com_mm"], bm["com_mm"])))
            max_com_mm = max(max_com_mm, com_delta)

        if vol_pct > vol_tol_pct or bb_delta > bbox_tol_mm or com_delta > com_tol_mm:
            drifted.append({
                "body": key,
                "vol_delta_pct": round(vol_pct, 4),
                "bbox_delta_mm": round(bb_delta, 4),
                "com_delta_mm": round(com_delta, 4),
            })

    status = "PASS" if (not drifted and not missing) else "FAIL"
    return {
        "status": status,
        "untouched_bodies_checked": checked,
        "max_vol_delta_pct": round(max_vol_pct, 5),
        "max_bbox_delta_mm": round(max_bbox_mm, 4),
        "max_com_delta_mm": round(max_com_mm, 4),
        "missing_visible_bodies": missing[:15],
        "deleted_orphans_accounted": accounted_deleted[:15],
        "drifted_bodies": drifted[:15],
    }


def format_delta_markdown(report: dict) -> str:
    """Format a compact Before -> After markdown scorecard table."""
    delta = report.get("delta") or {}
    inv = report.get("geometry_invariance") or {}
    verdict = report.get("verdict", "UNKNOWN")
    lines = [
        f"### In-Place Cleanup Verdict: **{verdict}** (`{report.get('document_name', '')}`)",
        "",
        "| Metric | Before | After | Status |",
        "|---|---:|---:|---|",
    ]
    rows = [
        ("Unhealthy features", "unhealthy_features", "no_increase"),
        ("Out-of-date X-Refs", "out_of_date_references", "lower_better"),
        ("Ungrouped timeline items", "ungrouped_root_items", "lower_better"),
        ("Timeline groups", "timeline_group_count", "info"),
        ("Floating occurrences", "floating_occurrences", "lower_better"),
        ("Hidden COTS/fasteners", "hidden_cots_fasteners", "lower_better"),
        ("User parameters (`fx`)", "user_parameter_count", "info"),
        ("Solid interferences", "solid_interferences", "no_increase"),
        ("Fastener crashes", "fastener_crashes", "no_increase"),
        ("Keep-out violations", "keepout_violations", "no_increase"),
    ]
    for label, key, rule in rows:
        entry = delta.get(key) or {}
        b_val = entry.get("before", "-")
        a_val = entry.get("after", "-")
        status = "OK"
        if isinstance(b_val, (int, float)) and isinstance(a_val, (int, float)):
            if rule == "no_increase" and a_val > b_val:
                status = "REGRESSION"
            elif rule == "lower_better" and a_val < b_val:
                status = "IMPROVED"
            elif rule == "lower_better" and a_val > b_val:
                status = "REGRESSION"
        lines.append(f"| {label} | {b_val} | {a_val} | {status} |")

    lines.append(
        f"\n**Geometry invariance (untouched native B-Reps):** `{inv.get('status', 'UNKNOWN')}` "
        f"({inv.get('untouched_bodies_checked', 0)} bodies checked, "
        f"max ΔV={inv.get('max_vol_delta_pct', 0)}%, "
        f"max Δbbox={inv.get('max_bbox_delta_mm', 0)} mm, "
        f"max ΔCoM={inv.get('max_com_delta_mm', 0)} mm)"
    )
    if report.get("fail_reasons"):
        lines.append("\n**Fail reasons:**")
        for r in report["fail_reasons"]:
            lines.append(f"- {r}")
    return "\n".join(lines)


def verify_cleanup_delta(
    design: Any,
    before_or_path: Any = DEFAULT_BEFORE_PATH,
    *,
    edited_components: Optional[Sequence[str]] = None,
    deleted_orphans: Optional[Sequence[str]] = None,
    cleanup_receipt: Optional[dict] = None,
    sheet_path: str = DEFAULT_SHEET_PATH,
    report_path: str = DEFAULT_REPORT_PATH,
    up_axis: Any = (0.0, 0.0, 1.0),
    include_sheet: bool = True,
) -> dict:
    """Step 4: Re-audit cleaned document, compute Before -> After delta & geometry invariance."""
    t0 = time.perf_counter()
    if isinstance(before_or_path, str):
        with open(before_or_path, "r", encoding="utf-8") as fh:
            before = json.load(fh)
    elif isinstance(before_or_path, dict):
        before = before_or_path
    else:
        raise ValueError("before_or_path must be a JSON file path or dict from inspect_for_cleanup().")

    out_dir = os.path.dirname(os.path.abspath(report_path)) or DEFAULT_OUT_DIR
    after = inspect_for_cleanup(
        design,
        out_dir=out_dir,
        output_filename="audit_after.json",
        include_screenshot=False,
        up_axis=up_axis,
    )

    b_sum = before.get("summary") or {}
    a_sum = after.get("summary") or {}
    tracked_keys = (
        "unhealthy_features",
        "out_of_date_references",
        "ungrouped_root_items",
        "ungrouped_timeline_items",
        "timeline_group_count",
        "floating_occurrences",
        "hidden_cots_fasteners",
        "hidden_custom_orphans",
        "user_parameter_count",
        "solid_interferences",
        "fastener_crashes",
        "keepout_violations",
        "coaxial_misalignments",
        "failures",
        "dfm_findings",
        "check_errors",
    )
    delta = {
        k: {
            "before": b_sum.get(k, 0),
            "after": a_sum.get(k, 0),
            "change": (a_sum.get(k, 0) - b_sum.get(k, 0))
            if isinstance(a_sum.get(k), (int, float)) and isinstance(b_sum.get(k), (int, float))
            else None,
        }
        for k in tracked_keys
    }

    all_deleted_orphans: List[str] = list(deleted_orphans or [])
    if isinstance(cleanup_receipt, dict):
        for do_item in cleanup_receipt.get("deleted_orphans") or ():
            if isinstance(do_item, dict):
                tok = str(do_item.get("name") or do_item.get("key") or do_item.get("body") or "").strip()
            else:
                tok = str(do_item or "").strip()
            if tok and tok not in all_deleted_orphans:
                all_deleted_orphans.append(tok)

    invariance = _compare_fingerprints(
        before.get("before_fingerprint") or {},
        after.get("before_fingerprint") or {},
        edited_components=edited_components,
        deleted_orphans=all_deleted_orphans,
    )

    fail_reasons: List[str] = []
    if invariance["status"] != "PASS":
        fail_reasons.append(
            f"geometry_invariance FAIL (drifted={len(invariance['drifted_bodies'])}, "
            f"missing={len(invariance['missing_visible_bodies'])})"
        )
    after_check_errors = list(after.get("check_errors") or [])
    if after_check_errors or int(a_sum.get("check_errors", 0) or 0) > 0:
        sample = [
            f"{e.get('check', '?')}: {str(e.get('error', e))[:80]}"
            if isinstance(e, dict)
            else str(e)[:80]
            for e in after_check_errors[:4]
        ]
        err_cnt = max(len(after_check_errors), int(a_sum.get("check_errors", 0) or 0))
        fail_reasons.append(f"audit_check_errors: {err_cnt} error(s) in after-audit ({sample})")
    if isinstance(cleanup_receipt, dict):
        rcpt_verdict = str(cleanup_receipt.get("verdict") or "").upper()
        rcpt_pending = list(cleanup_receipt.get("nested_xrefs_pending") or [])
        if rcpt_verdict == "FAIL":
            rcpt_detail = list(cleanup_receipt.get("warnings") or [])[:3] or rcpt_pending[:3] or ["verdict=FAIL"]
            fail_reasons.append(f"cleanup_receipt FAIL: {rcpt_detail}")
        elif rcpt_pending:
            fail_reasons.append(
                f"cleanup_receipt unresolved nested_xrefs_pending ({len(rcpt_pending)}): {rcpt_pending[:3]}"
            )
    for reg_key, label in (
        ("unhealthy_features", "Unhealthy features increased"),
        ("out_of_date_references", "Out-of-date X-Refs increased"),
        ("solid_interferences", "Solid interferences increased"),
        ("fastener_crashes", "Fastener crashes increased"),
        ("keepout_violations", "Keep-out violations increased"),
    ):
        bv = int(b_sum.get(reg_key, 0) or 0)
        av = int(a_sum.get(reg_key, 0) or 0)
        if av > bv:
            fail_reasons.append(f"{label}: {bv} -> {av}")

    saved_sheet = None
    screenshot_error = None
    norm_up = _normalize_up_axis(up_axis)
    if include_sheet:
        try:
            import cad_sdk as _sdk
            if hasattr(_sdk, "capture_composite_sheet"):
                saved_sheet = _sdk.capture_composite_sheet(design, sheet_path, up_axis=norm_up)
        except Exception as exc:
            saved_sheet = None
            screenshot_error = str(exc)

    after_fp = after.get("clean_fingerprint")
    verdict = "PASS" if not fail_reasons else "FAIL"
    report = {
        "schema_version": 2,
        "mode": "in_place_native_cleanup",
        "verdict": verdict,
        "document_name": after.get("document_name"),
        "creation_id": after.get("creation_id"),
        "clean_fingerprint": str(after_fp) if after_fp is not None else "",
        "source_document_name": before.get("document_name"),
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "delta": delta,
        "deleted_orphans": all_deleted_orphans,
        "geometry_invariance": invariance,
        "check_errors": after_check_errors,
        "fail_reasons": fail_reasons,
        "artifacts": {
            "report_path": report_path,
            "clean_sheet_path": saved_sheet,
            "screenshot_error": screenshot_error,
            "before_json_path": before.get("artifacts", {}).get("before_json_path"),
        },
    }
    report["markdown_summary"] = format_delta_markdown(report)
    _atomic_write_json(report_path, report)
    return report

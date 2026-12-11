"""Surgical parametric timeline editing, causal stack-up inspection, and atomic parameter/feature mutation."""

from __future__ import annotations

from collections import Counter
from contextlib import contextmanager
import inspect
import math
import re
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple, Union

from _geom_math import (
    bboxes_overlap as _bboxes_overlap,
    is_cots_occ as _is_cots_occ,
    iter_timeline_leaves as _iter_timeline_leaves,
)

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # Allow pure-Python unit tests outside Fusion's embedded runtime
    adsk = None  # type: ignore

_IDENT_RE = re.compile(r"\b[A-Za-z_][A-Za-z0-9_]*\b")
_EXTRUDE_EXTENT_NAMES = {
    0: "OneSide",
    1: "TwoSides",
    2: "Symmetric",
}
_FEATURE_OP_NAMES = {
    0: "Join",
    1: "Cut",
    2: "Intersect",
    3: "NewBody",
    4: "NewComponent",
}


def _decode_enum(val, table: Dict[int, str]) -> str:
    try:
        return table.get(int(val), str(val))
    except Exception:
        return str(val)
_UNIT_TOKENS = frozenset({
    "mm", "cm", "m", "in", "ft", "deg", "rad", "ul",
    "sin", "cos", "tan", "asin", "acos", "atan", "sqrt", "abs", "min", "max", "floor", "ceil", "round", "pi",
})


# ---------------------------------------------------------------------------
# Pure-Python causal analysis & edit planning helpers (100% offline-testable)
# ---------------------------------------------------------------------------

def parse_expression_user_params(expr: str, known_user_params: Iterable[str]) -> List[str]:
    """Extract ordered `UserParameter` names referenced in a Fusion expression string."""
    known = set(known_user_params)
    if not expr or not known:
        return []
    out: List[str] = []
    seen: Set[str] = set()
    for tok in _IDENT_RE.findall(str(expr)):
        if tok in known and tok not in _UNIT_TOKENS and tok not in seen:
            seen.add(tok)
            out.append(tok)
    return out


_AXIS_MAP = {
    "x": (1.0, 0.0, 0.0), "+x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0),
    "y": (0.0, 1.0, 0.0), "+y": (0.0, 1.0, 0.0), "-y": (0.0, -1.0, 0.0),
    "z": (0.0, 0.0, 1.0), "+z": (0.0, 0.0, 1.0), "-z": (0.0, 0.0, -1.0),
}


def _unit_vec(v: Union[str, Sequence[float]]) -> Tuple[float, float, float]:
    if isinstance(v, str):
        hit = _AXIS_MAP.get(v.strip().lower())
        if hit is not None:
            return hit
        raise ValueError(f"Unknown axis string: {v!r}")
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        return (0.0, 0.0, 1.0)
    return (x / n, y / n, z / n)


def _project_bbox_interval(bbox_mm: Sequence[float], axis_xyz: Sequence[float]) -> Tuple[float, float]:
    """Return `(min_proj_mm, max_proj_mm)` of an AABB projected onto `axis_xyz`."""
    ux, uy, uz = _unit_vec(axis_xyz)
    vals = [
        x * ux + y * uy + z * uz
        for x in (float(bbox_mm[0]), float(bbox_mm[3]))
        for y in (float(bbox_mm[1]), float(bbox_mm[4]))
        for z in (float(bbox_mm[2]), float(bbox_mm[5]))
    ]
    return (min(vals), max(vals))


def _lateral_overlaps(
    bbox_a_mm: Sequence[float],
    bbox_b_mm: Sequence[float],
    axis_xyz: Sequence[float],
    pad_mm: float = 0.5,
) -> bool:
    """Return True if two AABBs overlap in the plane perpendicular to `axis_xyz`."""
    ux, uy, uz = _unit_vec(axis_xyz)
    ref = (1.0, 0.0, 0.0) if abs(ux) < 0.9 else (0.0, 1.0, 0.0)
    # u1 = normalize(u x ref)
    u1x = uy * ref[2] - uz * ref[1]
    u1y = uz * ref[0] - ux * ref[2]
    u1z = ux * ref[1] - uy * ref[0]
    u1 = _unit_vec((u1x, u1y, u1z))
    u2 = (
        uy * u1[2] - uz * u1[1],
        uz * u1[0] - ux * u1[2],
        ux * u1[1] - uy * u1[0],
    )
    for b_ax in (u1, u2):
        a0, a1 = _project_bbox_interval(bbox_a_mm, b_ax)
        b0, b1 = _project_bbox_interval(bbox_b_mm, b_ax)
        if a1 + pad_mm < b0 or b1 + pad_mm < a0:
            return False
    return True


def classify_neighbor_stack_relation(
    target_bbox_mm: Sequence[float],
    neighbor_bbox_mm: Sequence[float],
    axis_xyz: Sequence[float],
    *,
    neighbor_name: str = "",
    measured_gap_mm: Optional[float] = None,
    shared_user_params: Sequence[str] = (),
    neighbor_datum_params: Sequence[str] = (),
    neighbor_is_grounded: bool = False,
    joint_kind: Optional[str] = None,
    contact_tol_mm: float = 0.15,
    near_pad_mm: float = 2.0,
) -> Optional[dict]:
    """Classify a neighbor's axial contact and propagation mode along `±axis_xyz`, or None if disjoint/far."""
    if not _lateral_overlaps(target_bbox_mm, neighbor_bbox_mm, axis_xyz, pad_mm=0.5):
        return None

    t0, t1 = _project_bbox_interval(target_bbox_mm, axis_xyz)
    n0, n1 = _project_bbox_interval(neighbor_bbox_mm, axis_xyz)

    # Signed axial separation along +axis and -axis
    gap_plus = n0 - t1   # neighbor lies on +axis side if >= -0.05
    gap_minus = t0 - n1  # neighbor lies on -axis side if >= -0.05

    if gap_plus >= -0.05 and gap_plus >= gap_minus:
        side = "+axis"
        axial_gap = gap_plus
    elif gap_minus >= -0.05 and gap_minus > gap_plus:
        side = "-axis"
        axial_gap = gap_minus
    else:
        # Axially overlapping (e.g. coaxial screw passing through or recessed pocket)
        side = "overlapping"
        axial_gap = max(gap_plus, gap_minus)

    eff_gap = float(measured_gap_mm) if measured_gap_mm is not None else float(axial_gap)
    if side != "overlapping" and eff_gap > float(near_pad_mm):
        return None

    if side == "overlapping":
        contact_kind = "overlapping"
    elif eff_gap <= float(contact_tol_mm):
        contact_kind = "contact"
    else:
        contact_kind = "near"

    jk = str(joint_kind or "").lower()
    if shared_user_params:
        propagation = "driven_by_same_param"
        auto_follows = True
    elif jk in ("face_to_face_joint", "planar_joint", "joint"):
        propagation = "face_to_face_joint"
        auto_follows = not neighbor_is_grounded
    elif neighbor_datum_params:
        propagation = "driven_by_datum_plane"
        auto_follows = False
    elif neighbor_is_grounded:
        propagation = "grounded_frame"
        auto_follows = False
    else:
        propagation = "as_built_joint_or_origin"
        auto_follows = False

    requires_prop = (contact_kind == "contact") and (not auto_follows)
    return {
        "neighbor": neighbor_name,
        "side": side,
        "contact_kind": contact_kind,
        "gap_mm": round(eff_gap, 3),
        "propagation": propagation,
        "auto_follows": auto_follows,
        "requires_stack_propagation": requires_prop,
        "shared_user_params": list(shared_user_params),
        "neighbor_datum_params": list(neighbor_datum_params),
        "neighbor_is_grounded": bool(neighbor_is_grounded),
    }


def detect_fixed_depth_hole_risks(
    holes: Sequence[dict],
    old_thickness_mm: float,
    new_thickness_mm: float,
) -> List[dict]:
    """Flag fixed-distance holes that turn blind on thickening or break through / leave <1.2 mm floor on thinning."""
    risks: List[dict] = []
    old_t = float(old_thickness_mm)
    new_t = float(new_thickness_mm)
    for h in holes:
        ext = str(h.get("extent_type") or "").lower()
        if "through" in ext or "all" in ext:
            continue
        depth = h.get("depth_mm")
        if depth is None:
            continue
        d = float(depth)
        name = str(h.get("feature_name") or h.get("name") or "Hole")
        if new_t > old_t + 1e-4:
            if d >= old_t - 0.1 and new_t > d + 0.05:
                risks.append({
                    "feature": name,
                    "kind": "through_hole_becomes_blind",
                    "severity": "FAIL",
                    "hole_depth_mm": round(d, 3),
                    "old_thickness_mm": round(old_t, 3),
                    "new_thickness_mm": round(new_t, 3),
                    "msg": f"Fixed hole '{name}' (depth={d:.2f} mm) becomes blind at {new_t:.2f} mm (was {old_t:.2f} mm); update depth or use ThroughAll.",
                })
        elif new_t < old_t - 1e-4:
            if d < old_t - 0.5 and (new_t - d) < 1.2:
                risks.append({
                    "feature": name,
                    "kind": "blind_hole_breakthrough_risk",
                    "severity": "FAIL" if (new_t - d) <= 0.1 else "WARN",
                    "hole_depth_mm": round(d, 3),
                    "remaining_floor_mm": round(new_t - d, 3),
                    "msg": f"Blind hole '{name}' (depth={d:.2f} mm) leaves {new_t - d:.2f} mm floor at {new_t:.2f} mm.",
                })
    return risks


def plan_parameter_edit(
    param_info: dict,
    *,
    new_value_mm: Optional[float] = None,
    delta_mm: Optional[float] = None,
    new_expr: Optional[str] = None,
    target_components: Sequence[str] = (),
    decouple_shared: bool = False,
) -> dict:
    """Select the safest parametric edit strategy without breaking `fx` links or mutating shared components."""
    cur_val = float(param_info.get("value_mm") or 0.0)
    if new_expr is not None:
        expr_out = str(new_expr).strip()
        target_val = None
    elif new_value_mm is not None:
        target_val = float(new_value_mm)
        expr_out = f"{target_val:.4g} mm"
    elif delta_mm is not None:
        target_val = cur_val + float(delta_mm)
        expr_out = f"{target_val:.4g} mm"
    else:
        raise ValueError("plan_parameter_edit requires one of new_value_mm, delta_mm, or new_expr.")

    if target_val is not None and target_val <= 0.0 and not param_info.get("allow_non_positive"):
        return {
            "strategy": "REJECTED_NON_POSITIVE",
            "reason": f"Computed parameter value {target_val:.3f} mm <= 0.",
        }

    up_list = list(param_info.get("upstream_user_params") or [])
    model_param = str(param_info.get("model_param") or "")
    target_set = {str(c).lower() for c in target_components}
    other_deps = [
        str(d) for d in (param_info.get("other_dependents") or [])
        if str(d).lower() not in target_set
    ]

    raw_expr = str(param_info.get("expression") or "").strip()
    if len(up_list) == 1 and raw_expr.lstrip("+- ").strip("()") == up_list[0]:
        up_name = up_list[0]
        if other_deps and not decouple_shared:
            return {
                "strategy": "BLOCKED_SHARED_USER_PARAM",
                "user_param": up_name,
                "other_dependents": other_deps,
                "reason": f"UserParameter '{up_name}' also drives {other_deps}; pass decouple_shared=True or confirm global edit.",
            }
        if other_deps and decouple_shared:
            return {
                "strategy": "decouple_model_parameter",
                "param_name": model_param,
                "former_user_param": up_name,
                "new_expr": expr_out,
                "other_dependents_preserved": other_deps,
            }
        return {
            "strategy": "update_user_parameter",
            "param_name": up_name,
            "new_expr": expr_out,
        }

    if up_list and new_expr is None:
        return {
            "strategy": "COMPOUND_FORMULA_CONFIRM",
            "model_param": model_param,
            "current_expression": raw_expr,
            "upstream_user_params": up_list,
            "proposed_literal": expr_out,
            "reason": f"ModelParameter '{model_param}' uses formula '{raw_expr}' ({up_list}); pass new_expr or edit upstream UserParameter.",
        }

    return {
        "strategy": "update_model_parameter",
        "param_name": model_param,
        "new_expr": expr_out,
    }


# ---------------------------------------------------------------------------
# Fusion Runtime Helpers & Verbs
# ---------------------------------------------------------------------------

def _bbox_mm_from_adsk(bb) -> List[float]:
    return [
        round(bb.minPoint.x * 10.0, 3),
        round(bb.minPoint.y * 10.0, 3),
        round(bb.minPoint.z * 10.0, 3),
        round(bb.maxPoint.x * 10.0, 3),
        round(bb.maxPoint.y * 10.0, 3),
        round(bb.maxPoint.z * 10.0, 3),
    ]


def _bbox_cm_from_adsk(bb) -> List[float]:
    return [
        float(bb.minPoint.x),
        float(bb.minPoint.y),
        float(bb.minPoint.z),
        float(bb.maxPoint.x),
        float(bb.maxPoint.y),
        float(bb.maxPoint.z),
    ]


def _visible_solid_bodies_with_bb_cm(occ) -> List[Tuple[Any, Optional[List[float]]]]:
    """Return `[(body, bbox_cm_or_None), ...]` for visible solid bodies of `occ`."""
    out: List[Tuple[Any, Optional[List[float]]]] = []
    bodies = getattr(occ, "bRepBodies", None)
    if bodies is None:
        return out
    for bi in range(bodies.count):
        b = bodies.item(bi)
        if not (getattr(b, "isSolid", True) and getattr(b, "isVisible", True)):
            continue
        bb_cm = None
        bb_raw = getattr(b, "boundingBox", None)
        if bb_raw is not None:
            try:
                bb_cm = _bbox_cm_from_adsk(bb_raw)
            except Exception:
                bb_cm = None
        out.append((b, bb_cm))
    return out


def _safe_param_mm(param, default: Optional[float] = None) -> Optional[float]:
    """Read parameter value using `cad_sdk.param_mm` so unitless/degree/text params are never blindly scaled by 10."""
    try:
        import cad_sdk as _sdk
        return _sdk.param_mm(param, default=default)
    except Exception:
        try:
            v = getattr(param, "value", None)
            return float(v) * 10.0 if isinstance(v, (int, float)) and not isinstance(v, bool) else default
        except Exception:
            return default


def _safe_tl_index(tl_obj) -> Optional[int]:
    """Read `TimelineObject.index` safely (Fusion throws `InternalValidationError: res >= 0` inside collapsed groups)."""
    try:
        idx = tl_obj.index
        return int(idx) if idx is not None and int(idx) >= 0 else None
    except Exception:
        return None


def _build_timeline_token_index(design) -> Dict[str, Tuple[Optional[int], Optional[str], Optional[int]]]:
    """Build `{entityToken: (timeline_index, group_name, group_slot)}` ONCE in O(T) (handles collapsed and expanded groups)."""
    tl = design.timeline
    index_map: Dict[str, Tuple[Optional[int], Optional[str], Optional[int]]] = {}
    for i in range(tl.count):
        item = tl.item(i)
        if getattr(item, "isGroup", False):
            grp = adsk.fusion.TimelineGroup.cast(item) if adsk is not None else item
            gname = getattr(grp, "name", None)
            for k in range(grp.count):
                sub = grp.item(k)
                ent = getattr(sub, "entity", None)
                tok = getattr(ent, "entityToken", None) if ent is not None else None
                if tok and tok not in index_map:
                    index_map[tok] = (_safe_tl_index(sub), gname, k)
        else:
            ent = getattr(item, "entity", None)
            tok = getattr(ent, "entityToken", None) if ent is not None else None
            if tok and tok not in index_map:
                idx = _safe_tl_index(item)
                pg = getattr(item, "parentGroup", None)
                gname = getattr(pg, "name", None) if pg is not None else None
                index_map[tok] = (idx if idx is not None else i, gname, None)
    return index_map


def _collect_timeline_entity_tokens(design) -> Set[str]:
    """Snapshot entityTokens of all current timeline leaves for Tier-3 mid-timeline rollback."""
    toks: Set[str] = set()
    for leaf, _grp in _iter_timeline_leaves(design.timeline):
        ent = getattr(leaf, "entity", None)
        tok = getattr(ent, "entityToken", None) if ent is not None else None
        if tok:
            toks.add(str(tok))
    return toks


def _snapshot_timeline_state(design) -> dict:
    """Capture pre-edit timeline identity (tokens, object refs/ids, counts, marker) for safe Tier-3 rollback."""
    tl = design.timeline
    tl_count = int(getattr(tl, "count", 0) or 0)
    marker_pos = int(getattr(tl, "markerPosition", tl_count))
    leaves = _iter_timeline_leaves(tl)
    tokens: Set[str] = set()
    leaf_ids: Set[int] = set()
    entity_ids: Set[int] = set()
    top_item_ids: Set[int] = set()
    pre_refs: List[Any] = []
    untokened_counts: Counter = Counter()

    for i in range(tl_count):
        try:
            it = tl.item(i)
            top_item_ids.add(id(it))
            pre_refs.append(it)
        except Exception:
            pass

    for leaf, grp in leaves:
        leaf_ids.add(id(leaf))
        pre_refs.append(leaf)
        ent = getattr(leaf, "entity", None)
        if ent is not None:
            entity_ids.add(id(ent))
            pre_refs.append(ent)
        tok = getattr(ent, "entityToken", None) if ent is not None else None
        if tok:
            tokens.add(str(tok))
        else:
            gname = getattr(grp, "name", None) if grp is not None else None
            untokened_counts[(str(getattr(leaf, "name", "") or ""), gname)] += 1

    return {
        "tl_count": tl_count,
        "leaf_count": len(leaves),
        "marker_position": marker_pos,
        "was_at_end": marker_pos >= tl_count,
        "tokens": tokens,
        "leaf_ids": leaf_ids,
        "entity_ids": entity_ids,
        "top_item_ids": top_item_ids,
        "untokened_counts": untokened_counts,
        "pre_refs": pre_refs,
    }


def _try_delete_timeline_entity(obj, method_name: str) -> bool:
    """Invoke a Fusion delete method and treat explicit `False` or raised exceptions as failure."""
    fn = getattr(obj, method_name, None)
    if not callable(fn):
        return False
    try:
        res = fn()
        return res is not False
    except Exception:
        return False


def _rollback_added_timeline_items(
    design,
    tl_before: int,
    tokens_before: Set[str],
    *,
    pre_snapshot: Optional[dict] = None,
) -> int:
    """Roll back timeline features added by an edit_fn without ever tail-truncating pre-existing features."""
    tl = design.timeline
    eff_tokens = set(tokens_before or ())
    if pre_snapshot is not None:
        eff_tokens |= set(pre_snapshot.get("tokens") or ())
    leaf_ids_before: Set[int] = set(pre_snapshot.get("leaf_ids") or ()) if pre_snapshot is not None else set()
    entity_ids_before: Set[int] = set(pre_snapshot.get("entity_ids") or ()) if pre_snapshot is not None else set()
    top_item_ids_before: Set[int] = set(pre_snapshot.get("top_item_ids") or ()) if pre_snapshot is not None else set()
    remaining_untokened: Counter = Counter(pre_snapshot.get("untokened_counts") or {}) if pre_snapshot is not None else Counter()

    # Classify leaves into pre-existing vs newly added (pass 1: exact token or object id; pass 2: untokened multiset)
    leaves = _iter_timeline_leaves(tl)
    is_preexisting: List[Optional[bool]] = [None] * len(leaves)
    for idx, (leaf, grp) in enumerate(leaves):
        ent = getattr(leaf, "entity", None)
        tok = getattr(ent, "entityToken", None) if ent is not None else None
        if tok:
            is_preexisting[idx] = (str(tok) in eff_tokens)
        elif pre_snapshot is not None:
            if id(leaf) in leaf_ids_before or (ent is not None and id(ent) in entity_ids_before):
                is_preexisting[idx] = True
                gname = getattr(grp, "name", None) if grp is not None else None
                sig = (str(getattr(leaf, "name", "") or ""), gname)
                if remaining_untokened[sig] > 0:
                    remaining_untokened[sig] -= 1
    if pre_snapshot is not None:
        for idx, (leaf, grp) in enumerate(leaves):
            if is_preexisting[idx] is not None:
                continue
            gname = getattr(grp, "name", None) if grp is not None else None
            sig = (str(getattr(leaf, "name", "") or ""), gname)
            if remaining_untokened[sig] > 0:
                remaining_untokened[sig] -= 1
                is_preexisting[idx] = True
            else:
                is_preexisting[idx] = False

    removed = 0
    to_delete = []
    for idx in range(len(leaves) - 1, -1, -1):
        if is_preexisting[idx] is False:
            leaf, _grp = leaves[idx]
            ent = getattr(leaf, "entity", None)
            to_delete.append((leaf, ent))

    for leaf, ent in to_delete:
        deleted = False
        if ent is not None:
            deleted = _try_delete_timeline_entity(ent, "deleteMe")
        if not deleted:
            deleted = _try_delete_timeline_entity(leaf, "deleteObject")
        if not deleted:
            deleted = _try_delete_timeline_entity(leaf, "deleteMe")
        if deleted:
            removed += 1

    # 2. Tail-truncation fallback ONLY when the edit explicitly appended at the tail
    #    (marker was at end AND zero pre-existing items appear at or after tl_before).
    if int(tl.count) > tl_before:
        was_at_end = bool(pre_snapshot.get("was_at_end", True)) if pre_snapshot is not None else True
        tail_has_preexisting = False
        if was_at_end:
            for ti in range(tl_before, int(tl.count)):
                try:
                    top_item = tl.item(ti)
                except Exception:
                    tail_has_preexisting = True
                    break
                if pre_snapshot is not None and id(top_item) in top_item_ids_before:
                    tail_has_preexisting = True
                    break
                sub_items = []
                if getattr(top_item, "isGroup", False):
                    grp = adsk.fusion.TimelineGroup.cast(top_item) if adsk is not None else top_item
                    g_cnt = int(getattr(grp, "count", 0) or 0)
                    for k in range(g_cnt):
                        sub_items.append((grp.item(k), getattr(grp, "name", None)))
                else:
                    sub_items.append((top_item, None))
                for sub_leaf, gname in sub_items:
                    ent = getattr(sub_leaf, "entity", None)
                    tok = getattr(ent, "entityToken", None) if ent is not None else None
                    if tok and str(tok) in eff_tokens:
                        tail_has_preexisting = True
                        break
                    if pre_snapshot is not None:
                        if id(sub_leaf) in leaf_ids_before or (ent is not None and id(ent) in entity_ids_before):
                            tail_has_preexisting = True
                            break
                        sig = (str(getattr(sub_leaf, "name", "") or ""), gname)
                        if (not tok) and pre_snapshot.get("untokened_counts", Counter()).get(sig, 0) > 0:
                            # Guard against SWIG re-wrapped untokened pre-existing tail item
                            tail_has_preexisting = True
                            break
                if tail_has_preexisting:
                    break
        if was_at_end and not tail_has_preexisting:
            try:
                import cad_compiler as _cc
                before_c = int(tl.count)
                _cc._rollback_timeline_range(design, tl_before)
                removed += max(0, before_c - int(tl.count))
            except Exception:
                pass
    return removed


def _restore_timeline_marker(tl, orig_marker: int, was_at_end: bool, expanded_groups: Sequence[Any], *, refresh_ui: bool = False) -> None:
    """Shared finally-block helper to restore timeline marker position and re-collapse expanded groups."""
    def _recollapse() -> None:
        for grp in reversed(list(expanded_groups)):
            try:
                if not getattr(grp, "isCollapsed", True):
                    grp.isCollapsed = True
            except Exception:
                pass

    try:
        if was_at_end:
            if hasattr(tl, "moveToEnd"):
                tl.moveToEnd()
            else:
                tl.markerPosition = int(tl.count)
        else:
            # Re-collapse expanded groups BEFORE restoring mid-timeline orig_marker so
            # orig_marker maps back into the original collapsed index space.
            _recollapse()
            tl.markerPosition = min(int(tl.count), max(0, orig_marker))
    finally:
        _recollapse()
        if refresh_ui and adsk is not None:
            adsk.doEvents()


def _resolve_target_components(design, target) -> Tuple[List[Any], Dict[str, List[Any]]]:
    """
    Resolve `target` (string substring, list of strings, Component, or Occurrence) into
    `(matched_components, occs_by_comp_id)`.
    """
    root = design.rootComponent
    occs_by_cid: Dict[str, List[Any]] = {}
    comp_by_cid: Dict[str, Any] = {}
    all_occs = root.allOccurrences
    for i in range(all_occs.count):
        o = all_occs.item(i)
        c = o.component
        occs_by_cid.setdefault(c.id, []).append(o)
        comp_by_cid[c.id] = c

    if isinstance(target, (str,)):
        selectors = [target]
    elif hasattr(target, "bRepBodies") or hasattr(target, "component"):
        selectors = [target]
    else:
        selectors = list(target)

    matched: List[Any] = []
    seen_cids: Set[str] = set()

    for sel in selectors:
        if isinstance(sel, str):
            needle = sel.strip().lower()
            if not needle:
                continue
            # Check exact component name first, then substring match across components & occurrences
            exact_hits = [c for c in comp_by_cid.values() if c.name.lower() == needle]
            if not exact_hits and root.name.lower() == needle:
                exact_hits = [root]
            cands = exact_hits if exact_hits else [
                c for cid, c in comp_by_cid.items()
                if needle in c.name.lower() or any(needle in o.name.lower() for o in occs_by_cid.get(cid, ()))
            ]
            # If both visible local custom components and hidden linked COTS copies share the same name
            # (e.g. a custom `Top Gearbox` replacing a hidden COTS sub-part), prefer the visible local ones!
            if len(cands) > 1:
                local_vis = [
                    c for c in cands
                    if any(
                        (not _is_cots_occ(o)) and o.isVisible and o.isLightBulbOn
                        for o in occs_by_cid.get(c.id, ())
                    )
                ]
                if local_vis:
                    cands = local_vis
            if not cands and needle in root.name.lower():
                cands = [root]
            for c in cands:
                if c.id not in seen_cids:
                    seen_cids.add(c.id)
                    matched.append(c)
        else:
            c = getattr(sel, "component", sel)
            if c.id not in seen_cids:
                seen_cids.add(c.id)
                matched.append(c)

    return matched, occs_by_cid


def _index_user_param_dependents(design) -> Dict[str, List[str]]:
    """Map each `UserParameter.name` -> sorted list of component names whose features/sketches depend on it."""
    dep_map: Dict[str, Set[str]] = {}
    ups = design.userParameters
    for i in range(ups.count):
        up = ups.item(i)
        comps: Set[str] = set()
        try:
            deps = up.dependentParameters
            for di in range(deps.count):
                mp = deps.item(di)
                cr = getattr(mp, "createdBy", None)
                pc = getattr(cr, "parentComponent", None) if cr is not None else None
                if pc is not None:
                    comps.add(pc.name)
        except Exception:
            pass
        dep_map[up.name] = comps
    return {k: sorted(v) for k, v in dep_map.items()}


def _extract_extrude_axis_and_span(feat, occ_transform=None) -> Tuple[Optional[List[float]], Optional[List[float]]]:
    """Infer world-space extrude axis and `[min_mm, max_mm]` span along it from an `ExtrudeFeature`."""
    try:
        faces = feat.endFaces
        if faces is None or faces.count == 0:
            faces = feat.startFaces
        if faces is not None and faces.count > 0:
            f0 = faces.item(0)
            ok, n = f0.evaluator.getNormalAtPoint(f0.pointOnFace)
            if ok:
                n = n.copy()
                if occ_transform is not None:
                    n.transformBy(occ_transform)
                n.normalize()
                axis = [round(n.x, 4), round(n.y, 4), round(n.z, 4)]
                # Compute span across startFaces & endFaces
                pts_proj: List[float] = []
                for fcoll in (feat.startFaces, feat.endFaces):
                    if fcoll is None:
                        continue
                    for fi in range(fcoll.count):
                        p = fcoll.item(fi).pointOnFace.copy()
                        if occ_transform is not None:
                            p.transformBy(occ_transform)
                        pts_proj.append((p.x * axis[0] + p.y * axis[1] + p.z * axis[2]) * 10.0)
                span = [round(min(pts_proj), 3), round(max(pts_proj), 3)] if pts_proj else None
                return axis, span
    except Exception:
        pass
    return None, None


def inspect_edit_target(
    design,
    target,
    *,
    axis: Optional[Sequence[float]] = None,
    contact_pad_mm: float = 2.0,
    max_items: int = 20,
) -> dict:
    """Inspect a target's editability, feature/parameter lineage, fixed holes, face-hosted sketches, and axial stack-up (`readOnly: true`)."""
    doc = design.parentDocument
    root = design.rootComponent
    is_parametric = (
        design.designType == adsk.fusion.DesignTypes.ParametricDesignType
        if adsk is not None else True
    )
    matched_comps, occs_by_cid = _resolve_target_components(design, target)
    up_names = [design.userParameters.item(i).name for i in range(design.userParameters.count)]
    up_dependents = _index_user_param_dependents(design)
    tl_token_index = _build_timeline_token_index(design)

    blockers: List[str] = []
    warnings: List[str] = []
    if not is_parametric:
        blockers.append("DIRECT_MODELING_ONLY: Direct Modeling mode (no timeline); re-master with fusion-cad-cleanup.")
    if not matched_comps:
        blockers.append(f"TARGET_NOT_FOUND: No component/occurrence matched {target!r}.")

    comp_summaries: List[dict] = []
    features_out: List[dict] = []
    fixed_holes_out: List[dict] = []
    target_comp_names: Set[str] = {c.name for c in matched_comps}
    target_comp_ids: Set[str] = {c.id for c in matched_comps}
    target_user_params: Set[str] = set()
    inferred_axis: Optional[Tuple[float, float, float]] = _unit_vec(axis) if axis is not None else None
    target_occs_all: List[Any] = []

    for comp in matched_comps:
        occs = occs_by_cid.get(comp.id, [])
        target_occs_all.extend(occs)
        is_linked = any(bool(_is_cots_occ(o)) for o in occs)
        if is_linked:
            blockers.append(f"CANNOT_EDIT_LINKED: '{comp.name}' is externally linked; edit in source doc or get approval to break link.")

        feats = comp.features
        bf_count = feats.baseFeatures.count if hasattr(feats, "baseFeatures") else 0
        if bf_count > 0:
            blockers.append(f"BASE_FEATURE_NO_HISTORY: '{comp.name}' has {bf_count} BaseFeature(s); re-master with fusion-cad-cleanup.")

        mirror_sources = []
        for coll_name in ("mirrorFeatures", "rectangularPatternFeatures", "circularPatternFeatures"):
            coll = getattr(feats, coll_name, None)
            if coll is not None:
                for fi in range(coll.count):
                    mirror_sources.append({"type": coll_name, "name": coll.item(fi).name})

        # Compute union world bbox across visible occurrences (falling back to hidden occ / component bodies)
        bbs = []
        vis_occs = [o for o in occs if o.isVisible and o.isLightBulbOn]
        for o in (vis_occs or occs):
            try:
                bbs.append(_bbox_mm_from_adsk(o.boundingBox))
            except Exception:
                pass
        if not bbs and comp.bRepBodies.count > 0:
            for bi in range(comp.bRepBodies.count):
                b = comp.bRepBodies.item(bi)
                if b.isSolid:
                    bbs.append(_bbox_mm_from_adsk(b.boundingBox))

        union_bb = (
            [
                min(b[0] for b in bbs), min(b[1] for b in bbs), min(b[2] for b in bbs),
                max(b[3] for b in bbs), max(b[4] for b in bbs), max(b[5] for b in bbs),
            ]
            if bbs else None
        )
        size_mm = (
            [round(union_bb[3] - union_bb[0], 3), round(union_bb[4] - union_bb[1], 3), round(union_bb[5] - union_bb[2], 3)]
            if union_bb else None
        )

        # Inspect defining features on `comp`
        first_xform = occs[0].transform2 if occs else None
        group_names: Set[str] = set()

        def _record_param(feat, ftype: str, extent_type: str, mp, extra: Optional[dict] = None):
            if mp is None:
                return
            ftok = getattr(feat, "entityToken", None)
            tl_idx, gname, gslot = tl_token_index.get(ftok, (None, None, None))
            if gname:
                group_names.add(gname)
            expr = str(getattr(mp, "expression", "") or "")
            raw_mm = _safe_param_mm(mp, default=0.0)
            val_mm = round(float(raw_mm if raw_mm is not None else 0.0), 3)
            ups = parse_expression_user_params(expr, up_names)
            target_user_params.update(ups)
            other_deps: Set[str] = set()
            for u in ups:
                for dep_c in up_dependents.get(u, ()):
                    if dep_c not in target_comp_names:
                        other_deps.add(dep_c)
            rec = {
                "component": comp.name,
                "timeline_index": tl_idx,
                "group_name": gname,
                "group_slot": gslot,
                "entity_token": ftok,
                "feature_name": feat.name,
                "feature_type": ftype,
                "extent_type": extent_type,
                "model_param": mp.name,
                "expression": expr,
                "value_mm": val_mm,
                "upstream_user_params": ups,
                "other_dependents": sorted(other_deps),
            }
            if extra:
                rec.update(extra)
            features_out.append(rec)

        # ExtrudeFeatures
        if hasattr(feats, "extrudeFeatures"):
            for ei in range(feats.extrudeFeatures.count):
                ef = feats.extrudeFeatures.item(ei)
                if ef.isSuppressed:
                    continue
                ex_axis, ex_span = _extract_extrude_axis_and_span(ef, first_xform)
                if inferred_axis is None and ex_axis is not None:
                    inferred_axis = _unit_vec(ex_axis)
                ext_type = _decode_enum(getattr(ef, "extentType", ""), _EXTRUDE_EXTENT_NAMES)
                e1 = getattr(ef, "extentOne", None)
                d1 = getattr(e1, "distance", None) if e1 is not None else None
                op_name = _decode_enum(getattr(ef, "operation", ""), _FEATURE_OP_NAMES)
                extra = {"operation": op_name}
                if ex_axis is not None:
                    extra["extrude_axis_world"] = ex_axis
                if ex_span is not None:
                    extra["face_span_mm"] = ex_span
                # Also capture start offset parameter if OffsetStartDefinition
                se = getattr(ef, "startExtent", None)
                if se is not None and hasattr(se, "offset") and getattr(se, "offset", None) is not None:
                    so = se.offset
                    extra["start_offset_param"] = so.name
                    extra["start_offset_expr"] = str(so.expression)
                    so_mm = _safe_param_mm(so, default=0.0)
                    extra["start_offset_mm"] = round(float(so_mm if so_mm is not None else 0.0), 3)
                if d1 is not None:
                    _record_param(ef, "ExtrudeFeature", ext_type, d1, extra=extra)
                e2 = getattr(ef, "extentTwo", None)
                d2 = getattr(e2, "distance", None) if e2 is not None else None
                if d2 is not None:
                    _record_param(ef, "ExtrudeFeature(Side2)", ext_type, d2, extra=extra)

        # HoleFeatures (also record fixed-distance holes for blind-pocket detection!)
        if hasattr(feats, "holeFeatures"):
            for hi in range(feats.holeFeatures.count):
                hf = feats.holeFeatures.item(hi)
                if hf.isSuppressed:
                    continue
                ext_def = getattr(hf, "extentDefinition", None)
                ext_cls = ext_def.objectType.split("::")[-1] if ext_def is not None else "Unknown"
                is_thru = "ThroughAll" in ext_cls
                dia_p = getattr(hf, "holeDiameter", None)
                dep_p = getattr(ext_def, "distance", None) if ext_def is not None else None
                dia_mm = _safe_param_mm(dia_p)
                dep_mm = _safe_param_mm(dep_p)
                h_rec = {
                    "component": comp.name,
                    "feature_name": hf.name,
                    "extent_type": "ThroughAll" if is_thru else ext_cls,
                    "dia_mm": round(float(dia_mm), 3) if dia_mm is not None else None,
                    "depth_mm": round(float(dep_mm), 3) if dep_mm is not None else None,
                    "depth_param": dep_p.name if dep_p is not None else None,
                }
                if not is_thru:
                    fixed_holes_out.append(h_rec)
                if dia_p is not None:
                    _record_param(hf, "HoleFeature(Dia)", h_rec["extent_type"], dia_p)
                if dep_p is not None:
                    _record_param(hf, "HoleFeature(Depth)", h_rec["extent_type"], dep_p)

        # Fillet / Chamfer features (extract radius/distance parameters when exposed; fallback to summary)
        for cname, ftype in (("filletFeatures", "FilletFeature"), ("chamferFeatures", "ChamferFeature")):
            coll = getattr(feats, cname, None)
            if coll is None:
                continue
            for fi in range(coll.count):
                ft = coll.item(fi)
                if ft.isSuppressed:
                    continue
                ftok = getattr(ft, "entityToken", None)
                tl_idx, gname, gslot = tl_token_index.get(ftok, (None, None, None))
                if gname:
                    group_names.add(gname)
                recorded_any = False
                if ftype == "FilletFeature":
                    esets = getattr(ft, "edgeSets", None)
                    if esets is not None:
                        for esi in range(getattr(esets, "count", 0)):
                            es = esets.item(esi)
                            rad_p = getattr(es, "radius", None)
                            if rad_p is not None and hasattr(rad_p, "name"):
                                _record_param(ft, ftype, "ConstantRadius", rad_p)
                                recorded_any = True
                else:
                    esets = getattr(ft, "edgeSets", None)
                    if esets is not None:
                        for esi in range(getattr(esets, "count", 0)):
                            es = esets.item(esi)
                            for d_attr in ("distance", "distanceOne", "distanceTwo"):
                                dp = getattr(es, d_attr, None)
                                if dp is not None and hasattr(dp, "name"):
                                    _record_param(ft, ftype, d_attr, dp)
                                    recorded_any = True
                    if not recorded_any:
                        cdef = getattr(ft, "chamferTypeDefinition", None)
                        if cdef is not None:
                            for d_attr in ("distance", "distanceOne", "distanceTwo"):
                                dp = getattr(cdef, d_attr, None)
                                if dp is not None and hasattr(dp, "name"):
                                    _record_param(ft, ftype, d_attr, dp)
                                    recorded_any = True
                if not recorded_any:
                    features_out.append({
                        "component": comp.name,
                        "timeline_index": tl_idx,
                        "group_name": gname,
                        "group_slot": gslot,
                        "entity_token": ftok,
                        "feature_name": ft.name,
                        "feature_type": ftype,
                    })

        # Sketch driving dimensions on `comp`
        if hasattr(comp, "sketches"):
            for si in range(comp.sketches.count):
                sk = comp.sketches.item(si)
                dims = getattr(sk, "sketchDimensions", None)
                if dims is None:
                    continue
                for di in range(getattr(dims, "count", 0)):
                    sd = dims.item(di)
                    sdp = getattr(sd, "parameter", None)
                    if sdp is not None and hasattr(sdp, "name"):
                        _record_param(sk, "SketchDimension", "SketchDim", sdp)

        # Construction Offset Planes on `comp`
        if hasattr(comp, "constructionPlanes"):
            for pi in range(comp.constructionPlanes.count):
                pl = comp.constructionPlanes.item(pi)
                pdef = getattr(pl, "definition", None)
                off_p = getattr(pdef, "offset", None) if pdef is not None else None
                if off_p is not None:
                    _record_param(pl, "ConstructionPlane(Offset)", "OffsetPlane", off_p)

        cap = max(1, int(max_items))
        comp_summaries.append({
            "component": comp.name,
            "occurrence_names": [o.name for o in occs][:cap],
            "occurrence_count": len(occs),
            "is_visible": bool(vis_occs) if occs else True,
            "is_shared_instance": len(occs) > 1,
            "is_linked_external": is_linked,
            "base_feature_count": bf_count,
            "mirror_or_pattern_sources": mirror_sources[:cap],
            "bbox_mm": union_bb,
            "size_mm": size_mm,
            "timeline_groups": sorted(group_names),
        })

    # Fallback axis: thinnest dimension of first matched component
    if inferred_axis is None and comp_summaries and comp_summaries[0].get("size_mm"):
        sz = comp_summaries[0]["size_mm"]
        min_i = min(range(3), key=lambda k: sz[k])
        inferred_axis = (1.0 if min_i == 0 else 0.0, 1.0 if min_i == 1 else 0.0, 1.0 if min_i == 2 else 0.0)
    if inferred_axis is None:
        inferred_axis = (0.0, 1.0, 0.0)

    # Single-pass `design.allComponents` walk for BOTH face-hosted downstream sketches AND construction datum planes
    face_hosted_dependents: List[dict] = []
    datum_params_by_comp: Dict[str, List[str]] = {}
    all_comps = design.allComponents
    for ci in range(all_comps.count):
        c = all_comps.item(ci)
        for si in range(c.sketches.count):
            sk = c.sketches.item(si)
            try:
                rp = sk.referencePlane
            except Exception as exc:
                # Fusion throws `referencePlane is a BRepFace - need to roll timeline back before sketch`
                # when a sketch is hosted on a BRepFace later consumed by downstream features!
                if c.id in target_comp_ids and "brepface" in str(exc).lower().replace("brefface", "brepface"):
                    face_hosted_dependents.append({
                        "sketch": f"{c.name}::{sk.name}",
                        "host_component": c.name,
                        "same_component": True,
                        "note": "BRepFace modified by downstream feature",
                    })
                continue
            if rp is not None and "BRepFace" in getattr(rp, "objectType", ""):
                try:
                    owner_comp = rp.body.parentComponent
                    if owner_comp is not None and owner_comp.id in target_comp_ids:
                        face_hosted_dependents.append({
                            "sketch": f"{c.name}::{sk.name}",
                            "host_component": owner_comp.name,
                            "same_component": (c.id == owner_comp.id),
                        })
                except Exception:
                    pass

        pnames: List[str] = []
        for pi in range(c.constructionPlanes.count):
            pl = c.constructionPlanes.item(pi)
            off_p = getattr(getattr(pl, "definition", None), "offset", None)
            if off_p is not None:
                pnames.append(f"{pl.name}({off_p.name}={off_p.expression})")
        if pnames:
            datum_params_by_comp[c.name] = pnames

    # Build joint lookup for stack-up propagation analysis
    joint_map: Dict[Tuple[str, str], str] = {}
    for coll, kind_tag in ((root.asBuiltJoints, "as_built"), (root.joints, "face_to_face_joint")):
        for ji in range(coll.count):
            j = coll.item(ji)
            if getattr(j, "isSuppressed", False):
                continue
            o1 = getattr(j, "occurrenceOne", None)
            o2 = getattr(j, "occurrenceTwo", None)
            if o1 is not None and o2 is not None:
                k = tuple(sorted((o1.component.name, o2.component.name)))
                joint_map[k] = kind_tag

    # Pre-cache neighbor `boundingBox` & COTS flags ONCE outside the `t_occ` loop
    # Include both top-level occurrences AND sub-assembly siblings of any nested target occurrence
    neighbor_cache = []
    seen_neighbor_tokens: Set[Any] = set()

    def _add_neighbor_occ(other) -> None:
        if other.component.id in target_comp_ids:
            return
        if not (other.isVisible and other.isLightBulbOn):
            return
        ntok = getattr(other, "entityToken", id(other))
        if ntok in seen_neighbor_tokens:
            return
        try:
            o_bb = _bbox_mm_from_adsk(other.boundingBox)
        except Exception:
            return
        seen_neighbor_tokens.add(ntok)
        o_bb_cm = [v / 10.0 for v in o_bb]
        neighbor_cache.append((other, o_bb, o_bb_cm, bool(_is_cots_occ(other))))

    for oi in range(root.occurrences.count):
        _add_neighbor_occ(root.occurrences.item(oi))
    for t_occ in target_occs_all:
        cur_child = t_occ
        cur_parent = getattr(t_occ, "assemblyContext", None)
        while cur_parent is not None:
            sibs = getattr(cur_parent, "childOccurrences", None)
            if sibs is not None:
                cur_child_tok = getattr(cur_child, "entityToken", id(cur_child))
                for si in range(sibs.count):
                    sib = sibs.item(si)
                    if getattr(sib, "entityToken", id(sib)) == cur_child_tok:
                        continue
                    _add_neighbor_occ(sib)
            cur_child = cur_parent
            cur_parent = getattr(cur_parent, "assemblyContext", None)

    # Directional stack-up contact analysis against all other visible top-level occurrences
    mm_mgr = adsk.core.Application.get().measureManager if adsk is not None else None
    o_bodies_cache: Dict[Any, List[Tuple[Any, Optional[List[float]]]]] = {}
    pad_cm = float(contact_pad_mm) / 10.0 + 0.05
    stack_per_occ: List[dict] = []
    any_ambiguity = False
    for t_occ in target_occs_all:
        if not (t_occ.isVisible and t_occ.isLightBulbOn):
            continue
        # Collect ancestor occurrence tokens so a nested sub-occ is not compared against its own parent assembly!
        ancestor_tokens: Set[str] = {t_occ.entityToken}
        cur_anc = getattr(t_occ, "assemblyContext", None)
        while cur_anc is not None:
            ancestor_tokens.add(cur_anc.entityToken)
            cur_anc = getattr(cur_anc, "assemblyContext", None)

        t_bb = _bbox_mm_from_adsk(t_occ.boundingBox)
        t_bb_cm = [v / 10.0 for v in t_bb]
        t_bodies: Optional[List[Tuple[Any, Optional[List[float]]]]] = None
        sides: Dict[str, List[dict]] = {"+axis": [], "-axis": [], "overlapping": []}
        for other, o_bb, o_bb_cm, other_is_cots in neighbor_cache:
            if other.entityToken in ancestor_tokens:
                continue
            if not _bboxes_overlap(t_bb_cm, o_bb_cm, pad=pad_cm):
                continue
            # Check lateral overlap BEFORE calling expensive `measureMinimumDistance`
            if not _lateral_overlaps(t_bb, o_bb, inferred_axis, pad_mm=0.5):
                continue
            meas_mm = None
            if mm_mgr is not None:
                try:
                    if t_bodies is None:
                        t_bodies = _visible_solid_bodies_with_bb_cm(t_occ)
                    o_tok = getattr(other, "entityToken", id(other))
                    o_bodies = o_bodies_cache.get(o_tok)
                    if o_bodies is None:
                        o_bodies = _visible_solid_bodies_with_bb_cm(other)
                        o_bodies_cache[o_tok] = o_bodies
                    # Measure minimum distance across overlapping visible solid body pairs; early break on contact
                    best_cm = None
                    contact_confirmed = False
                    for tb, tb_bb_cm in t_bodies:
                        for ob, ob_bb_cm in o_bodies:
                            if tb_bb_cm is not None and ob_bb_cm is not None:
                                if not _bboxes_overlap(tb_bb_cm, ob_bb_cm, pad=pad_cm):
                                    continue
                            mr = mm_mgr.measureMinimumDistance(tb, ob)
                            if mr is not None:
                                v = float(mr.value)
                                if best_cm is None or v < best_cm:
                                    best_cm = v
                                if best_cm <= 0.001:
                                    contact_confirmed = True
                                    break
                        if contact_confirmed:
                            break
                    if best_cm is not None:
                        meas_mm = best_cm * 10.0
                    elif t_bodies and o_bodies:
                        # All body pairs exceeded `pad_cm` AABB separation
                        meas_mm = pad_cm * 10.0
                except Exception:
                    meas_mm = None

            shared_ups = sorted(
                u for u in target_user_params
                if other.component.name in up_dependents.get(u, ())
            )
            jkind = joint_map.get(tuple(sorted((t_occ.component.name, other.component.name))))
            # Never treat a COTS part's internal vendor planes (e.g. `Plane1(adsk_headh)`) as assembly datum planes!
            n_datums = () if other_is_cots else datum_params_by_comp.get(other.component.name, ())
            rel = classify_neighbor_stack_relation(
                t_bb,
                o_bb,
                inferred_axis,
                neighbor_name=other.name,
                measured_gap_mm=meas_mm,
                shared_user_params=shared_ups,
                neighbor_datum_params=n_datums,
                neighbor_is_grounded=bool(getattr(other, "isGrounded", False)),
                joint_kind=jkind,
                near_pad_mm=contact_pad_mm,
            )
            if rel is not None:
                rel["is_cots"] = other_is_cots
                sides[rel["side"]].append(rel)

        plus_blocked = any(r["requires_stack_propagation"] for r in sides["+axis"])
        minus_blocked = any(r["requires_stack_propagation"] for r in sides["-axis"])
        sandwiched = plus_blocked and minus_blocked
        if sandwiched:
            any_ambiguity = True
        side_cap = min(8, max(1, int(max_items)))
        stack_per_occ.append({
            "occurrence": t_occ.name,
            "axis_world": [round(v, 4) for v in inferred_axis],
            "span_along_axis_mm": [round(v, 3) for v in _project_bbox_interval(t_bb, inferred_axis)],
            "+axis": sides["+axis"][:side_cap],
            "+axis_total_count": len(sides["+axis"]),
            "-axis": sides["-axis"][:side_cap],
            "-axis_total_count": len(sides["-axis"]),
            "overlapping_fasteners_or_parts": sides["overlapping"][:side_cap],
            "overlapping_total_count": len(sides["overlapping"]),
            "sandwiched_both_sides": sandwiched,
        })

    if any_ambiguity:
        warnings.append("SANDWICHED_STACK_UP: Mated on both +axis/-axis with non-auto-following neighbors; clarify anchor or co-propagate.")
    if fixed_holes_out:
        warnings.append(f"FIXED_DEPTH_HOLES: {len(fixed_holes_out)} non-ThroughAll hole(s); verify depth after thickness change.")

    cap = max(1, int(max_items))
    root_datums = datum_params_by_comp.get(root.name, [])
    truncated = (
        len(comp_summaries) > cap
        or len(features_out) > cap
        or len(fixed_holes_out) > cap
        or len(face_hosted_dependents) > cap
        or len(root_datums) > cap
        or len(stack_per_occ) > cap
        or any(
            s["+axis_total_count"] > len(s["+axis"])
            or s["-axis_total_count"] > len(s["-axis"])
            or s["overlapping_total_count"] > len(s["overlapping_fasteners_or_parts"])
            for s in stack_per_occ
        )
    )
    rec_tier = "BLOCKED" if blockers else "Tier 1 (Parameter Edit)"
    return {
        "document": doc.name,
        "creation_id": doc.creationId,
        "design_type": "Parametric" if is_parametric else "Direct",
        "recommended_tier": rec_tier,
        "blockers": blockers,
        "warnings": warnings,
        "truncated": truncated,
        "matched_components": comp_summaries[:cap],
        "matched_components_total_count": len(comp_summaries),
        "features": features_out[:cap],
        "features_total_count": len(features_out),
        "fixed_depth_holes": fixed_holes_out[:cap],
        "fixed_depth_holes_total_count": len(fixed_holes_out),
        "face_hosted_dependents": face_hosted_dependents[:cap],
        "face_hosted_dependents_total_count": len(face_hosted_dependents),
        "root_datum_planes": root_datums[:cap],
        "root_datum_planes_total_count": len(root_datums),
        "stack_analysis": stack_per_occ[:cap],
        "stack_analysis_total_count": len(stack_per_occ),
    }


@contextmanager
def edit_at_timeline_node(design, tl_obj_or_index, *, roll_before: bool = False):
    """Temporarily roll back to a timeline node (`TimelineObject`, `int` index, or `entityToken` str) and restore marker + collapse state in `finally`."""
    tl = design.timeline
    orig_marker = int(tl.markerPosition)
    orig_count = int(tl.count)
    was_at_end = (orig_marker >= orig_count)

    # Resolve target node & parent collapsed group(s) if any
    target_obj = None
    target_idx: Optional[int] = None
    expanded_groups: List[Any] = []
    expanded_ids: Set[int] = set()

    def _expand_group(grp) -> None:
        if grp is not None and getattr(grp, "isCollapsed", False) and id(grp) not in expanded_ids:
            grp.isCollapsed = False
            expanded_groups.append(grp)
            expanded_ids.add(id(grp))

    try:
        if isinstance(tl_obj_or_index, str):
            want_tok = tl_obj_or_index.strip()
            for i in range(tl.count):
                it = tl.item(i)
                if getattr(it, "isGroup", False):
                    grp = adsk.fusion.TimelineGroup.cast(it) if adsk is not None else it
                    for k in range(grp.count):
                        sub = grp.item(k)
                        ent = getattr(sub, "entity", None)
                        if ent is not None and getattr(ent, "entityToken", None) == want_tok:
                            target_obj = sub
                            _expand_group(grp)
                            break
                else:
                    ent = getattr(it, "entity", None)
                    if ent is not None and getattr(ent, "entityToken", None) == want_tok:
                        target_obj = it
                if target_obj is not None:
                    break
            if target_obj is None:
                raise ValueError(f"edit_at_timeline_node(): entityToken {tl_obj_or_index!r} not found in timeline.")
            target_idx = _safe_tl_index(target_obj)
        elif isinstance(tl_obj_or_index, int):
            target_idx = int(tl_obj_or_index)
            collapsed_groups = []
            for i in range(tl.count):
                it = tl.item(i)
                if getattr(it, "isGroup", False):
                    grp = adsk.fusion.TimelineGroup.cast(it) if adsk is not None else it
                    if getattr(grp, "isCollapsed", False):
                        collapsed_groups.append(grp)
                    for k in range(grp.count):
                        sub = grp.item(k)
                        s_idx = _safe_tl_index(sub)
                        if s_idx is not None and s_idx == target_idx:
                            target_obj = sub
                            _expand_group(grp)
                            break
                else:
                    it_idx = _safe_tl_index(it)
                    if (it_idx if it_idx is not None else i) == target_idx:
                        target_obj = it
                if target_obj is not None:
                    break
            # Collapsed TimelineGroup children throw InternalValidationError on .index until expanded
            if target_obj is None and collapsed_groups:
                for grp in collapsed_groups:
                    _expand_group(grp)
                    for k in range(grp.count):
                        sub = grp.item(k)
                        s_idx = _safe_tl_index(sub)
                        if s_idx is not None and s_idx == target_idx:
                            target_obj = sub
                            break
                    if target_obj is not None:
                        break
            if target_obj is None:
                raise ValueError(f"edit_at_timeline_node(): timeline index {target_idx} not found.")
        else:
            if tl_obj_or_index is None:
                raise ValueError("edit_at_timeline_node(): target timeline node is None.")
            target_obj = tl_obj_or_index
            pg = getattr(target_obj, "parentGroup", None)
            _expand_group(pg)
            target_idx = _safe_tl_index(target_obj)

        if target_obj is not None and hasattr(target_obj, "rollTo"):
            target_obj.rollTo(bool(roll_before))
        elif target_idx is not None:
            pos = target_idx if roll_before else target_idx + 1
            tl.markerPosition = min(int(tl.count), max(0, pos))
        yield target_obj
    finally:
        _restore_timeline_marker(tl, orig_marker, was_at_end, expanded_groups)


def _invoke_node_edit_fn(fn: Callable, design, node):
    """Invoke a node edit callable cleanly whether it accepts `()`, `(design,)`, or `(design, node)`."""
    try:
        sig = inspect.signature(fn)
        pos = [
            p for p in sig.parameters.values()
            if p.kind in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD)
        ]
        has_varargs = any(p.kind == inspect.Parameter.VAR_POSITIONAL for p in sig.parameters.values())
    except (ValueError, TypeError):
        return fn(design)
    if len(pos) == 0 and not has_varargs:
        return fn()
    if len(pos) >= 2:
        return fn(design, node)
    return fn(design)


def edit_timeline_nodes(
    design,
    edits: Sequence[Any],
    *,
    refresh_ui: bool = False,
) -> dict:
    """Sort multi-node edits ascending, roll back once, step forward through each node, and run one final `moveToEnd()`."""
    normalized: List[Tuple[int, int, Callable, str]] = []
    for orig_pos, entry in enumerate(edits or ()):
        if isinstance(entry, dict):
            idx = int(entry["index"])
            fn = entry["fn"]
            label = str(entry.get("label") or f"node_{idx}")
        else:
            idx = int(entry[0])
            fn = entry[1]
            label = str(entry[2]) if len(entry) >= 3 and entry[2] else f"node_{idx}"
        normalized.append((idx, orig_pos, fn, label))

    if not normalized:
        return {"ok": True, "count": 0, "order": [], "results": [], "errors": []}

    normalized.sort(key=lambda t: (t[0], t[1]))

    tl = design.timeline
    orig_marker = int(tl.markerPosition)
    orig_count = int(tl.count)
    was_at_end = (orig_marker >= orig_count)

    # Index timeline nodes once and track any collapsed groups needing temporary expansion
    target_indices = {t[0] for t in normalized}
    node_by_idx: Dict[int, Tuple[Any, Optional[Any]]] = {}
    collapsed_groups: List[Any] = []
    for i in range(tl.count):
        it = tl.item(i)
        if getattr(it, "isGroup", False):
            grp = adsk.fusion.TimelineGroup.cast(it) if adsk is not None else it
            if getattr(grp, "isCollapsed", False):
                collapsed_groups.append(grp)
            for k in range(grp.count):
                sub = grp.item(k)
                s_idx = _safe_tl_index(sub)
                if s_idx is not None:
                    node_by_idx[s_idx] = (sub, grp)
        else:
            it_idx = _safe_tl_index(it)
            eff_idx = it_idx if it_idx is not None else i
            node_by_idx[eff_idx] = (it, getattr(it, "parentGroup", None))

    expanded_groups: List[Any] = []
    expanded_ids: Set[int] = set()
    results: List[dict] = []
    errors: List[dict] = []
    executed_order: List[int] = []

    try:
        # Expand collapsed groups only if a target node is missing or belongs to a collapsed group
        missing_targets = target_indices - set(node_by_idx.keys())
        if missing_targets and collapsed_groups:
            for grp in collapsed_groups:
                if id(grp) not in expanded_ids:
                    grp.isCollapsed = False
                    expanded_groups.append(grp)
                    expanded_ids.add(id(grp))
                for k in range(grp.count):
                    sub = grp.item(k)
                    s_idx = _safe_tl_index(sub)
                    if s_idx is not None:
                        node_by_idx[s_idx] = (sub, grp)
        still_missing = sorted(target_indices - set(node_by_idx.keys()))
        if still_missing:
            raise ValueError(f"edit_timeline_nodes(): timeline index(es) not found: {still_missing}")

        for t_idx in target_indices:
            hit = node_by_idx.get(t_idx)
            if hit is not None:
                _, pgrp = hit
                if pgrp is not None and getattr(pgrp, "isCollapsed", False) and id(pgrp) not in expanded_ids:
                    pgrp.isCollapsed = False
                    expanded_groups.append(pgrp)
                    expanded_ids.add(id(pgrp))

        last_rolled_idx: Optional[int] = None
        for idx, _orig_pos, fn, label in normalized:
            hit = node_by_idx.get(idx)
            node = hit[0] if hit is not None else None
            if idx != last_rolled_idx:
                if node is not None and hasattr(node, "rollTo"):
                    node.rollTo(False)
                else:
                    tl.markerPosition = min(int(tl.count), max(0, idx + 1))
                last_rolled_idx = idx
            executed_order.append(idx)
            try:
                val = _invoke_node_edit_fn(fn, design, node)
                results.append({"index": idx, "label": label, "ok": True, "result": val})
            except Exception as exc:
                err_rec = {"index": idx, "label": label, "ok": False, "error": str(exc)}
                results.append(err_rec)
                errors.append(err_rec)
    finally:
        _restore_timeline_marker(tl, orig_marker, was_at_end, expanded_groups, refresh_ui=refresh_ui)

    return {
        "ok": len(errors) == 0,
        "count": len(results),
        "order": executed_order,
        "results": results,
        "errors": errors,
    }


def _lookup_parameter(design, name: str):
    """Look up a parameter by name in `userParameters` first, then `allParameters`."""
    up = design.userParameters.itemByName(name)
    if up is not None:
        return up
    all_p = getattr(design, "allParameters", None)
    if all_p is not None:
        return all_p.itemByName(name)
    return None


def _snapshot_occ_bboxes(root, focus_names: Optional[Set[str]]) -> Dict[str, List[float]]:
    """Compute live world-space B-Rep AABBs (mm) for occurrences matching `focus_names`."""
    out: Dict[str, List[float]] = {}
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        matched = (
            focus_names is None
            or o.name in focus_names
            or o.name.split(":")[0] in focus_names
            or o.component.name in focus_names
        )
        if not matched:
            continue
        if focus_names is None and not (o.isVisible and o.isLightBulbOn):
            continue
        bbs: List[List[float]] = []
        bodies = getattr(o, "bRepBodies", None)
        if bodies is not None and bodies.count > 0:
            for bi in range(bodies.count):
                b = bodies.item(bi)
                if getattr(b, "isSolid", True):
                    try:
                        bbs.append(_bbox_mm_from_adsk(b.boundingBox))
                    except Exception:
                        pass
        if bbs:
            out[o.name] = [
                min(bb[0] for bb in bbs), min(bb[1] for bb in bbs), min(bb[2] for bb in bbs),
                max(bb[3] for bb in bbs), max(bb[4] for bb in bbs), max(bb[5] for bb in bbs),
            ]
        else:
            try:
                out[o.name] = _bbox_mm_from_adsk(o.boundingBox)
            except Exception:
                pass
    return out


def _union_live_bbox_cm(root, names: Set[str]) -> Optional[Tuple[float, float, float, float, float, float]]:
    """Compute live union world AABB (cm) for occurrences matching `names` via live body bboxes."""
    if not names:
        return None
    bbs: List[List[float]] = []
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        if not (o.name in names or o.name.split(":")[0] in names or o.component.name in names):
            continue
        found_body_bb = False
        bodies = getattr(o, "bRepBodies", None)
        if bodies is not None and bodies.count > 0:
            for bi in range(bodies.count):
                b = bodies.item(bi)
                if getattr(b, "isSolid", True) and getattr(b, "isVisible", True):
                    try:
                        bbs.append(_bbox_cm_from_adsk(b.boundingBox))
                        found_body_bb = True
                    except Exception:
                        pass
        if not found_body_bb:
            try:
                bbs.append(_bbox_cm_from_adsk(o.boundingBox))
            except Exception:
                pass
    if not bbs:
        return None
    return (
        min(bb[0] for bb in bbs), min(bb[1] for bb in bbs), min(bb[2] for bb in bbs),
        max(bb[3] for bb in bbs), max(bb[4] for bb in bbs), max(bb[5] for bb in bbs),
    )


def _merge_bboxes_cm(
    b1: Optional[Tuple[float, float, float, float, float, float]],
    b2: Optional[Tuple[float, float, float, float, float, float]],
) -> Optional[Tuple[float, float, float, float, float, float]]:
    if b1 is None:
        return b2
    if b2 is None:
        return b1
    return (
        min(b1[0], b2[0]), min(b1[1], b2[1]), min(b1[2], b2[2]),
        max(b1[3], b2[3]), max(b1[4], b2[4]), max(b1[5], b2[5]),
    )


def _bboxes_mm_from_records(records: Sequence[dict], focus_names: Optional[Set[str]]) -> Dict[str, List[float]]:
    """Derive per-occurrence world AABBs (mm) directly from collected solid `body_records`."""
    by_top: Dict[str, List[Sequence[float]]] = {}
    for rec in records:
        top = str(rec.get("top") or "")
        if not top or top == "Root":
            continue
        comp = str(rec.get("comp") or top.split(":")[0])
        if focus_names is not None and not (
            top in focus_names or top.split(":")[0] in focus_names or comp in focus_names
        ):
            continue
        bb = rec.get("bbox")
        if bb is not None and len(bb) == 6:
            by_top.setdefault(top, []).append(bb)
    out: Dict[str, List[float]] = {}
    for top, bbs in by_top.items():
        out[top] = [
            round(min(b[0] for b in bbs) * 10.0, 3),
            round(min(b[1] for b in bbs) * 10.0, 3),
            round(min(b[2] for b in bbs) * 10.0, 3),
            round(max(b[3] for b in bbs) * 10.0, 3),
            round(max(b[4] for b in bbs) * 10.0, 3),
            round(max(b[5] for b in bbs) * 10.0, 3),
        ]
    return out


def _has_hardware_or_cots(records: Sequence[dict]) -> bool:
    """Return True if any record in the scoped set is a hardware leaf or linked COTS body."""
    return any(bool(r.get("is_hw_leaf", False)) or (not bool(r.get("is_custom", True))) for r in records)


def apply_timeline_edit(
    design,
    *,
    param_updates: Optional[Dict[str, str]] = None,
    edit_fn: Optional[Callable[[Any], Any]] = None,
    target_components: Optional[Sequence[str]] = None,
    affected_tops: Optional[Sequence[str]] = None,
    expected_delta_timeline: Optional[int] = 0,
    atomic: bool = True,
    check_interferences: bool = True,
    check_unseated_hardware: bool = True,
    check_brief_clearances: bool = True,
    refresh_ui: bool = False,
    include_before_after: bool = False,
    capture_sheet_path: Optional[str] = None,
    section_plane=None,
    up_axis=None,
) -> dict:
    """Apply batched parameter updates and/or `edit_fn` with atomic rollback, bloat/health/interference/clearance verification, and optional sheet capture."""
    import audit_design as _ad
    import cad_sdk as _sdk

    t0 = time.perf_counter()
    root = design.rootComponent
    updates = dict(param_updates or {})
    if not updates and edit_fn is None:
        raise ValueError("apply_timeline_edit() requires `param_updates` and/or `edit_fn`.")

    # Resolve all parameters BEFORE mutating anything
    resolved_params = []
    before_exprs: Dict[str, str] = {}
    before_vals_mm: Dict[str, float] = {}
    dep_comp_names: Set[str] = set()
    missing_params = []
    for pname, new_expr in updates.items():
        p = _lookup_parameter(design, pname)
        if p is None:
            missing_params.append(pname)
        else:
            resolved_params.append((pname, p, str(new_expr)))
            before_exprs[pname] = str(p.expression)
            bv = _safe_param_mm(p, default=0.0)
            before_vals_mm[pname] = round(float(bv if bv is not None else 0.0), 4)
            try:
                cr = getattr(p, "createdBy", None)
                pc = getattr(cr, "parentComponent", None) if cr is not None else None
                if pc is not None and getattr(pc, "name", None):
                    dep_comp_names.add(pc.name)
            except Exception:
                pass
            try:
                deps = getattr(p, "dependentParameters", None)
                if deps is not None:
                    for di in range(deps.count):
                        mp = deps.item(di)
                        cr = getattr(mp, "createdBy", None)
                        pc = getattr(cr, "parentComponent", None) if cr is not None else None
                        if pc is not None and getattr(pc, "name", None):
                            dep_comp_names.add(pc.name)
            except Exception:
                pass
    if missing_params:
        raise _sdk.CADRuleError(f"apply_timeline_edit(): parameter(s) not found: {missing_params}")

    focus_set: Optional[Set[str]] = None
    if target_components or affected_tops:
        focus_set = set(target_components or ()) | set(affected_tops or ())

    # Scope union: explicit `focus_set` U `dependentParameters` components
    scope_focus_names: Optional[Set[str]] = None
    if focus_set is not None:
        scope_focus_names = set(focus_set) | dep_comp_names
    elif dep_comp_names:
        scope_focus_names = set(dep_comp_names)

    tl_before = int(design.timeline.count)
    tl_leaves_before = len(_iter_timeline_leaves(design.timeline))
    unhealthy_before = {u.get("name") for u in _sdk.unhealthy_timeline_items(design)}

    # Snapshot pre-existing unseated hardware & interferences within the live-AABB scope (+5 mm pad)
    mm_mgr = adsk.core.Application.get().measureManager if adsk is not None else None

    def _measure_cm(r1, r2):
        if mm_mgr is None:
            return None
        res = mm_mgr.measureMinimumDistance(r1["body"], r2["body"])
        return float(res.value) if res is not None else None

    scope_bbox_before_cm = _union_live_bbox_cm(root, scope_focus_names) if scope_focus_names else None
    recs_before: Optional[list] = None
    unseated_before: Set[str] = set()
    inter_before_vol: Dict[Tuple[str, str], float] = {}
    if check_unseated_hardware or check_interferences:
        try:
            dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            if scope_bbox_before_cm is not None:
                recs_before = _ad._collect_all_solids(
                    root,
                    dummy,
                    scope_bbox_cm=scope_bbox_before_cm,
                    pad_cm=0.5,
                    live_bbox_names=scope_focus_names,
                )
            else:
                recs_before = _ad._collect_all_solids(root, dummy)
            if check_unseated_hardware and _has_hardware_or_cots(recs_before):
                unseated_before = {
                    u.get("occurrence")
                    for u in _ad.find_unseated_hardware(recs_before, measure_min_dist_cm=_measure_cm, pad_cm=0.05)
                }
            if check_interferences:
                ib = _ad.check_interferences(design, focus_tops=focus_set, body_records=recs_before)
                for e in ib.get("interferences", []) + ib.get("fastener_crash_interferences", []):
                    pair_k = tuple(sorted((str(e.get("body1") or ""), str(e.get("body2") or ""))))
                    inter_before_vol[pair_k] = max(inter_before_vol.get(pair_k, 0.0), float(e.get("volume_mm3") or 0.0))
        except Exception:
            pass

    # Derive `bboxes_before` from collected records when possible (avoiding duplicate full-assembly walks)
    can_derive_bboxes = (
        recs_before is not None
        and len(recs_before) > 0
        and (focus_set is not None or scope_bbox_before_cm is None)
    )
    bboxes_before = _bboxes_mm_from_records(recs_before, focus_set) if can_derive_bboxes else {}
    if not bboxes_before:
        bboxes_before = _snapshot_occ_bboxes(root, focus_set)

    # Execute Tier 1 batched parameter update and/or Tier 2/3 edit_fn
    rolled_back = False
    edit_fn_result = None
    reasons: List[str] = []
    warnings: List[str] = []

    def _restore_params() -> bool:
        if not resolved_params:
            return True
        p_col = [p for _, p, _ in resolved_params]
        v_col = [adsk.core.ValueInput.createByString(before_exprs[n]) for n, _, _ in resolved_params]
        return bool(design.modifyParameters(p_col, v_col))

    def _maybe_refresh_ui() -> None:
        if refresh_ui and adsk is not None:
            adsk.doEvents()

    if resolved_params:
        p_col = [p for _, p, _ in resolved_params]
        v_col = [adsk.core.ValueInput.createByString(expr) for _, _, expr in resolved_params]
        ok_mod = bool(design.modifyParameters(p_col, v_col))
        if not ok_mod:
            if atomic:
                _restore_params()
                rolled_back = True
            _maybe_refresh_ui()
            return {
                "verdict": "FAIL",
                "elapsed_s": round(time.perf_counter() - t0, 3),
                "rolled_back": rolled_back,
                "reasons": [f"design.modifyParameters() rejected updates: {updates}"],
            }

    hygiene_before: Optional[dict] = None
    tokens_before: Optional[Set[str]] = None
    tl_snapshot_before: Optional[dict] = None
    if edit_fn is not None:
        tl_snapshot_before = _snapshot_timeline_state(design)
        tokens_before = set(tl_snapshot_before["tokens"])
        if hasattr(_ad, "audit_timeline_hygiene"):
            try:
                t_parts_pre = list(target_components) if target_components else None
                hygiene_before = _ad.audit_timeline_hygiene(design, part_names=t_parts_pre, check_global=True)
            except Exception:
                hygiene_before = None

    if edit_fn is not None:
        try:
            edit_fn_result = edit_fn(design)
        except Exception as exc:
            if atomic:
                removed = _rollback_added_timeline_items(
                    design, tl_before, tokens_before or set(), pre_snapshot=tl_snapshot_before
                )
                params_restored = False
                if resolved_params:
                    params_restored = _restore_params()
                tl_leaves_post_exc = len(_iter_timeline_leaves(design.timeline))
                rolled_back = bool(
                    (tl_leaves_post_exc <= tl_leaves_before and (removed > 0 or tl_leaves_post_exc == tl_leaves_before))
                    and (params_restored if resolved_params else True)
                )
            _maybe_refresh_ui()
            raise _sdk.CADRuleError(f"apply_timeline_edit() edit_fn failed: {exc}") from exc

    # Inline Verification (count timeline leaves so edits inside collapsed TimelineGroups report true delta!)
    tl_leaves_after = len(_iter_timeline_leaves(design.timeline))
    delta_tl = tl_leaves_after - tl_leaves_before
    if expected_delta_timeline is not None and delta_tl != int(expected_delta_timeline):
        reasons.append(
            f"TIMELINE_BLOAT_VIOLATION: expected delta_timeline_count={expected_delta_timeline}, "
            f"got {delta_tl} ({tl_leaves_before}->{tl_leaves_after})."
        )

    unhealthy_after_all = _sdk.unhealthy_timeline_items(design)
    new_unhealthy = [u for u in unhealthy_after_all if u.get("name") not in unhealthy_before]
    if new_unhealthy:
        reasons.append(f"{len(new_unhealthy)} new unhealthy feature(s): {new_unhealthy[:5]}")

    # Atomic rollback immediately if Tier 1 parameter update broke downstream timeline health
    if atomic and new_unhealthy and resolved_params and edit_fn is None:
        _restore_params()
        rolled_back = True
        _maybe_refresh_ui()
        return {
            "verdict": "FAIL",
            "elapsed_s": round(time.perf_counter() - t0, 3),
            "rolled_back": True,
            "delta_timeline_count": delta_tl,
            "new_unhealthy_features": new_unhealthy,
            "reasons": reasons,
        }

    # Record before/after param values
    param_changes = []
    for pname, p, _ in resolved_params:
        nv_raw = _safe_param_mm(p, default=0.0)
        nv = round(float(nv_raw if nv_raw is not None else 0.0), 4)
        param_changes.append({
            "name": pname,
            "old_expr": before_exprs[pname],
            "new_expr": str(p.expression),
            "old_mm": before_vals_mm[pname],
            "new_mm": nv,
            "delta_mm": round(nv - before_vals_mm[pname], 4),
        })

    # Scoped body collection after edit (union of before + after live AABBs + 5 mm pad so moved/shrunk
    # parts never leave newly unseated hardware outside the check window!)
    interferences: List[dict] = []
    pre_existing_interferences: List[dict] = []
    newly_unseated: List[dict] = []
    recs_after = None
    scope_bbox_after_cm = _union_live_bbox_cm(root, scope_focus_names) if scope_focus_names else None
    scope_bbox_union_cm = _merge_bboxes_cm(scope_bbox_before_cm, scope_bbox_after_cm)
    if check_interferences or check_unseated_hardware:
        try:
            dummy_after = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            if scope_bbox_union_cm is not None:
                recs_after = _ad._collect_all_solids(
                    root,
                    dummy_after,
                    scope_bbox_cm=scope_bbox_union_cm,
                    pad_cm=0.5,
                    live_bbox_names=scope_focus_names,
                )
            else:
                recs_after = _ad._collect_all_solids(root, dummy_after)
        except Exception as exc:
            warnings.append(f"body_collection failed: {exc}")

    # Derive `bboxes_after` from `recs_after` when possible, avoiding duplicate full-assembly walk
    can_derive_after = (
        recs_after is not None
        and len(recs_after) > 0
        and (focus_set is not None or scope_bbox_union_cm is None)
    )
    bboxes_after = _bboxes_mm_from_records(recs_after, focus_set) if can_derive_after else {}
    if not bboxes_after:
        bboxes_after = _snapshot_occ_bboxes(root, focus_set)

    bbox_deltas_mm: Dict[str, dict] = {}
    unchanged_occurrences_count = 0
    for oname, bb_after in bboxes_after.items():
        bb_before = bboxes_before.get(oname)
        if bb_before is None:
            continue
        if not any(abs(bb_after[k] - bb_before[k]) > 1e-3 for k in range(6)):
            unchanged_occurrences_count += 1
            continue
        min_d = [round(bb_after[k] - bb_before[k], 3) for k in range(3)]
        max_d = [round(bb_after[k + 3] - bb_before[k + 3], 3) for k in range(3)]
        sz_before = [bb_before[k + 3] - bb_before[k] for k in range(3)]
        sz_after = [bb_after[k + 3] - bb_after[k] for k in range(3)]
        sz_d = [round(sz_after[k] - sz_before[k], 3) for k in range(3)]
        entry = {
            "min_delta_mm": min_d,
            "max_delta_mm": max_d,
            "size_delta_mm": sz_d,
        }
        if include_before_after:
            entry["before_mm"] = bb_before
            entry["after_mm"] = bb_after
        bbox_deltas_mm[oname] = entry

    if check_interferences and recs_after is not None:
        try:
            inter = _ad.check_interferences(design, focus_tops=focus_set, body_records=recs_after)
            all_inter = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
            for e in all_inter:
                pair_k = tuple(sorted((str(e.get("body1") or ""), str(e.get("body2") or ""))))
                v_after = float(e.get("volume_mm3") or 0.0)
                v_before = inter_before_vol.get(pair_k)
                if v_before is None or v_after > v_before + 0.05:
                    interferences.append(e)
                else:
                    pre_existing_interferences.append(e)
            if interferences:
                reasons.append(f"{len(interferences)} new/worsened interference(s) in scope")
            if pre_existing_interferences:
                warnings.append(f"{len(pre_existing_interferences)} pre-existing interference(s) in scope")
        except Exception as exc:
            warnings.append(f"scoped interference check failed: {exc}")

    if check_unseated_hardware and recs_after is not None and _has_hardware_or_cots(recs_after):
        try:
            unseated_after = _ad.find_unseated_hardware(recs_after, measure_min_dist_cm=_measure_cm, pad_cm=0.05)
            newly_unseated = [u for u in unseated_after if u.get("occurrence") not in unseated_before]
            if newly_unseated:
                reasons.append(f"{len(newly_unseated)} newly unseated hardware occ(s)")
        except Exception as exc:
            warnings.append(f"unseated hardware check failed: {exc}")

    # Re-check brief clearances if declared
    clearance_violations: List[dict] = []
    if check_brief_clearances:
        try:
            brief = _sdk.load_brief(design)
            if brief and brief.get("clearances"):
                _, clearance_violations = _ad._evaluate_brief_clearances(root, brief)
                if clearance_violations:
                    reasons.append(f"{len(clearance_violations)} DesignBrief clearance violation(s)")
        except Exception as exc:
            warnings.append(f"brief clearance check failed: {exc}")

    # Timeline hygiene check on Tier-2/3 structural edits (delta_tl > 0 or edit_fn supplied; delta-checked vs baseline so legacy dirty docs don't false-fail)
    timeline_hygiene: Optional[dict] = None
    if (delta_tl > 0 or edit_fn is not None) and hasattr(_ad, "audit_timeline_hygiene"):
        try:
            t_parts = list(target_components) if target_components else None
            hyg_after = _ad.audit_timeline_hygiene(design, part_names=t_parts, check_global=True)
            hyg_keys = getattr(
                _ad,
                "TIMELINE_HYGIENE_LIST_KEYS",
                (
                    "expanded_groups", "global_unhealthy", "ungrouped_items",
                    "coplanar_duplicate_cuts", "extruded_fastener_holes",
                    "duplicate_construction_planes", "high_plane_ratio_components",
                    "mirror_duplicate_features", "aux_cutter_combines", "feature_budget_exceeded",
                ),
            )
            if hygiene_before is not None:
                new_hyg_reasons: List[str] = []
                for hk in hyg_keys:
                    b_cnt = len(hygiene_before.get(hk) or [])
                    a_items = hyg_after.get(hk) or []
                    if len(a_items) > b_cnt:
                        new_hyg_reasons.append(f"New timeline hygiene regression in '{hk}': {b_cnt}->{len(a_items)}")
                if new_hyg_reasons:
                    reasons.extend(new_hyg_reasons)
                    timeline_hygiene = hyg_after
                else:
                    timeline_hygiene = {"verdict": "PASS"}
            else:
                if hyg_after.get("verdict") != "PASS":
                    reasons.extend(hyg_after.get("reasons", []))
                    timeline_hygiene = hyg_after
                else:
                    timeline_hygiene = {"verdict": "PASS"}
        except Exception as exc:
            reasons.append(f"TIMELINE_HYGIENE_ERROR: {exc}")
            timeline_hygiene = {"verdict": "FAIL", "error": str(exc)}

    verdict = "PASS" if not reasons else "FAIL"
    if atomic and verdict == "FAIL" and not rolled_back:
        if edit_fn is None and resolved_params:
            # Tier-1 atomic rollback on ANY failure (interferences, unseated hardware, clearances, bloat)
            try:
                rolled_back = bool(_restore_params())
            except Exception:
                rolled_back = False
        elif edit_fn is not None:
            removed = _rollback_added_timeline_items(
                design, tl_before, tokens_before or set(), pre_snapshot=tl_snapshot_before
            )
            params_restored = False
            if resolved_params:
                try:
                    params_restored = bool(_restore_params())
                except Exception:
                    params_restored = False
            tl_leaves_post_rb = len(_iter_timeline_leaves(design.timeline))
            if delta_tl > 0:
                all_removed = (removed > 0 and tl_leaves_post_rb <= tl_leaves_before)
                rolled_back = bool(all_removed) and (params_restored if resolved_params else True)
                if not all_removed:
                    warnings.append(
                        f"Tier-3 rollback could not safely delete all added timeline leaf(s) "
                        f"({tl_leaves_before}->{tl_leaves_after}, post-rollback={tl_leaves_post_rb}); "
                        f"tail features preserved, rolled_back=False."
                    )
            elif resolved_params:
                rolled_back = bool(params_restored)
                warnings.append("Tier-2 in-place edit_fn mutations with delta_timeline_count=0 cannot be automatically rolled back; only parameters were restored.")
            else:
                rolled_back = False
                warnings.append("Tier-2 in-place edit_fn mutations with delta_timeline_count=0 cannot be automatically rolled back; rolled_back=False.")
    _maybe_refresh_ui()

    sheet_path: Optional[str] = None
    if capture_sheet_path and verdict == "PASS":
        try:
            eff_up = tuple(up_axis) if up_axis is not None else (0.0, 1.0, 0.0)
            if section_plane is not None:
                sheet_path = _sdk.capture_composite_sheet(
                    design,
                    capture_sheet_path,
                    up_axis=eff_up,
                    section_plane=section_plane,
                )
            else:
                sheet_path = _sdk.capture_contact_sheet(
                    capture_sheet_path,
                    up_axis=eff_up,
                )
        except Exception as exc:
            warnings.append(f"capture_sheet failed: {exc}")

    out = {
        "verdict": verdict,
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "rolled_back": rolled_back,
        "delta_timeline_count": delta_tl,
        "param_changes": param_changes,
        "bbox_deltas_mm": bbox_deltas_mm,
        "unchanged_occurrences_count": unchanged_occurrences_count,
        "new_unhealthy_features": new_unhealthy,
        "interferences": interferences[:10],
        "pre_existing_interferences_count": len(pre_existing_interferences),
        "newly_unseated_hardware": newly_unseated[:10],
        "clearance_violations": clearance_violations[:10],
        "timeline_hygiene": timeline_hygiene,
        "edit_fn_result": edit_fn_result,
        "reasons": reasons,
        "warnings": warnings,
    }
    if sheet_path is not None:
        out["sheet_path"] = sheet_path
    return out

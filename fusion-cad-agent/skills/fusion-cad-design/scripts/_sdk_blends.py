"""Fillet/chamfer modeling verbs and edge-bisection blend diagnostics (internal module for cad_sdk)."""

from __future__ import annotations

import math
import re
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

try:
    import adsk.core
    import adsk.fusion
except Exception:
    adsk = None  # type: ignore

MM = 0.1  # 1 mm = 0.1 cm in Fusion


def _sdk():
    return sys.modules["cad_sdk"]


def _adsk():
    return _sdk().adsk


_BLEND_DIAG_MAX_TRIALS = 16
_BLEND_DIAG_MAX_WALL_S = 8.0
_BLEND_DIAG_SIZE_ITERS = 6
_BLEND_DIAG_FLOOR_MM = 0.05
_SIZE_LITERAL_RE = re.compile(r"^\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))\s*(mm|cm|m|in|ft)?\s*$", re.IGNORECASE)
_UNIT_TO_MM = {"mm": 1.0, "cm": 10.0, "m": 1000.0, "in": 25.4, "ft": 304.8}
_SURFACE_TYPE_NAMES_DEFAULT = {
    0: "Plane",
    1: "Cylinder",
    2: "Cone",
    3: "Sphere",
    4: "Torus",
    5: "EllipticalCylinder",
    6: "EllipticalCone",
    7: "Nurbs",
}


class _BlendRollbackError(RuntimeError):
    """Internal signal that a diagnosis trial feature failed to roll back cleanly."""

    def __init__(self, feature_name: str, detail: str = ""):
        self.feature_name = str(feature_name)
        self.detail = str(detail)
        msg = f"DIAGNOSIS ROLLBACK FAILED: trial feature {self.feature_name} may remain in the timeline"
        if self.detail:
            msg = f"{msg} ({self.detail})"
        super().__init__(msg)


class _BlendDiagBudget:
    def __init__(self, max_trials: int = _BLEND_DIAG_MAX_TRIALS, max_wall_s: float = _BLEND_DIAG_MAX_WALL_S):
        self.max_trials = max(0, int(max_trials))
        self.max_wall_s = max(0.0, float(max_wall_s))
        self.trials_used = 0
        self.start_time = time.monotonic()

    def elapsed_s(self) -> float:
        return max(0.0, time.monotonic() - self.start_time)

    @property
    def exhausted(self) -> bool:
        return self.trials_used >= self.max_trials or self.elapsed_s() >= self.max_wall_s

    def consume(self) -> bool:
        if self.exhausted:
            return False
        self.trials_used += 1
        return True


def _comp_timeline(comp: Any) -> Any:
    des = getattr(comp, "parentDesign", None)
    return getattr(des, "timeline", None) if des is not None else None


def _timeline_count_safe(tl: Any) -> Optional[int]:
    if tl is None:
        return None
    try:
        return int(tl.count)
    except Exception:
        return None


def _is_direct_modeling_design(comp: Any) -> bool:
    des = getattr(comp, "parentDesign", None)
    if des is None:
        return False
    dt = getattr(des, "designType", None)
    if dt is None:
        return False
    dt_cls = getattr(getattr(_adsk(), "fusion", None), "DesignTypes", None) if _adsk() is not None else None
    param_dt = getattr(dt_cls, "ParametricDesignType", 1) if dt_cls is not None else 1
    return dt != param_dt


def _delete_trial_feature(
    feat: Any,
    timeline: Any = None,
    expected_tl_count: Optional[int] = None,
) -> bool:
    """Delete a diagnosis trial feature and verify `deleteMe()` result plus timeline count restoration."""
    if feat is None:
        return True
    deleted = False
    if hasattr(feat, "deleteMe"):
        try:
            res = feat.deleteMe()
            deleted = True if res is None else bool(res)
        except Exception:
            deleted = False
    if not deleted:
        try:
            tl_obj = getattr(feat, "timelineObject", None)
            if tl_obj is not None:
                if hasattr(tl_obj, "deleteObject"):
                    res = tl_obj.deleteObject()
                    deleted = True if res is None else bool(res)
                if not deleted and hasattr(tl_obj, "deleteMe"):
                    res = tl_obj.deleteMe()
                    deleted = True if res is None else bool(res)
        except Exception:
            deleted = False
    if not deleted:
        return False
    if timeline is not None and expected_tl_count is not None:
        after = _timeline_count_safe(timeline)
        if after is not None and after != expected_tl_count:
            return False
    return True


def _run_blend_trial(
    try_add_fn: Callable[[], Any],
    budget: _BlendDiagBudget,
    timeline: Any = None,
) -> Optional[bool]:
    if not budget.consume():
        return None
    pre_tl_count = _timeline_count_safe(timeline)
    feat = None
    try:
        feat = try_add_fn()
        if feat is None:
            return False
        holder = feat if hasattr(feat, "healthState") else getattr(feat, "timelineObject", None)
        if holder is not None:
            healthy = getattr(
                getattr(getattr(_adsk(), "fusion", None), "FeatureHealthStates", None),
                "HealthyFeatureHealthState",
                0,
            )
            if getattr(holder, "healthState", healthy) != healthy:
                return False
        return True
    except Exception:
        return False
    finally:
        if feat is not None:
            if not _delete_trial_feature(feat, timeline=timeline, expected_tl_count=pre_tl_count):
                fname = str(getattr(feat, "name", None) or type(feat).__name__)
                after_tl = _timeline_count_safe(timeline)
                detail = (
                    f"timeline.count={after_tl}, expected={pre_tl_count}"
                    if (after_tl is not None and pre_tl_count is not None)
                    else ""
                )
                raise _BlendRollbackError(fname, detail)


def _doc_default_length_unit(comp: Any) -> str:
    try:
        des = getattr(comp, "parentDesign", None)
        um = getattr(des, "unitsManager", None) if des is not None else None
        du = getattr(um, "defaultLengthUnits", None) if um is not None else None
        if isinstance(du, str) and du.strip().lower() in _UNIT_TO_MM:
            return du.strip().lower()
    except Exception:
        pass
    return "mm"


def _eval_size_expr_mm(comp: Any, expr: Optional[str]) -> Optional[float]:
    if expr is None:
        return None
    s = str(expr).strip()
    if not s:
        return None
    default_unit = _doc_default_length_unit(comp)
    m = _SIZE_LITERAL_RE.match(s)
    if m:
        val = float(m.group(1))
        unit = (m.group(2) or default_unit).lower()
        return val * _UNIT_TO_MM.get(unit, 1.0)
    try:
        des = getattr(comp, "parentDesign", None)
        um = getattr(des, "unitsManager", None) if des is not None else None
        if um is not None and hasattr(um, "evaluateExpression"):
            raw = float(um.evaluateExpression(s, default_unit))
            if raw > 0.0:
                if hasattr(um, "convert"):
                    try:
                        mm_val = float(um.convert(raw, "internalUnits", "mm"))
                        if mm_val > 0.0:
                            return mm_val
                    except Exception:
                        pass
                try:
                    probe = float(um.evaluateExpression("1 mm", "mm"))
                    if 0.05 <= probe <= 0.15:
                        return raw / MM
                except Exception:
                    pass
                return raw
    except Exception:
        pass
    return None


def _surface_type_name(geom: Any) -> str:
    if geom is None:
        return "Unknown"
    st = getattr(geom, "surfaceType", None)
    if st is not None:
        st_cls = getattr(getattr(_adsk(), "core", None), "SurfaceTypes", None) if _adsk() is not None else None
        if st_cls is not None:
            for attr in dir(st_cls):
                if attr.endswith("SurfaceType") and getattr(st_cls, attr, None) == st:
                    return attr[: -len("SurfaceType")]
        if st in _SURFACE_TYPE_NAMES_DEFAULT:
            return _SURFACE_TYPE_NAMES_DEFAULT[st]
    ot = str(getattr(geom, "objectType", "") or "")
    if ot:
        return ot.rsplit("::", 1)[-1]
    return type(geom).__name__


def _describe_edge_for_diag(edge: Any) -> str:
    len_mm: Optional[float] = None
    try:
        raw_len = getattr(edge, "length", None)
        if raw_len is not None:
            len_mm = float(raw_len) / MM
    except Exception:
        len_mm = None
    if len_mm is None:
        try:
            sv = getattr(getattr(edge, "startVertex", None), "geometry", None)
            ev = getattr(getattr(edge, "endVertex", None), "geometry", None)
            if sv is not None and ev is not None:
                dx = float(ev.x) - float(sv.x)
                dy = float(ev.y) - float(sv.y)
                dz = float(ev.z) - float(sv.z)
                len_mm = math.sqrt(dx * dx + dy * dy + dz * dz) / MM
        except Exception:
            len_mm = None
    len_str = f"{len_mm:.2f}mm" if len_mm is not None else "unknown"

    face_types: List[str] = []
    try:
        faces = getattr(edge, "faces", None)
        for f in _sdk()._iter_occ_collection(faces):
            face_types.append(_surface_type_name(getattr(f, "geometry", None)))
    except Exception:
        pass
    return f"len={len_str}, faces=[{', '.join(face_types)}]"


def _bisect_failing_edges(
    n_edges: int,
    trial_subset_fn: Callable[[Sequence[int]], Optional[bool]],
    budget: _BlendDiagBudget,
) -> Tuple[List[int], List[List[int]]]:
    if n_edges <= 0:
        return [], []
    if n_edges == 1:
        return [0], []

    failing_singles: List[int] = []
    failing_interactions: List[List[int]] = []
    bisect_cap = max(budget.max_trials - _BLEND_DIAG_SIZE_ITERS, 4)
    stack: List[Tuple[List[int], bool]] = [(list(range(n_edges)), True)]

    while stack and not budget.exhausted:
        if failing_singles and budget.trials_used >= bisect_cap:
            break
        chunk, known_failing = stack.pop()
        if not chunk:
            continue
        if not known_failing:
            res = trial_subset_fn(chunk)
            if res is None:
                break
            if res is True:
                continue
        if len(chunk) == 1:
            if chunk[0] not in failing_singles:
                failing_singles.append(chunk[0])
            continue
        mid = len(chunk) // 2
        left = chunk[:mid]
        right = chunk[mid:]
        res_l = trial_subset_fn(left)
        if res_l is None:
            break
        if res_l is False:
            stack.append((right, False))
            if len(left) == 1:
                if left[0] not in failing_singles:
                    failing_singles.append(left[0])
            else:
                stack.append((left, True))
        else:
            res_r = trial_subset_fn(right)
            if res_r is None:
                break
            if res_r is False:
                if len(right) == 1:
                    if right[0] not in failing_singles:
                        failing_singles.append(right[0])
                else:
                    stack.append((right, True))
            else:
                failing_interactions.append(list(chunk))

    failing_singles.sort()
    return failing_singles, failing_interactions


def _binary_search_max_size_mm(
    hi_mm: float,
    trial_size_fn: Callable[[float], Optional[bool]],
    budget: _BlendDiagBudget,
    max_iters: int = _BLEND_DIAG_SIZE_ITERS,
) -> Tuple[Optional[float], float]:
    floor_mm = max(0.005, min(_BLEND_DIAG_FLOOR_MM, hi_mm * 0.1))
    if hi_mm <= floor_mm or budget.exhausted or max_iters <= 0:
        return None, floor_mm
    first = trial_size_fn(floor_mm)
    if first is None or first is False:
        return None, floor_mm
    lo = floor_mm
    hi = hi_mm
    best = floor_mm
    iters = 1
    tol = max(0.02, hi_mm * 0.01)
    while iters < max_iters and not budget.exhausted and (hi - lo) > tol:
        mid = 0.5 * (lo + hi)
        res = trial_size_fn(mid)
        iters += 1
        if res is None:
            break
        if res is True:
            lo = mid
            best = mid
        else:
            hi = mid
    return best, floor_mm


def _build_enriched_exception(exc: Exception, suffix: str) -> Exception:
    orig_msg = str(exc)
    combined = f"{orig_msg}\n{suffix}" if orig_msg else suffix
    try:
        return type(exc)(combined)
    except Exception:
        try:
            exc.args = (combined,)
        except Exception:
            pass
        return exc


def _diagnose_blend_failure(
    op_name: str,
    edges_seq: Sequence[Any],
    add_subset_fn: Callable[[Sequence[int]], Any],
    size_for_idx_fn: Callable[[int], Optional[float]],
    add_idx_size_fn: Callable[[Sequence[int], float], Any],
    *,
    timeline: Any = None,
    max_trials: int = _BLEND_DIAG_MAX_TRIALS,
    max_wall_s: float = _BLEND_DIAG_MAX_WALL_S,
) -> str:
    budget = _BlendDiagBudget(max_trials=max_trials, max_wall_s=max_wall_s)
    n_edges = len(edges_seq)
    orig_tl_count = _timeline_count_safe(timeline)
    orig_marker: Optional[int] = None
    if timeline is not None:
        try:
            orig_marker = int(timeline.markerPosition)
        except Exception:
            orig_marker = None

    def _try_subset(idxs: Sequence[int]) -> Optional[bool]:
        return _run_blend_trial(lambda: add_subset_fn(idxs), budget, timeline=timeline)

    failing_singles: List[int] = []
    failing_interactions: List[List[int]] = []
    details: List[str] = []
    inter_details: List[str] = []
    rollback_warning: Optional[str] = None

    try:
        failing_singles, failing_interactions = _bisect_failing_edges(n_edges, _try_subset, budget)

        for idx in failing_singles:
            edge_desc = _describe_edge_for_diag(edges_seq[idx])
            hi_mm = size_for_idx_fn(idx)
            size_note = "max_working_size=unknown"
            if hi_mm is not None and hi_mm > 0.0 and not budget.exhausted:
                best_mm, floor_mm = _binary_search_max_size_mm(
                    hi_mm,
                    lambda sz, _i=idx: _run_blend_trial(
                        lambda: add_idx_size_fn([_i], sz), budget, timeline=timeline
                    ),
                    budget,
                )
                if best_mm is not None:
                    size_note = f"max_working_size={best_mm:.2f}mm (requested={hi_mm:.2f}mm)"
                else:
                    size_note = f"max_working_size=<{floor_mm:.2f}mm (requested={hi_mm:.2f}mm)"
            details.append(f"edge[{idx}] ({edge_desc}, {size_note})")

        for grp in failing_interactions:
            hi_mm = size_for_idx_fn(grp[0]) if grp else None
            size_note = ""
            if hi_mm is not None and hi_mm > 0.0 and not budget.exhausted:
                best_mm, floor_mm = _binary_search_max_size_mm(
                    hi_mm,
                    lambda sz, _g=grp: _run_blend_trial(
                        lambda: add_idx_size_fn(_g, sz), budget, timeline=timeline
                    ),
                    budget,
                )
                if best_mm is not None:
                    size_note = f", max_working_size={best_mm:.2f}mm"
                else:
                    size_note = f", max_working_size=<{floor_mm:.2f}mm"
            edescs = "; ".join(f"edge[{i}]({_describe_edge_for_diag(edges_seq[i])})" for i in grp[:4])
            inter_details.append(f"edges{grp} ({edescs}{size_note})")
    except _BlendRollbackError as rb_exc:
        rollback_warning = str(rb_exc)
    finally:
        if timeline is not None and orig_marker is not None:
            try:
                cur_count = _timeline_count_safe(timeline)
                target_marker = min(orig_marker, cur_count) if cur_count is not None else orig_marker
                if int(timeline.markerPosition) != target_marker:
                    timeline.markerPosition = target_marker
            except Exception:
                pass
        if rollback_warning is None and timeline is not None and orig_tl_count is not None:
            after_count = _timeline_count_safe(timeline)
            if after_count is not None and after_count != orig_tl_count:
                rollback_warning = (
                    f"DIAGNOSIS ROLLBACK FAILED: trial feature <unknown> may remain in the timeline "
                    f"(timeline.count={after_count}, expected={orig_tl_count})"
                )

    parts: List[str] = []
    if rollback_warning:
        parts.append(rollback_warning)
    if failing_singles and details:
        parts.append(f"failing_edges={failing_singles} out of {n_edges}: {'; '.join(details)}")
    elif failing_singles:
        parts.append(f"failing_edges={failing_singles} out of {n_edges}")
    if inter_details:
        parts.append(
            f"failing_interactions={failing_interactions} out of {n_edges} "
            f"(each subset worked alone): {'; '.join(inter_details)}"
        )
    if not parts:
        parts.append(f"no minimal subset isolated within budget (edges={n_edges})")

    return (
        f"[{op_name} diagnosis (trials={budget.trials_used}/{budget.max_trials}, "
        f"{budget.elapsed_s():.2f}s): {'; '.join(parts)}]"
    )


def _validate_fillet_radius_expr(comp: Any, val: Any) -> str:
    if isinstance(val, bool):
        raise _sdk().CADRuleError(f"apply_fillet radius_expr cannot be a boolean ({val!r}).")
    text = str(val).strip()
    if not text:
        raise _sdk().CADRuleError("apply_fillet radius_expr cannot be empty.")
    try:
        des = getattr(comp, "parentDesign", None)
        um = getattr(des, "unitsManager", None) if des is not None else None
        if um is not None and callable(getattr(um, "isValidExpression", None)):
            default_unit = _doc_default_length_unit(comp)
            if um.isValidExpression(text, default_unit) is False:
                raise _sdk().CADRuleError(
                    f"apply_fillet invalid radius expression {text!r} (units={default_unit!r})."
                )
    except _sdk().CADRuleError:
        raise
    except Exception:
        pass
    return text


def apply_fillet(
    comp: adsk.fusion.Component,
    edges,
    radius_expr: str,
    name: Optional[str] = None,
    tangent_chain: bool = True,
    allow_override: bool = False,
    diagnose: bool = True,
) -> adsk.fusion.FilletFeature:
    """Process-aware FilletFeature wrapper (checks FDM Print-Z & CNC tool-R rules before adding; diagnoses failing edges on failure)."""
    edge_list = _sdk()._iter_collection(edges)
    if not edge_list:
        raise _sdk().CADRuleError(f"apply_fillet called with empty edge set.{_sdk()._format_last_find_edges_diag()}")
    radius_text = _validate_fillet_radius_expr(comp, radius_expr)
    if not allow_override:
        _sdk()._check_fillet_dfm(comp, edge_list, radius_text)

    def _build_fillet_input(sub_edges: Sequence[Any], r_expr: str):
        fl_in = comp.features.filletFeatures.createInput()
        added = fl_in.addConstantRadiusEdgeSet(
            _sdk()._as_collection(sub_edges),
            _adsk().core.ValueInput.createByString(r_expr),
            tangent_chain,
        )
        if added is False:
            raise _sdk().CADRuleError(
                f"apply_fillet edge set was rejected by Fusion (radius={r_expr!r}, tangent_chain={tangent_chain})."
            )
        return fl_in

    # Build and validate input before the diagnosed try block so non-geometric input errors never trigger trials
    fl_in = _build_fillet_input(edge_list, radius_text)
    tl = _comp_timeline(comp)
    pre_tl_count = _timeline_count_safe(tl)
    feat = None
    try:
        feat = comp.features.filletFeatures.add(fl_in)
        if name:
            feat.name = name
        return _sdk().assert_healthy(feat, name)
    except Exception as exc:
        rollback_warn: Optional[str] = None
        if feat is not None:
            if not _delete_trial_feature(feat, timeline=tl, expected_tl_count=pre_tl_count):
                fname = str(getattr(feat, "name", None) or type(feat).__name__)
                rollback_warn = f"DIAGNOSIS ROLLBACK FAILED: trial feature {fname} may remain in the timeline"
        if not diagnose or _is_direct_modeling_design(comp):
            if rollback_warn:
                enriched = _build_enriched_exception(exc, f"[apply_fillet: {rollback_warn}]")
                if enriched is exc:
                    raise enriched
                raise enriched from exc
            raise
        if rollback_warn:
            diag_text = f"[apply_fillet diagnosis aborted: {rollback_warn}]"
        else:
            try:
                orig_mm = _eval_size_expr_mm(comp, radius_text)
                diag_text = _sdk()._diagnose_blend_failure(
                    "apply_fillet",
                    edge_list,
                    lambda idxs: comp.features.filletFeatures.add(
                        _build_fillet_input([edge_list[i] for i in idxs], radius_text)
                    ),
                    lambda _idx: orig_mm,
                    lambda idxs, sz_mm: comp.features.filletFeatures.add(
                        _build_fillet_input([edge_list[i] for i in idxs], f"{sz_mm:.4g} mm")
                    ),
                    timeline=tl,
                )
            except Exception as diag_exc:
                diag_text = f"[apply_fillet diagnosis failed: {type(diag_exc).__name__}: {diag_exc}]"
        enriched = _build_enriched_exception(exc, diag_text)
        if enriched is exc:
            raise enriched
        raise enriched from exc


def apply_rule_fillet(
    comp: adsk.fusion.Component,
    targets,
    radius_expr: str,
    between_targets=None,
    topology: str = "all",
    name: Optional[str] = None,
) -> adsk.fusion.FilletFeature:
    """Apply a native Fusion Rule Fillet targeting Features or Faces (`topology`: `'all'|'rounds'|'fillets'`)."""
    topo_map = {
        "all": _adsk().fusion.RuleFilletTopologyTypes.RoundsAndFilletsRuleFilletTopologyType,
        "rounds": _adsk().fusion.RuleFilletTopologyTypes.RoundsOnlyRuleFilletTopologyType,
        "fillets": _adsk().fusion.RuleFilletTopologyTypes.FilletsOnlyRuleFilletTopologyType,
    }
    if topology not in topo_map:
        raise _sdk().CADRuleError(f"Invalid topology={topology!r}. Use 'all', 'rounds', or 'fillets'.")
    rf_in = comp.features.filletFeatures.createRuleFilletInput()
    r_val = _adsk().core.ValueInput.createByString(radius_expr)
    rf_in.radius = r_val
    rf_in.topologyType = topo_map[topology]
    if between_targets is not None:
        rf_in.setByBetweenFacesOrFeatures(list(targets), list(between_targets))
    else:
        rf_in.setByAllEdges(list(targets))
    feat = comp.features.filletFeatures.addRuleFillet(rf_in)
    if name:
        feat.name = name
    return _sdk().assert_healthy(feat, name)


def _resolve_chamfer_corner_type(corner_type: Any):
    """Resolve a string alias or `adsk.fusion.ChamferCornerTypes` enum for `ChamferFeatureInput.cornerType`."""
    if isinstance(corner_type, bool):
        raise _sdk().CADRuleError(f"Unsupported chamfer corner_type: {corner_type!r}.")
    if isinstance(corner_type, str):
        key = corner_type.strip().lower().replace("-", "_").replace(" ", "_")
        cct = getattr(getattr(_adsk(), "fusion", None), "ChamferCornerTypes", None)
        chamfer_val = getattr(cct, "ChamferCornerType", 0) if cct is not None else 0
        miter_val = getattr(cct, "MiterCornerType", 1) if cct is not None else 1
        blend_val = (
            getattr(cct, "BlendCornertype", getattr(cct, "BlendCornerType", 2))
            if cct is not None
            else 2
        )
        mapping = {
            "chamfer": chamfer_val,
            "chamfercornertype": chamfer_val,
            "chamfer_corner_type": chamfer_val,
            "miter": miter_val,
            "mitercornertype": miter_val,
            "miter_corner_type": miter_val,
            "blend": blend_val,
            "blendcornertype": blend_val,
            "blend_corner_type": blend_val,
        }
        if key not in mapping:
            raise _sdk().CADRuleError(
                f"Unsupported chamfer corner_type: {corner_type!r}. "
                "Expected 'chamfer', 'miter', 'blend', or adsk.fusion.ChamferCornerTypes enum."
            )
        return mapping[key]
    return corner_type


def _edge_needs_chamfer_flip(edge, target_n: tuple) -> Optional[bool]:
    """Return False if `dist1` (coEdge.isParamReversed==False) already lies on `target_n`, True if flipped, None if indeterminate."""
    co_edges = getattr(edge, "coEdges", None)
    if co_edges is None:
        return None
    try:
        if hasattr(co_edges, "count") and hasattr(co_edges, "item"):
            co_list = [co_edges.item(i) for i in range(int(co_edges.count))]
        else:
            co_list = _sdk()._iter_collection(co_edges)
    except Exception:
        return None
    if len(co_list) != 2:
        return None
    # Evaluate face normals near the edge midpoint so curved faces work accurately too.
    sample_pt = None
    try:
        ev = getattr(edge, "evaluator", None)
        if ev is not None:
            ok_p, p0, p1 = ev.getParameterExtents()
            if ok_p:
                ok_pt, mid = ev.getPointAtParameter(0.5 * (p0 + p1))
                if ok_pt:
                    sample_pt = mid
    except Exception:
        sample_pt = None

    fwd_dot = None
    rev_dot = None
    tx, ty, tz = target_n
    for co in co_list:
        try:
            loop = getattr(co, "loop", None)
            face = getattr(loop, "face", None) if loop is not None else None
            if face is None:
                return None
            fev = getattr(face, "evaluator", None)
            if fev is None:
                return None
            pt = sample_pt if sample_pt is not None else getattr(face, "pointOnFace", None)
            if pt is None:
                return None
            ok_n, nvec = fev.getNormalAtPoint(pt)
            if not ok_n:
                ok_n, nvec = fev.getNormalAtPoint(face.pointOnFace)
            if not ok_n:
                return None
            nlen = math.sqrt(nvec.x * nvec.x + nvec.y * nvec.y + nvec.z * nvec.z)
            if nlen <= 1e-12:
                return None
            dot = (nvec.x * tx + nvec.y * ty + nvec.z * tz) / nlen
            if bool(getattr(co, "isParamReversed", False)):
                rev_dot = dot
            else:
                fwd_dot = dot
        except Exception:
            return None
    if fwd_dot is None or rev_dot is None:
        return None
    if abs(fwd_dot - rev_dot) <= 1e-6:
        return None
    return rev_dot > fwd_dot


def _normalize_ref_normal(ref_face_normal) -> tuple:
    if not isinstance(ref_face_normal, (list, tuple)) or len(ref_face_normal) != 3:
        raise _sdk().CADRuleError(f"apply_chamfer ref_face_normal must be a 3-vector (nx, ny, nz), got {ref_face_normal!r}.")
    nx, ny, nz = (float(ref_face_normal[0]), float(ref_face_normal[1]), float(ref_face_normal[2]))
    mag = math.sqrt(nx * nx + ny * ny + nz * nz)
    if mag <= 1e-12:
        raise _sdk().CADRuleError(f"apply_chamfer ref_face_normal must be non-zero, got {ref_face_normal!r}.")
    return (nx / mag, ny / mag, nz / mag)


def _validate_chamfer_expr(val: Any, label: str) -> str:
    if isinstance(val, bool):
        raise _sdk().CADRuleError(f"apply_chamfer {label} cannot be a boolean ({val!r}).")
    text = str(val).strip()
    if not text:
        raise _sdk().CADRuleError(f"apply_chamfer {label} cannot be empty.")
    return text


def apply_chamfer(
    comp: adsk.fusion.Component,
    edges=None,
    dist_expr: Optional[str] = None,
    name: Optional[str] = None,
    tangent_chain: bool = False,
    dist2_expr: Optional[str] = None,
    angle_expr: Optional[str] = None,
    is_flipped: bool = False,
    edge_sets: Optional[Sequence[dict]] = None,
    corner_type: Optional[Any] = None,
    ref_face_normal: Optional[Sequence[float]] = None,
    diagnose: bool = True,
) -> adsk.fusion.ChamferFeature:
    """Expression-driven equal, two-distance, or distance-and-angle ChamferFeature wrapper (supports multi-edge-set batching, `corner_type`, `ref_face_normal` orientation, and failing-edge diagnosis)."""
    if dist2_expr is not None and angle_expr is not None:
        raise _sdk().CADRuleError(
            "apply_chamfer cannot specify both 'dist2_expr' and 'angle_expr'; "
            "choose either two-distance or distance-and-angle chamfer."
        )
    sets_to_add: List[dict] = []
    if edge_sets is not None:
        sets_to_add.extend(edge_sets)
    if edges is not None:
        raw_edges = list(edges) if isinstance(edges, (list, tuple)) else _sdk()._iter_collection(edges)
        if raw_edges and all(isinstance(it, dict) and "edges" in it for it in raw_edges):
            sets_to_add.extend(raw_edges)
        else:
            sets_to_add.insert(0, {
                "edges": raw_edges,
                "dist": dist_expr,
                "dist2": dist2_expr,
                "angle": angle_expr,
                "is_flipped": is_flipped,
                "tangent_chain": tangent_chain,
                "ref_face_normal": ref_face_normal,
            })

    if not sets_to_add:
        raise _sdk().CADRuleError(f"apply_chamfer called with empty edge set.{_sdk()._format_last_find_edges_diag()}")

    prepared_sets = []
    for set_idx, s_spec in enumerate(sets_to_add):
        edge_items = _sdk()._iter_collection(s_spec.get("edges") or [])
        if not edge_items:
            raise _sdk().CADRuleError(f"apply_chamfer called with empty edge set.{_sdk()._format_last_find_edges_diag()}")
        d1_raw = s_spec.get("dist")
        if d1_raw is None:
            d1_raw = s_spec.get("dist_expr", dist_expr)
        if d1_raw is None:
            raise _sdk().CADRuleError("apply_chamfer edge set missing 'dist' / 'dist_expr'.")
        d1 = _validate_chamfer_expr(d1_raw, f"edge_sets[{set_idx}].dist")

        set_d2 = s_spec.get("dist2") if s_spec.get("dist2") is not None else s_spec.get("dist2_expr")
        set_ang = s_spec.get("angle") if s_spec.get("angle") is not None else s_spec.get("angle_expr")
        if set_d2 is not None and set_ang is not None:
            raise _sdk().CADRuleError(
                f"apply_chamfer edge_sets[{set_idx}] cannot specify both 'dist2' and 'angle'; "
                "choose either two-distance or distance-and-angle chamfer."
            )
        d2_raw = set_d2 if set_d2 is not None else (None if set_ang is not None else dist2_expr)
        ang_raw = set_ang if set_ang is not None else (None if set_d2 is not None else angle_expr)
        d2 = _validate_chamfer_expr(d2_raw, f"edge_sets[{set_idx}].dist2") if d2_raw is not None else None
        ang = _validate_chamfer_expr(ang_raw, f"edge_sets[{set_idx}].angle") if ang_raw is not None else None
        flipped = bool(s_spec.get("is_flipped", is_flipped))
        tc = bool(s_spec.get("tangent_chain", tangent_chain))
        rfn = s_spec.get("ref_face_normal")
        if rfn is None:
            rfn = ref_face_normal

        if rfn is not None and (d2 is not None or ang is not None):
            target_n = _normalize_ref_normal(rfn)
            unflipped_edges = []
            flipped_edges = []
            for e in edge_items:
                needs_flip = _edge_needs_chamfer_flip(e, target_n)
                eff_flip = (not flipped) if needs_flip is True else flipped
                if eff_flip:
                    flipped_edges.append(e)
                else:
                    unflipped_edges.append(e)
            if unflipped_edges:
                prepared_sets.append((set_idx, unflipped_edges, _sdk()._as_collection(unflipped_edges), d1, d2, ang, False, tc))
            if flipped_edges:
                prepared_sets.append((set_idx, flipped_edges, _sdk()._as_collection(flipped_edges), d1, d2, ang, True, tc))
        else:
            col = _sdk()._as_collection(edge_items)
            if col.count == 0:
                raise _sdk().CADRuleError(f"apply_chamfer called with empty edge set.{_sdk()._format_last_find_edges_diag()}")
            prepared_sets.append((set_idx, list(edge_items), col, d1, d2, ang, flipped, tc))

    if not prepared_sets:
        raise _sdk().CADRuleError(f"apply_chamfer called with empty edge set.{_sdk()._format_last_find_edges_diag()}")

    resolved_corner = _resolve_chamfer_corner_type(corner_type) if corner_type is not None else None

    def _build_chamfer_input(sets_spec):
        ci = comp.features.chamferFeatures.createInput2()
        if resolved_corner is not None:
            ci.cornerType = resolved_corner
        for s_idx, _items, col, d1_s, d2_s, ang_s, fl_s, tc_s in sets_spec:
            if ang_s is not None:
                mode = "distance_and_angle"
                added = ci.chamferEdgeSets.addDistanceAndAngleChamferEdgeSet(
                    col,
                    _adsk().core.ValueInput.createByString(d1_s),
                    _adsk().core.ValueInput.createByString(ang_s),
                    fl_s,
                    tc_s,
                )
            elif d2_s is not None:
                mode = "two_distances"
                added = ci.chamferEdgeSets.addTwoDistancesChamferEdgeSet(
                    col,
                    _adsk().core.ValueInput.createByString(d1_s),
                    _adsk().core.ValueInput.createByString(d2_s),
                    fl_s,
                    tc_s,
                )
            else:
                mode = "equal_distance"
                added = ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(
                    col,
                    _adsk().core.ValueInput.createByString(d1_s),
                    tc_s,
                )
            if added is False:
                raise _sdk().CADRuleError(
                    f"apply_chamfer edge_sets[{s_idx}] ({mode}) was rejected by Fusion "
                    f"(dist={d1_s!r}, dist2={d2_s!r}, angle={ang_s!r}, is_flipped={fl_s}, tangent_chain={tc_s})."
                )
        return ci

    ch_in = _build_chamfer_input(prepared_sets)
    tl = _comp_timeline(comp)
    pre_tl_count = _timeline_count_safe(tl)
    feat = None
    try:
        feat = comp.features.chamferFeatures.add(ch_in)
        if name:
            feat.name = name
        return _sdk().assert_healthy(feat, name)
    except Exception as exc:
        rollback_warn: Optional[str] = None
        if feat is not None:
            if not _delete_trial_feature(feat, timeline=tl, expected_tl_count=pre_tl_count):
                fname = str(getattr(feat, "name", None) or type(feat).__name__)
                rollback_warn = f"DIAGNOSIS ROLLBACK FAILED: trial feature {fname} may remain in the timeline"
        if not diagnose or _is_direct_modeling_design(comp):
            if rollback_warn:
                enriched = _build_enriched_exception(exc, f"[apply_chamfer: {rollback_warn}]")
                if enriched is exc:
                    raise enriched
                raise enriched from exc
            raise
        if rollback_warn:
            diag_text = f"[apply_chamfer diagnosis aborted: {rollback_warn}]"
        else:
            try:
                flat_edges: List[Any] = []
                flat_meta: List[Tuple[int, str, Optional[str], Optional[str], bool, bool]] = []
                for s_idx, e_items, _col, d1_s, d2_s, ang_s, fl_s, tc_s in prepared_sets:
                    meta = (s_idx, d1_s, d2_s, ang_s, fl_s, tc_s)
                    for e in e_items:
                        flat_edges.append(e)
                        flat_meta.append(meta)

                def _add_chamfer_subset(idxs: Sequence[int], override_d1_mm: Optional[float] = None):
                    grouped: Dict[tuple, List[Any]] = {}
                    for i in idxs:
                        meta = flat_meta[i]
                        grouped.setdefault(meta, []).append(flat_edges[i])
                    sub_sets = []
                    for (s_idx, d1_s, d2_s, ang_s, fl_s, tc_s), sub_items in grouped.items():
                        use_d1, use_d2 = d1_s, d2_s
                        if override_d1_mm is not None:
                            use_d1 = f"{override_d1_mm:.4g} mm"
                            if d2_s is not None:
                                orig_d1 = _eval_size_expr_mm(comp, d1_s)
                                orig_d2 = _eval_size_expr_mm(comp, d2_s)
                                if orig_d1 and orig_d2 and orig_d1 > 0.0:
                                    use_d2 = f"{override_d1_mm * (orig_d2 / orig_d1):.4g} mm"
                                else:
                                    use_d2 = use_d1
                        sub_sets.append((s_idx, sub_items, _sdk()._as_collection(sub_items), use_d1, use_d2, ang_s, fl_s, tc_s))
                    ci = _build_chamfer_input(sub_sets)
                    return comp.features.chamferFeatures.add(ci)

                diag_text = _sdk()._diagnose_blend_failure(
                    "apply_chamfer",
                    flat_edges,
                    lambda idxs: _add_chamfer_subset(idxs, None),
                    lambda idx: _eval_size_expr_mm(comp, flat_meta[idx][1]),
                    lambda idxs, sz_mm: _add_chamfer_subset(idxs, sz_mm),
                    timeline=tl,
                )
            except Exception as diag_exc:
                diag_text = f"[apply_chamfer diagnosis failed: {type(diag_exc).__name__}: {diag_exc}]"
        enriched = _build_enriched_exception(exc, diag_text)
        if enriched is exc:
            raise enriched
        raise enriched from exc


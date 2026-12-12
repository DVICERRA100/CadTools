"""Declarative part compiler, nested timeline checkpoints, 1-call COTS anchoring, and packet-driven joint rigging."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass, field
import inspect
import json
import math
import os
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple
import warnings

from _geom_math import is_cots_occ

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # Allow pure-Python unit tests outside Fusion's embedded runtime
    adsk = None  # type: ignore


class CADCompileError(RuntimeError):
    """Structured error raised by `cad_compiler` with explicit op_name and missing-selection context."""


def _require_op_key(op_spec: dict, key: str, op_name: str) -> Any:
    """Fetch required `key` from `op_spec`, raising `CADCompileError` with `op_name` context if missing."""
    if not isinstance(op_spec, dict) or key not in op_spec or op_spec[key] is None:
        raise CADCompileError(
            f"compile_part op '{op_name}': missing required key '{key}'."
        )
    return op_spec[key]


@dataclass
class CheckpointResult:
    """Outcome of a nested `checkpoint()` block."""

    label: str
    ok: bool = True
    error: Optional[str] = None
    start_idx: int = 0
    end_idx: int = 0
    rolled_back_count: int = 0
    extra: Dict[str, Any] = field(default_factory=dict)


def _rollback_timeline_range(design, target_count: int) -> int:
    """Roll back timeline items added after `target_count` and return the count deleted."""
    tl = design.timeline
    start_count = int(tl.count)
    if start_count <= target_count:
        return 0
    if hasattr(tl, "deleteAllAfterMarker") and hasattr(tl, "markerPosition"):
        try:
            tl.markerPosition = int(target_count)
            tl.deleteAllAfterMarker()
            after = int(tl.count)
            if after < start_count:
                return start_count - after
        except Exception:
            pass
    cur = int(tl.count)
    deleted = 0
    while cur > target_count:
        try:
            it = tl.item(cur - 1)
            if getattr(it, "isGroup", False):
                try:
                    it.isCollapsed = True
                except Exception:
                    pass
                it.deleteMe(True)
            else:
                ent = getattr(it, "entity", None)
                if ent is not None and hasattr(ent, "deleteMe"):
                    ent.deleteMe()
                elif hasattr(it, "deleteMe"):
                    it.deleteMe()
                else:
                    break
            deleted += 1
        except Exception:
            break
        nxt = int(tl.count)
        if nxt >= cur:
            break
        cur = nxt
    return deleted


@contextmanager
def checkpoint(
    design,
    label: str,
    *,
    rollback_on_error: bool = True,
    reraise: bool = False,
):
    """Nested feature checkpoint that rolls back only its own timeline additions on error."""
    start_idx = int(design.timeline.count)
    cp = CheckpointResult(label=label, start_idx=start_idx, end_idx=start_idx)
    try:
        yield cp
        cp.end_idx = int(design.timeline.count)
    except Exception as exc:
        cp.ok = False
        cp.error = f"{type(exc).__name__}: {exc}"
        if rollback_on_error:
            cp.rolled_back_count = _rollback_timeline_range(design, start_idx)
        cp.end_idx = int(design.timeline.count)
        if reraise:
            raise


def match_cots_to_hosts(
    cots_records: Sequence[dict],
    host_records: Sequence[dict],
    *,
    host_map: Optional[Dict[str, str]] = None,
    coaxial_stacks: Optional[Sequence[dict]] = None,
    pad_mm: float = 1.0,
) -> Dict[str, Optional[str]]:
    """Map each COTS occurrence to its best structural host via `host_map`, coaxial stacks, or AABB proximity."""
    hmap = dict(host_map or {})
    host_names = {h["name"] for h in host_records}
    host_by_comp = {str(h.get("component") or h["name"]).lower(): h["name"] for h in host_records}

    coax_partners: Dict[str, List[str]] = {}
    for st in (coaxial_stacks or []):
        raw_members = st.get("parts") or st.get("members") or []
        members: List[str] = []
        for m in raw_members:
            if isinstance(m, dict):
                tok = str(m.get("body") or m.get("component") or m.get("name") or "").strip()
                if tok:
                    members.append(tok)
                    if "/" in tok:
                        members.append(tok.split("/")[0])
                        members.append(tok.rsplit("/", 1)[0].rsplit("/", 1)[-1])
            elif m is not None:
                tok = str(m).strip()
                if tok:
                    members.append(tok)
        for m in members:
            coax_partners.setdefault(m.lower(), []).extend(members)

    def _bbox_gap2(a: Sequence[float], b: Sequence[float]) -> float:
        dx = max(0.0, max(a[0] - b[3], b[0] - a[3]))
        dy = max(0.0, max(a[1] - b[4], b[1] - a[4]))
        dz = max(0.0, max(a[2] - b[5], b[2] - a[5]))
        return dx * dx + dy * dy + dz * dz

    def _center(b: Sequence[float]) -> Tuple[float, float, float]:
        return (0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), 0.5 * (b[2] + b[5]))

    pad_mm2 = float(pad_mm) ** 2
    hosts_with_bb = [(hr["name"], hr["bbox_mm"], _center(hr["bbox_mm"])) for hr in host_records if hr.get("bbox_mm")]

    out: Dict[str, Optional[str]] = {}
    for cr in cots_records:
        cname = cr["name"]
        if cname in hmap:
            out[cname] = hmap[cname]
            continue
        matched = None
        for cand in coax_partners.get(cname.lower(), []):
            if cand in host_names:
                matched = cand
                break
            hc = host_by_comp.get(cand.lower().split(":")[0])
            if hc:
                matched = hc
                break
        if matched:
            out[cname] = matched
            continue
        cbb = cr.get("bbox_mm")
        if cbb and hosts_with_bb:
            cx, cy, cz = _center(cbb)
            best_host = None
            best_score = (1e18, 1e18)
            for hname, hbb, (hx, hy, hz) in hosts_with_bb:
                gap2 = _bbox_gap2(cbb, hbb)
                cdist2 = (cx - hx) ** 2 + (cy - hy) ** 2 + (cz - hz) ** 2
                score = (0.0 if gap2 <= pad_mm2 else gap2, cdist2)
                if score < best_score:
                    best_score = score
                    best_host = hname
            out[cname] = best_host
        else:
            out[cname] = None
    return out


def partition_moving_occurrences(
    occ_names: Sequence[str],
    grounded_names: Sequence[str],
    rigid_edges: Sequence[Tuple[str, str]],
    non_rigid_edges: Sequence[Tuple[str, str]],
) -> Tuple[Set[str], Set[str]]:
    """BFS-partition occurrences into `(static_tops, moving_tops)` using grounded nodes and rigid vs non-rigid edges."""
    all_set = set(occ_names)
    adj: Dict[str, Set[str]] = {n: set() for n in all_set}
    for a, b in rigid_edges:
        if a in adj and b in adj:
            adj[a].add(b)
            adj[b].add(a)

    static_set: Set[str] = set()
    queue = [g for g in grounded_names if g in all_set]
    for g in queue:
        static_set.add(g)
    qi = 0
    while qi < len(queue):
        u = queue[qi]
        qi += 1
        for v in adj.get(u, ()):
            if v not in static_set:
                static_set.add(v)
                queue.append(v)

    moving_set = all_set - static_set
    # If nothing was grounded, BFS from non-rigid endpoints across rigid edges so rigidly attached
    # hardware/fasteners on moving links stay in `moving_set`!
    if not static_set and non_rigid_edges:
        moving_set = {x for pair in non_rigid_edges for x in pair if x in all_set}
        m_queue = list(moving_set)
        m_qi = 0
        while m_qi < len(m_queue):
            u = m_queue[m_qi]
            m_qi += 1
            for v in adj.get(u, ()):
                if v not in moving_set:
                    moving_set.add(v)
                    m_queue.append(v)
        static_set = all_set - moving_set
    return static_set, moving_set


def _same_occurrence(a, b) -> bool:
    """SWIG-safe occurrence identity check: compare `entityToken` when present, falling back to `==`."""
    if a is b:
        return True
    tok_a = getattr(a, "entityToken", None)
    tok_b = getattr(b, "entityToken", None)
    if tok_a and tok_b:
        return str(tok_a) == str(tok_b)
    try:
        return bool(a == b)
    except Exception:
        return False


def _resolve_plane_arg(comp, plane_spec, *, design=None, occ=None):
    """Resolve plane shorthand `'xy'|'xz'|'yz'`, `'root:<PlaneName>'`, or pass through a ConstructionPlane/BRepFace."""
    if isinstance(plane_spec, str):
        raw = plane_spec.strip()
        p = raw.lower()
        if p == "xy":
            return comp.xYConstructionPlane
        if p == "xz":
            return comp.xZConstructionPlane
        if p == "yz":
            return comp.yZConstructionPlane
        if p.startswith("root:"):
            pname = raw.split(":", 1)[1].strip()
            if not pname:
                raise ValueError(f"Empty root plane name in {plane_spec!r}; expected 'root:<PlaneName>'.")
            des = design or getattr(comp, "parentDesign", None)
            root_comp = getattr(des, "rootComponent", None) if des is not None else None
            if root_comp is None:
                raise CADCompileError(
                    f"Cannot resolve root plane {plane_spec!r}: design.rootComponent is unavailable."
                )
            pl = None
            cplanes = getattr(root_comp, "constructionPlanes", None)
            if cplanes is not None:
                if hasattr(cplanes, "itemByName"):
                    pl = cplanes.itemByName(pname)
                if pl is None and hasattr(cplanes, "count") and hasattr(cplanes, "item"):
                    target_low = pname.lower()
                    for ci in range(int(cplanes.count)):
                        cand = cplanes.item(ci)
                        if str(getattr(cand, "name", "") or "").strip().lower() == target_low:
                            pl = cand
                            break
            if pl is None:
                p_low = pname.lower()
                if p_low == "xy" and hasattr(root_comp, "xYConstructionPlane"):
                    pl = root_comp.xYConstructionPlane
                elif p_low == "xz" and hasattr(root_comp, "xZConstructionPlane"):
                    pl = root_comp.xZConstructionPlane
                elif p_low == "yz" and hasattr(root_comp, "yZConstructionPlane"):
                    pl = root_comp.yZConstructionPlane
            if pl is None:
                avail: List[str] = []
                if cplanes is not None and hasattr(cplanes, "count") and hasattr(cplanes, "item"):
                    avail = [str(getattr(cplanes.item(ci), "name", "")) for ci in range(int(cplanes.count))]
                raise CADCompileError(
                    f"Root construction plane '{pname}' not found on rootComponent (available: {avail})."
                )
            if (
                occ is not None
                and getattr(pl, "component", None) is getattr(occ, "component", None)
                and hasattr(pl, "createForAssemblyContext")
            ):
                try:
                    pl = pl.createForAssemblyContext(occ)
                except Exception:
                    pass
            return pl
        raise ValueError(f"Unknown plane shorthand {plane_spec!r}; expected 'xy', 'xz', 'yz', or 'root:<PlaneName>'.")
    return plane_spec


def _is_root_plane_binding(plane_spec, resolved_plane, comp, design) -> bool:
    if isinstance(plane_spec, str) and plane_spec.strip().lower().startswith("root:"):
        return True
    root_comp = getattr(design, "rootComponent", None) if design is not None else None
    if root_comp is not None and comp is not root_comp:
        if getattr(resolved_plane, "component", None) is root_comp:
            return True
    return False


def _sketch_on_resolved_plane(sdk, comp, plane, sk_name: str, *, is_root_plane: bool, occ=None):
    if is_root_plane and occ is not None:
        try:
            return sdk.sketch_on_face(comp, plane, sk_name, occurrence=occ)
        except TypeError:
            pass
    return sdk.sketch_on_face(comp, plane, sk_name)


def _live_user_params_mm(design) -> Dict[str, float]:
    """Build a live `{param_name: value_mm}` dictionary from `design.userParameters` (safe on text params)."""
    import cad_sdk as sdk

    out: Dict[str, float] = {}
    ups = getattr(design, "userParameters", None)
    if ups is None or not hasattr(ups, "count") or not hasattr(ups, "item"):
        return out
    for i in range(int(ups.count)):
        try:
            up = ups.item(i)
            pname = str(getattr(up, "name", "") or "").strip()
            if not pname:
                continue
            val = sdk.param_mm(up, default=None)
            if val is not None:
                out[pname] = val
                continue
            expr = str(getattr(up, "expression", "") or "").strip()
            if expr:
                import shape2d as _s2d
                out[pname] = _s2d.eval_mm(expr, params=out, design=design if hasattr(design, "unitsManager") else None)
        except Exception:
            continue
    return out


def _invoke_selector(fn: Callable, target: Any, params_mm: Dict[str, float]):
    """Invoke a 1-arg `(target,)` or 2-arg/kwarg `(target, params)` edge/face selector cleanly."""
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):
        return fn(target)
    params = list(sig.parameters.values())
    if "params" in sig.parameters:
        p_obj = sig.parameters["params"]
        if p_obj.kind == inspect.Parameter.POSITIONAL_ONLY:
            return fn(target, params_mm)
        return fn(target, params=params_mm)
    pos_params = [
        p for p in params
        if p.kind in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD)
    ]
    has_var_pos = any(p.kind == inspect.Parameter.VAR_POSITIONAL for p in params)
    has_var_kw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params)
    if len(pos_params) >= 2 or has_var_pos:
        return fn(target, params_mm)
    if has_var_kw:
        return fn(target, params=params_mm)
    return fn(target)


def _validate_chamfer_blend_guard(
    op_spec: dict,
    op_name: str,
    eff_corner_type: Any,
    raw_sets: Any,
    *,
    allow_blend_chamfer: Optional[bool] = None,
) -> None:
    if not _is_blend_corner_type(eff_corner_type):
        return
    if bool(op_spec.get("allow_blend_chamfer", False) if allow_blend_chamfer is None else allow_blend_chamfer):
        return
    if raw_sets is not None:
        blend_tc = any(bool(s.get("tangent_chain", op_spec.get("tangent_chain", True))) for s in raw_sets)
    else:
        blend_tc = bool(op_spec.get("tangent_chain", True))
    if blend_tc:
        raise ValueError(
            f"compile_part op '{op_name}': corner_type='blend' with tangent_chain=True risks an ASM kernel hang. "
            "Use corner_type='chamfer' or 'miter', set tangent_chain=False, or pass allow_blend_chamfer=True to override."
        )


def _iter_items_safe(seq) -> List[Any]:
    if seq is None:
        return []
    if hasattr(seq, "count") and hasattr(seq, "item") and not callable(seq.count):
        return [seq.item(i) for i in range(int(seq.count))]
    if isinstance(seq, (list, tuple, set)):
        return list(seq)
    return []


def _summarize_body_geom_diag(body) -> dict:
    """Compact pre-rollback summary of a solid body for selector/chamfer/fillet diagnostics."""
    if body is None:
        return {}
    diag: Dict[str, Any] = {"body": str(getattr(body, "name", "") or "?")}
    try:
        bb = getattr(body, "boundingBox", None)
        if bb is not None and getattr(bb, "minPoint", None) is not None and getattr(bb, "maxPoint", None) is not None:
            diag["bbox_mm"] = [
                round(float(bb.minPoint.x) * 10.0, 2), round(float(bb.minPoint.y) * 10.0, 2), round(float(bb.minPoint.z) * 10.0, 2),
                round(float(bb.maxPoint.x) * 10.0, 2), round(float(bb.maxPoint.y) * 10.0, 2), round(float(bb.maxPoint.z) * 10.0, 2),
            ]
    except Exception:
        pass
    try:
        faces = getattr(body, "faces", None)
        edges = getattr(body, "edges", None)
        if faces is not None and hasattr(faces, "count"):
            diag["face_count"] = int(faces.count)
        if edges is not None and hasattr(edges, "count"):
            ec = int(edges.count)
            diag["edge_count"] = ec
            lengths, zs = [], set()
            for i in range(min(ec, 120)):
                e = edges.item(i)
                el = getattr(e, "length", None)
                if isinstance(el, (int, float)):
                    lengths.append(float(el) * 10.0)
                ebb = getattr(e, "boundingBox", None)
                if ebb is not None and getattr(ebb, "minPoint", None) is not None and getattr(ebb, "maxPoint", None) is not None:
                    z0, z1 = float(ebb.minPoint.z) * 10.0, float(ebb.maxPoint.z) * 10.0
                    if abs(z1 - z0) <= 0.05:
                        zs.add(round(0.5 * (z0 + z1), 2))
            if lengths:
                diag["edge_len_mm"] = [round(min(lengths), 3), round(max(lengths), 3)]
            if zs:
                diag["planar_edge_z_mm"] = sorted(zs)[:10]
    except Exception:
        pass
    return diag


def _summarize_selection_diag(selected, op_spec: Optional[dict] = None) -> dict:
    """Summarize resolved edges/faces right before a failing op rolls back."""
    items = _iter_items_safe(selected)
    if not items:
        return {}
    diag: Dict[str, Any] = {"selected_count": len(items)}
    lengths, mids = [], []
    for it in items[:80]:
        try:
            el = getattr(it, "length", None)
            if isinstance(el, (int, float)):
                lengths.append(float(el) * 10.0)
            bb = getattr(it, "boundingBox", None)
            if bb is not None and getattr(bb, "minPoint", None) is not None and getattr(bb, "maxPoint", None) is not None and len(mids) < 6:
                mids.append([
                    round(0.5 * (float(bb.minPoint.x) + float(bb.maxPoint.x)) * 10.0, 2),
                    round(0.5 * (float(bb.minPoint.y) + float(bb.maxPoint.y)) * 10.0, 2),
                    round(0.5 * (float(bb.minPoint.z) + float(bb.maxPoint.z)) * 10.0, 2),
                ])
        except Exception:
            continue
    if lengths:
        diag["selected_len_mm"] = [round(min(lengths), 3), round(max(lengths), 3)]
    if mids:
        diag["sample_midpoints_mm"] = mids
    if isinstance(op_spec, dict):
        for k in ("dist", "dist2", "radius", "angle", "thickness", "corner_type", "tangent_chain"):
            if op_spec.get(k) is not None:
                diag[k] = op_spec[k]
    return diag


def _validate_selection(sel, op_name: str, kind: str, label: str, *, body=None):
    if sel is None:
        raise CADCompileError(f"compile_part op '{op_name}': '{kind}' received None for {label}.")
    if isinstance(sel, dict):
        raise CADCompileError(
            f"compile_part op '{op_name}': '{kind}' expected a sequence/ObjectCollection for {label}, "
            f"got dict (keys={list(sel.keys())})."
        )
    empty = False
    if hasattr(sel, "count") and not callable(sel.count):
        empty = int(sel.count) == 0
    elif hasattr(sel, "__len__"):
        empty = len(sel) == 0
    if empty:
        bdiag = _summarize_body_geom_diag(body)
        hint = f" [body_diag={bdiag}]" if bdiag else ""
        raise CADCompileError(f"compile_part op '{op_name}': '{kind}' resolved 0 items for {label}.{hint}")
    return sel


def _is_blend_corner_type(corner_type: Any) -> bool:
    if corner_type is None:
        return False
    if isinstance(corner_type, str):
        return corner_type.strip().lower().replace("_", "") in ("blend", "blendcornertype")
    if adsk is not None:
        enum_cls = getattr(getattr(adsk, "fusion", None), "ChamferCornerTypes", None)
        if enum_cls is not None:
            blend_val = getattr(enum_cls, "BlendCornertype", getattr(enum_cls, "BlendCornerType", None))
            if blend_val is not None and corner_type == blend_val:
                return True
    return False


_POST_COTS_GROUP_NAMES = frozenset({"purchased hardware", "assembly joints", "assembly fasteners"})


def _detect_post_cots_timeline_groups(design) -> List[dict]:
    """Detect existing Purchased Hardware / Assembly Joints / Assembly Fasteners timeline groups."""
    found: List[dict] = []
    seen_names: Set[str] = set()
    tl = getattr(design, "timeline", None)
    if tl is None:
        return found
    tl_count = int(getattr(tl, "count", 0) or 0)
    for idx in range(tl_count):
        try:
            it = tl.item(idx)
            nm = str(getattr(it, "name", "") or "").strip()
            low = nm.lower()
            if low in _POST_COTS_GROUP_NAMES and low not in seen_names:
                seen_names.add(low)
                found.append({"name": nm, "index": idx})
        except Exception:
            continue
    tl_groups = getattr(tl, "timelineGroups", None)
    if tl_groups is not None and hasattr(tl_groups, "count") and hasattr(tl_groups, "item"):
        for gi in range(int(tl_groups.count)):
            try:
                grp = tl_groups.item(gi)
                nm = str(getattr(grp, "name", "") or "").strip()
                low = nm.lower()
                if low in _POST_COTS_GROUP_NAMES and low not in seen_names:
                    seen_names.add(low)
                    g_idx = getattr(grp, "index", -1)
                    found.append({"name": nm, "index": int(g_idx) if g_idx is not None else -1})
            except Exception:
                continue
    return found


def _resolve_target_parent(root, target_spec: Any, subasm_cache: Dict[str, Any], sdk):
    """Resolve a target parent Component (from Component, Occurrence, or sub-assembly name) -> `(parent_comp, root_occ)`."""
    if target_spec is None or target_spec is root:
        return root, None
    if isinstance(target_spec, str):
        sname = target_spec.strip()
        if not sname:
            return root, None
        skey = sname.lower()
        if skey in subasm_cache:
            cached_occ = subasm_cache[skey]
            return cached_occ.component, cached_occ
        occs = getattr(root, "occurrences", None)
        if occs is not None and hasattr(occs, "count") and hasattr(occs, "item"):
            for i in range(int(occs.count)):
                o = occs.item(i)
                oname = str(getattr(o, "name", "") or "").strip().lower()
                cname = str(getattr(getattr(o, "component", None), "name", "") or "").strip().lower()
                if skey in (oname, oname.rsplit(":", 1)[0], cname):
                    subasm_cache[skey] = o
                    return o.component, o
        new_occ = sdk.create_component(root, sname)
        subasm_cache[skey] = new_occ
        return new_occ.component, new_occ
    comp_attr = getattr(target_spec, "component", None)
    if comp_attr is not None:
        return comp_attr, target_spec
    # Already a Component
    parent_occ = None
    occs = getattr(root, "occurrences", None)
    if occs is not None and hasattr(occs, "count") and hasattr(occs, "item"):
        for i in range(int(occs.count)):
            o = occs.item(i)
            if getattr(o, "component", None) is target_spec:
                parent_occ = o
                break
    return target_spec, parent_occ


def _resolve_axis_arg(comp, axis_spec):
    """Resolve axis shorthand `'x'|'y'|'z'` or pass through a Fusion ConstructionAxis/BRepEdge."""
    if isinstance(axis_spec, str):
        a = axis_spec.strip().lower()
        if a == "x":
            return comp.xConstructionAxis
        if a == "y":
            return comp.yConstructionAxis
        if a == "z":
            return comp.zConstructionAxis
        raise ValueError(f"Unknown axis shorthand {axis_spec!r}; expected 'x', 'y', or 'z'.")
    return axis_spec


def _coalesce_coplanar_extrude_ops(ops: Sequence[dict]) -> List[dict]:
    """Auto-merge adjacent coplanar same-extent declarative Cut/Join extrude ops into one Shape2D union."""
    if not ops:
        return []

    # Collect op names referenced downstream (e.g. by mirror/circular_pattern) so we never swallow their individual identity.
    referenced_names = set()
    for op_spec in ops:
        for ref_key in ("features", "feature"):
            rv = op_spec.get(ref_key)
            if isinstance(rv, str):
                referenced_names.add(rv)
            elif isinstance(rv, (list, tuple)):
                for item in rv:
                    if isinstance(item, str):
                        referenced_names.add(item)

    merged: List[dict] = []

    def _plane_key(pl):
        if pl is None:
            return None
        if isinstance(pl, str):
            return ("plane_str", pl.strip().lower())
        tok = getattr(pl, "entityToken", None)
        if tok:
            return ("plane_tok", str(tok))
        return ("plane_id", id(pl))

    def _coplanar_key(op_spec: dict, idx: int):
        if callable(op_spec.get("fn")) or op_spec.get("coalesce") is False:
            return None
        if str(op_spec.get("op") or "").lower() != "extrude":
            return None
        op_name = str(op_spec.get("name") or "")
        if op_name and op_name in referenced_names:
            return None
        raw_op_kind = op_spec.get("operation")
        op_kind = str(raw_op_kind).lower() if raw_op_kind is not None else ("new" if idx == 0 else "join")
        if op_kind not in ("cut", "join"):
            return None
        if op_spec.get("shape") is None or op_spec.get("participant_bodies") is not None:
            return None
        pl = op_spec.get("plane")
        fn_raw = op_spec.get("face_normal")
        pl_key = _plane_key(pl) if pl is not None else (
            "face",
            tuple(fn_raw) if fn_raw is not None else None,
            op_spec.get("face_mode", "max"),
            op_spec.get("target_coord_mm"),
        )
        return (
            op_kind,
            pl_key,
            str(op_spec.get("distance")),
            str(op_spec.get("direction")),
            bool(op_spec.get("symmetric", False)),
            bool(op_spec.get("full_length", False)),
            str(op_spec.get("start_offset_expr")),
            str(op_spec.get("taper_angle_expr")),
        )

    prev_key = None
    for idx, op_spec in enumerate(ops):
        k = _coplanar_key(op_spec, idx)
        if k is not None and k == prev_key and merged:
            try:
                comb_shape = merged[-1]["shape"] | op_spec["shape"]
                new_prev = dict(merged[-1])
                new_prev["shape"] = comb_shape
                aliases = list(new_prev.get("_aliases") or [])
                if op_spec.get("name"):
                    aliases.append(str(op_spec["name"]))
                new_prev["_aliases"] = aliases
                merged[-1] = new_prev
                continue
            except Exception:
                pass
        merged.append(op_spec)
        prev_key = k
    return merged


def _op_extrude(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    raw_plane = op_spec.get("plane")
    is_root_pl = False
    if raw_plane is not None:
        plane = _resolve_plane_arg(comp, raw_plane, design=design, occ=occ)
        is_root_pl = _is_root_plane_binding(raw_plane, plane, comp, design)
    else:
        b = st["primary_body"]()
        if b is not None and op_spec.get("face_normal") is not None:
            _fp_kw = {
                "normal": op_spec["face_normal"],
                "mode": op_spec.get("face_mode", "max"),
                "target_coord_mm": op_spec.get("target_coord_mm"),
            }
            if op_spec.get("near_pt_mm") is not None:
                _fp_kw["near_pt_mm"] = op_spec["near_pt_mm"]
            plane = sdk.find_planar_face(b, **_fp_kw)
        else:
            plane = comp.xYConstructionPlane
    if kind in ("extrude_through_all", "extrude_to_face") and op_spec.get("start_offset_expr") is not None:
        so_str = str(op_spec["start_offset_expr"]).strip()
        if so_str and so_str not in ("0", "0 mm", "0.0 mm", "0.0"):
            plane = st["get_offset_plane"](plane, so_str, f"PL_{op_name}")
            is_root_pl = False
    shape_arg = _require_op_key(op_spec, "shape", op_name)
    dist_arg = _require_op_key(op_spec, "distance", op_name) if kind == "extrude" else None
    sk = _sketch_on_resolved_plane(sdk, comp, plane, f"SK_{op_name}", is_root_plane=is_root_pl, occ=occ)
    prof = sdk.compose_sketch_profiles(sk, shape_arg, design=design)
    b_cur = st["primary_body"]()
    st["last_body"] = b_cur
    op_kind = op_spec.get("operation", "new" if b_cur is None else "join")
    p_bodies = op_spec.get("participant_bodies")
    if p_bodies is None and str(op_kind).lower() == "cut":
        if b_cur is None:
            raise CADCompileError(
                f"compile_part op '{op_name}': cut extrude requires an existing solid body. {st['describe_bodies']()}"
            )
        p_bodies = [b_cur]
    if kind == "extrude_through_all":
        return sdk.extrude_through_all(
            comp, prof, operation=op_kind, direction=op_spec.get("direction", "neg"),
            participant_bodies=p_bodies, name=op_name,
        )
    if kind == "extrude_to_face":
        t_face = op_spec.get("target_face")
        if t_face is None and b_cur is not None and op_spec.get("target_face_normal") is not None:
            _tf_kw = {
                "normal": op_spec["target_face_normal"],
                "mode": op_spec.get("target_face_mode", "max"),
                "target_coord_mm": op_spec.get("target_face_coord_mm"),
            }
            if op_spec.get("target_face_near_pt_mm") is not None:
                _tf_kw["near_pt_mm"] = op_spec["target_face_near_pt_mm"]
            t_face = sdk.find_planar_face(b_cur, **_tf_kw)
        if t_face is None:
            raise CADCompileError(
                f"compile_part op '{op_name}': 'extrude_to_face' missing 'target_face' or matching 'target_face_normal'."
            )
        return sdk.extrude_to_face(
            comp, prof, t_face, operation=op_kind, participant_bodies=p_bodies,
            direction=op_spec.get("direction"), is_chained=bool(op_spec.get("is_chained", False)), name=op_name,
        )
    return sdk.extrude_distance(
        comp, prof, dist_arg, operation=op_kind, participant_bodies=p_bodies, name=op_name,
        direction=op_spec.get("direction"), start_offset_expr=op_spec.get("start_offset_expr"),
        taper_angle_expr=op_spec.get("taper_angle_expr"),
        symmetric=bool(op_spec.get("symmetric", False)), full_length=bool(op_spec.get("full_length", False)),
    )


def _op_holes(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    vis_solids = st["visible_solids"]()
    b = vis_solids[0] if vis_solids else None
    st["last_body"] = b
    if b is None and op_spec.get("participant_bodies") is None:
        raise CADCompileError(
            f"compile_part op '{op_name}': '{kind}' requires an existing solid body. {st['describe_bodies']()}"
        )
    raw_face_spec, raw_plane_spec = op_spec.get("face"), op_spec.get("plane")
    face, matched_body, is_root_pl = raw_face_spec, b, False
    if face is not None:
        face = _resolve_plane_arg(comp, face, design=design, occ=occ)
        is_root_pl = _is_root_plane_binding(raw_face_spec, face, comp, design)
    elif raw_plane_spec is not None:
        face = _resolve_plane_arg(comp, raw_plane_spec, design=design, occ=occ)
        is_root_pl = _is_root_plane_binding(raw_plane_spec, face, comp, design)
    elif vis_solids:
        _hf_kw = {
            "normal": op_spec.get("face_normal", (0, 0, 1)),
            "mode": op_spec.get("face_mode", "max"),
            "target_coord_mm": op_spec.get("target_coord_mm"),
        }
        if op_spec.get("near_pt_mm") is not None:
            _hf_kw["near_pt_mm"] = op_spec["near_pt_mm"]
        last_face_err, face = None, None
        for cand_b in vis_solids:
            try:
                face = sdk.find_planar_face(cand_b, **_hf_kw)
                matched_body = cand_b
                break
            except Exception as exc:
                if last_face_err is None:
                    last_face_err = exc
        if face is None and last_face_err is not None:
            raise last_face_err
    if face is None:
        raise CADCompileError(f"compile_part op '{op_name}': '{kind}' could not resolve target face/plane.")
    if op_spec.get("start_offset_expr") is not None:
        so_str = str(op_spec["start_offset_expr"]).strip()
        if so_str and so_str not in ("0", "0 mm", "0.0 mm", "0.0"):
            face = st["get_offset_plane"](face, so_str, f"PL_{op_name}")
            is_root_pl = False
    sk = _sketch_on_resolved_plane(sdk, comp, face, f"SK_{op_name}", is_root_plane=is_root_pl, occ=occ)
    pts = (
        sdk.add_hole_points_3d(sk, op_spec["points_3d_mm"], design=design)
        if op_spec.get("points_3d_mm") is not None
        else sdk.add_hole_points(sk, _require_op_key(op_spec, "points", op_name), design=design)
    )
    sdk.finish_sketch(sk)
    p_bodies = op_spec.get("participant_bodies") or ([matched_body] if matched_body is not None else None)
    hole_to_face = op_spec.get("to_face", op_spec.get("target_face"))
    common_kw = dict(
        depth_expr=op_spec.get("depth"),
        participant_bodies=p_bodies,
        drill_dir_xyz=op_spec.get("drill_dir_xyz"),
        tip_angle_expr=op_spec.get("tip_angle") or op_spec.get("tip_angle_expr"),
        flat_bottom=bool(op_spec.get("flat_bottom", False)),
        name=op_name,
        **({"to_face": hole_to_face, "match_shape": bool(op_spec.get("match_shape", True))} if hole_to_face is not None else {}),
    )
    if kind == "holes":
        return sdk.add_simple_holes(comp, pts, _require_op_key(op_spec, "dia", op_name), **common_kw)
    if kind == "counterbored_holes":
        return sdk.add_counterbored_holes(
            comp, pts, _require_op_key(op_spec, "dia", op_name),
            _require_op_key(op_spec, "cb_dia", op_name), _require_op_key(op_spec, "cb_depth", op_name),
            screw_head_od_mm=op_spec.get("screw_head_od_mm"), **common_kw,
        )
    return sdk.add_tapped_holes(
        comp, pts, _require_op_key(op_spec, "designation", op_name),
        thread_class=op_spec.get("thread_class", "6H"), is_modeled=bool(op_spec.get("is_modeled", False)), **common_kw,
    )


def _op_mirror(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    plane = _resolve_plane_arg(comp, _require_op_key(op_spec, "plane", op_name), design=design, occ=occ)
    feats = _validate_selection(st["resolve_refs"](_require_op_key(op_spec, "features", op_name)), op_name, kind, "features")
    return sdk.mirror_features(comp, feats, plane, name=op_name)


def _op_circular_pattern(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp = st["sdk"], st["comp"]
    axis = _resolve_axis_arg(comp, _require_op_key(op_spec, "axis", op_name))
    feats = _validate_selection(st["resolve_refs"](_require_op_key(op_spec, "features", op_name)), op_name, kind, "features")
    return sdk.circular_pattern_features(
        comp, feats, axis, _require_op_key(op_spec, "qty", op_name),
        angle_expr=str(op_spec.get("angle", "360 deg")), name=op_name,
    )


def _op_revolve(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    raw_plane = op_spec.get("plane", "xz")
    plane = _resolve_plane_arg(comp, raw_plane, design=design, occ=occ)
    is_root_pl = _is_root_plane_binding(raw_plane, plane, comp, design)
    axis = _resolve_axis_arg(comp, _require_op_key(op_spec, "axis", op_name))
    sk = _sketch_on_resolved_plane(sdk, comp, plane, f"SK_{op_name}", is_root_plane=is_root_pl, occ=occ)
    prof = sdk.compose_sketch_profiles(sk, _require_op_key(op_spec, "shape", op_name), design=design)
    b_cur = st["primary_body"]()
    st["last_body"] = b_cur
    op_kind = op_spec.get("operation", "new" if b_cur is None else "join")
    p_bodies = op_spec.get("participant_bodies")
    if p_bodies is None and str(op_kind).lower() == "cut":
        if b_cur is None:
            raise CADCompileError(
                f"compile_part op '{op_name}': cut revolve requires an existing solid body. {st['describe_bodies']()}"
            )
        p_bodies = [b_cur]
    return sdk.revolve_profile(
        comp, prof, axis, angle_expr=str(op_spec.get("angle", "360 deg")),
        operation=op_kind, name=op_name, participant_bodies=p_bodies,
    )


def _op_shell(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design = st["sdk"], st["comp"], st["design"]
    b = st["primary_body"]()
    st["last_body"] = b
    if b is None:
        raise CADCompileError(f"compile_part op '{op_name}': 'shell' requires an existing solid body.")
    if callable(op_spec.get("open_faces_fn")):
        open_faces = _invoke_selector(op_spec["open_faces_fn"], b, _live_user_params_mm(design))
    elif op_spec.get("open_faces") is not None:
        open_faces = op_spec["open_faces"]
    elif op_spec.get("open_face_normals") is not None:
        open_faces = [sdk.find_planar_face(b, normal=nrm, mode=op_spec.get("face_mode", "max")) for nrm in op_spec["open_face_normals"]]
    else:
        open_faces = [sdk.find_planar_face(b, normal=op_spec.get("face_normal", (0, 0, 1)), mode=op_spec.get("face_mode", "max"))]
    open_faces = _validate_selection(open_faces, op_name, kind, "open_faces", body=b)
    st["last_selected"] = open_faces
    return sdk.shell_body(comp, open_faces, _require_op_key(op_spec, "thickness", op_name), direction=op_spec.get("direction", "inside"), name=op_name)


def _op_draft(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    b = st["primary_body"]()
    st["last_body"] = b
    plane = _resolve_plane_arg(comp, _require_op_key(op_spec, "plane", op_name), design=design, occ=occ)
    if callable(op_spec.get("faces_fn")):
        if b is None:
            raise CADCompileError(f"compile_part op '{op_name}': 'draft' requires an existing solid body. {st['describe_bodies']()}")
        faces = _invoke_selector(op_spec["faces_fn"], b, _live_user_params_mm(design))
    else:
        faces = _require_op_key(op_spec, "faces", op_name)
    faces = _validate_selection(faces, op_name, kind, "faces", body=b)
    st["last_selected"] = faces
    return sdk.apply_draft(comp, plane, faces, _require_op_key(op_spec, "angle", op_name), name=op_name)


def _op_pocket(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, ctx = st["sdk"], st["comp"], st["ctx"]
    b = st["primary_body"]()
    st["last_body"] = b
    if b is None:
        raise CADCompileError(f"compile_part op '{op_name}': 'pocket' requires an existing solid body.")
    face = op_spec.get("face")
    if face is None:
        _pk_kw = {
            "normal": op_spec.get("face_normal", (0, 0, 1)),
            "mode": op_spec.get("face_mode", "max"),
            "target_coord_mm": op_spec.get("target_coord_mm"),
        }
        if op_spec.get("near_pt_mm") is not None:
            _pk_kw["near_pt_mm"] = op_spec["near_pt_mm"]
        face = sdk.find_planar_face(b, **_pk_kw)
    _sk_p, cut_feat, floor_face = sdk.cut_constant_wall_pocket(
        comp, b, face, _require_op_key(op_spec, "wall_t", op_name), _require_op_key(op_spec, "depth", op_name),
        name=op_name, floor_fillet_expr=op_spec.get("floor_fillet"), taper_angle_expr=op_spec.get("taper"),
    )
    if floor_face is not None:
        ctx.setdefault("faces", {})[op_name] = floor_face
    return cut_feat


def _op_loft(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    sections = _require_op_key(op_spec, "sections", op_name)
    if isinstance(sections, dict) or not hasattr(sections, "__len__") or len(sections) < 2:
        raise CADCompileError(f"compile_part op '{op_name}': 'loft' requires a sequence of at least 2 sections.")
    profs, top_off = [], op_spec.get("start_offset_expr")
    for s_idx, sec in enumerate(sections):
        raw_s_pl = sec.get("plane", op_spec.get("plane"))
        s_plane = _resolve_plane_arg(comp, raw_s_pl, design=design, occ=occ)
        is_root_pl = _is_root_plane_binding(raw_s_pl, s_plane, comp, design)
        off_expr = sec.get("start_offset_expr")
        if off_expr is None:
            off_expr = sec.get("offset_expr")
        if off_expr is None and s_idx == 0 and top_off is not None:
            off_expr = top_off
        if off_expr is not None and str(off_expr).strip() not in ("", "0", "0 mm", "0.0", "0.0 mm"):
            s_plane = st["get_offset_plane"](s_plane, str(off_expr), f"PL_{op_name}_{s_idx + 1}")
            is_root_pl = False
        sk_s = _sketch_on_resolved_plane(sdk, comp, s_plane, f"SK_{op_name}_{s_idx + 1}", is_root_plane=is_root_pl, occ=occ)
        raw_sec_profs = sdk.compose_sketch_profiles(sk_s, _require_op_key(sec, "shape", f"{op_name}.sections[{s_idx}]"), design=design)
        unwrapped = sdk._unwrap_loft_profiles(raw_sec_profs)
        if not isinstance(unwrapped, (list, tuple)) or len(unwrapped) != 1:
            got_n = len(unwrapped) if hasattr(unwrapped, "__len__") else type(unwrapped).__name__
            raise sdk.CADRuleError(f"compile_part op '{op_name}': loft section {s_idx + 1} produced {got_n} profiles (expected exactly 1).")
        profs.append(unwrapped[0])
    b_cur = st["primary_body"]()
    st["last_body"] = b_cur
    return sdk.loft_profiles(comp, profs, operation=op_spec.get("operation", "new" if b_cur is None else "join"), name=op_name)


def _op_split_body(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design, occ = st["sdk"], st["comp"], st["design"], st["occ"]
    b = op_spec.get("body") or st["primary_body"]()
    st["last_body"] = b
    if b is None:
        raise CADCompileError(f"compile_part op '{op_name}': 'split_body' requires an existing solid body. {st['describe_bodies']()}")
    raw_tool = op_spec.get("plane") if op_spec.get("plane") is not None else _require_op_key(op_spec, "splitting_tool", op_name)
    tool = _resolve_plane_arg(comp, raw_tool, design=design, occ=occ)
    if op_spec.get("start_offset_expr") is not None:
        so_str = str(op_spec["start_offset_expr"]).strip()
        if so_str and so_str not in ("0", "0 mm", "0.0 mm", "0.0"):
            tool = st["get_offset_plane"](tool, so_str, f"PL_{op_name}")
    return sdk.split_body(comp, b, tool, name=op_name)


def _op_fillet(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design = st["sdk"], st["comp"], st["design"]
    b = st["primary_body"]()
    st["last_body"] = b
    edges = st["select_edges"](op_name, kind, b, op_spec, _live_user_params_mm(design))
    st["last_selected"] = edges
    return sdk.apply_fillet(
        comp, edges, _require_op_key(op_spec, "radius", op_name), name=op_name,
        tangent_chain=bool(op_spec.get("tangent_chain", True)), allow_override=bool(op_spec.get("allow_override", False)),
    )


def _op_chamfer(st: dict, op_name: str, kind: str, op_spec: dict):
    sdk, comp, design = st["sdk"], st["comp"], st["design"]
    b = st["primary_body"]()
    st["last_body"] = b
    raw_sets = op_spec.get("edge_sets")
    raw_ct = op_spec.get("corner_type")
    eff_corner_type = "chamfer" if raw_ct is None else raw_ct
    _validate_chamfer_blend_guard(op_spec, op_name, eff_corner_type, raw_sets, allow_blend_chamfer=bool(op_spec.get("allow_blend_chamfer", False)))
    params_mm = _live_user_params_mm(design)
    extra_ch_kw: Dict[str, Any] = {}
    if op_spec.get("ref_face_normal") is not None:
        extra_ch_kw["ref_face_normal"] = op_spec["ref_face_normal"]
    if raw_sets is not None:
        if isinstance(raw_sets, dict) or not hasattr(raw_sets, "__len__") or len(raw_sets) == 0:
            raise CADCompileError(f"compile_part op '{op_name}': 'chamfer' edge_sets must be a non-empty sequence.")
        resolved_sets, flat_edges = [], []
        for s_idx, s_item in enumerate(raw_sets):
            s_copy = dict(s_item)
            s_edges = st["select_edges"](f"{op_name}.edge_sets[{s_idx}]", kind, b, s_item, params_mm)
            s_copy["edges"] = s_edges
            flat_edges.extend(_iter_items_safe(s_edges))
            resolved_sets.append(s_copy)
        st["last_selected"] = flat_edges
        for src_k, dst_k in (("dist", "dist_expr"), ("dist2", "dist2_expr"), ("angle", "angle_expr")):
            if op_spec.get(src_k) is not None:
                extra_ch_kw[dst_k] = op_spec[src_k]
        return sdk.apply_chamfer(
            comp, name=op_name, tangent_chain=bool(op_spec.get("tangent_chain", False)),
            is_flipped=bool(op_spec.get("is_flipped", False)), edge_sets=resolved_sets,
            corner_type=eff_corner_type, **extra_ch_kw,
        )
    edges = st["select_edges"](op_name, kind, b, op_spec, params_mm)
    st["last_selected"] = edges
    return sdk.apply_chamfer(
        comp, edges, _require_op_key(op_spec, "dist", op_name), name=op_name,
        tangent_chain=bool(op_spec.get("tangent_chain", False)), dist2_expr=op_spec.get("dist2"),
        angle_expr=op_spec.get("angle"), is_flipped=bool(op_spec.get("is_flipped", False)),
        corner_type=eff_corner_type, **extra_ch_kw,
    )


_COMPILE_OP_HANDLERS: Dict[str, Callable] = {
    "extrude": _op_extrude,
    "extrude_through_all": _op_extrude,
    "extrude_to_face": _op_extrude,
    "holes": _op_holes,
    "counterbored_holes": _op_holes,
    "tapped_holes": _op_holes,
    "mirror": _op_mirror,
    "circular_pattern": _op_circular_pattern,
    "revolve": _op_revolve,
    "shell": _op_shell,
    "draft": _op_draft,
    "pocket": _op_pocket,
    "loft": _op_loft,
    "split_body": _op_split_body,
    "fillet": _op_fillet,
    "chamfer": _op_chamfer,
}


def compile_part(
    root,
    spec: dict,
    *,
    packet_path: Optional[str] = None,
    verify: bool = True,
    strict_hygiene: bool = True,
    waived_regions: Optional[Sequence[dict]] = None,
    replace: bool = False,
    isolate_viewport: bool = True,
    atomic_part: Optional[bool] = None,
    check_global: bool = True,
    parent_comp: Optional[Any] = None,
    allow_post_cots_recompile: bool = False,
    _was_replace: bool = False,
    _subasm_cache: Optional[Dict[str, Any]] = None,
    _before_verify: Optional[Callable[[], None]] = None,
) -> dict:
    """Compile a declarative part `spec` with per-op checkpoints, strict hygiene pre-check, optional idempotent purge, viewport isolation, auto coplanar merge, material assignment, timeline grouping, and inline gate."""
    import cad_sdk as sdk

    t0 = time.perf_counter()
    design = root.parentDesign
    name = str(spec["name"])
    group_name = str(spec.get("group_name") or name)
    raw_ops = spec.get("ops", [])
    eff_strict_hygiene = bool(spec.get("strict_hygiene", strict_hygiene))
    ops = _coalesce_coplanar_extrude_ops(raw_ops)
    # R2-H6: Materialize part-local `spec["params"]` into Fusion userParameters before pre-flight & ops!
    raw_spec_params = spec.get("params")
    if raw_spec_params and getattr(design, "userParameters", None) is not None and hasattr(design.userParameters, "add"):
        p_specs: Dict[str, Any] = {}
        if isinstance(raw_spec_params, dict):
            for pk, pv in raw_spec_params.items():
                if isinstance(pv, (int, float)) and not isinstance(pv, bool):
                    p_specs[str(pk)] = f"{pv} mm"
                elif isinstance(pv, (str, tuple, list)):
                    p_specs[str(pk)] = pv
        elif isinstance(raw_spec_params, (list, tuple)):
            for pit in raw_spec_params:
                if isinstance(pit, dict) and pit.get("name"):
                    expr_p = pit.get("expression") or (f"{pit['value_mm']} mm" if pit.get("value_mm") is not None else None)
                    if expr_p is not None:
                        p_specs[str(pit["name"])] = (str(expr_p), pit.get("unit"), str(pit.get("comment") or ""))
        if p_specs and hasattr(sdk, "ensure_user_params"):
            sdk.ensure_user_params(design, p_specs)

    _pkt_pref = None
    if isinstance(packet_path, (str, os.PathLike)) and os.path.isfile(str(packet_path)):
        try:
            with open(str(packet_path), "r", encoding="utf-8") as _pfh:
                _pkt_pref = json.load(_pfh)
            if not isinstance(_pkt_pref, dict):
                raise ValueError(f"expected JSON object, got {type(_pkt_pref).__name__}")
        except Exception as _pkt_exc:
            return {
                "verdict": "FAIL",
                "part": name,
                "elapsed_s": round(time.perf_counter() - t0, 3),
                "material": None,
                "grouped": False,
                "group_error": None,
                "ops_completed": 0,
                "ops_total": len(raw_ops),
                "failed_op": {
                    "name": "packet_read",
                    "ok": False,
                    "error": f"PACKET_READ_ERROR: failed to parse packet '{packet_path}': {_pkt_exc}",
                    "rolled_back_count": 0,
                },
                "bbox_error": None,
                "gate": None,
            }

    if eff_strict_hygiene:
        import cad_blueprint as cb
        up_values = _live_user_params_mm(design)
        up_names = sorted(up_values.keys())
        ups = getattr(design, "userParameters", None)
        if not up_names and ups is not None and hasattr(ups, "count"):
            for pi in range(int(ups.count)):
                try:
                    pn = str(getattr(ups.item(pi), "name", "") or "")
                    if pn:
                        up_names.append(pn)
                except Exception:
                    pass
        exp_mat = spec.get("_expected_material")
        if not exp_mat and isinstance(_pkt_pref, dict):
            for _cb_rec in (_pkt_pref.get("custom_bodies") or []):
                if isinstance(_cb_rec, dict) and str(_cb_rec.get("component") or "") == name and _cb_rec.get("material"):
                    exp_mat = str(_cb_rec["material"])
                    break
        # Validate on the post-coalesced op list; exclude this part's own freshly materialized spec["params"]
        # from `user_params` so validate_part_spec does not emit a self-collision HYGIENE_PARAM_COLLISION!
        own_param_names = set(raw_spec_params.keys()) if isinstance(raw_spec_params, dict) else {
            str(p["name"]) for p in (raw_spec_params or ()) if isinstance(p, dict) and p.get("name")
        }
        shared_up_names = [n for n in up_names if n not in own_param_names]
        spec_for_val = dict(spec)
        spec_for_val["ops"] = ops
        vres = cb.validate_part_spec(
            spec_for_val,
            user_params=shared_up_names or None,
            strict_hygiene=True,
            allow_micro_fillet=bool(spec.get("allow_micro_fillet", False)),
            allow_blend_chamfer=bool(spec.get("allow_blend_chamfer", False)),
            expected_material=exp_mat,
            param_values=up_values or None,
        )
        h_errs = list(vres.get("hygiene_errors") or ())
        preflight_hard_codes = {"OP_INVALID_FACE_MODE", "OP_CUT_MISSES_STOCK", "SPEC_MATERIAL_MISMATCH"}
        p_errs = [e for e in (vres.get("errors") or ()) if e.get("code") in preflight_hard_codes]
        combined_preflight = p_errs + h_errs
        if combined_preflight:
            return {
                "verdict": "FAIL",
                "part": name,
                "elapsed_s": round(time.perf_counter() - t0, 3),
                "material": None,
                "grouped": False,
                "group_error": None,
                "ops_completed": 0,
                "ops_total": len(raw_ops),
                "failed_op": {
                    "name": "strict_hygiene_preflight",
                    "ok": False,
                    "error": "; ".join(f"{e.get('code', 'HYGIENE')}: {e.get('message', '')}" for e in combined_preflight[:6]),
                    "rolled_back_count": 0,
                },
                "hygiene_errors": h_errs,
                "preflight_errors": p_errs,
                "bbox_error": None,
                "gate": None,
            }

    eff_replace = bool(spec.get("replace", replace))
    eff_allow_post_cots = bool(spec.get("allow_post_cots_recompile", allow_post_cots_recompile))
    post_cots_groups = (
        _detect_post_cots_timeline_groups(design)
        if ((eff_replace or _was_replace) and not eff_allow_post_cots)
        else []
    )

    # Resolve optional sub-assembly parent target BEFORE purge_part so sub-assembly retries purge the right scope
    raw_parent = parent_comp if parent_comp is not None else (spec.get("sub_assembly") or spec.get("parent"))
    sub_cache = _subasm_cache if _subasm_cache is not None else {}
    target_parent, parent_root_occ = _resolve_target_parent(root, raw_parent, sub_cache, sdk)

    purged_info = None
    occ = spec.get("existing_occ")
    if eff_replace and occ is None and hasattr(sdk, "purge_part"):
        purge_kw: Dict[str, Any] = {"group_name": group_name}
        if target_parent is not root:
            purge_kw["parent_comp"] = target_parent
        purged_info = sdk.purge_part(design, name, **purge_kw)
        if (
            isinstance(purged_info, dict)
            and not purged_info.get("purged", True)
            and purged_info.get("reason") != "not_found"
        ):
            p_errs = purged_info.get("errors") or []
            p_detail = "; ".join(str(e) for e in p_errs) if p_errs else str(purged_info.get("reason") or "purge_part returned purged=False")
            return {
                "verdict": "FAIL",
                "part": name,
                "elapsed_s": round(time.perf_counter() - t0, 3),
                "material": None,
                "grouped": False,
                "group_error": None,
                "ops_completed": 0,
                "ops_total": len(raw_ops),
                "failed_op": {
                    "name": "purge_part",
                    "ok": False,
                    "error": f"PURGE_FAILED: {p_detail}",
                    "rolled_back_count": 0,
                },
                "purged": purged_info,
                "bbox_error": None,
                "gate": None,
            }

    # On explicit replace retries, default atomic_part=True so a broken retry never leaves ungrouped partial debris.
    use_atomic = eff_replace if atomic_part is None else bool(atomic_part)
    tl_start = int(design.timeline.count)

    created_new_occ = occ is None
    if isinstance(occ, str):
        found_occ = None
        if target_parent is not root:
            found_occ = sdk.find_occ(target_parent, occ, strict=False)
        occ = found_occ if found_occ is not None else sdk.find_occ(root, occ, strict=True)
    elif occ is None:
        occ = sdk.create_component(target_parent, name)
    comp = occ.component
    raw_allow_cf = spec.get("allow_custom_fastener")
    if isinstance(raw_allow_cf, str) and raw_allow_cf.strip():
        if getattr(comp, "attributes", None) is not None and hasattr(sdk, "tag_component"):
            sdk.tag_component(comp, "custom_fastener", raw_allow_cf.strip())
    ctx: Dict[str, Any] = {"occ": occ, "comp": comp, "design": design, "root": root, "parent_comp": target_parent, "features": {}, "offset_planes": {}}

    def _plane_cache_key(base_pl, off_expr: str) -> tuple:
        # SWIG-safe plane identity: compare entityToken first, never rely solely on Python `is` or `id()`!
        b_tok = getattr(base_pl, "entityToken", None)
        if b_tok:
            bkey = f"tok:{b_tok}"
        else:
            b_name = str(getattr(base_pl, "name", "") or "")
            if base_pl is getattr(comp, "xYConstructionPlane", None) or b_name == "XY":
                bkey = "origin:xy"
            elif base_pl is getattr(comp, "xZConstructionPlane", None) or b_name == "XZ":
                bkey = "origin:xz"
            elif base_pl is getattr(comp, "yZConstructionPlane", None) or b_name == "YZ":
                bkey = "origin:yz"
            elif b_name:
                bkey = f"name:{b_name}"
            else:
                bkey = f"id:{id(base_pl)}"
        okey = " ".join(str(off_expr).strip().split()).lower()
        return (bkey, okey)

    def _get_or_create_offset_plane(base_pl, off_expr: str, plane_name: str):
        key = _plane_cache_key(base_pl, off_expr)
        cached = ctx["offset_planes"].get(key)
        if cached is not None and bool(getattr(cached, "isValid", True)):
            return cached
        pl = sdk.offset_plane(comp, base_pl, str(off_expr), name=plane_name)
        ctx["offset_planes"][key] = pl
        return pl

    op_results = []
    failed_op = None

    def _visible_solid_bodies():
        solids = []
        for i in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(i)
            if b.isSolid and b.isVisible:
                try:
                    vol = float(getattr(b, "volume", 0.0) or 0.0)
                except Exception:
                    vol = 0.0
                solids.append((vol, i, b))
        solids.sort(key=lambda t: (-t[0], t[1]))
        return [b for _, _, b in solids]

    def _primary_body():
        solids = _visible_solid_bodies()
        return solids[0] if solids else None

    def _describe_comp_bodies() -> str:
        avail = []
        for i in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(i)
            avail.append(f"{getattr(b, 'name', '?')}(solid={getattr(b, 'isSolid', '?')},vis={getattr(b, 'isVisible', '?')})")
        return f"Available bodies in '{comp.name}' ({len(avail)}): {avail[:10]}"

    def _resolve_feature_refs(refs):
        if refs is None:
            return []
        seq = [refs] if not isinstance(refs, (list, tuple)) else list(refs)
        out = []

        def _append_flat(item):
            if item is None:
                return
            if isinstance(item, (list, tuple)):
                for sub in item:
                    _append_flat(sub)
            else:
                out.append(item)

        for r in seq:
            if isinstance(r, str):
                if r not in ctx["features"]:
                    raise KeyError(f"Feature reference '{r}' not found in ctx['features'] ({list(ctx['features'].keys())}).")
                _append_flat(ctx["features"][r])
            else:
                _append_flat(r)
        return out

    def _record_feature(op_name: str, op_spec: dict, feat):
        ctx["features"][op_name] = feat
        for alias in op_spec.get("_aliases") or ():
            ctx["features"][alias] = feat

    hidden_siblings = []
    if isolate_viewport and hasattr(root, "occurrences"):
        to_hide_sibs = []
        for oi in range(root.occurrences.count):
            o_sib = root.occurrences.item(oi)
            try:
                if (
                    getattr(o_sib, "isValid", True)
                    and not _same_occurrence(o_sib, occ)
                    and (parent_root_occ is None or not _same_occurrence(o_sib, parent_root_occ))
                    and (target_parent is root or getattr(o_sib, "component", None) is not target_parent)
                    and getattr(o_sib, "isLightBulbOn", False)
                ):
                    to_hide_sibs.append(o_sib)
            except RuntimeError:
                continue
        if to_hide_sibs:
            hidden_siblings.extend(sdk._set_light_bulb_batch(design, to_hide_sibs, False))

    def _select_edges_for_op(op_name: str, kind: str, b, item_spec: dict, params_mm: Dict[str, float]):
        if callable(item_spec.get("edges_fn")):
            if b is None:
                raise CADCompileError(
                    f"compile_part op '{op_name}': '{kind}' requires an existing solid body. {_describe_comp_bodies()}"
                )
            sel = _invoke_selector(item_spec["edges_fn"], b, params_mm)
            return _validate_selection(sel, op_name, kind, "edges_fn", body=b)
        if callable(item_spec.get("edge_predicate")) or callable(item_spec.get("edge_filter")):
            if b is None:
                raise CADCompileError(
                    f"compile_part op '{op_name}': '{kind}' requires an existing solid body. {_describe_comp_bodies()}"
                )
            pred = item_spec.get("edge_predicate") or item_spec.get("edge_filter")
            raw_b_edges = getattr(b, "edges", None)
            if raw_b_edges is None:
                raise CADCompileError(f"compile_part op '{op_name}': body '{getattr(b, 'name', '?')}' exposes no edges.")
            matched_edges = []
            if hasattr(raw_b_edges, "count") and hasattr(raw_b_edges, "item"):
                for ei in range(int(raw_b_edges.count)):
                    e = raw_b_edges.item(ei)
                    if _invoke_selector(pred, e, params_mm):
                        matched_edges.append(e)
            else:
                for e in raw_b_edges:
                    if _invoke_selector(pred, e, params_mm):
                        matched_edges.append(e)
            return _validate_selection(matched_edges, op_name, kind, "edge_predicate", body=b)
        raw_edges = _require_op_key(item_spec, "edges", op_name)
        if callable(raw_edges):
            if b is None:
                raise CADCompileError(
                    f"compile_part op '{op_name}': '{kind}' requires an existing solid body. {_describe_comp_bodies()}"
                )
            raw_edges = _invoke_selector(raw_edges, b, params_mm)
        return _validate_selection(raw_edges, op_name, kind, "edges", body=b)

    op_state = {
        "sdk": sdk,
        "comp": comp,
        "design": design,
        "occ": occ,
        "ctx": ctx,
        "primary_body": _primary_body,
        "visible_solids": _visible_solid_bodies,
        "describe_bodies": _describe_comp_bodies,
        "resolve_refs": _resolve_feature_refs,
        "get_offset_plane": _get_or_create_offset_plane,
        "select_edges": _select_edges_for_op,
        "last_body": None,
        "last_selected": None,
    }

    try:
        for idx, op_spec in enumerate(ops):
            op_name = str(op_spec.get("name") or f"op_{idx + 1}")
            planes_snap = dict(ctx["offset_planes"])
            op_state["last_body"] = None
            op_state["last_selected"] = None
            op_diag: Dict[str, Any] = {}
            with checkpoint(design, op_name, rollback_on_error=True, reraise=False) as cp:
                try:
                    fn = op_spec.get("fn")
                    if callable(fn):
                        feat = fn(comp, ctx)
                    else:
                        kind = str(op_spec.get("op") or "").lower()
                        handler = _COMPILE_OP_HANDLERS.get(kind)
                        if handler is None:
                            raise ValueError(f"Unsupported compile_part op kind: {kind!r}")
                        feat = handler(op_state, op_name, kind, op_spec)
                    _record_feature(op_name, op_spec, feat)
                except Exception:
                    b_diag = _summarize_body_geom_diag(op_state["last_body"] or _primary_body())
                    s_diag = _summarize_selection_diag(op_state["last_selected"], op_spec)
                    if b_diag:
                        op_diag["body"] = b_diag
                    if s_diag:
                        op_diag["selection"] = s_diag
                    raise
            err_msg = cp.error
            if not cp.ok and op_diag and err_msg and "[body_diag=" not in err_msg:
                err_msg = f"{err_msg} [op_diag={op_diag}]"
            op_rec = {
                "name": op_name,
                "ok": cp.ok,
                "error": err_msg,
                "rolled_back_count": cp.rolled_back_count,
            }
            if not cp.ok and op_diag:
                op_rec["diagnostics"] = op_diag
            op_results.append(op_rec)
            if not cp.ok:
                ctx["offset_planes"] = planes_snap
                failed_op = op_results[-1]
                break
    finally:
        if hidden_siblings:
            sdk._set_light_bulb_batch(design, hidden_siblings, True)

    # If atomic_part=True OR 0 ops succeeded on a newly created component, roll back cleanly so no ungrouped orphan lingers.
    rolled_back_part = False
    if failed_op is not None and created_new_occ and (use_atomic or not any(r["ok"] for r in op_results)):
        _rollback_timeline_range(design, tl_start)
        rolled_back_part = True

    # Hygiene: rename default 'Body1' to match component name when a single visible solid body was produced
    if failed_op is None:
        vis_solids = [
            comp.bRepBodies.item(i)
            for i in range(comp.bRepBodies.count)
            if getattr(comp.bRepBodies.item(i), "isSolid", False) and getattr(comp.bRepBodies.item(i), "isVisible", False)
        ]
        if len(vis_solids) == 1 and str(getattr(vis_solids[0], "name", "")) == "Body1":
            try:
                vis_solids[0].name = name
            except Exception:
                pass

    # Assign calibrated material immediately (never on a rolled-back/deleted component!)
    mat_assigned = None
    mat_spec = spec.get("material")
    if mat_spec and not rolled_back_part and (any(r["ok"] for r in op_results) or not created_new_occ):
        mat_assigned = sdk.assign_material(comp, mat_spec)

    # Optional bbox check when all ops succeeded
    bbox_err = None
    if failed_op is None and spec.get("assert_bbox") is not None:
        b = _primary_body()
        if b is None:
            bbox_err = f"assert_bbox failed: component '{name}' produced 0 visible solid bodies."
        else:
            ab = spec["assert_bbox"]
            if isinstance(ab, dict):
                mn = ab.get("min")
                mx = ab.get("max")
                tol = ab.get("tol", ab.get("tol_mm", 0.25))
            elif isinstance(ab, (list, tuple)) and len(ab) >= 2:
                mn, mx = ab[0], ab[1]
                tol = ab[2] if len(ab) > 2 else 0.25
            else:
                mn = mx = None
                tol = 0.25
                bbox_err = f"assert_bbox failed on '{name}': expected (min_xyz, max_xyz[, tol_mm]) or {{'min', 'max'}}, got {ab!r}."
            if bbox_err is None:
                if mn is None or mx is None:
                    bbox_err = f"assert_bbox failed on '{name}': missing min/max bounds in {ab!r}."
                else:
                    try:
                        sdk.assert_bbox(b, mn, mx, tol_mm=tol)
                    except Exception as exc:
                        bbox_err = str(exc)

    # Only collapse into a finalized TimelineGroup when all ops succeeded (avoid partial-commit group traps!).
    # When retrying/appending onto an existing_occ, pass merge_existing=True to merge cleanly into the prior group.
    tl_end = int(design.timeline.count) - 1
    grouped = False
    group_error = None
    if failed_op is None:
        if not created_new_occ and tl_end >= tl_start:
            try:
                grp = sdk.safe_group_timeline(
                    design, tl_start, tl_end, group_name, collapse=True, merge_existing=True
                )
                grouped = grp is not None
            except Exception as exc:
                grouped = False
                group_error = str(exc)
        elif tl_end - tl_start >= 1:
            try:
                grp = sdk.safe_group_timeline(design, tl_start, tl_end, group_name, collapse=True)
                grouped = grp is not None
            except Exception as exc:
                grouped = False
                group_error = str(exc)

    # Inline shift-left per-part micro-gate when all ops succeeded
    gate_res = None
    if verify and failed_op is None:
        if callable(_before_verify):
            _before_verify()
        eff_check_global = bool(spec.get("check_global", check_global))
        gate_res = sdk.verify_part_gate(
            design,
            name,
            packet_or_path=packet_path,
            waived_regions=waived_regions,
            check_global=eff_check_global,
        )

    ok_all = (
        (failed_op is None)
        and (bbox_err is None)
        and (group_error is None)
        and (gate_res is None or gate_res.get("verdict") == "PASS")
    )
    dead_params: List[str] = []
    if ok_all:
        ups = getattr(design, "userParameters", None)
        if ups is not None and hasattr(ups, "count"):
            for pi in range(ups.count):
                try:
                    up = ups.item(pi)
                    deps = getattr(up, "dependentParameters", None)
                    if deps is not None and int(getattr(deps, "count", 0) or 0) == 0:
                        dead_params.append(str(getattr(up, "name", "")))
                except Exception:
                    pass
    out_res = {
        "verdict": "PASS" if ok_all else "FAIL",
        "part": name,
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "material": mat_assigned,
        "grouped": grouped,
        "group_error": group_error,
        "ops_completed": sum(1 for r in op_results if r["ok"]),
        "ops_total": len(ops),
        "failed_op": failed_op,
        "bbox_error": bbox_err,
        "gate": gate_res,
    }
    if target_parent is not root:
        out_res["sub_assembly"] = getattr(target_parent, "name", str(target_parent))
    if post_cots_groups:
        existing_names = [g["name"] for g in post_cots_groups]
        warn_msg = (
            f"compile_part('{name}', replace=True) ran AFTER {existing_names} already existed in the timeline. "
            "Recompiled features land after COTS/Joints; prefer surgical edit_at_timeline_node() or re-run COTS/Joints "
            "after custom parts, or pass allow_post_cots_recompile=True to acknowledge."
        )
        out_res["timeline_order_warning"] = {
            "code": "POST_COTS_RECOMPILE",
            "part": name,
            "existing_groups": existing_names,
            "earliest_group_index": min(g["index"] for g in post_cots_groups),
            "message": warn_msg,
        }
        warnings.warn(warn_msg, UserWarning, stacklevel=2)
    if dead_params:
        out_res["dead_user_params"] = dead_params[:12]
    return out_res


def _extend_tl_start_for_active_pins(design, tl_start: int) -> int:
    """Include any immediately-preceding ungrouped active `Pin<N>` ground-state items so no ungrouped `Pin` lingers."""
    import cad_sdk as sdk

    tl = getattr(design, "timeline", None)
    if tl is None:
        return tl_start
    start = int(tl_start)
    while start > 0:
        try:
            prev = tl.item(start - 1)
            if (
                sdk._is_pin_timeline_item(prev)
                and str(getattr(prev, "name", "") or "").startswith("Pin")
            ):
                start -= 1
                continue
        except Exception:
            pass
        break
    return start


def anchor_rehydrated_cots(
    root,
    cots_occs: Sequence,
    *,
    host_map: Optional[Dict[str, str]] = None,
    packet: Optional[dict] = None,
    mode: str = "as_built_rigid",
    group_name: str = "Assembly Fasteners",
    include_hosts: Optional[Sequence] = None,
    rigid_group_name: Optional[str] = None,
    ground_base: Optional[Any] = None,
    allow_single_host_collapse: bool = False,
) -> dict:
    """Anchor rehydrated COTS occurrences via Rigid AsBuiltJoints (`mode='as_built_rigid'`) or 1 RigidGroup + minimal AsBuiltJoints (`mode='rigid_group'`), enforcing single-ground and sub-assembly discipline."""
    import cad_sdk as sdk

    if mode not in ("as_built_rigid", "rigid_group"):
        raise ValueError(
            f"anchor_rehydrated_cots(): unsupported mode={mode!r}; expected 'as_built_rigid' or 'rigid_group'."
        )

    design = root.parentDesign
    if hasattr(sdk, "cleanup_transient_pin_items"):
        sdk.cleanup_transient_pin_items(design)
    tl_start = int(design.timeline.count)

    # Collect visible non-COTS top-level structural host records
    occ_by_name: Dict[str, Any] = {}
    root_occs: List[Any] = []
    host_records: List[dict] = []
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        root_occs.append(o)
        occ_by_name[o.name] = o
        occ_by_name.setdefault(o.component.name, o)
        if not o.isVisible or not o.isLightBulbOn:
            continue
        if not is_cots_occ(o):
            bb = o.boundingBox
            host_records.append({
                "name": o.name,
                "component": o.component.name,
                "bbox_mm": [
                    bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0,
                    bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0,
                ],
            })

    anchor_warnings: List[str] = []
    grounded_base_name: Optional[str] = None
    if ground_base is not None:
        gb_occ = (
            occ_by_name.get(ground_base)
            or occ_by_name.get(str(ground_base).split(":")[0])
            if isinstance(ground_base, str)
            else ground_base
        )
        if gb_occ is None:
            raise ValueError(
                f"anchor_rehydrated_cots(): ground_base={ground_base!r} not found in root.occurrences."
            )
        ungrounded_others: List[str] = []
        for ro in root_occs:
            if not _same_occurrence(ro, gb_occ) and bool(getattr(ro, "isGrounded", False)):
                ro.isGrounded = False
                ungrounded_others.append(getattr(ro, "name", str(ro)))
        if not bool(getattr(gb_occ, "isGrounded", False)):
            gb_occ.isGrounded = True
        grounded_base_name = getattr(gb_occ, "name", str(gb_occ))
        if ungrounded_others:
            msg = (
                f"Single-ground discipline: ungrounded {ungrounded_others} so only '{grounded_base_name}' "
                "remains grounded at root."
            )
            anchor_warnings.append(msg)
            warnings.warn(msg, UserWarning, stacklevel=2)
    else:
        already_grounded = [getattr(ro, "name", str(ro)) for ro in root_occs if bool(getattr(ro, "isGrounded", False))]
        if len(already_grounded) > 1:
            msg = (
                f"Single-ground discipline warning: {len(already_grounded)} root occurrences are grounded "
                f"({already_grounded}); pass ground_base=<base_occ> so strictly 1 root base frame is grounded."
            )
            anchor_warnings.append(msg)
            warnings.warn(msg, UserWarning, stacklevel=2)

    cots_records = []
    cots_by_name = {}
    for o in cots_occs:
        bb = o.boundingBox
        cots_by_name[o.name] = o
        cots_records.append({
            "name": o.name,
            "component": o.component.name,
            "bbox_mm": [
                bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0,
                bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0,
            ],
        })

    mapping = match_cots_to_hosts(
        cots_records,
        host_records,
        host_map=host_map,
        coaxial_stacks=(packet or {}).get("coaxial_stacks"),
    )

    anchored = []
    unmatched = []
    rigid_group_count = 0
    as_built_joint_count = 0
    rigid_group_member_names: List[str] = []

    def _is_custom_subassembly(occ_obj) -> bool:
        if occ_obj is None or is_cots_occ(occ_obj):
            return False
        ch = getattr(occ_obj, "childOccurrences", None)
        return ch is not None and int(getattr(ch, "count", 0) or 0) > 0

    if mode == "rigid_group":
        non_rigid_occs: Set[str] = set()
        for jspec in (packet or {}).get("kinematic_joints") or ():
            mraw = str(jspec.get("motion") or jspec.get("motion_type") or "").lower()
            if any(k in mraw for k in ("revolute", "cylindrical", "slider")):
                for k_name in ("occ_one", "occ1", "occ_two", "occ2"):
                    v = jspec.get(k_name)
                    if v:
                        non_rigid_occs.add(str(v))
                        non_rigid_occs.add(str(v).split(":")[0])

        rigid_members: List[Any] = []
        rigid_seen: Set[Any] = set()
        rigid_pairs: List[Tuple[str, Any, Any]] = []
        joint_pairs: List[Tuple[str, Any, Any]] = []
        custom_subasm_collapsed: List[str] = []
        custom_in_cots_collapsed: List[str] = []
        distinct_custom_hosts: List[str] = []

        def _add_rigid_member(occ_obj) -> None:
            if occ_obj is None:
                return
            key = getattr(occ_obj, "entityToken", None) or id(occ_obj)
            if key not in rigid_seen:
                rigid_seen.add(key)
                rigid_members.append(occ_obj)

        for extra_h in (include_hosts or ()):
            h_obj = occ_by_name.get(extra_h) if isinstance(extra_h, str) else extra_h
            if h_obj is not None and not sdk.has_internal_joints(h_obj):
                if _is_custom_subassembly(h_obj):
                    custom_subasm_collapsed.append(getattr(h_obj, "name", str(h_obj)))
                if not is_cots_occ(h_obj):
                    hn = getattr(h_obj, "name", str(h_obj))
                    if hn not in distinct_custom_hosts:
                        distinct_custom_hosts.append(hn)
                _add_rigid_member(h_obj)

        for cname, hname in mapping.items():
            c_occ = cots_by_name[cname]
            h_occ = occ_by_name.get(hname) if hname else None
            if h_occ is None:
                unmatched.append(cname)
                continue
            host_is_moving = (h_occ.name in non_rigid_occs) or (h_occ.component.name in non_rigid_occs)
            if sdk.has_internal_joints(c_occ) or host_is_moving:
                joint_pairs.append((cname, c_occ, h_occ))
            else:
                if _is_custom_subassembly(h_occ):
                    hn = getattr(h_occ, "name", str(h_occ))
                    if hn not in custom_subasm_collapsed:
                        custom_subasm_collapsed.append(hn)
                if not is_cots_occ(c_occ):
                    if cname not in custom_in_cots_collapsed:
                        custom_in_cots_collapsed.append(cname)
                if not is_cots_occ(h_occ):
                    hn = getattr(h_occ, "name", str(h_occ))
                    if hn not in distinct_custom_hosts:
                        distinct_custom_hosts.append(hn)
                rigid_pairs.append((cname, c_occ, h_occ))
                _add_rigid_member(h_occ)
                _add_rigid_member(c_occ)

        if custom_subasm_collapsed or custom_in_cots_collapsed:
            detail_parts = []
            if custom_subasm_collapsed:
                detail_parts.append(f"custom sub-assembly host(s) {custom_subasm_collapsed}")
            if custom_in_cots_collapsed:
                detail_parts.append(f"non-COTS occurrence(s) {custom_in_cots_collapsed}")
            msg = (
                f"anchor_rehydrated_cots(mode='rigid_group'): detected {' and '.join(detail_parts)} being "
                "collapsed into a monolithic COTS RigidGroup. mode='rigid_group' is intended for fastener/COTS batches; "
                "use mode='as_built_rigid' for custom sub-assembly joints or pass allow_single_host_collapse=True to override."
            )
            if not allow_single_host_collapse:
                raise ValueError(msg)
            anchor_warnings.append(msg)
            warnings.warn(msg, UserWarning, stacklevel=2)
        elif len(distinct_custom_hosts) > 1:
            msg = (
                f"anchor_rehydrated_cots(mode='rigid_group'): collapsing {len(distinct_custom_hosts)} distinct "
                f"custom hosts ({distinct_custom_hosts}) into one monolithic COTS RigidGroup."
            )
            anchor_warnings.append(msg)
            warnings.warn(msg, UserWarning, stacklevel=2)

        if len(rigid_members) >= 2:
            rg = sdk.add_rigid_group(
                root,
                rigid_members,
                name=rigid_group_name,
                include_children=False,
            )
            rigid_group_count = 1
            rg_label = getattr(rg, "name", None) or rigid_group_name or "RigidGroup"
            rigid_group_member_names = [getattr(o, "name", str(o)) for o in rigid_members]
            for cname, _c_occ, h_occ in rigid_pairs:
                anchored.append({"cots": cname, "host": h_occ.name, "joint": rg_label, "kind": "rigid_group"})
        else:
            joint_pairs = rigid_pairs + joint_pairs

        preexisting_anchor_names: set = set()
        preexisting_anchor_pairs: set = set()
        for coll_attr in ("asBuiltJoints", "joints"):
            jcoll = getattr(root, coll_attr, None)
            if jcoll is None:
                continue
            for ji in range(int(getattr(jcoll, "count", 0) or 0)):
                ej = jcoll.item(ji)
                if not getattr(ej, "isValid", True) or getattr(ej, "isSuppressed", False):
                    continue
                eo1 = getattr(ej, "occurrenceOne", None)
                eo2 = getattr(ej, "occurrenceTwo", None)
                if eo1 is None or eo2 is None:
                    continue
                if not getattr(eo1, "isValid", True) or not getattr(eo2, "isValid", True):
                    continue
                ej_name = str(getattr(ej, "name", "") or "").strip()
                if ej_name:
                    preexisting_anchor_names.add(ej_name)
                n1 = str(getattr(eo1, "name", "") or "").strip()
                n2 = str(getattr(eo2, "name", "") or "").strip()
                if n1 and n2:
                    preexisting_anchor_pairs.add(tuple(sorted((n1, n2))))

        already_anchored = []
        for cname, c_occ, h_occ in joint_pairs:
            jname = f"ABJ_{cname.replace(':', '_')}_to_{h_occ.component.name.replace(' ', '_')}"
            pkey = tuple(sorted((str(c_occ.name), str(h_occ.name))))
            if jname in preexisting_anchor_names or pkey in preexisting_anchor_pairs:
                already_anchored.append({"cots": cname, "host": h_occ.name, "joint": jname, "kind": "as_built_joint"})
                continue
            sdk.add_as_built_joint(root, c_occ, h_occ, "rigid", jname)
            as_built_joint_count += 1
            anchored.append({"cots": cname, "host": h_occ.name, "joint": jname, "kind": "as_built_joint"})
    else:
        preexisting_anchor_names = set()
        preexisting_anchor_pairs = set()
        for coll_attr in ("asBuiltJoints", "joints"):
            jcoll = getattr(root, coll_attr, None)
            if jcoll is None:
                continue
            for ji in range(int(getattr(jcoll, "count", 0) or 0)):
                ej = jcoll.item(ji)
                if not getattr(ej, "isValid", True) or getattr(ej, "isSuppressed", False):
                    continue
                eo1 = getattr(ej, "occurrenceOne", None)
                eo2 = getattr(ej, "occurrenceTwo", None)
                if eo1 is None or eo2 is None:
                    continue
                if not getattr(eo1, "isValid", True) or not getattr(eo2, "isValid", True):
                    continue
                ej_name = str(getattr(ej, "name", "") or "").strip()
                if ej_name:
                    preexisting_anchor_names.add(ej_name)
                n1 = str(getattr(eo1, "name", "") or "").strip()
                n2 = str(getattr(eo2, "name", "") or "").strip()
                if n1 and n2:
                    preexisting_anchor_pairs.add(tuple(sorted((n1, n2))))

        already_anchored = []
        for cname, hname in mapping.items():
            c_occ = cots_by_name[cname]
            h_occ = occ_by_name.get(hname) if hname else None
            if h_occ is None:
                unmatched.append(cname)
                continue
            jname = f"ABJ_{cname.replace(':', '_')}_to_{h_occ.component.name.replace(' ', '_')}"
            pkey = tuple(sorted((str(c_occ.name), str(h_occ.name))))
            if jname in preexisting_anchor_names or pkey in preexisting_anchor_pairs:
                already_anchored.append({"cots": cname, "host": h_occ.name, "joint": jname})
                continue
            sdk.add_as_built_joint(root, c_occ, h_occ, "rigid", jname)
            as_built_joint_count += 1
            anchored.append({"cots": cname, "host": h_occ.name, "joint": jname})

    tl_group_start = _extend_tl_start_for_active_pins(design, tl_start)
    tl_end = int(design.timeline.count) - 1
    grouped = False
    if group_name and tl_end - tl_group_start >= 1:
        try:
            sdk.safe_group_timeline(design, tl_group_start, tl_end, group_name, collapse=True, merge_existing=True)
            grouped = True
        except Exception:
            grouped = False

    out = {
        "anchored_count": len(anchored),
        "already_anchored_count": len(already_anchored),
        "unmatched": unmatched,
        "grouped": grouped,
        "anchored": anchored,
        "already_anchored": already_anchored,
        "mode": mode,
        "rigid_group_count": rigid_group_count,
        "as_built_joint_count": as_built_joint_count,
    }
    if rigid_group_member_names:
        out["rigid_group_members"] = rigid_group_member_names
    if grounded_base_name is not None:
        out["grounded_base"] = grounded_base_name
    if anchor_warnings:
        out["warnings"] = anchor_warnings
    return out


def rig_joints_from_packet(
    root,
    packet_or_path,
    *,
    occ_name_map: Optional[Dict[str, str]] = None,
    group_name: str = "Assembly Joints",
    max_bore_dist_mm: float = 1.0,
) -> dict:
    """Create packet-driven kinematic AsBuiltJoints with bore-edge resolution and motion limits, collapsing `group_name`."""
    import cad_sdk as sdk

    if isinstance(packet_or_path, str):
        with open(packet_or_path, "r", encoding="utf-8") as fh:
            packet = json.load(fh)
    else:
        packet = packet_or_path

    design = root.parentDesign
    if hasattr(sdk, "cleanup_transient_pin_items"):
        sdk.cleanup_transient_pin_items(design)
    tl_start = int(design.timeline.count)
    nmap = dict(occ_name_map or {})

    occ_lookup = {}
    all_occs = getattr(root, "allOccurrences", None)
    if all_occs is not None:
        for i in range(all_occs.count):
            o = all_occs.item(i)
            fp = getattr(o, "fullPathName", None)
            if fp:
                occ_lookup[fp] = o
            occ_lookup.setdefault(o.name, o)
            occ_lookup.setdefault(o.component.name, o)
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        occ_lookup[o.name] = o
        occ_lookup[o.component.name] = o
        fp = getattr(o, "fullPathName", None)
        if fp:
            occ_lookup[fp] = o

    def _resolve_occ(raw_name: str):
        if not raw_name:
            return None
        mapped = nmap.get(raw_name, raw_name)
        return (
            occ_lookup.get(mapped)
            or occ_lookup.get(str(mapped).split(":")[0])
            or occ_lookup.get(str(mapped).rsplit("+", 1)[-1])
            or occ_lookup.get(str(mapped).rsplit("+", 1)[-1].split(":")[0])
        )

    # Pre-index joint origins per occurrence so bore-edge scanning skips far-away edges BEFORE `e.geometry`
    # and caches circular edges per occurrence across multiple joints!
    kin_joints = list(packet.get("kinematic_joints", []))
    origins_by_occ: Dict[int, List[Tuple[float, float, float]]] = {}
    for jspec in kin_joints:
        orig = jspec.get("origin_mm")
        if not orig or len(orig) < 3:
            continue
        pt_mm = (float(orig[0]), float(orig[1]), float(orig[2]))
        for raw_key in (jspec.get("occ_one") or jspec.get("occ1") or "", jspec.get("occ_two") or jspec.get("occ2") or ""):
            o_res = _resolve_occ(raw_key)
            if o_res is not None:
                origins_by_occ.setdefault(id(o_res), []).append(pt_mm)

    circle_edge_cache: Dict[int, List[Tuple[Any, Tuple[float, float, float], Tuple[float, float, float]]]] = {}
    circle_type = adsk.core.Curve3DTypes.Circle3DCurveType if adsk is not None else None
    max_d_mm = float(max_bore_dist_mm)
    max_d_pad2 = (max_d_mm + 0.05) ** 2

    def _get_occ_circle_edges(occ):
        okey = id(occ)
        if okey in circle_edge_cache:
            return circle_edge_cache[okey]
        target_origins = origins_by_occ.get(okey)
        cached: List[Tuple[Any, Tuple[float, float, float], Tuple[float, float, float]]] = []
        for bi in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(bi)
            for ei in range(b.edges.count):
                e = b.edges.item(ei)
                # 1. Cheap length check BEFORE e.geometry
                elen = getattr(e, "length", None)
                if elen is not None and elen <= 1e-6:
                    continue
                # 2. Cheap boundingBox proximity pre-filter BEFORE e.geometry:
                #    a circle's center always lies inside its AABB, so dist(origin, AABB) <= dist(origin, center)!
                bb = getattr(e, "boundingBox", None)
                if bb is not None and target_origins:
                    near_any = False
                    min_x, min_y, min_z = bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0
                    max_x, max_y, max_z = bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0
                    for ox, oy, oz in target_origins:
                        dx = max(0.0, max(min_x - ox, ox - max_x))
                        dy = max(0.0, max(min_y - oy, oy - max_y))
                        dz = max(0.0, max(min_z - oz, oz - max_z))
                        if dx * dx + dy * dy + dz * dz <= max_d_pad2:
                            near_any = True
                            break
                    if not near_any:
                        continue
                g = e.geometry
                if g is None or g.curveType != circle_type:
                    continue
                c3 = adsk.core.Circle3D.cast(g)
                n = c3.normal
                ctr = c3.center
                cached.append((
                    e,
                    (ctr.x * 10.0, ctr.y * 10.0, ctr.z * 10.0),
                    (n.x, n.y, n.z),
                ))
        circle_edge_cache[okey] = cached
        return cached

    def _find_bore_edge(occ, origin_mm: Sequence[float], axis_xyz: Sequence[float]):
        ax = (float(axis_xyz[0]), float(axis_xyz[1]), float(axis_xyz[2]))
        alen = math.sqrt(ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2) or 1.0
        u = (ax[0] / alen, ax[1] / alen, ax[2] / alen)
        best_e = None
        best_d = 1e9
        ox, oy, oz = float(origin_mm[0]), float(origin_mm[1]), float(origin_mm[2])
        for e, (cx, cy, cz), (nx, ny, nz) in _get_occ_circle_edges(occ):
            if abs(nx * u[0] + ny * u[1] + nz * u[2]) < 0.98:
                continue
            d = math.sqrt((cx - ox) ** 2 + (cy - oy) ** 2 + (cz - oz) ** 2)
            if d < best_d:
                best_d = d
                best_e = e
        if best_d > max_d_mm:
            return None, best_d
        return best_e, best_d

    avail_occ_sample = sorted({o.name for o in occ_lookup.values()})[:15]
    preexisting_joint_names: set = set()
    preexisting_joint_pairs: set = set()
    for coll_attr in ("asBuiltJoints", "joints"):
        jcoll = getattr(root, coll_attr, None)
        if jcoll is None:
            continue
        for ji in range(int(getattr(jcoll, "count", 0) or 0)):
            ej = jcoll.item(ji)
            ej_name = str(getattr(ej, "name", "") or "").strip()
            if ej_name:
                preexisting_joint_names.add(ej_name)
            eo1 = getattr(ej, "occurrenceOne", None)
            eo2 = getattr(ej, "occurrenceTwo", None)
            if eo1 is not None and eo2 is not None:
                n1 = str(getattr(eo1, "name", "") or "").strip()
                n2 = str(getattr(eo2, "name", "") or "").strip()
                if n1 and n2:
                    preexisting_joint_pairs.add(tuple(sorted((n1, n2))))

    created = []
    skipped = []
    already_present = []
    created_joint_names: set = set()
    created_joint_pairs: set = set()
    for jspec in kin_joints:
        mtype_raw = str(jspec.get("motion") or jspec.get("motion_type") or "").lower()
        if "revolute" in mtype_raw:
            motion = "revolute"
        elif "cylindrical" in mtype_raw:
            motion = "cylindrical"
        elif "slider" in mtype_raw:
            motion = "slider"
        else:
            motion = "rigid"
        raw_o1 = jspec.get("occ_one") or jspec.get("occ1") or ""
        raw_o2 = jspec.get("occ_two") or jspec.get("occ2") or ""
        o1 = _resolve_occ(raw_o1)
        o2 = _resolve_occ(raw_o2)
        if o1 is None or o2 is None:
            skipped.append({
                "joint": jspec.get("name"),
                "reason": "unresolved_occurrence",
                "occ_one": raw_o1,
                "occ_two": raw_o2,
                "available_occurrences": avail_occ_sample,
            })
            continue
        jname = str(jspec.get("name") or f"JNT_{o1.component.name}_{o2.component.name}")
        pair_key = tuple(sorted((str(o1.name), str(o2.name))))
        if jname in preexisting_joint_names or pair_key in preexisting_joint_pairs:
            already_present.append({"name": jname, "motion": motion, "occ1": o1.name, "occ2": o2.name})
            continue
        pivot_edge = None
        if motion in ("revolute", "cylindrical"):
            if jspec.get("origin_mm") and jspec.get("axis"):
                e1, d1 = _find_bore_edge(o1, jspec["origin_mm"], jspec["axis"])
                e2, d2 = _find_bore_edge(o2, jspec["origin_mm"], jspec["axis"])
                pivot_edge = e1 if (e1 is not None and (e2 is None or d1 <= d2)) else e2
            if pivot_edge is None:
                skipped.append({
                    "joint": jspec.get("name"),
                    "reason": f"no_matching_bore_edge_within_{max_bore_dist_mm}mm",
                })
                continue
        if jname in created_joint_names or pair_key in created_joint_pairs:
            already_present.append({"name": jname, "motion": motion, "occ1": o1.name, "occ2": o2.name})
            continue
        lims = jspec.get("limits_deg") if isinstance(jspec.get("limits_deg"), dict) else {}
        min_deg = jspec.get("min_deg") if jspec.get("min_deg") is not None else lims.get("min")
        max_deg = jspec.get("max_deg") if jspec.get("max_deg") is not None else lims.get("max")
        j = sdk.add_as_built_joint(
            root,
            o1,
            o2,
            motion,
            jname,
            pivot_edge=pivot_edge,
            min_deg=min_deg,
            max_deg=max_deg,
        )
        created_joint_names.add(jname)
        created_joint_pairs.add(pair_key)
        created.append({"name": j.name, "motion": motion, "occ1": o1.name, "occ2": o2.name})

    tl_group_start = _extend_tl_start_for_active_pins(design, tl_start)
    tl_end = int(design.timeline.count) - 1
    grouped = False
    if group_name and tl_end - tl_group_start >= 1:
        try:
            sdk.safe_group_timeline(design, tl_group_start, tl_end, group_name, collapse=True, merge_existing=True)
            grouped = True
        except Exception:
            grouped = False

    return {
        "created_count": len(created),
        "already_present_count": len(already_present),
        "skipped": skipped,
        "grouped": grouped,
        "created": created,
        "already_present": already_present,
    }

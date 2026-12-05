"""Declarative part compiler, nested timeline checkpoints, 1-call COTS anchoring, and packet-driven joint rigging."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass, field
import json
import math
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

from _geom_math import is_cots_occ

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # Allow pure-Python unit tests outside Fusion's embedded runtime
    adsk = None  # type: ignore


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


def _coalesce_coplanar_extrude_ops(ops: Sequence[dict]) -> List[dict]:
    """Merge consecutive coplanar same-extent `extrude` ops into one sketch + one extrude (`shape_a | shape_b`)."""
    merged: List[dict] = []

def _resolve_plane_arg(comp, plane_spec):
    """Resolve plane shorthand `'xy'|'xz'|'yz'` or pass through a Fusion ConstructionPlane/BRepFace."""
    if isinstance(plane_spec, str):
        p = plane_spec.strip().lower()
        if p == "xy":
            return comp.xYConstructionPlane
        if p == "xz":
            return comp.xZConstructionPlane
        if p == "yz":
            return comp.yZConstructionPlane
        raise ValueError(f"Unknown plane shorthand {plane_spec!r}; expected 'xy', 'xz', or 'yz'.")
    return plane_spec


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


def compile_part(
    root,
    spec: dict,
    *,
    packet_path: Optional[str] = None,
    verify: bool = True,
    waived_regions: Optional[Sequence[dict]] = None,
    replace: bool = False,
    isolate_viewport: bool = True,
    atomic_part: Optional[bool] = None,
) -> dict:
    """Compile a declarative part `spec` with per-op checkpoints, optional idempotent purge, viewport isolation, auto coplanar merge, material assignment, timeline grouping, and inline gate."""
    import cad_sdk as sdk

    t0 = time.perf_counter()
    design = root.parentDesign
    name = str(spec["name"])
    group_name = str(spec.get("group_name") or name)
    raw_ops = spec.get("ops", [])
    ops = _coalesce_coplanar_extrude_ops(raw_ops)

    purged_info = None
    occ = spec.get("existing_occ")
    if replace and occ is None and hasattr(sdk, "purge_part"):
        purged_info = sdk.purge_part(design, name, group_name=group_name)

    # On explicit replace retries, default atomic_part=True so a broken retry never leaves ungrouped partial debris.
    use_atomic = bool(replace) if atomic_part is None else bool(atomic_part)
    tl_start = int(design.timeline.count)

    created_new_occ = occ is None
    if isinstance(occ, str):
        occ = sdk.find_occ(root, occ, strict=True)
    elif occ is None:
        occ = sdk.create_component(root, name)
    comp = occ.component
    ctx: Dict[str, Any] = {"occ": occ, "comp": comp, "design": design, "root": root, "features": {}}

    op_results = []
    failed_op = None

    def _primary_body():
        for i in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(i)
            if b.isSolid and b.isVisible:
                return b
        return None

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
        for r in seq:
            if isinstance(r, str):
                if r not in ctx["features"]:
                    raise KeyError(f"Feature reference '{r}' not found in ctx['features'] ({list(ctx['features'].keys())}).")
                out.append(ctx["features"][r])
            else:
                out.append(r)
        return out

    def _record_feature(op_name: str, op_spec: dict, feat):
        ctx["features"][op_name] = feat
        for alias in op_spec.get("_aliases") or ():
            ctx["features"][alias] = feat

    hidden_siblings = []
    if isolate_viewport and hasattr(root, "occurrences"):
        for oi in range(root.occurrences.count):
            sib = root.occurrences.item(oi)
            if sib is not occ and getattr(sib, "isLightBulbOn", False):
                try:
                    sib.isLightBulbOn = False
                    hidden_siblings.append(sib)
                except Exception:
                    pass

    try:
        for idx, op_spec in enumerate(ops):
            op_name = str(op_spec.get("name") or f"op_{idx + 1}")
            with checkpoint(design, op_name, rollback_on_error=True, reraise=False) as cp:
                fn = op_spec.get("fn")
                if callable(fn):
                    res = fn(comp, ctx)
                    _record_feature(op_name, op_spec, res)
                else:
                    kind = str(op_spec.get("op") or "").lower()
                    if kind in ("extrude", "extrude_through_all", "extrude_to_face"):
                        plane = op_spec.get("plane")
                        if plane is not None:
                            plane = _resolve_plane_arg(comp, plane)
                        else:
                            b = _primary_body()
                            if b is not None and op_spec.get("face_normal") is not None:
                                plane = sdk.find_planar_face(
                                    b,
                                    normal=op_spec["face_normal"],
                                    mode=op_spec.get("face_mode", "max"),
                                    target_coord_mm=op_spec.get("target_coord_mm"),
                                )
                            else:
                                plane = comp.xYConstructionPlane
                        sk = sdk.sketch_on_face(comp, plane, f"SK_{op_name}")
                        prof = sdk.compose_sketch_profiles(sk, op_spec["shape"], design=design)
                        b_cur = _primary_body()
                        op_kind = op_spec.get("operation", "new" if b_cur is None else "join")
                        p_bodies = op_spec.get("participant_bodies")
                        if p_bodies is None and str(op_kind).lower() == "cut":
                            if b_cur is None:
                                raise RuntimeError(
                                    f"compile_part op '{op_name}': cut extrude requires an existing solid body. {_describe_comp_bodies()}"
                                )
                            p_bodies = [b_cur]
                        if kind == "extrude_through_all":
                            feat = sdk.extrude_through_all(
                                comp,
                                prof,
                                operation=op_kind,
                                direction=op_spec.get("direction", "neg"),
                                participant_bodies=p_bodies,
                                name=op_name,
                            )
                        elif kind == "extrude_to_face":
                            t_face = op_spec.get("target_face")
                            if t_face is None and b_cur is not None and op_spec.get("target_face_normal") is not None:
                                t_face = sdk.find_planar_face(
                                    b_cur,
                                    normal=op_spec["target_face_normal"],
                                    mode=op_spec.get("target_face_mode", "max"),
                                    target_coord_mm=op_spec.get("target_face_coord_mm"),
                                )
                            feat = sdk.extrude_to_face(
                                comp,
                                prof,
                                t_face,
                                operation=op_kind,
                                participant_bodies=p_bodies,
                                name=op_name,
                            )
                        else:
                            feat = sdk.extrude_distance(
                                comp,
                                prof,
                                op_spec["distance"],
                                operation=op_kind,
                                participant_bodies=p_bodies,
                                name=op_name,
                                direction=op_spec.get("direction"),
                                start_offset_expr=op_spec.get("start_offset_expr"),
                                taper_angle_expr=op_spec.get("taper_angle_expr"),
                                symmetric=bool(op_spec.get("symmetric", False)),
                                full_length=bool(op_spec.get("full_length", False)),
                            )
                        _record_feature(op_name, op_spec, feat)
                    elif kind in ("holes", "counterbored_holes", "tapped_holes"):
                        b = _primary_body()
                        if b is None and op_spec.get("participant_bodies") is None:
                            raise RuntimeError(
                                f"compile_part op '{op_name}': '{kind}' requires an existing solid body. {_describe_comp_bodies()}"
                            )
                        face = op_spec.get("face")
                        if face is not None:
                            face = _resolve_plane_arg(comp, face)
                        elif op_spec.get("plane") is not None:
                            face = _resolve_plane_arg(comp, op_spec["plane"])
                        elif b is not None:
                            face = sdk.find_planar_face(
                                b,
                                normal=op_spec.get("face_normal", (0, 0, 1)),
                                mode=op_spec.get("face_mode", "max"),
                                target_coord_mm=op_spec.get("target_coord_mm"),
                            )
                        sk = sdk.sketch_on_face(comp, face, f"SK_{op_name}")
                        pts = sdk.add_hole_points(sk, op_spec["points"], design=design)
                        sdk.finish_sketch(sk)
                        p_bodies = op_spec.get("participant_bodies") or ([b] if b is not None else None)
                        drill_dir = op_spec.get("drill_dir_xyz")
                        if kind == "holes":
                            feat = sdk.add_simple_holes(
                                comp,
                                pts,
                                op_spec["dia"],
                                depth_expr=op_spec.get("depth"),
                                participant_bodies=p_bodies,
                                drill_dir_xyz=drill_dir,
                                name=op_name,
                            )
                        elif kind == "counterbored_holes":
                            feat = sdk.add_counterbored_holes(
                                comp,
                                pts,
                                op_spec["dia"],
                                op_spec["cb_dia"],
                                op_spec["cb_depth"],
                                depth_expr=op_spec.get("depth"),
                                participant_bodies=p_bodies,
                                drill_dir_xyz=drill_dir,
                                screw_head_od_mm=op_spec.get("screw_head_od_mm"),
                                name=op_name,
                            )
                        else:
                            feat = sdk.add_tapped_holes(
                                comp,
                                pts,
                                op_spec["designation"],
                                depth_expr=op_spec.get("depth"),
                                thread_class=op_spec.get("thread_class", "6H"),
                                is_modeled=bool(op_spec.get("is_modeled", False)),
                                participant_bodies=p_bodies,
                                drill_dir_xyz=drill_dir,
                                name=op_name,
                            )
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "mirror":
                        plane = _resolve_plane_arg(comp, op_spec["plane"])
                        feats_to_mirror = _resolve_feature_refs(op_spec["features"])
                        feat = sdk.mirror_features(comp, feats_to_mirror, plane, name=op_name)
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "circular_pattern":
                        axis = _resolve_axis_arg(comp, op_spec["axis"])
                        feats_to_pat = _resolve_feature_refs(op_spec["features"])
                        feat = sdk.circular_pattern(
                            comp,
                            feats_to_pat,
                            axis,
                            op_spec["qty"],
                            angle_expr=op_spec.get("angle", "360 deg"),
                            name=op_name,
                        )
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "revolve":
                        plane = _resolve_plane_arg(comp, op_spec.get("plane", "xz"))
                        axis = _resolve_axis_arg(comp, op_spec["axis"])
                        sk = sdk.sketch_on_face(comp, plane, f"SK_{op_name}")
                        prof = sdk.compose_sketch_profiles(sk, op_spec["shape"], design=design)
                        b_cur = _primary_body()
                        op_kind = op_spec.get("operation", "new" if b_cur is None else "join")
                        feat = sdk.revolve_angle(
                            comp,
                            prof,
                            axis,
                            angle_expr=op_spec.get("angle", "360 deg"),
                            operation=op_kind,
                            name=op_name,
                        )
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "shell":
                        b = _primary_body()
                        if b is None:
                            raise RuntimeError(f"compile_part op '{op_name}': 'shell' requires an existing solid body.")
                        if callable(op_spec.get("open_faces_fn")):
                            open_faces = op_spec["open_faces_fn"](b)
                        elif op_spec.get("open_faces") is not None:
                            open_faces = op_spec["open_faces"]
                        elif op_spec.get("open_face_normals") is not None:
                            open_faces = [
                                sdk.find_planar_face(b, normal=nrm, mode=op_spec.get("face_mode", "max"))
                                for nrm in op_spec["open_face_normals"]
                            ]
                        else:
                            open_faces = [sdk.find_planar_face(b, normal=op_spec.get("face_normal", (0, 0, 1)), mode=op_spec.get("face_mode", "max"))]
                        feat = sdk.apply_shell(
                            comp,
                            open_faces,
                            op_spec["thickness"],
                            direction=op_spec.get("direction", "inside"),
                            name=op_name,
                        )
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "draft":
                        b = _primary_body()
                        plane = _resolve_plane_arg(comp, op_spec["plane"])
                        faces = op_spec["faces_fn"](b) if callable(op_spec.get("faces_fn")) else op_spec["faces"]
                        feat = sdk.apply_draft(comp, plane, faces, op_spec["angle"], name=op_name)
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "pocket":
                        b = _primary_body()
                        if b is None:
                            raise RuntimeError(f"compile_part op '{op_name}': 'pocket' requires an existing solid body.")
                        face = op_spec.get("face")
                        if face is None:
                            face = sdk.find_planar_face(
                                b,
                                normal=op_spec.get("face_normal", (0, 0, 1)),
                                mode=op_spec.get("face_mode", "max"),
                                target_coord_mm=op_spec.get("target_coord_mm"),
                            )
                        feat = sdk.cut_constant_wall_pocket(
                            comp,
                            face,
                            op_spec["wall_t"],
                            op_spec["depth"],
                            name=op_name,
                            floor_fillet_expr=op_spec.get("floor_fillet"),
                            taper_angle_expr=op_spec.get("taper"),
                        )
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "loft":
                        profs = []
                        for s_idx, sec in enumerate(op_spec["sections"]):
                            s_plane = _resolve_plane_arg(comp, sec["plane"])
                            sk_s = sdk.sketch_on_face(comp, s_plane, f"SK_{op_name}_{s_idx + 1}")
                            profs.append(sdk.compose_sketch_profiles(sk_s, sec["shape"], design=design))
                        b_cur = _primary_body()
                        op_kind = op_spec.get("operation", "new" if b_cur is None else "join")
                        feat = sdk.loft_profiles(comp, profs, operation=op_kind, name=op_name)
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "split_body":
                        b = op_spec.get("body") or _primary_body()
                        tool = _resolve_plane_arg(comp, op_spec.get("plane") or op_spec["splitting_tool"])
                        feat = sdk.split_body(comp, b, tool, name=op_name)
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "fillet":
                        b = _primary_body()
                        if b is None and callable(op_spec.get("edges_fn")):
                            raise RuntimeError(
                                f"compile_part op '{op_name}': 'fillet' requires an existing solid body. {_describe_comp_bodies()}"
                            )
                        edges = op_spec["edges_fn"](b) if callable(op_spec.get("edges_fn")) else op_spec["edges"]
                        feat = sdk.apply_fillet(
                            comp,
                            edges,
                            op_spec["radius"],
                            name=op_name,
                            tangent_chain=bool(op_spec.get("tangent_chain", True)),
                            allow_override=bool(op_spec.get("allow_override", False)),
                        )
                        _record_feature(op_name, op_spec, feat)
                    elif kind == "chamfer":
                        b = _primary_body()
                        if b is None and callable(op_spec.get("edges_fn")):
                            raise RuntimeError(
                                f"compile_part op '{op_name}': 'chamfer' requires an existing solid body. {_describe_comp_bodies()}"
                            )
                        edges = op_spec["edges_fn"](b) if callable(op_spec.get("edges_fn")) else op_spec["edges"]
                        feat = sdk.apply_chamfer(
                            comp,
                            edges,
                            op_spec["dist"],
                            name=op_name,
                            tangent_chain=bool(op_spec.get("tangent_chain", False)),
                            dist2_expr=op_spec.get("dist2"),
                            angle_expr=op_spec.get("angle"),
                        )
                        _record_feature(op_name, op_spec, feat)
                    else:
                        raise ValueError(f"Unsupported compile_part op kind: {kind!r}")
            op_results.append({
                "name": op_name,
                "ok": cp.ok,
                "error": cp.error,
                "rolled_back_count": cp.rolled_back_count,
            })
            if not cp.ok:
                failed_op = op_results[-1]
                break
    finally:
        for sib in hidden_siblings:
            try:
                sib.isLightBulbOn = True
            except Exception:
                pass

    # If atomic_part=True OR 0 ops succeeded on a newly created component, roll back cleanly so no ungrouped orphan lingers.
    if failed_op is not None and created_new_occ and (use_atomic or not any(r["ok"] for r in op_results)):
        _rollback_timeline_range(design, tl_start)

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

    # Assign calibrated material immediately (only if at least one op succeeded or existing_occ had geometry)
    mat_assigned = None
    mat_spec = spec.get("material")
    if mat_spec and (any(r["ok"] for r in op_results) or not created_new_occ):
        if isinstance(mat_spec, dict):
            mat_assigned = sdk.assign_material(
                comp,
                mat_spec["name"],
                fallback_base=mat_spec.get("fallback_base"),
                density_g_cm3=mat_spec.get("density_g_cm3"),
                strict=bool(mat_spec.get("strict", False)),
            )
        else:
            mat_assigned = sdk.assign_material(comp, mat_spec)

    # Optional bbox check when all ops succeeded
    bbox_err = None
    if failed_op is None and spec.get("assert_bbox") is not None:
        b = _primary_body()
        if b is None:
            bbox_err = f"assert_bbox failed: component '{name}' produced 0 visible solid bodies."
        else:
            mn, mx = spec["assert_bbox"][0], spec["assert_bbox"][1]
            tol = spec["assert_bbox"][2] if len(spec["assert_bbox"]) > 2 else 0.25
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
        gate_res = sdk.verify_part_gate(
            design,
            name,
            packet_or_path=packet_path,
            waived_regions=waived_regions,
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
    if dead_params:
        out_res["dead_user_params"] = dead_params[:12]
    return out_res


def anchor_rehydrated_cots(
    root,
    cots_occs: Sequence,
    *,
    host_map: Optional[Dict[str, str]] = None,
    packet: Optional[dict] = None,
    mode: str = "as_built_rigid",
    group_name: str = "Assembly Fasteners",
) -> dict:
    """Anchor rehydrated COTS occurrences to contacting structural hosts via Rigid AsBuiltJoints and collapse `group_name`."""
    import cad_sdk as sdk

    if mode != "as_built_rigid":
        raise ValueError(f"anchor_rehydrated_cots(): unsupported mode={mode!r}; only 'as_built_rigid' is supported.")

    design = root.parentDesign
    tl_start = int(design.timeline.count)

    # Collect visible non-COTS top-level structural host records
    occ_by_name: Dict[str, Any] = {}
    host_records: List[dict] = []
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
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
    for cname, hname in mapping.items():
        c_occ = cots_by_name[cname]
        h_occ = occ_by_name.get(hname) if hname else None
        if h_occ is None:
            unmatched.append(cname)
            continue
        jname = f"ABJ_{cname.replace(':', '_')}_to_{h_occ.component.name.replace(' ', '_')}"
        sdk.add_as_built_joint(root, c_occ, h_occ, "rigid", jname)
        anchored.append({"cots": cname, "host": h_occ.name, "joint": jname})

    tl_end = int(design.timeline.count) - 1
    grouped = False
    if group_name and tl_end - tl_start >= 1:
        try:
            sdk.safe_group_timeline(design, tl_start, tl_end, group_name, collapse=True)
            grouped = True
        except Exception:
            grouped = False

    return {
        "anchored_count": len(anchored),
        "unmatched": unmatched,
        "grouped": grouped,
        "anchored": anchored,
    }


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
    created = []
    skipped = []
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
        lims = jspec.get("limits_deg") if isinstance(jspec.get("limits_deg"), dict) else {}
        min_deg = jspec.get("min_deg") if jspec.get("min_deg") is not None else lims.get("min")
        max_deg = jspec.get("max_deg") if jspec.get("max_deg") is not None else lims.get("max")
        j = sdk.add_as_built_joint(
            root,
            o1,
            o2,
            motion,
            str(jspec.get("name") or f"JNT_{o1.component.name}_{o2.component.name}"),
            pivot_edge=pivot_edge,
            min_deg=min_deg,
            max_deg=max_deg,
        )
        created.append({"name": j.name, "motion": motion, "occ1": o1.name, "occ2": o2.name})

    tl_end = int(design.timeline.count) - 1
    grouped = False
    if group_name and tl_end - tl_start >= 1:
        try:
            sdk.safe_group_timeline(design, tl_start, tl_end, group_name, collapse=True)
            grouped = True
        except Exception:
            grouped = False

    return {
        "created_count": len(created),
        "skipped": skipped,
        "grouped": grouped,
        "created": created,
    }


def compile_parts(
    root,
    part_specs: Sequence[dict],
    *,
    packet_path: Optional[str] = None,
    verify_each: bool = True,
    stop_on_fail: bool = False,
    **kwargs,
) -> dict:
    """Compile a sequence of `part_specs` in one call with per-part checkpoint rollback isolation."""
    import cad_sdk as sdk

    t0 = time.perf_counter()
    design = root.parentDesign
    waived_regions = kwargs.get("waived_regions")
    replace_all = bool(kwargs.get("replace", False))
    isolate_all = bool(kwargs.get("isolate_viewport", True))
    passed: List[str] = []
    failed: List[str] = []
    results: List[dict] = []

    for idx, spec in enumerate(part_specs):
        pname = str(spec.get("name") or f"part_{idx + 1}")
        want_replace = bool(spec.get("replace", replace_all))
        if want_replace and spec.get("existing_occ") is None and hasattr(sdk, "purge_part"):
            sdk.purge_part(design, pname, group_name=str(spec.get("group_name") or pname))
        part_res: Optional[dict] = None
        with sdk.checkpoint(design, f"part:{pname}", rollback_on_error=True, reraise=False) as cp:
            part_res = compile_part(
                root,
                spec,
                packet_path=spec.get("packet_path", packet_path),
                verify=bool(spec.get("verify", verify_each)),
                waived_regions=spec.get("waived_regions", waived_regions),
                replace=False,
                isolate_viewport=bool(spec.get("isolate_viewport", isolate_all)),
                atomic_part=bool(spec.get("atomic_part", want_replace)),
            )
        if not cp.ok or part_res is None:
            part_res = {
                "verdict": "FAIL",
                "part": pname,
                "error": cp.error,
                "rolled_back_count": cp.rolled_back_count,
            }
        results.append(part_res)
        if part_res.get("verdict") == "PASS":
            passed.append(pname)
        else:
            failed.append(pname)
            if stop_on_fail:
                break

    return {
        "verdict": "PASS" if not failed else "FAIL",
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "total": len(part_specs),
        "passed_count": len(passed),
        "failed_count": len(failed),
        "passed": passed,
        "failed": failed,
        "results": results,
    }


def assemble_from_packet(
    root,
    packet_or_path,
    *,
    rehydrate: bool = True,
    anchor: bool = True,
    rig_joints: bool = True,
    sweep: bool = True,
    sweep_deltas_deg: Optional[Sequence[float]] = None,
    **kwargs,
) -> dict:
    """Chain COTS rehydration, fastener anchoring, joint rigging, and kinematic sweep with stage checkpoints."""
    import cad_sdk as sdk

    t0 = time.perf_counter()
    if isinstance(packet_or_path, str):
        with open(packet_or_path, "r", encoding="utf-8") as fh:
            packet = json.load(fh)
    else:
        packet = packet_or_path or {}

    design = root.parentDesign
    errors: List[dict] = []
    rehydrated_occs: List[Any] = []

    # 1. Rehydrate linked COTS manifest
    rehydrate_res: dict = {"status": "SKIPPED"}
    rehydrate_failed = False
    if rehydrate and packet.get("cots_manifest"):
        rehydrate_kw = {}
        for k in ("filter_fn", "pose_overrides", "skip_occurrences", "resolve_data_file", "pose_tol_mm", "pose_tol_deg"):
            if k in kwargs:
                rehydrate_kw[k] = kwargs[k]
        with sdk.checkpoint(design, "assemble:rehydrate", rollback_on_error=True, reraise=False) as cp_r:
            raw_r = sdk.rehydrate_cots_manifest(root, packet["cots_manifest"], **rehydrate_kw)
            rehydrated_occs = list(raw_r.get("occurrences", []))
            rehydrate_res = {
                "status": "PASS",
                "inserted_count": raw_r.get("inserted_count", 0),
                "unlinked_local_count": raw_r.get("unlinked_local_count", 0),
                "skipped_count": raw_r.get("skipped_count", 0),
                "occurrence_names": [getattr(o, "name", str(o)) for o in rehydrated_occs],
            }
        if not cp_r.ok:
            rehydrate_failed = True
            rehydrate_res = {"status": "FAIL", "error": cp_r.error, "rolled_back_count": cp_r.rolled_back_count}
            errors.append({"stage": "rehydrate", "error": cp_r.error})

    # 2. Anchor COTS fasteners/hardware with zero-displacement AsBuilt Rigid joints
    anchor_res: dict = {"status": "SKIPPED"}
    if anchor and not rehydrate_failed:
        cots_occs = rehydrated_occs
        if not cots_occs and hasattr(root, "occurrences"):
            cots_occs = []
            for i in range(root.occurrences.count):
                o = root.occurrences.item(i)
                if getattr(o, "isVisible", True) and getattr(o, "isLightBulbOn", True) and is_cots_occ(o):
                    cots_occs.append(o)
        if cots_occs:
            with sdk.checkpoint(design, "assemble:anchor", rollback_on_error=True, reraise=False) as cp_a:
                raw_a = anchor_rehydrated_cots(
                    root,
                    cots_occs,
                    host_map=kwargs.get("host_map"),
                    packet=packet,
                    group_name=kwargs.get("fastener_group_name", "Assembly Fasteners"),
                )
                anchor_res = {"status": "PASS", **raw_a}
            if not cp_a.ok:
                anchor_res = {"status": "FAIL", "error": cp_a.error, "rolled_back_count": cp_a.rolled_back_count}
                errors.append({"stage": "anchor", "error": cp_a.error})

    # 3. Rig packet-driven kinematic joints
    rig_res: dict = {"status": "SKIPPED"}
    rig_failed = False
    if rig_joints and packet.get("kinematic_joints"):
        with sdk.checkpoint(design, "assemble:rig_joints", rollback_on_error=True, reraise=False) as cp_j:
            raw_j = rig_joints_from_packet(
                root,
                packet,
                occ_name_map=kwargs.get("occ_name_map"),
                group_name=kwargs.get("joints_group_name", "Assembly Joints"),
                max_bore_dist_mm=kwargs.get("max_bore_dist_mm", 1.0),
            )
            rig_res = {"status": "PASS", **raw_j}
        if not cp_j.ok:
            rig_failed = True
            rig_res = {"status": "FAIL", "error": cp_j.error, "rolled_back_count": cp_j.rolled_back_count}
            errors.append({"stage": "rig_joints", "error": cp_j.error})

    # 4. Moving-only kinematic sweep
    sweep_res: dict = {"status": "SKIPPED", "poses": []}
    if sweep and not rig_failed:
        with sdk.checkpoint(design, "assemble:sweep", rollback_on_error=False, reraise=False) as cp_s:
            sweep_res = sdk.run_kinematic_sweep(
                design,
                deltas_deg=sweep_deltas_deg,
                check_fn=kwargs.get("sweep_check_fn"),
            )
        if not cp_s.ok:
            sweep_res = {"status": "FAIL", "error": cp_s.error}
            errors.append({"stage": "sweep", "error": cp_s.error})
        elif isinstance(sweep_res, dict) and sweep_res.get("status") == "FAIL":
            errors.append({"stage": "sweep", "error": sweep_res.get("reason") or "kinematic_sweep_failed"})

    return {
        "verdict": "PASS" if not errors else "FAIL",
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "rehydrate": rehydrate_res,
        "anchor": anchor_res,
        "rig_joints": rig_res,
        "sweep": sweep_res,
        "errors": errors,
    }

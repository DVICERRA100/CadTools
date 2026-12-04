"""
cad_compiler.py — Declarative Part Compiler, Nested Feature Checkpoints,
1-Call COTS Anchoring, and Packet-Driven Kinematic Joint Rigging.

Turns 10-25 imperative micro-stepping MCP calls per part into 1-2 transactional,
partially-committing, inline-verified calls while keeping 100% native parametric Fusion
feature history and collapsed Title Case timeline groups.
"""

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
    """
    Roll back ONLY timeline items added after `target_count` (preserving all earlier features!).
    Prefers Fusion's atomic `markerPosition` + `deleteAllAfterMarker()` when available,
    falling back to tail deletion for lightweight test doubles.
    Returns the number of deleted timeline items.
    """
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
    """
    Nested feature-level transaction checkpoint inside `sdk.stage()` or `sdk.cleanup_stage()`.
    If an operation raises inside the block:
      - Rolls back ONLY the timeline nodes added since entering this checkpoint (preserving
        all previously completed features!).
      - Records `cp.ok = False`, `cp.error = str(exc)`, and `cp.rolled_back_count`.
      - Suppresses the exception when `reraise=False` so a batch compiler can stop cleanly,
        group completed features, and return actionable diagnostics for just the failed op.
    """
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
    """
    Pure-Python deterministic matcher mapping each COTS occurrence name to its best structural
    host occurrence name using priority order:
      1. Explicit `host_map[occ_name]` override
      2. Coaxial stack partner in `coaxial_stacks`
      3. Nearest overlapping structural host AABB (smallest center-to-center distance among hosts
         whose AABB overlaps the fastener AABB padded by `pad_mm`, else nearest AABB distance)
    """
    hmap = dict(host_map or {})
    host_names = {h["name"] for h in host_records}
    host_by_comp = {str(h.get("component") or h["name"]).lower(): h["name"] for h in host_records}

    # Pre-index coaxial partners (supports both string names and dict member records from cad_parity)
    coax_partners: Dict[str, List[str]] = {}
    for st in (coaxial_stacks or []):
        raw_members = st.get("parts") or st.get("members") or []
        members: List[str] = []
        for m in raw_members:
            if isinstance(m, dict):
                tok = str(m.get("body") or m.get("component") or m.get("name") or "").strip()
                if tok:
                    members.append(tok)
                    # Also include leaf segment if path-like ("Top/Comp/Body")
                    if "/" in tok:
                        members.append(tok.split("/")[0])
                        members.append(tok.rsplit("/", 1)[0].rsplit("/", 1)[-1])
            elif m is not None:
                tok = str(m).strip()
                if tok:
                    members.append(tok)
        for m in members:
            coax_partners.setdefault(m.lower(), []).extend(members)

    def _bbox_gap(a: Sequence[float], b: Sequence[float]) -> float:
        dx = max(0.0, max(a[0] - b[3], b[0] - a[3]))
        dy = max(0.0, max(a[1] - b[4], b[1] - a[4]))
        dz = max(0.0, max(a[2] - b[5], b[2] - a[5]))
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def _center(b: Sequence[float]) -> Tuple[float, float, float]:
        return (0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), 0.5 * (b[2] + b[5]))

    out: Dict[str, Optional[str]] = {}
    for cr in cots_records:
        cname = cr["name"]
        if cname in hmap:
            out[cname] = hmap[cname]
            continue
        # Try coaxial stack partner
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
        # Fall back to AABB proximity against structural hosts
        cbb = cr.get("bbox_mm")
        if cbb and host_records:
            cc = _center(cbb)
            best_host = None
            best_score = (1e9, 1e9)
            for hr in host_records:
                hbb = hr.get("bbox_mm")
                if not hbb:
                    continue
                gap = _bbox_gap(cbb, hbb)
                hc = _center(hbb)
                cdist = math.sqrt(sum((cc[k] - hc[k]) ** 2 for k in range(3)))
                score = (0.0 if gap <= pad_mm else gap, cdist)
                if score < best_score:
                    best_score = score
                    best_host = hr["name"]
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
    """
    Pure-Python BFS graph partition splitting occurrences into `(static_tops, moving_tops)`:
      - Start from `grounded_names`.
      - Traverse ONLY `rigid_edges` (Rigid Joints & RigidGroups) to collect every static occurrence.
      - Everything else (especially occurrences touched by `non_rigid_edges`) is in `moving_tops`!
    Used by `sdk.run_kinematic_sweep()` to skip redundant static<->static interference pairs at every pose.
    """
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


def compile_part(
    root,
    spec: dict,
    *,
    packet_path: Optional[str] = None,
    verify: bool = True,
    waived_regions: Optional[Sequence[dict]] = None,
) -> dict:
    """
    Declarative Batch Part Compiler — turns 10-25 imperative micro-step MCP calls into 1 call!

    `spec` schema:
      {
        "name": "Upper Link",
        "material": "PA6-CF" | {"name": "PA6-CF", "fallback_base": "Nylon 6/6", "density_g_cm3": 1.22},
        "group_name": "Upper Link",               # optional; defaults to spec["name"]
        "existing_occ": None,                     # optional Occurrence if adding ops to existing part
        "ops": [
          {"name": "BasePlate", "fn": lambda comp, ctx: ...},
          # OR declarative dicts:
          #   {"op": "extrude", "name": "...", "plane": ..., "shape": Shape2D, "distance": "5 mm", "operation": "new"|"join"|"cut", "taper_angle_expr": None}
          #   {"op": "holes", "name": "...", "face_normal": (0,0,1), "face_mode": "max", "points": [(x,y), ...], "dia": "3.2 mm", "depth": None}
          #   {"op": "counterbored_holes", "name": "...", "face_normal": (0,0,1), "points": [...], "dia": "3.2 mm", "cb_dia": "6.0 mm", "cb_depth": "3.2 mm", "depth": None}
          #   {"op": "tapped_holes", "name": "...", "face_normal": (0,0,1), "points": [...], "designation": "M3x0.5", "thread_class": "6H", "depth": "8 mm"}
          #   {"op": "fillet", "name": "...", "edges_fn": lambda body: [...], "radius": "2 mm"}
          #   {"op": "chamfer", "name": "...", "edges_fn": lambda body: [...], "dist": "0.5 mm"}
        ],
        "assert_bbox": (min_mm, max_mm, tol_mm),  # optional
      }

    Every op runs inside a nested `checkpoint()` so if op #k fails, ops #1..#(k-1) remain
    committed, op #k is cleanly rolled back, completed features are grouped, and exact
    diagnostics are returned. On full success, assigns material, collapses timeline group,
    and runs inline `sdk.verify_part_gate()` when `verify=True`!
    """
    import cad_sdk as sdk

    t0 = time.perf_counter()
    design = root.parentDesign
    name = str(spec["name"])
    group_name = str(spec.get("group_name") or name)
    tl_start = int(design.timeline.count)

    occ = spec.get("existing_occ")
    created_new_occ = occ is None
    if occ is None:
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

    for idx, op_spec in enumerate(spec.get("ops", [])):
        op_name = str(op_spec.get("name") or f"op_{idx + 1}")
        with checkpoint(design, op_name, rollback_on_error=True, reraise=False) as cp:
            fn = op_spec.get("fn")
            if callable(fn):
                res = fn(comp, ctx)
                ctx["features"][op_name] = res
            else:
                kind = str(op_spec.get("op") or "").lower()
                if kind == "extrude":
                    plane = op_spec.get("plane")
                    if plane is None:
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
                            raise RuntimeError(f"compile_part op '{op_name}': cut extrude requires an existing solid body.")
                        p_bodies = [b_cur]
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
                    )
                    ctx["features"][op_name] = feat
                elif kind in ("holes", "counterbored_holes", "tapped_holes"):
                    b = _primary_body()
                    if b is None and op_spec.get("participant_bodies") is None:
                        raise RuntimeError(f"compile_part op '{op_name}': '{kind}' requires an existing solid body.")
                    face = op_spec.get("face")
                    if face is None and b is not None:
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
                    if kind == "holes":
                        feat = sdk.add_simple_holes(
                            comp,
                            pts,
                            op_spec["dia"],
                            depth_expr=op_spec.get("depth"),
                            participant_bodies=p_bodies,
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
                            name=op_name,
                        )
                    ctx["features"][op_name] = feat
                elif kind == "fillet":
                    b = _primary_body()
                    edges = op_spec["edges_fn"](b) if callable(op_spec.get("edges_fn")) else op_spec["edges"]
                    feat = sdk.apply_fillet(
                        comp,
                        edges,
                        op_spec["radius"],
                        name=op_name,
                        tangent_chain=bool(op_spec.get("tangent_chain", True)),
                        allow_override=bool(op_spec.get("allow_override", False)),
                    )
                    ctx["features"][op_name] = feat
                elif kind == "chamfer":
                    b = _primary_body()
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
                    ctx["features"][op_name] = feat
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

    # If 0 ops succeeded on a newly created component, roll back the empty component so no orphan shell lingers
    if failed_op is not None and created_new_occ and not any(r["ok"] for r in op_results):
        _rollback_timeline_range(design, tl_start)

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

    # Collapse timeline group whenever >= 2 timeline items were created
    tl_end = int(design.timeline.count) - 1
    grouped = False
    group_error = None
    if tl_end - tl_start >= 1:
        try:
            sdk.safe_group_timeline(design, tl_start, tl_end, group_name, collapse=True)
            grouped = True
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

    ok_all = (failed_op is None) and (bbox_err is None) and (gate_res is None or gate_res.get("verdict") == "PASS")
    return {
        "verdict": "PASS" if ok_all else "FAIL",
        "part": name,
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "material": mat_assigned,
        "grouped": grouped,
        "group_error": group_error,
        "ops_completed": sum(1 for r in op_results if r["ok"]),
        "ops_total": len(spec.get("ops", [])),
        "failed_op": failed_op,
        "bbox_error": bbox_err,
        "gate": gate_res,
    }


def anchor_rehydrated_cots(
    root,
    cots_occs: Sequence,
    *,
    host_map: Optional[Dict[str, str]] = None,
    packet: Optional[dict] = None,
    mode: str = "as_built_rigid",
    group_name: str = "Assembly Fasteners",
) -> dict:
    """
    1-Call COTS Fastener & Hardware Anchoring:
    Matches each rehydrated COTS occurrence (already placed to `<= 0.01 mm` by
    `rehydrate_cots_manifest()`) to its contacting structural host via `host_map`,
    `packet["coaxial_stacks"]`, or AABB proximity, wires zero-displacement Rigid
    `AsBuiltJoint`s (zero edge-hunting, zero flips!), and collapses `group_name`.
    """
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
    """
    1-Call Packet-Driven Kinematic Joint Rigger:
    Reads `packet["kinematic_joints"]` (canonical `cad_parity` schema: `motion`/`motion_type`,
    `occ_one`/`occ1`, `occ_two`/`occ2`, `limits_deg["min"]`/`["max"]` or `min_deg`/`max_deg`),
    resolves circular bore `BRepEdge`s within `max_bore_dist_mm` of each baseline joint's
    `origin_mm` and `axis`, applies exact motion limits, and collapses `group_name`.
    """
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

    def _find_bore_edge(occ, origin_mm: Sequence[float], axis_xyz: Sequence[float]):
        ax = (float(axis_xyz[0]), float(axis_xyz[1]), float(axis_xyz[2]))
        alen = math.sqrt(ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2) or 1.0
        u = (ax[0] / alen, ax[1] / alen, ax[2] / alen)
        best_e = None
        best_d = 1e9
        circle_type = adsk.core.Curve3DTypes.Circle3DCurveType
        for bi in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(bi)
            for ei in range(b.edges.count):
                e = b.edges.item(ei)
                g = e.geometry
                if g is None or g.curveType != circle_type:
                    continue
                c3 = adsk.core.Circle3D.cast(g)
                n = c3.normal
                if abs(n.x * u[0] + n.y * u[1] + n.z * u[2]) < 0.98:
                    continue
                ctr = c3.center
                d = math.sqrt(
                    (ctr.x * 10.0 - origin_mm[0]) ** 2
                    + (ctr.y * 10.0 - origin_mm[1]) ** 2
                    + (ctr.z * 10.0 - origin_mm[2]) ** 2
                )
                if d < best_d:
                    best_d = d
                    best_e = e
        if best_d > float(max_bore_dist_mm):
            return None, best_d
        return best_e, best_d

    created = []
    skipped = []
    for jspec in packet.get("kinematic_joints", []):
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
            skipped.append({"joint": jspec.get("name"), "reason": "unresolved_occurrence", "occ_one": raw_o1, "occ_two": raw_o2})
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

"""Read-only Principal-Engineer Autodesk Fusion CAD auditor outputting bounded JSON for hygiene, interference, DFM, and triage."""

from __future__ import annotations

import json
import math
import re
from collections import Counter, defaultdict, deque
from typing import Any, Dict, List, Optional, Sequence, Tuple

from _geom_math import (
    ALWAYS_BANNED_DIRECT_EDIT_TYPES as _ALWAYS_BANNED_DIRECT_EDIT_TYPES,
    compute_clean_fingerprint_from_records as _compute_clean_fingerprint_from_records,
    is_cots_occ as _is_cots_occ,
    is_keepout_entity as _is_keepout_entity,
    is_ref_or_placeholder as _is_ref_or_placeholder,
    is_standard_fastener_name as _is_standard_fastener_name,
)

try:
    from _geom_math import walk_custom_occs as _gm_walk_custom_occs
except ImportError:
    _gm_walk_custom_occs = None


def _walk_custom_occs(root, *, visible_only: bool = True):
    """Yield custom occurrences top-down while pruning linked COTS and `local_cots_fallback` subtrees."""
    if _gm_walk_custom_occs is not None:
        for occ in _gm_walk_custom_occs(root):
            if visible_only and (
                not getattr(occ, "isVisible", True) or not getattr(occ, "isLightBulbOn", True)
            ):
                continue
            yield occ
        return

    def _rec(occ):
        if visible_only:
            if not getattr(occ, "isLightBulbOn", True) or not getattr(occ, "isVisible", True):
                return
        if bool(getattr(occ, "isReferencedComponent", False)) or _is_cots_occ(occ):
            return
        yield occ
        children = getattr(occ, "childOccurrences", None)
        if children is not None:
            for ci in range(children.count):
                yield from _rec(children.item(ci))

    root_occs = getattr(root, "occurrences", None)
    if root_occs is not None:
        for oi in range(root_occs.count):
            yield from _rec(root_occs.item(oi))

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # Allow pure-Python unit tests outside Fusion's embedded runtime
    adsk = None  # type: ignore

ATTR_GROUP = "senior_cad"
ATTR_BRIEF = "design_brief"

HEALTH_LABELS = {0: "Healthy", 1: "Warning", 2: "Error", 3: "Suppressed", 4: "RolledBack", 5: "Unknown"}

DEFAULT_NAME_RE = re.compile(
    r"^(Sketch|Extrude|Revolve|Sweep|Loft|Hole|Thread|Fillet|Chamfer|Shell|Split ?Body|Split|Combine|"
    r"Mirror|Circular Pattern|Rectangular Pattern|Pattern|Rib|Web|Emboss|Coil|Plane|Offset Plane|Axis|"
    r"Joint|As-built Joint|Rigid ?Group|Group|Component|Body)\s?\d+(:\d+)?$"
)

# Leaf hardware tokens allowed as intended-fit candidates ONLY when NOT paired with a structural noun
HARDWARE_LEAF_RE = re.compile(
    r"(DIN\s?912|DIN\s?7991|DIN\s?985|DIN\s?471|ISO\s?4762|ISO\s?7380|ISO\s?10642|ISO\s?4032|"
    r"screw|bolt|insert|heat.?set|shoulder|\bpin\b|dowel|bearing|bushing|\bnut\b|washer|standoff|retaining)",
    re.IGNORECASE,
)
STRUCTURAL_NOUN_RE = re.compile(
    r"(housing|bracket|mount|plate|link|arm|cover|carrier|shell|flange|block|frame|gearbox|spreader|shroud|chassis|"
    r"battery|tray|door|lid|case|enclosure|duct|bay|box|panel|handle|base)",
    re.IGNORECASE,
)
REF_PREFIX_RE = re.compile(r"^(REF_|ENV_|KEEP_OUT_|SRF_)", re.IGNORECASE)
MOVING_KEYWORD_RE = re.compile(r"(link|arm|gear|rotor|carrier|pivot|crank|rocker|lever|hinge)", re.IGNORECASE)
_IDENT_RE = re.compile(r"[A-Za-z_]\w*")
_VERSION_TAG_RE = re.compile(r"\bv\d+\b")


def _iter_timeline(tl):
    """Yield `(loc, item, grp_name)` for every leaf timeline item via `_geom_math.iter_timeline_leaves` (no expanded-group double-counting)."""
    from _geom_math import iter_timeline_leaves
    for idx, (leaf, grp) in enumerate(iter_timeline_leaves(tl)):
        gname = getattr(grp, "name", None) if grp is not None else None
        yield str(idx), leaf, gname


def _safe_body_volume_mm3(body, *, digits: int = 3, on_error: Optional[float] = 0.0) -> Optional[float]:
    """Safely read `body.volume * 1000.0` in mm^3; returns `on_error` when `.volume` raises."""
    if body is None:
        return 0.0
    try:
        return round(float(body.volume) * 1000.0, digits)
    except Exception:
        return on_error


def _is_local_import_group(grp, authored_groups: set, brief_part_names: set) -> bool:
    """Return True only when `grp` is a local-import COTS history group (not a custom/human-named group)."""
    if not grp or grp.count == 0:
        return False
    gname = getattr(grp, "name", "") or ""
    if gname.startswith("GRP_") or gname in authored_groups:
        return False
    try:
        first_item = grp.item(0)
        first = first_item.entity
    except Exception:
        return False
    if first is None or not getattr(first, "objectType", "").endswith("Occurrence"):
        return False
    # Linked external COTS occurrences (e.g. inside "Hardware & COTS") are NOT unlinked local-import history bloat
    if getattr(first, "isReferencedComponent", False):
        return False
    first_item_name = (getattr(first_item, "name", "") or "").strip()
    if first_item_name.startswith("Component Insert"):
        return True
    comp = getattr(first, "component", None)
    comp_name = (getattr(comp, "name", "") or "").strip() if comp is not None else ""
    try:
        if comp is not None:
            role_attr = comp.attributes.itemByName("senior_cad", "component_role")
            if role_attr and role_attr.value == "local_cots_fallback":
                return True
    except Exception:
        pass
    if comp_name and comp_name in brief_part_names:
        return False
    # Imported local STEP/f3d assemblies carry BaseFeature nodes or version-tagged group names matching the component
    has_base_feature = False
    for k in range(1, min(grp.count, 12)):
        try:
            ent = grp.item(k).entity
            if ent is not None and getattr(ent, "objectType", "").endswith("BaseFeature"):
                has_base_feature = True
                break
        except Exception:
            pass
    if has_base_feature or _VERSION_TAG_RE.search(gname):
        return True
    return False


def _imported_group_names(tl, design=None):
    """Identify local-import COTS TimelineGroups whether collapsed or expanded."""
    authored_groups = set()
    brief_part_names = set()
    if design is not None:
        try:
            attr = design.attributes.itemByName("senior_cad", "authored_timeline_groups")
            if attr and attr.value:
                authored_groups = set(json.loads(attr.value))
        except Exception:
            pass
        try:
            b_attr = design.attributes.itemByName("senior_cad", "design_brief")
            if b_attr and b_attr.value:
                brief = json.loads(b_attr.value)
                parts = brief.get("parts") or {}
                if isinstance(parts, dict):
                    brief_part_names = set(parts.keys())
                elif isinstance(parts, list):
                    brief_part_names = {p.get("name", "") for p in parts if isinstance(p, dict)}
        except Exception:
            pass

    names = {}
    tgs = getattr(tl, "timelineGroups", None)
    if tgs is not None:
        for gi in range(tgs.count):
            grp = tgs.item(gi)
            if _is_local_import_group(grp, authored_groups, brief_part_names):
                names[grp.name] = grp.count
        return names
    # Fallback for mocks without timelineGroups
    for i in range(tl.count):
        item = tl.item(i)
        if not item.isGroup:
            continue
        grp = adsk.fusion.TimelineGroup.cast(item)
        if _is_local_import_group(grp, authored_groups, brief_part_names):
            names[grp.name] = grp.count
    return names


def _safe_entity_token(obj) -> Optional[str]:
    """Read `obj.entityToken`, returning None for non-root-parented Fusion proxies that raise RuntimeError."""
    if obj is None:
        return None
    try:
        tok = getattr(obj, "entityToken", None)
        return tok if tok else None
    except (RuntimeError, AttributeError):
        return None


def _detect_duplicate_timeline_groups(tl):
    """Detect duplicate group names or overlapping member ranges in tl.timelineGroups."""
    issues = []
    tgs = getattr(tl, "timelineGroups", None)
    if tgs is None:
        return issues
    seen_names = defaultdict(list)
    seen_items = {}
    for gi in range(tgs.count):
        grp = tgs.item(gi)
        if not grp:
            continue
        seen_names[grp.name].append(gi)
        for k in range(grp.count):
            try:
                it = grp.item(k)
                ent = getattr(it, "entity", None)
                tok = _safe_entity_token(ent)
                if not tok:
                    continue
                it_name = getattr(it, "name", "") or ""
                # Fusion Pin/Unpin ground-state timeline items share the Occurrence's entityToken
                # with the component-creation item; grounding in Assembly Joints is NOT an overlap.
                if (
                    it_name.startswith(("Pin", "Unpin"))
                    and getattr(ent, "objectType", "") == "adsk::fusion::Occurrence"
                ):
                    continue
                if tok in seen_items and seen_items[tok] != grp.name:
                    issues.append({
                        "kind": "overlapping_group",
                        "groups": [seen_items[tok], grp.name],
                        "item_name": it_name,
                    })
                else:
                    seen_items[tok] = grp.name
            except Exception:
                pass
    for gname, idxs in seen_names.items():
        if len(idxs) > 1:
            issues.append({"kind": "duplicate_group_name", "name": gname, "count": len(idxs)})
    return issues


def _has_comp_tag(comp, tag_name: str) -> bool:
    try:
        attrs = comp.attributes
        return attrs is not None and attrs.itemByName("senior_cad", tag_name) is not None
    except Exception:
        return False


def _top_level_occ(occ):
    cur = occ
    while cur is not None and cur.assemblyContext is not None:
        cur = cur.assemblyContext
    return cur


def _is_org_container_occ(occ) -> bool:
    """True when `occ` is a custom organizational container (not referenced/COTS, 0 direct bodies, has children)."""
    if occ is None:
        return False
    if bool(getattr(occ, "isReferencedComponent", False)):
        return False
    comp = getattr(occ, "component", None)
    if comp is not None and _has_comp_tag(comp, "local_cots_fallback"):
        return False
    children = getattr(occ, "childOccurrences", None)
    if children is None or int(getattr(children, "count", 0) or 0) == 0:
        return False
    occ_bodies = getattr(occ, "bRepBodies", None)
    if occ_bodies is not None and int(getattr(occ_bodies, "count", 0) or 0) > 0:
        return False
    comp_bodies = getattr(comp, "bRepBodies", None) if comp is not None else None
    if comp_bodies is not None and int(getattr(comp_bodies, "count", 0) or 0) > 0:
        return False
    return True


def _interference_group_key(occ) -> str:
    """Return interference-exclusion group key for an occurrence.

    Flat root occurrences and linked/local-COTS sub-assemblies group by their top-level occurrence name
    (skipping internal overlaps inside a single part or linked COTS assembly). Organizational containers
    (custom, 0 direct bodies, has children) group by their direct child occurrence path
    (e.g. `Chassis:1+Top Shell:1` or `Purchased Hardware:1+Linkage Mockup V4:1`).
    """
    if occ is None:
        return "Root"
    chain = []
    cur = occ
    seen = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        chain.append(cur)
        cur = getattr(cur, "assemblyContext", None)
    chain.reverse()  # [top_occ, ..., occ]
    idx = 0
    while idx + 1 < len(chain) and _is_org_container_occ(chain[idx]):
        idx += 1
    target = chain[idx]
    if idx == 0:
        return str(getattr(target, "name", "") or getattr(target, "fullPathName", "") or "Root")
    fp = getattr(target, "fullPathName", None)
    if fp:
        return str(fp)
    return "+".join(str(getattr(c, "name", "") or "") for c in chain[: idx + 1])


def _rec_group_key(rec: dict) -> str:
    return str(rec.get("group_key") or rec.get("top") or "")


def _bbox_tuple(bb):
    return (
        bb.minPoint.x, bb.minPoint.y, bb.minPoint.z,
        bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z,
    )


def _bboxes_overlap(a, b, pad_cm=0.005):
    return not (
        a[3] + pad_cm < b[0] or b[3] + pad_cm < a[0]
        or a[4] + pad_cm < b[1] or b[4] + pad_cm < a[1]
        or a[5] + pad_cm < b[2] or b[5] + pad_cm < a[2]
    )


def _is_hardware_leaf(comp_path: str, body_name: str, top_name: str = "") -> bool:
    """True only for actual leaf hardware parts (fasteners/inserts/bearings/bushings), excluding structural housings/mounts."""
    label = f"{top_name} {comp_path} {body_name}"
    return bool(HARDWARE_LEAF_RE.search(label)) and not bool(STRUCTURAL_NOUN_RE.search(comp_path))


def find_unseated_hardware(
    records: list,
    measure_min_dist_cm=None,
    pad_cm: float = 0.05,
    *,
    errors_out: Optional[list] = None,
) -> list:
    """BFS contact-graph check flagging hardware leaves disconnected (> `pad_cm`) from structural solids."""
    active = []
    for r in records:
        leaf_name = str(r.get("path", "")).rsplit("/", 1)[-1]
        if REF_PREFIX_RE.match(leaf_name):
            continue
        active.append(r)

    structural_idxs = [i for i, r in enumerate(active) if not r.get("is_hw_leaf", False)]
    hw_idxs = [i for i, r in enumerate(active) if r.get("is_hw_leaf", False)]
    if not structural_idxs or not hw_idxs:
        return []

    visited = set(structural_idxs)
    unvisited_hw = set(hw_idxs)
    queue = deque(structural_idxs)

    while queue and unvisited_hw:
        u = queue.popleft()
        bb_u = active[u]["bbox"]
        newly_reached = []
        for v in list(unvisited_hw):
            if not _bboxes_overlap(bb_u, active[v]["bbox"], pad_cm=pad_cm):
                continue
            if measure_min_dist_cm is not None:
                try:
                    d_cm = measure_min_dist_cm(active[u], active[v])
                except Exception as exc:
                    if errors_out is not None:
                        errors_out.append({
                            "check": "unseated_hardware",
                            "error": f"measureMinimumDistance failed for {active[u].get('path')} vs {active[v].get('path')}: {exc}",
                        })
                        continue
                    raise
                if d_cm is not None and d_cm > pad_cm:
                    continue
            newly_reached.append(v)
        for v in newly_reached:
            unvisited_hw.discard(v)
            visited.add(v)
            queue.append(v)

    unseated = []
    seen_tops = set()
    for v in sorted(unvisited_hw):
        r = active[v]
        top_name = r.get("top") or r.get("path")
        if top_name in seen_tops:
            continue
        seen_tops.add(top_name)
        bb = r["bbox"]
        unseated.append({
            "occurrence": top_name,
            "path": r.get("path"),
            "bbox_mm": [round(float(x) * 10.0, 2) for x in bb],
        })
    return unseated


def _body_material_name(b) -> str:
    try:
        m = getattr(b, "material", None)
        return str(m.name) if m and getattr(m, "name", None) else ""
    except Exception:
        return ""


def _collect_all_solids(
    root,
    report,
    *,
    scope_bbox_cm: Optional[Sequence[float]] = None,
    pad_cm: float = 0.005,
    live_bbox_names: Optional[set] = None,
    compute_volume: bool = True,
    keepout_out: Optional[list] = None,
):
    """Collect visible physical solids (optionally AABB-pruned) and keep-out volumes (even when hidden)."""
    records = []  # list of dict(body, top, comp, occ_name, path, bbox, vol_mm3, is_hw_leaf, is_custom)
    scope_bb = tuple(float(v) for v in scope_bbox_cm) if scope_bbox_cm is not None else None
    live_set = set(live_bbox_names) if live_bbox_names is not None else None

    def _matches_live(occ) -> bool:
        if not live_set:
            return False
        oname = getattr(occ, "name", "") or ""
        cname = getattr(getattr(occ, "component", None), "name", "") or ""
        return (oname in live_set) or (oname.split(":")[0] in live_set) or (cname in live_set)

    def _add(b, top_name, comp_path, occ_name, is_custom_comp, force_include: bool = False, eager_vol: bool = True, hidden_branch: bool = False):
        bname = getattr(b, "name", "") or ""
        bmat = _body_material_name(b)
        is_ko = _is_keepout_entity(bname, comp_path)
        is_ref = is_ko or _is_ref_or_placeholder(bname, comp_path, bmat)
        if not b.isSolid:
            if not hidden_branch and is_custom_comp and not is_ref:
                report["sliver_or_surface_bodies"].append({
                    "body": f"{comp_path}/{bname}",
                    "kind": "open_surface",
                })
            return
        if is_ko:
            if keepout_out is not None:
                bb = _bbox_tuple(b.boundingBox)
                if scope_bb is None or force_include or _bboxes_overlap(bb, scope_bb, pad_cm=pad_cm):
                    comp_leaf = str(comp_path).rsplit("/", 1)[-1].split(":")[0]
                    keepout_out.append({
                        "body": b,
                        "top": top_name,
                        "comp": comp_leaf,
                        "occ_name": occ_name,
                        "path": f"{comp_path}/{bname}",
                        "bbox": bb,
                        "visible": (not hidden_branch) and bool(b.isVisible),
                        "material": bmat or "None",
                    })
            return
        if is_ref or hidden_branch:
            return
        if not b.isVisible:
            if is_custom_comp:
                report["hidden_custom_bodies"].append(f"{comp_path}/{bname}")
            return
        bb = _bbox_tuple(b.boundingBox)
        if scope_bb is not None and not force_include and not _bboxes_overlap(bb, scope_bb, pad_cm=pad_cm):
            return
        vol_mm3 = None
        if is_custom_comp and compute_volume and eager_vol:
            vol_mm3 = round(b.volume * 1000.0, 3)
            if 0.0 < vol_mm3 < 10.0:
                report["sliver_or_surface_bodies"].append({
                    "body": f"{comp_path}/{bname}",
                    "kind": "micro_sliver",
                    "volume_mm3": vol_mm3,
                })
        is_hw = _is_hardware_leaf(comp_path, bname, top_name)
        comp_leaf = str(comp_path).rsplit("/", 1)[-1].split("+")[-1].split(":")[0]
        records.append({
            "body": b,
            "top": top_name,
            "group_key": top_name,
            "comp": comp_leaf,
            "occ_name": occ_name,
            "path": f"{comp_path}/{bname}",
            "bbox": bb,
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
            "is_custom": is_custom_comp,
        })

    root_bodies = root.bRepBodies
    root_is_live = bool(live_set and ("Root" in live_set or getattr(root, "name", "") in live_set))
    for bi in range(root_bodies.count):
        _add(root_bodies.item(bi), "Root", root.name, "Root", True, force_include=root_is_live)

    def _walk(occ, top_name, parent_is_cots: bool = False, parent_is_live: bool = False, hidden_branch: bool = False):
        occ_hidden = hidden_branch or (not occ.isLightBulbOn) or (not occ.isVisible)
        if occ_hidden and keepout_out is None:
            return
        is_live = parent_is_live or _matches_live(occ)
        if scope_bb is not None and not is_live:
            occ_bb_raw = getattr(occ, "boundingBox", None)
            if occ_bb_raw is not None:
                try:
                    if not _bboxes_overlap(_bbox_tuple(occ_bb_raw), scope_bb, pad_cm=pad_cm):
                        return
                except Exception:
                    pass
        is_cots = parent_is_cots or bool(occ.isReferencedComponent) or _has_comp_tag(occ.component, "local_cots_fallback")
        is_custom = not is_cots
        cname = getattr(occ, "fullPathName", None) or occ.component.name
        bodies = occ.bRepBodies
        for bi in range(bodies.count):
            _add(bodies.item(bi), top_name, cname, occ.name, is_custom, force_include=is_live, hidden_branch=occ_hidden)
        is_org_container = (not is_cots) and _is_org_container_occ(occ)
        children = occ.childOccurrences
        for ci in range(children.count):
            ch = children.item(ci)
            if is_org_container:
                ch_top = getattr(ch, "fullPathName", None) or f"{top_name}+{ch.name}"
            else:
                ch_top = top_name
            _walk(ch, ch_top, is_cots, is_live, hidden_branch=occ_hidden)

    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        _walk(occ, occ.name, False, False, False)

    return records


def _entity_path_tokens(*raws: str) -> set:
    """Return normalized exact path / occurrence / component / body segment tokens for anti-cheat waiver matching."""
    toks = set()
    for raw_in in raws:
        raw = str(raw_in or "").strip().lower()
        if not raw:
            continue
        toks.add(raw)
        for slash_seg in raw.split("/"):
            ss = slash_seg.strip()
            if ss:
                toks.add(ss)
        for plus_seg in raw.split("+"):
            ps = plus_seg.strip()
            if ps:
                toks.add(ps)
            for slash_seg in ps.split("/"):
                ss = slash_seg.strip()
                if not ss:
                    continue
                toks.add(ss)
                base = re.sub(r":\d+$", "", ss).strip()
                if base:
                    toks.add(base)
                for colon_seg in ss.split(":"):
                    cs = colon_seg.strip()
                    if cs:
                        toks.add(cs)
    return toks


def _selector_matches_tokens(sel: str, side_toks: set) -> bool:
    """Require an explicit non-wildcard selector (>= 3 chars) matching an exact entity segment token."""
    s = str(sel or "").strip().lower()
    if len(s) < 3 or "*" in s or "?" in s:
        return False
    return s in side_toks


def _match_keepout_waiver(
    entry: dict,
    waived_keepouts: Optional[Sequence[dict]],
    *,
    keepout_top: str = "",
    intruder_top: str = "",
) -> Optional[str]:
    """Match a keep-out intrusion against explicit non-wildcard waivers on BOTH keep-out zone and intruder."""
    if not waived_keepouts:
        return None
    ko_toks = _entity_path_tokens(entry.get("keepout") or "", keepout_top)
    in_toks = _entity_path_tokens(entry.get("intruder") or "", intruder_top)
    vol = float(entry.get("volume_mm3") or 0.0)
    for w in waived_keepouts:
        if not isinstance(w, dict):
            continue
        reason = str(w.get("reason") or "").strip()
        if not reason:
            continue
        ko_sel = str(w.get("keepout") or w.get("zone") or w.get("keepout_path") or "").strip()
        in_sel = str(w.get("intruder") or w.get("part") or w.get("body") or "").strip()
        if not ko_sel or not in_sel:
            continue
        if not (_selector_matches_tokens(ko_sel, ko_toks) and _selector_matches_tokens(in_sel, in_toks)):
            continue
        max_v = w.get("max_volume_mm3")
        if max_v is not None and vol > float(max_v):
            continue
        dirty_v = w.get("dirty_volume_mm3")
        if dirty_v is not None and vol > (float(dirty_v) * 1.15 + 0.5):
            continue
        return reason
    return None


def _build_interference_index(records_seq: Sequence[dict]) -> dict:
    """Index solid records by instance path, assemblyContext token, object id, and shared native entityToken list."""
    by_path: Dict[str, dict] = {}
    by_ctx_tok: Dict[Tuple[str, str], dict] = {}
    by_obj_id: Dict[int, dict] = {}
    by_tok: Dict[str, List[dict]] = defaultdict(list)
    seen_tok_path: Dict[str, set] = defaultdict(set)

    for rec in records_seq:
        path = rec["path"]
        by_path[path] = rec
        b = rec["body"]
        by_obj_id[id(b)] = rec
        bname = getattr(b, "name", "") or ""
        ctx = getattr(b, "assemblyContext", None)
        if ctx is not None:
            ctx_tok = _safe_entity_token(ctx)
            if ctx_tok:
                by_ctx_tok[(ctx_tok, bname)] = rec
        tok = _safe_entity_token(b)
        if tok and path not in seen_tok_path[tok]:
            by_tok[tok].append(rec)
            seen_tok_path[tok].add(path)
        nat = getattr(b, "nativeObject", None)
        if nat is not None:
            ntok = _safe_entity_token(nat)
            if ntok and path not in seen_tok_path[ntok]:
                by_tok[ntok].append(rec)
                seen_tok_path[ntok].add(path)

    return {
        "by_path": by_path,
        "by_ctx_tok": by_ctx_tok,
        "by_obj_id": by_obj_id,
        "by_tok": by_tok,
    }


def _body_bbox_tuple_safe(body) -> Optional[Tuple[float, float, float, float, float, float]]:
    if body is None:
        return None
    bb = getattr(body, "boundingBox", None)
    if bb is None:
        return None
    try:
        return _bbox_tuple(bb)
    except Exception:
        return None


def _aabb_overlap_vol(a, b) -> float:
    return (
        max(0.0, min(a[3], b[3]) - max(a[0], b[0]))
        * max(0.0, min(a[4], b[4]) - max(a[1], b[1]))
        * max(0.0, min(a[5], b[5]) - max(a[2], b[2]))
    )


def _resolve_interference_entity(
    ent,
    batch_idx: dict,
    global_idx: dict,
    *,
    inter_bb: Optional[Tuple[float, float, float, float, float, float]] = None,
    exclude_path: Optional[str] = None,
) -> Optional[dict]:
    """Resolve an `InterferenceResult` entity to its exact occurrence-level solid record without collapsing shared tokens."""
    if ent is None:
        return None

    # 1. Exact Python object identity (fast path for in-process mocks and direct references)
    for idx in (batch_idx, global_idx):
        rec = idx["by_obj_id"].get(id(ent))
        if rec is not None and rec["path"] != exclude_path:
            return rec

    # 2. Exact assemblyContext occurrence path / token (authoritative in Fusion for multi-instance component proxies)
    bname = getattr(ent, "name", "") or ""
    ctx = getattr(ent, "assemblyContext", None)
    if ctx is not None:
        ctx_path = getattr(ctx, "fullPathName", None) or getattr(ctx, "name", "") or ""
        if ctx_path:
            full_p = f"{ctx_path}/{bname}" if bname else ctx_path
            for idx in (batch_idx, global_idx):
                rec = idx["by_path"].get(full_p)
                if rec is not None and rec["path"] != exclude_path:
                    return rec
        ctx_tok = _safe_entity_token(ctx)
        if ctx_tok:
            for idx in (batch_idx, global_idx):
                rec = idx["by_ctx_tok"].get((ctx_tok, bname))
                if rec is not None and rec["path"] != exclude_path:
                    return rec

    # 3. Token-list lookup scoped to the current batch first, disambiguated spatially via interferenceBody.boundingBox
    toks = []
    t = _safe_entity_token(ent)
    if t:
        toks.append(t)
    nat = getattr(ent, "nativeObject", None)
    if nat is not None:
        nt = _safe_entity_token(nat)
        if nt and nt not in toks:
            toks.append(nt)

    for idx in (batch_idx, global_idx):
        cands: List[dict] = []
        seen_p = set()
        for tok in toks:
            for rec in idx["by_tok"].get(tok, ()):
                p = rec["path"]
                if p not in seen_p:
                    seen_p.add(p)
                    cands.append(rec)
        if not cands:
            continue
        if exclude_path and len(cands) > 1:
            filtered = [r for r in cands if r["path"] != exclude_path]
            if filtered:
                cands = filtered
        if len(cands) == 1:
            return cands[0]
        # Multiple occurrences share this component entityToken: try unique SWIG proxy equality first
        eq_hits = []
        for rec in cands:
            try:
                if ent == rec["body"]:
                    eq_hits.append(rec)
            except Exception:
                pass
        if len(eq_hits) == 1:
            return eq_hits[0]
        # Disambiguate by world-space interferenceBody AABB overlap
        if inter_bb is not None:
            overlapping = [r for r in cands if _bboxes_overlap(r["bbox"], inter_bb, pad_cm=0.01)]
            if len(overlapping) == 1:
                return overlapping[0]
            if len(overlapping) > 1:
                icx = 0.5 * (inter_bb[0] + inter_bb[3])
                icy = 0.5 * (inter_bb[1] + inter_bb[4])
                icz = 0.5 * (inter_bb[2] + inter_bb[5])
                return max(
                    overlapping,
                    key=lambda r: (
                        _aabb_overlap_vol(r["bbox"], inter_bb),
                        -(
                            (0.5 * (r["bbox"][0] + r["bbox"][3]) - icx) ** 2
                            + (0.5 * (r["bbox"][1] + r["bbox"][4]) - icy) ** 2
                            + (0.5 * (r["bbox"][2] + r["bbox"][5]) - icz) ** 2
                        ),
                    ),
                )
        return cands[0]

    return None


def check_keepout_violations(
    design,
    solid_records: Sequence[dict],
    keepout_records: Sequence[dict],
    waived_keepouts: Optional[Sequence[dict]] = None,
    *,
    waived_out: Optional[List[dict]] = None,
    errors_out: Optional[List[dict]] = None,
    baseline_occurrences: Optional[set] = None,
    telemetry_out: Optional[dict] = None,
) -> List[dict]:
    """Check physical solids against keep-out / no-go / cutaway / FOV volumes (including hidden zones)."""
    if telemetry_out is not None:
        telemetry_out.setdefault("skipped_disjoint_aabb", 0)
        telemetry_out.setdefault("skipped_baseline_pairs", 0)
    if not keepout_records or not solid_records:
        return []
    pad_cm = 0.005  # 0.05 mm AABB margin
    base_occs = set(baseline_occurrences) if baseline_occurrences else set()
    violations = []
    seen_pairs = set()
    for ko in keepout_records:
        ko_b = ko["body"]
        ko_bb = ko.get("bbox") or _body_bbox_tuple_safe(ko_b)
        ko_top = ko["top"]
        ko_is_base = bool(base_occs) and _rec_is_baseline(ko, base_occs)
        cands = []
        for s in solid_records:
            if s["top"] == ko_top:
                continue
            if ko_is_base and _rec_is_baseline(s, base_occs):
                if telemetry_out is not None:
                    telemetry_out["skipped_baseline_pairs"] += 1
                continue
            s_bb = s.get("bbox") or _body_bbox_tuple_safe(s.get("body"))
            if ko_bb is not None and s_bb is not None and not _bboxes_overlap(ko_bb, s_bb, pad_cm=pad_cm):
                if telemetry_out is not None:
                    telemetry_out["skipped_disjoint_aabb"] += 1
                continue
            cands.append(s)
        if not cands:
            continue
        ko_tok = _safe_entity_token(ko_b)
        ko_nat = getattr(ko_b, "nativeObject", None)
        ko_toks = {t for t in (ko_tok, _safe_entity_token(ko_nat)) if t}
        sol_by_tok = {}
        for s in cands:
            sb = s["body"]
            sb_tok = _safe_entity_token(sb)
            if sb_tok:
                sol_by_tok[sb_tok] = s
            snat = getattr(sb, "nativeObject", None)
            snat_tok = _safe_entity_token(snat)
            if snat_tok:
                sol_by_tok.setdefault(snat_tok, s)
        for s in cands:
            pkey = (ko["path"], s["path"])
            if pkey in seen_pairs:
                continue
            seen_pairs.add(pkey)
            s_bb = s.get("bbox") or _body_bbox_tuple_safe(s.get("body"))
            if ko_bb is not None and s_bb is not None and not _bboxes_overlap(ko_bb, s_bb, pad_cm=pad_cm):
                if telemetry_out is not None:
                    telemetry_out["skipped_disjoint_aabb"] += 1
                continue
            try:
                col = adsk.core.ObjectCollection.create()
                col.add(ko_b)
                col.add(s["body"])
                inp = design.createInterferenceInput(col)
                inp.areCoincidentFacesIncluded = False
                res = design.analyzeInterference(inp)
                for ri in range(res.count):
                    r = res.item(ri)
                    e1, e2 = r.entityOne, r.entityTwo
                    t1, t2 = _safe_entity_token(e1), _safe_entity_token(e2)
                    if not ((t1 in ko_toks and t2 in sol_by_tok) or (t2 in ko_toks and t1 in sol_by_tok)):
                        continue
                    vol_mm3 = _safe_body_volume_mm3(getattr(r, "interferenceBody", None), digits=2, on_error=None)
                    if vol_mm3 is None:
                        if errors_out is not None:
                            errors_out.append({
                                "check": "keepout_analysis",
                                "error": f"Failed to read keep-out interference volume for {ko['path']} vs {s['path']}",
                            })
                        violations.append({
                            "keepout": ko["path"],
                            "keepout_visible": bool(ko.get("visible", False)),
                            "intruder": s["path"],
                            "volume_mm3": None,
                            "volume_unreadable": True,
                        })
                        continue
                    if vol_mm3 < 0.05:
                        continue
                    entry = {
                        "keepout": ko["path"],
                        "keepout_visible": bool(ko.get("visible", False)),
                        "intruder": s["path"],
                        "volume_mm3": vol_mm3,
                    }
                    waiver_reason = _match_keepout_waiver(
                        entry,
                        waived_keepouts,
                        keepout_top=ko_top,
                        intruder_top=s["top"],
                    )
                    if waiver_reason is not None:
                        if waived_out is not None:
                            waived_entry = dict(entry)
                            waived_entry["waiver_reason"] = waiver_reason
                            waived_out.append(waived_entry)
                        continue
                    violations.append(entry)
            except Exception as exc:
                if errors_out is not None:
                    errors_out.append({
                        "check": "keepout_analysis",
                        "error": f"{ko['path']} vs {s['path']}: {exc}",
                    })
                    continue
                raise
    return violations


def _anchored_top_occs(root):
    ROOT = "__root__"
    adj = defaultdict(set)

    def _node(o):
        if o is None:
            return ROOT
        top = _top_level_occ(o)
        return (_safe_entity_token(top) or id(top)) if top is not None else ROOT

    def _link(a, b):
        if a != b:
            adj[a].add(b)
            adj[b].add(a)

    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        if occ.isGrounded:
            _link(ROOT, _safe_entity_token(occ) or id(occ))

    def _iter_seq(c):
        if hasattr(c, "count") and hasattr(c, "item"):
            return (c.item(k) for k in range(c.count))
        return iter(c)

    # Root joints/constraints only (subassembly internal joints only connect a top-level occ to itself)
    for coll_name in ("joints", "asBuiltJoints", "allAssemblyConstraints"):
        try:
            coll = getattr(root, coll_name, None)
        except Exception:
            coll = None
        if coll is None:
            continue
        for j in _iter_seq(coll):
            try:
                _link(_node(j.occurrenceOne), _node(j.occurrenceTwo))
            except Exception:
                pass
    try:
        rg_coll = getattr(root, "rigidGroups", None)
    except Exception:
        rg_coll = None
    if rg_coll is not None:
        for rg in _iter_seq(rg_coll):
            try:
                occs = rg.occurrences
                if occs is not None and occs.count >= 2:
                    nodes = [_node(occs.item(k)) for k in range(occs.count)]
                    for n in nodes[1:]:
                        _link(nodes[0], n)
            except Exception:
                pass

    seen, queue = {ROOT}, deque([ROOT])
    while queue:
        n = queue.popleft()
        for m in adj[n]:
            if m not in seen:
                seen.add(m)
                queue.append(m)
    return seen


def _sketch_placement(sk):
    try:
        rp = sk.referencePlane
        if rp is None:
            return "Other"
        if rp.objectType.endswith("BRepFace"):
            return "BRepFace"
        if rp.objectType.endswith("ConstructionPlane"):
            return "OriginPlane" if getattr(rp, "name", "") in ("XY", "XZ", "YZ") else "ConstructionPlane"
        return "Other"
    except Exception as e:
        return "BRepFace" if ("BRefFace" in str(e) or "BRepFace" in str(e)) else "Other"


def _check_fixed_sketch_entities(sk) -> int:
    cnt = 0
    pts = sk.sketchPoints
    orig = sk.originPoint
    for i in range(pts.count):
        pt = pts.item(i)
        if not pt.isFixed:
            continue
        if pt == orig or getattr(pt, "isReference", False) or getattr(pt, "isLinked", False):
            continue
        cnt += 1
    curves = sk.sketchCurves
    for i in range(curves.count):
        cv = curves.item(i)
        if not cv.isFixed:
            continue
        if getattr(cv, "isReference", False) or getattr(cv, "isLinked", False):
            continue
        cnt += 1
    return cnt


def _record_vol_mm3(m: dict) -> float:
    """Resolve and cache a body's volume in mm³ lazily (pure-Python safe when `vol_mm3` is present)."""
    v = m.get("vol_mm3")
    if v is None:
        b = m.get("body")
        v = round(b.volume * 1000.0, 3) if b is not None else 0.0
        m["vol_mm3"] = v
    return float(v)


def _bbox_span_mm(bb) -> Optional[list]:
    if not bb or len(bb) != 6:
        return None
    return [round((bb[3] - bb[0]) * 10.0, 2), round((bb[4] - bb[1]) * 10.0, 2), round((bb[5] - bb[2]) * 10.0, 2)]


def classify_interference_pair(m1: dict, m2: dict, vol_mm3: float) -> tuple:
    """Classify an overlapping body pair into internal overlap, solid interference, fastener crash, or intended fit."""
    g1 = _rec_group_key(m1)
    g2 = _rec_group_key(m2)
    entry = {
        "body1": m1["path"],
        "body2": m2["path"],
        "top1": g1,
        "top2": g2,
        "volume_mm3": round(vol_mm3, 3),
    }
    if g1 == g2:
        return ("internal_subassembly_overlaps", entry)
    hw_side = m1 if (m1["is_hw_leaf"] and not m2["is_hw_leaf"]) else (
        m2 if (m2["is_hw_leaf"] and not m1["is_hw_leaf"]) else (
            m1 if (m1["is_hw_leaf"] and m2["is_hw_leaf"]) else None
        )
    )
    if hw_side is None:
        return ("interferences", entry)
    v1 = _record_vol_mm3(m1)
    v2 = _record_vol_mm3(m2)
    min_vol = max(min(v1, v2), 1e-3)
    frac = vol_mm3 / min_vol
    if frac > 0.25 or (vol_mm3 > 25.0 and min_vol < 600.0):
        entry["overlap_frac"] = round(frac, 3)
        return ("fastener_crash_interferences", entry)
    entry["overlap_frac"] = round(frac, 3)
    span = _bbox_span_mm(hw_side.get("bbox"))
    if span is not None:
        entry["hw_bbox_mm"] = span
    return ("intended_fit_candidates", entry)


def _find_cross_top_pairs(
    records: list,
    pad_cm: float = 0.005,
    custom_only: bool = False,
    *,
    baseline_occurrences: Optional[set] = None,
    telemetry_out: Optional[dict] = None,
) -> list:
    """Sweep-and-prune AABB filter returning cross-group overlapping body index pairs `(i, j)`."""
    if telemetry_out is not None:
        telemetry_out.setdefault("skipped_disjoint_aabb", 0)
        telemetry_out.setdefault("skipped_baseline_pairs", 0)
    if len(records) < 2:
        return []
    base_occs = set(baseline_occurrences) if baseline_occurrences else set()
    rec_is_base = [bool(base_occs) and _rec_is_baseline(r, base_occs) for r in records]

    # 1. Aggregate AABB and counts per interference group key to reject disjoint/intra-baseline assemblies in O(T^2)
    top_bboxes = {}
    group_total = Counter()
    group_base = Counter()
    group_cots_nonbase = Counter()
    for idx, rec in enumerate(records):
        t = _rec_group_key(rec)
        b = rec["bbox"]
        group_total[t] += 1
        if rec_is_base[idx]:
            group_base[t] += 1
        elif not rec.get("is_custom", True):
            group_cots_nonbase[t] += 1
        cur = top_bboxes.get(t)
        if cur is None:
            top_bboxes[t] = b
        else:
            top_bboxes[t] = (
                min(cur[0], b[0]), min(cur[1], b[1]), min(cur[2], b[2]),
                max(cur[3], b[3]), max(cur[4], b[4]), max(cur[5], b[5]),
            )
    top_names = list(top_bboxes.keys())
    overlapping_tops = set()
    skipped_baseline_pairs = 0
    eligible_pairs = 0
    for a_i in range(len(top_names)):
        ta = top_names[a_i]
        ba = top_bboxes[ta]
        for b_i in range(a_i + 1, len(top_names)):
            tb = top_names[b_i]
            pair_base = group_base[ta] * group_base[tb] if base_occs else 0
            skipped_baseline_pairs += pair_base
            pair_total = group_total[ta] * group_total[tb]
            rem = pair_total - pair_base
            if custom_only:
                # Non-custom pairs that weren't already skipped as baseline
                cots_a = group_cots_nonbase[ta] + group_base[ta]
                cots_b = group_cots_nonbase[tb] + group_base[tb]
                rem = max(0, pair_total - cots_a * cots_b)
            eligible_pairs += rem
            if rem == 0:
                continue
            if _bboxes_overlap(ba, top_bboxes[tb], pad_cm=pad_cm):
                overlapping_tops.add((ta, tb) if ta < tb else (tb, ta))
    if not overlapping_tops:
        if telemetry_out is not None:
            telemetry_out["skipped_baseline_pairs"] += skipped_baseline_pairs
            telemetry_out["skipped_disjoint_aabb"] += eligible_pairs
        return []

    # 2. X-axis sweep-and-prune over all bodies (O(N log N + K))
    order = sorted(range(len(records)), key=lambda idx: records[idx]["bbox"][0])
    pairs = []
    n = len(order)
    for pos_a in range(n):
        ia = order[pos_a]
        ra = records[ia]
        ba = ra["bbox"]
        ax_max = ba[3] + pad_cm
        ta = _rec_group_key(ra)
        ca = ra.get("is_custom", True)
        base_a = rec_is_base[ia]
        for pos_b in range(pos_a + 1, n):
            ib = order[pos_b]
            rb = records[ib]
            bb = rb["bbox"]
            if bb[0] > ax_max:
                break
            tb = _rec_group_key(rb)
            if ta == tb:
                continue
            if base_a and rec_is_base[ib]:
                continue
            key = (ta, tb) if ta < tb else (tb, ta)
            if key not in overlapping_tops:
                continue
            if custom_only and not (ca or rb.get("is_custom", True)):
                continue
            if not (ba[4] + pad_cm < bb[1] or bb[4] + pad_cm < ba[1]
                    or ba[5] + pad_cm < bb[2] or bb[5] + pad_cm < ba[2]):
                pairs.append((ia, ib) if ia < ib else (ib, ia))
    if telemetry_out is not None:
        telemetry_out["skipped_baseline_pairs"] += skipped_baseline_pairs
        telemetry_out["skipped_disjoint_aabb"] += max(0, eligible_pairs - len(pairs))
    return pairs


def _bbox_vol(b) -> float:
    return max(0.0, b[3] - b[0]) * max(0.0, b[4] - b[1]) * max(0.0, b[5] - b[2])


def _hollow_cavity_prune(records: list, pairs: list, hub_threshold: int = 8, pad_cm: float = 0.005) -> list:
    """Prune provably disjoint bodies inside high-degree hollow hub AABBs via face-AABB and `pointContainment` tests."""
    if not pairs or adsk is None:
        return pairs
    deg = Counter()
    for i, j in pairs:
        deg[i] += 1
        deg[j] += 1
    hubs = {idx for idx, d in deg.items() if d >= hub_threshold}
    if not hubs:
        return pairs

    face_aabbs_cache = {}
    outside_enum = adsk.fusion.PointContainment.PointOutsidePointContainment

    def _get_face_aabbs(idx: int):
        res = face_aabbs_cache.get(idx)
        if res is None:
            b = records[idx]["body"]
            faces = b.faces
            res = [_bbox_tuple(faces.item(fi).boundingBox) for fi in range(faces.count)]
            face_aabbs_cache[idx] = res
        return res

    def _is_provably_outside_hub(hub_idx: int, other_idx: int) -> bool:
        hb = records[hub_idx]["bbox"]
        ob = records[other_idx]["bbox"]
        # Only prune strictly smaller bodies against the larger hub (eliminates A-inside-B case)
        if _bbox_vol(ob) >= _bbox_vol(hb):
            return False
        face_aabbs = _get_face_aabbs(hub_idx)
        if not face_aabbs:
            return False
        for fbb in face_aabbs:
            if _bboxes_overlap(fbb, ob, pad_cm=pad_cm):
                return False
        other_body = records[other_idx]["body"]
        if other_body.faces.count == 0:
            return False
        try:
            pt = other_body.faces.item(0).pointOnFace
            return records[hub_idx]["body"].pointContainment(pt) == outside_enum
        except Exception:
            return False

    kept = []
    for i, j in pairs:
        if i in hubs and _is_provably_outside_hub(i, j):
            continue
        if j in hubs and _is_provably_outside_hub(j, i):
            continue
        kept.append((i, j))
    return kept


def _pack_zero_intra_top_batches(records: list, pairs: list) -> list:
    """Greedily pack candidate pairs into interference batches with at most one body per `top` occurrence."""
    if not pairs:
        return []
    rem = set((min(i, j), max(i, j)) for i, j in pairs)
    adj = defaultdict(set)
    for i, j in rem:
        adj[i].add(j)
        adj[j].add(i)

    batches = []
    while rem:
        # Seed with a pair touching the highest remaining-degree vertex
        seed = max(rem, key=lambda e: len(adj[e[0]]) + len(adj[e[1]]))
        batch = {seed[0], seed[1]}
        used_tops = {_rec_group_key(records[seed[0]]), _rec_group_key(records[seed[1]])}

        # Expand batch with vertices connected to current batch whose group key is unused
        changed = True
        while changed:
            changed = False
            best_v = None
            best_hits = 0
            candidates = set()
            for u in batch:
                candidates.update(adj[u])
            for v in candidates:
                if v in batch or _rec_group_key(records[v]) in used_tops:
                    continue
                hits = sum(1 for u in batch if u in adj[v])
                if hits > best_hits:
                    best_hits = hits
                    best_v = v
            if best_v is not None:
                batch.add(best_v)
                used_tops.add(_rec_group_key(records[best_v]))
                changed = True

        # Pack any remaining disjoint cross-group pairs into the same Fusion call (0 intra-group risk)
        for u, v in list(rem):
            if u in batch and v in batch:
                continue
            tu, tv = _rec_group_key(records[u]), _rec_group_key(records[v])
            if (u in batch or tu not in used_tops) and (v in batch or tv not in used_tops) and tu != tv:
                if u not in batch:
                    batch.add(u)
                    used_tops.add(tu)
                if v not in batch:
                    batch.add(v)
                    used_tops.add(tv)

        # Mark all pairs covered by this batch
        covered = [(u, v) for (u, v) in rem if u in batch and v in batch]
        for e in covered:
            rem.remove(e)
            adj[e[0]].discard(e[1])
            adj[e[1]].discard(e[0])
        batches.append(sorted(batch))
    return batches


def _resolve_entity_by_name(root, name: str):
    """Find an occurrence or body matching `name` (supports fullPathName like 'MJ5208:1+Rotor:1', exact name, or base name without ':1')."""
    if not name:
        return None
    all_occs = root.allOccurrences
    # 1. Exact fullPathName match (e.g. 'MJ5208:1+Rotor:1')
    if "+" in name:
        for oi in range(all_occs.count):
            occ = all_occs.item(oi)
            if occ.fullPathName == name:
                return occ
    # 2. Top-level occurrence match
    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        if occ.name == name or occ.component.name == name or occ.name.split(":")[0] == name:
            return occ
    # 3. Nested occurrence match
    for oi in range(all_occs.count):
        occ = all_occs.item(oi)
        if occ.fullPathName == name or occ.name == name or occ.component.name == name or occ.name.split(":")[0] == name:
            return occ
    # 4. Root body match
    for bi in range(root.bRepBodies.count):
        b = root.bRepBodies.item(bi)
        if b.name == name:
            return b
    return None


def _build_occ_index(root) -> Dict[str, Any]:
    """Build a 1-pass name-to-entity index for O(1) lookup in `_evaluate_brief_clearances()`."""
    idx: Dict[str, Any] = {}

    def _reg(key: Optional[str], ent: Any):
        if key:
            idx.setdefault(key, ent)
            idx.setdefault(key.lower(), ent)

    root_occs = getattr(root, "occurrences", None)
    if root_occs is not None:
        for oi in range(root_occs.count):
            occ = root_occs.item(oi)
            _reg(getattr(occ, "fullPathName", None), occ)
            oname = getattr(occ, "name", "") or ""
            _reg(oname, occ)
            comp = getattr(occ, "component", None)
            if comp is not None:
                _reg(getattr(comp, "name", None), occ)
            if ":" in oname:
                _reg(oname.split(":")[0], occ)

    all_occs = getattr(root, "allOccurrences", None)
    if all_occs is not None:
        for oi in range(all_occs.count):
            occ = all_occs.item(oi)
            _reg(getattr(occ, "fullPathName", None), occ)
            oname = getattr(occ, "name", "") or ""
            _reg(oname, occ)
            comp = getattr(occ, "component", None)
            if comp is not None:
                _reg(getattr(comp, "name", None), occ)
            if ":" in oname:
                _reg(oname.split(":")[0], occ)

    root_bodies = getattr(root, "bRepBodies", None)
    if root_bodies is not None:
        for bi in range(root_bodies.count):
            b = root_bodies.item(bi)
            _reg(getattr(b, "name", None), b)
    return idx


def _evaluate_brief_clearances(
    root,
    brief: Optional[dict],
    *,
    occ_index: Optional[Dict[str, Any]] = None,
    resolved_pairs: Optional[Dict[Tuple[str, str], Tuple[Any, Any]]] = None,
) -> tuple:
    """Measure every clearance declared in `brief['clearances']` via Fusion's MeasureManager."""
    if not brief or not brief.get("clearances") or adsk is None:
        return [], []
    mm_mgr = adsk.core.Application.get().measureManager
    idx: Optional[Dict[str, Any]] = occ_index
    checks = []
    violations = []
    for spec in brief.get("clearances", []):
        if not isinstance(spec, dict):
            continue
        a_name = spec.get("a", "")
        b_name = spec.get("b", "")
        min_mm = spec.get("min_mm")
        max_mm = spec.get("max_mm")
        reason = spec.get("reason", "")
        pair_key = (a_name, b_name)
        if resolved_pairs is not None and pair_key in resolved_pairs:
            ea, eb = resolved_pairs[pair_key]
        else:
            if idx is None:
                idx = _build_occ_index(root)
            ea = (idx.get(a_name) or idx.get(a_name.lower())) if a_name else None
            eb = (idx.get(b_name) or idx.get(b_name.lower())) if b_name else None
            if isinstance(resolved_pairs, dict) and ea is not None and eb is not None:
                resolved_pairs[pair_key] = (ea, eb)
        if ea is None or eb is None:
            entry = {
                "a": a_name, "b": b_name, "min_mm": min_mm, "max_mm": max_mm,
                "measured_mm": None, "status": "UNRESOLVED", "reason": reason,
            }
            checks.append(entry)
            violations.append(entry)
            continue
        try:
            d_mm = round(mm_mgr.measureMinimumDistance(ea, eb).value * 10.0, 4)
        except Exception as exc:
            entry = {
                "a": a_name, "b": b_name, "min_mm": min_mm, "max_mm": max_mm,
                "measured_mm": None, "status": f"ERROR: {exc}", "reason": reason,
            }
            checks.append(entry)
            violations.append(entry)
            continue
        ok = True
        if min_mm is not None and d_mm < float(min_mm) - 1e-4:
            ok = False
        if max_mm is not None and d_mm > float(max_mm) + 1e-4:
            ok = False
        entry = {
            "a": a_name, "b": b_name, "measured_mm": d_mm,
            "min_mm": min_mm, "max_mm": max_mm,
            "status": "PASS" if ok else "FAIL", "reason": reason,
        }
        checks.append(entry)
        if not ok:
            violations.append(entry)
    return checks, violations


# Standard ISO metric tap-drill and clearance hole ranges (mm) for deterministic fastener-bore checks
ISO_METRIC_BORE_SPECS: Dict[str, Dict[str, Tuple[float, float]]] = {
    "M2":   {"tap_drill": (1.50, 1.72), "clearance": (2.10, 2.55)},
    "M2.5": {"tap_drill": (1.95, 2.18), "clearance": (2.60, 3.05)},
    "M3":   {"tap_drill": (2.40, 2.65), "clearance": (3.10, 3.80)},
    "M4":   {"tap_drill": (3.20, 3.45), "clearance": (4.15, 4.80)},
    "M5":   {"tap_drill": (4.10, 4.35), "clearance": (5.15, 5.90)},
    "M6":   {"tap_drill": (4.90, 5.15), "clearance": (6.20, 7.00)},
}

_METRIC_SIZE_RE = re.compile(r"(?<![A-Za-z0-9])M(2\.5|2|3|4|5|6)(?![0-9\.])", re.IGNORECASE)


def classify_fdm_face_overhang(
    normal: Sequence[float],
    up: Sequence[float],
    z_face_mm: float,
    z_min_mm: float,
    area_mm2: float,
    spans_mm: Tuple[float, float],
    *,
    max_overhang_deg: float = 45.0,
    is_sacrificial_cb: bool = False,
    waived_1to1: bool = False,
    is_cylindrical_bore: bool = False,
    bore_dia_mm: float = 0.0,
) -> Optional[dict]:
    """Classify a single face for FDM elevated air-bridged cavities or steep overhangs in the print-Z frame."""
    nx, ny, nz = float(normal[0]), float(normal[1]), float(normal[2])
    ux, uy, uz = float(up[0]), float(up[1]), float(up[2])
    nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
    ulen = math.sqrt(ux * ux + uy * uy + uz * uz)
    if nlen < 1e-9 or ulen < 1e-9:
        return None
    dot = (nx * ux + ny * uy + nz * uz) / (nlen * ulen)
    if dot >= 0.0:
        return None  # upward or vertical face

    height_above_bed = float(z_face_mm) - float(z_min_mm)
    if height_above_bed <= 0.30:
        return None  # resting on print bed

    min_span = min(float(spans_mm[0]), float(spans_mm[1]))
    max_span = max(float(spans_mm[0]), float(spans_mm[1]))

    # Exempt small horizontal cylindrical bores (<= 4.0 mm, per standards.md) BEFORE Branch 1 so a top-crown
    # pointOnFace sample (dot < -0.95) does not falsely trigger `fdm_air_bridged_cavity`.
    if is_cylindrical_bore and 0.0 < float(bore_dia_mm) <= 4.0:
        return None

    # 1. Elevated down-facing horizontal ceiling / step-down cavity
    if dot < -0.95:
        if float(area_mm2) < 4.0:
            return None
        if is_sacrificial_cb or min_span <= 0.35:
            return None
        hard_fail = (float(area_mm2) >= 15.0 and min_span >= 3.0 and not waived_1to1)
        return {
            "kind": "fdm_air_bridged_cavity",
            "severity": "FAIL" if hard_fail else "ADVISORY",
            "z_mm": round(float(z_face_mm), 2),
            "height_above_bed_mm": round(height_above_bed, 2),
            "area_mm2": round(float(area_mm2), 2),
            "min_span_mm": round(min_span, 2),
            "max_span_mm": round(max_span, 2),
            "waived_1to1": bool(waived_1to1),
            "msg": (
                f"Elevated down-facing horizontal cavity/ceiling ({area_mm2:.1f} mm², "
                f"span {min_span:.1f}×{max_span:.1f} mm at +{height_above_bed:.1f} mm above bed)."
            ),
        }

    # 2. Steep non-horizontal overhang (> max_overhang_deg from vertical; dot < -sin(max_overhang_deg))
    overhang_deg = math.degrees(math.asin(min(1.0, abs(dot))))
    if overhang_deg <= float(max_overhang_deg) + 1.5:
        return None
    if float(area_mm2) < 5.0:
        return None
    hard_fail = (float(area_mm2) >= 25.0 and overhang_deg > float(max_overhang_deg) + 10.0 and not waived_1to1)
    return {
        "kind": "fdm_steep_overhang",
        "severity": "FAIL" if hard_fail else "ADVISORY",
        "overhang_deg": round(overhang_deg, 1),
        "height_above_bed_mm": round(height_above_bed, 2),
        "area_mm2": round(float(area_mm2), 2),
        "waived_1to1": bool(waived_1to1),
        "msg": f"Steep FDM overhang {overhang_deg:.1f}° from vertical ({area_mm2:.1f} mm², limit {max_overhang_deg:.0f}°).",
    }


def build_coaxial_alignment_matrix(
    cylinders: Sequence[dict],
    *,
    cots_cylinders: Optional[Sequence[dict]] = None,
    aligned_tol_mm: float = 0.05,
    max_search_mm: float = 2.5,
    max_axial_gap_mm: float = 30.0,
    focus_parts: Optional[Sequence[str]] = None,
) -> dict:
    """Check cross-part parallel cylindrical bores and COTS fasteners for coaxial alignment (`<= aligned_tol_mm`)."""
    all_cyls = [dict(c, is_cots=bool(c.get("is_cots", False))) for c in cylinders]
    for cc in (cots_cylinders or []):
        all_cyls.append(dict(cc, is_cots=True))

    # Precompute unit axes and sorted axial spans once per cylinder
    prepared = []
    for c in all_cyls:
        ax = c["axis"]
        alen = math.sqrt(ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2)
        if alen < 1e-9:
            continue
        u = (ax[0] / alen, ax[1] / alen, ax[2] / alen)
        s0, s1 = c.get("axial_span_mm", (0.0, 0.0))
        if s0 > s1:
            s0, s1 = s1, s0
        prepared.append((c, u, c["origin_mm"], s0, s1, float(c.get("dia_mm", 0.0))))

    aligned = []
    misaligned = []

    def _eval_pair(item_i, item_j):
        ci, ui, oi, si0, si1, di = item_i
        cj, uj, oj, sj0, sj1, dj = item_j
        if ci.get("part") == cj.get("part"):
            return
        if ci["is_cots"] and cj["is_cots"]:
            return
        dot = ui[0] * uj[0] + ui[1] * uj[1] + ui[2] * uj[2]
        if abs(dot) < 0.998:
            return
        dx, dy, dz = oj[0] - oi[0], oj[1] - oi[1], oj[2] - oi[2]
        proj = dx * ui[0] + dy * ui[1] + dz * ui[2]
        px, py, pz = dx - proj * ui[0], dy - proj * ui[1], dz - proj * ui[2]
        d_perp = math.sqrt(px * px + py * py + pz * pz)
        if d_perp > max_search_mm:
            return
        if dot < 0.0:
            sj0, sj1 = -sj1, -sj0
        if si0 == 0.0 and si1 == 0.0 and sj0 == 0.0 and sj1 == 0.0:
            axial_gap = abs(proj)
        else:
            j_lo = proj + min(sj0, sj1)
            j_hi = proj + max(sj0, sj1)
            axial_gap = max(0.0, max(si0 - j_hi, j_lo - si1))
        if axial_gap > max_axial_gap_mm:
            return
        if di > 0.0 and dj > 0.0 and max(di, dj) / min(di, dj) > 2.6:
            return
        rec = {
            "part_a": ci.get("part"),
            "part_b": cj.get("part"),
            "dia_a_mm": round(di, 3),
            "dia_b_mm": round(dj, 3),
            "radial_err_mm": round(d_perp, 4),
            "axial_gap_mm": round(axial_gap, 3),
            "delta_xyz_mm": [round(px, 4), round(py, 4), round(pz, 4)],
            "origin_a_mm": [round(float(v), 3) for v in oi],
        }
        if d_perp <= aligned_tol_mm:
            aligned.append(rec)
        else:
            misaligned.append(rec)

    if focus_parts is not None:
        focus_set = set()
        for p in focus_parts:
            s = str(p or "").strip()
            if s:
                focus_set.add(s)
                focus_set.add(s.split(":")[0])
        focus_items = []
        other_items = []
        for item in prepared:
            pname = str(item[0].get("part") or "")
            if (pname in focus_set) or (pname.split(":")[0] in focus_set):
                focus_items.append(item)
            else:
                other_items.append(item)
        nf = len(focus_items)
        for a in range(nf):
            for b in range(a + 1, nf):
                _eval_pair(focus_items[a], focus_items[b])
            for other in other_items:
                _eval_pair(focus_items[a], other)
    else:
        n = len(prepared)
        for i in range(n):
            for j in range(i + 1, n):
                _eval_pair(prepared[i], prepared[j])

    return {
        "aligned_count": len(aligned),
        "misaligned_count": len(misaligned),
        "misaligned_pairs": misaligned,
        "aligned_sample": aligned[:12],
    }


def classify_fastener_bore_fit(
    fastener_name: str,
    bore_dia_mm: float,
    has_thread_feature: bool,
    *,
    overlap_frac: float = 0.0,
    coaxial_err_mm: float = 0.0,
) -> dict:
    """Classify an ISO metric fastener-to-bore fit as verified thread/clearance/hardware fit, missing thread, or suspicious."""
    m = _METRIC_SIZE_RE.search(str(fastener_name or ""))
    size_key = f"M{m.group(1)}" if m else None
    spec = ISO_METRIC_BORE_SPECS.get(size_key) if size_key else None
    dia = float(bore_dia_mm)

    if spec is not None:
        t_lo, t_hi = spec["tap_drill"]
        c_lo, c_hi = spec["clearance"]
        if t_lo <= dia <= t_hi:
            if not has_thread_feature:
                return {
                    "status": "MISSING_THREAD_FEATURE",
                    "severity": "FAIL",
                    "metric_size": size_key,
                    "bore_dia_mm": round(dia, 3),
                    "msg": f"{size_key} fastener '{fastener_name}' coaxial with Ø{dia:.2f} mm ISO tap-drill bore missing ThreadFeature/TappedHole.",
                }
            return {
                "status": "VERIFIED_HARDWARE_FIT",
                "severity": "PASS",
                "metric_size": size_key,
                "bore_dia_mm": round(dia, 3),
                "msg": f"Verified {size_key} tapped thread engagement.",
            }
        if c_lo <= dia <= c_hi and overlap_frac <= 0.05:
            return {
                "status": "VERIFIED_CLEARANCE_HOLE",
                "severity": "PASS",
                "metric_size": size_key,
                "bore_dia_mm": round(dia, 3),
                "msg": f"Verified {size_key} clearance bore (Ø{dia:.2f} mm).",
            }
        # Known metric screw with out-of-band bore diameter (neither tap drill nor clearance):
        # allow heat-set insert / minor press fit ONLY within plausible band (tap_drill_hi .. clearance_hi + 2.5 mm)
        if t_hi < dia <= c_hi + 2.5 and coaxial_err_mm <= 0.08 and overlap_frac <= 0.18:
            return {
                "status": "VERIFIED_HARDWARE_FIT",
                "severity": "PASS",
                "metric_size": size_key,
                "bore_dia_mm": round(dia, 3),
                "msg": f"Verified {size_key} coaxial hardware/insert fit (Ø{dia:.2f} mm, overlap_frac={overlap_frac:.3f}).",
            }
        return {
            "status": "SUSPICIOUS_FIT",
            "severity": "WARN",
            "metric_size": size_key,
            "bore_dia_mm": round(dia, 3),
            "msg": f"Out-of-band bore Ø{dia:.2f} mm for {size_key} fastener '{fastener_name}' (tap={t_lo:.2f}..{t_hi:.2f}, clr={c_lo:.2f}..{c_hi:.2f}).",
        }

    if coaxial_err_mm <= 0.08 and overlap_frac <= 0.18:
        return {
            "status": "VERIFIED_HARDWARE_FIT",
            "severity": "PASS",
            "metric_size": size_key,
            "bore_dia_mm": round(dia, 3),
            "msg": f"Verified coaxial hardware fit (overlap_frac={overlap_frac:.3f}).",
        }

    return {
        "status": "SUSPICIOUS_FIT",
        "severity": "WARN",
        "metric_size": size_key,
        "bore_dia_mm": round(dia, 3),
        "msg": f"Unverified fastener/bore fit for '{fastener_name}' (Ø{dia:.2f} mm, overlap_frac={overlap_frac:.3f}).",
    }


def _collect_scoped_solids_for_focus(root, focus_set: set, pad_cm: float = 0.005) -> list:
    """Collect focus solids first, then AABB-prune disjoint non-focus occurrences without eager volume reads."""
    focus_records: list = []
    other_records: list = []

    def _matches_name(top_name: str, comp_name: str) -> bool:
        return (
            (top_name in focus_set)
            or (top_name.split(":")[0] in focus_set)
            or (comp_name in focus_set)
        )

    def _make_rec(b, top_name, comp_path, occ_name, is_custom_comp, bb, eager_vol: bool):
        vol_mm3 = round(b.volume * 1000.0, 3) if (is_custom_comp and eager_vol) else None
        is_hw = _is_hardware_leaf(comp_path, b.name, top_name)
        comp_leaf = str(comp_path).rsplit("/", 1)[-1].split("+")[-1].split(":")[0]
        return {
            "body": b,
            "top": top_name,
            "group_key": top_name,
            "comp": comp_leaf,
            "occ_name": occ_name,
            "path": f"{comp_path}/{b.name}",
            "bbox": bb,
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
            "is_custom": is_custom_comp,
        }

    def _is_excluded_helper_body(b, comp_path: str) -> bool:
        bname = getattr(b, "name", "") or ""
        bmat = _body_material_name(b)
        return _is_keepout_entity(bname, comp_path) or _is_ref_or_placeholder(bname, comp_path, bmat)

    def _walk_collect(occ, top_name, dest: list, parent_is_cots: bool, prune_bb, eager_vol: bool):
        if not occ.isLightBulbOn or not occ.isVisible:
            return
        if prune_bb is not None:
            occ_bb_raw = getattr(occ, "boundingBox", None)
            if occ_bb_raw is not None:
                try:
                    if not _bboxes_overlap(_bbox_tuple(occ_bb_raw), prune_bb, pad_cm=pad_cm):
                        return
                except Exception:
                    pass
        is_cots = parent_is_cots or bool(occ.isReferencedComponent) or _has_comp_tag(occ.component, "local_cots_fallback")
        is_custom = not is_cots
        cname = getattr(occ, "fullPathName", None) or occ.component.name
        bodies = occ.bRepBodies
        for bi in range(bodies.count):
            b = bodies.item(bi)
            if not b.isSolid or not b.isVisible:
                continue
            if _is_excluded_helper_body(b, cname):
                continue
            bb = _bbox_tuple(b.boundingBox)
            if prune_bb is not None and not _bboxes_overlap(bb, prune_bb, pad_cm=pad_cm):
                continue
            dest.append(_make_rec(b, top_name, cname, occ.name, is_custom, bb, eager_vol=eager_vol))
        is_org_container = (not is_cots) and _is_org_container_occ(occ)
        children = occ.childOccurrences
        for ci in range(children.count):
            ch = children.item(ci)
            if is_org_container:
                ch_top = getattr(ch, "fullPathName", None) or f"{top_name}+{ch.name}"
            else:
                ch_top = top_name
            _walk_collect(ch, ch_top, dest, is_cots, prune_bb, eager_vol)

    # Phase 1: Collect focus bodies FIRST
    matched_focus_container = False
    root_is_focus = _matches_name("Root", getattr(root, "name", "") or "")
    if root_is_focus:
        matched_focus_container = True
        root_bodies = root.bRepBodies
        for bi in range(root_bodies.count):
            b = root_bodies.item(bi)
            if b.isSolid and b.isVisible and not _is_excluded_helper_body(b, root.name):
                focus_records.append(_make_rec(b, "Root", root.name, "Root", True, _bbox_tuple(b.boundingBox), eager_vol=True))

    non_focus_top_occs = []
    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        if not occ.isLightBulbOn or not occ.isVisible:
            continue
        if _matches_name(occ.name, occ.component.name):
            matched_focus_container = True
            _walk_collect(occ, occ.name, focus_records, False, prune_bb=None, eager_vol=True)
        else:
            non_focus_top_occs.append(occ)

    if not matched_focus_container:
        # `focus_set` may refer to a nested child component — fall back to full walk
        sliver_dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
        return _collect_all_solids(root, sliver_dummy, compute_volume=False)

    if not focus_records:
        return []

    # Union AABB of all focus bodies
    focus_bbox = (
        min(r["bbox"][0] for r in focus_records),
        min(r["bbox"][1] for r in focus_records),
        min(r["bbox"][2] for r in focus_records),
        max(r["bbox"][3] for r in focus_records),
        max(r["bbox"][4] for r in focus_records),
        max(r["bbox"][5] for r in focus_records),
    )

    # Phase 2: Collect non-focus bodies overlapping `focus_bbox` (prune by occ.boundingBox, skip eager b.volume)
    if not root_is_focus:
        root_bodies = root.bRepBodies
        for bi in range(root_bodies.count):
            b = root_bodies.item(bi)
            if not b.isSolid or not b.isVisible:
                continue
            if _is_excluded_helper_body(b, root.name):
                continue
            bb = _bbox_tuple(b.boundingBox)
            if _bboxes_overlap(bb, focus_bbox, pad_cm=pad_cm):
                other_records.append(_make_rec(b, "Root", root.name, "Root", True, bb, eager_vol=False))

    for occ in non_focus_top_occs:
        _walk_collect(occ, occ.name, other_records, False, prune_bb=focus_bbox, eager_vol=False)

    return focus_records + other_records


def _normalize_strict_1to1_waivers(waivers: Any) -> List[dict]:
    """Normalize `strict_1to1_interference_waivers` (list or dict) into a list of canonical pair-waiver dicts."""
    if not waivers:
        return []
    out: List[dict] = []
    if isinstance(waivers, dict):
        if isinstance(waivers.get("pairs"), list):
            return _normalize_strict_1to1_waivers(waivers["pairs"])
        if isinstance(waivers.get("waivers"), list):
            return _normalize_strict_1to1_waivers(waivers["waivers"])
        for k, v in waivers.items():
            s1, s2 = "", ""
            if isinstance(k, (tuple, list)) and len(k) == 2:
                s1, s2 = str(k[0]).strip(), str(k[1]).strip()
            elif isinstance(k, str):
                for sep in ("<->", "|", "::"):
                    if sep in k:
                        p = k.split(sep, 1)
                        s1, s2 = p[0].strip(), p[1].strip()
                        break
            if isinstance(v, dict):
                item = dict(v)
                if s1 and not (item.get("body1") or item.get("top1") or item.get("part1") or item.get("a")):
                    item["body1"] = s1
                if s2 and not (item.get("body2") or item.get("top2") or item.get("part2") or item.get("b")):
                    item["body2"] = s2
                out.append(item)
            elif s1 and s2 and isinstance(v, (int, float)):
                out.append({"body1": s1, "body2": s2, "dirty_volume_mm3": float(v), "reason": "Strict 1:1 Dirty baseline"})
        return out
    if isinstance(waivers, (list, tuple, set)):
        for w in waivers:
            if isinstance(w, dict):
                out.append(w)
    return out


def _match_strict_1to1_interference_waiver(entry: dict, waivers: Any) -> Optional[dict]:
    """Match an interference pair against approved Dirty baseline waivers (strictly `clean <= dirty * 1.10 + 0.02`).

    Returns waiver metadata dict on match, or None for brand-new / grown / unapproved pairs.
    """
    norm = _normalize_strict_1to1_waivers(waivers)
    if not norm:
        return None
    b1 = str(entry.get("body1") or "")
    b2 = str(entry.get("body2") or "")
    t1 = str(entry.get("top1") or "")
    t2 = str(entry.get("top2") or "")
    vol = float(entry.get("volume_mm3") or 0.0)
    t1_toks = _entity_path_tokens(b1, t1)
    t2_toks = _entity_path_tokens(b2, t2)

    for w in norm:
        s1 = str(w.get("body1") or w.get("top1") or w.get("part1") or w.get("a") or "").strip()
        s2 = str(w.get("body2") or w.get("top2") or w.get("part2") or w.get("b") or "").strip()
        if not s1 or not s2:
            continue
        dirty_raw = w.get("dirty_volume_mm3")
        if dirty_raw is None:
            continue
        try:
            dirty_v = float(dirty_raw)
        except Exception:
            continue
        if dirty_v < 0.0:
            continue
        pair_ok = (
            (_selector_matches_tokens(s1, t1_toks) and _selector_matches_tokens(s2, t2_toks))
            or (_selector_matches_tokens(s1, t2_toks) and _selector_matches_tokens(s2, t1_toks))
        )
        if not pair_ok:
            continue
        max_allowed = dirty_v * 1.10 + 0.02
        if vol > max_allowed + 1e-9:
            continue
        reason = str(w.get("reason") or "Approved Dirty 1:1 baseline interference").strip()
        return {
            "reason": reason,
            "dirty_volume_mm3": round(dirty_v, 4),
            "max_allowed_mm3": round(max_allowed, 4),
        }
    return None


def _read_design_brief(design) -> Optional[dict]:
    """Read persisted DesignBrief JSON from `senior_cad/design_brief` or `fusion_cad_design/design_brief_v1`."""
    attrs = getattr(design, "attributes", None)
    if attrs is None:
        return None
    attr = attrs.itemByName(ATTR_GROUP, ATTR_BRIEF) or attrs.itemByName("fusion_cad_design", "design_brief_v1")
    if attr and getattr(attr, "value", None):
        try:
            data = json.loads(attr.value)
            return data if isinstance(data, dict) else None
        except Exception:
            return None
    return None


def check_interferences(
    design,
    *,
    focus_tops: Optional[Sequence[str]] = None,
    interference_scope: str = "full",
    body_records: Optional[list] = None,
    strict_1to1_interference_waivers: Optional[Any] = None,
    waived_cots_collisions: Optional[Sequence[dict]] = None,
    baseline_occurrences: Optional[set] = None,
    errors_out: Optional[List[dict]] = None,
) -> dict:
    """Run zero-intra-group B-Rep interference checks (full assembly or scoped to `focus_tops`)."""
    root = design.rootComponent
    focus_set = set(focus_tops) if focus_tops is not None else None
    if baseline_occurrences is None:
        _, base_occs = _parse_baseline_scope(_read_design_brief(design))
    else:
        base_occs = {str(x).strip() for x in baseline_occurrences if str(x).strip()}

    if body_records is None:
        if focus_set is not None:
            body_records = _collect_scoped_solids_for_focus(root, focus_set, pad_cm=0.005) if focus_set else []
        else:
            sliver_dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            body_records = _collect_all_solids(root, sliver_dummy)

    telemetry = {"skipped_disjoint_aabb": 0, "skipped_baseline_pairs": 0}

    if focus_set is not None:
        # Filter to pairs touching `focus_set` via focus_idxs x (focus_idxs U other_idxs)
        def _in_focus(rec: dict) -> bool:
            top = str(rec.get("top") or "")
            gk = _rec_group_key(rec)
            root_top = gk.split("+", 1)[0]
            comp = str(rec.get("comp") or top.split("+")[-1].split(":")[0])
            return (
                (top in focus_set)
                or (top.split(":")[0] in focus_set)
                or (gk in focus_set)
                or (root_top in focus_set)
                or (root_top.split(":")[0] in focus_set)
                or (comp in focus_set)
            )

        focus_idxs = []
        other_idxs = []
        for idx, rec in enumerate(body_records):
            if _in_focus(rec):
                focus_idxs.append(idx)
            else:
                other_idxs.append(idx)

        edges = []
        nf = len(focus_idxs)
        for a in range(nf):
            i = focus_idxs[a]
            ri = body_records[i]
            ti = _rec_group_key(ri)
            bi = ri["bbox"]
            i_base = bool(base_occs) and _rec_is_baseline(ri, base_occs)
            for b in range(a + 1, nf):
                j = focus_idxs[b]
                rj = body_records[j]
                if ti == _rec_group_key(rj):
                    continue
                if i_base and _rec_is_baseline(rj, base_occs):
                    telemetry["skipped_baseline_pairs"] += 1
                    continue
                if _bboxes_overlap(bi, rj["bbox"], pad_cm=0.005):
                    edges.append((i, j) if i < j else (j, i))
                else:
                    telemetry["skipped_disjoint_aabb"] += 1
            for j in other_idxs:
                rj = body_records[j]
                if ti == _rec_group_key(rj):
                    continue
                if i_base and _rec_is_baseline(rj, base_occs):
                    telemetry["skipped_baseline_pairs"] += 1
                    continue
                if _bboxes_overlap(bi, rj["bbox"], pad_cm=0.005):
                    edges.append((i, j) if i < j else (j, i))
                else:
                    telemetry["skipped_disjoint_aabb"] += 1
        edges = _hollow_cavity_prune(body_records, edges)
        batches = _pack_zero_intra_top_batches(body_records, edges)
    else:
        cand_pairs = _find_cross_top_pairs(
            body_records,
            custom_only=(interference_scope == "custom_vs_all"),
            baseline_occurrences=base_occs,
            telemetry_out=telemetry,
        )
        cand_pairs = _hollow_cavity_prune(body_records, cand_pairs)
        batches = _pack_zero_intra_top_batches(body_records, cand_pairs)

    global_idx = _build_interference_index(body_records)

    buckets: Dict[str, list] = {
        "interferences": [],
        "fastener_crash_interferences": [],
        "intended_fit_candidates": [],
        "internal_subassembly_overlaps": [],
        "waived_cots_collisions": [],
        "waived_strict_1to1_interferences": [],
    }
    checked_indices = {idx for batch in batches for idx in batch}
    seen_pairs = set()
    local_errors: List[dict] = []

    def _rec_err(msg: str) -> None:
        err_rec = {"check": "interference_analysis", "error": msg}
        local_errors.append(err_rec)
        if errors_out is not None:
            errors_out.append(err_rec)

    executed_batches = 0
    for batch in batches:
        if len(batch) < 2:
            continue
        batch_recs = [body_records[idx] for idx in batch]
        if base_occs and all(_rec_is_baseline(r, base_occs) for r in batch_recs):
            continue
        executed_batches += 1
        batch_idx = _build_interference_index(batch_recs)
        check_col = adsk.core.ObjectCollection.create()
        for rec in batch_recs:
            check_col.add(rec["body"])
        inter_in = design.createInterferenceInput(check_col)
        inter_in.areCoincidentFacesIncluded = False
        results = design.analyzeInterference(inter_in)
        if results is None:
            continue
        for ri in range(results.count):
            r = results.item(ri)
            inter_body = getattr(r, "interferenceBody", None)
            vol_mm3 = _safe_body_volume_mm3(inter_body, digits=3, on_error=None)
            vol_unreadable = vol_mm3 is None
            if not vol_unreadable and vol_mm3 <= 0.01:
                continue
            inter_bb = _body_bbox_tuple_safe(inter_body)
            m1 = _resolve_interference_entity(r.entityOne, batch_idx, global_idx, inter_bb=inter_bb)
            m2 = _resolve_interference_entity(
                r.entityTwo,
                batch_idx,
                global_idx,
                inter_bb=inter_bb,
                exclude_path=(m1["path"] if m1 is not None else None),
            )
            if m1 is None or m2 is None:
                e1_name = getattr(r.entityOne, "name", None) if r.entityOne is not None else None
                e2_name = getattr(r.entityTwo, "name", None) if r.entityTwo is not None else None
                _rec_err(
                    f"Unresolved interference entity (entityOne={'ok' if m1 else repr(e1_name)}, "
                    f"entityTwo={'ok' if m2 else repr(e2_name)}, "
                    f"volume_mm3={'unknown' if vol_unreadable else vol_mm3})"
                )
                p1 = m1["path"] if m1 is not None else f"<unresolved:{e1_name or 'entityOne'}>"
                p2 = m2["path"] if m2 is not None else f"<unresolved:{e2_name or 'entityTwo'}>"
                pkey = (p1, p2) if p1 <= p2 else (p2, p1)
                if pkey not in seen_pairs:
                    seen_pairs.add(pkey)
                    entry = {
                        "body1": p1,
                        "body2": p2,
                        "volume_mm3": None if vol_unreadable else vol_mm3,
                        "unresolved_entity": True,
                    }
                    if vol_unreadable:
                        entry["volume_unreadable"] = True
                    if inter_bb is not None:
                        entry["overlap_bbox_mm"] = [round(float(v) * 10.0, 3) for v in inter_bb]
                    buckets["interferences"].append(entry)
                continue
            p1, p2 = m1["path"], m2["path"]
            pkey = (p1, p2) if p1 <= p2 else (p2, p1)
            if pkey in seen_pairs:
                continue
            seen_pairs.add(pkey)
            if vol_unreadable:
                _rec_err(f"Unreadable interference volume for {p1} vs {p2}")
                entry = {
                    "body1": p1,
                    "body2": p2,
                    "top1": _rec_group_key(m1),
                    "top2": _rec_group_key(m2),
                    "volume_mm3": None,
                    "volume_unreadable": True,
                }
                if inter_bb is not None:
                    entry["overlap_bbox_mm"] = [round(float(v) * 10.0, 3) for v in inter_bb]
                buckets["interferences"].append(entry)
                continue
            bucket, entry = classify_interference_pair(m1, m2, vol_mm3)
            if inter_bb is not None:
                entry["overlap_bbox_mm"] = [round(float(v) * 10.0, 3) for v in inter_bb]
            if bucket in ("interferences", "fastener_crash_interferences"):
                involves_custom = bool(m1.get("is_custom", True) or m2.get("is_custom", True))
                waiver_reason = _match_cots_collision_waiver(entry, involves_custom, waived_cots_collisions)
                if waiver_reason is not None:
                    waived_entry = dict(entry)
                    waived_entry["bucket"] = bucket
                    waived_entry["waiver_reason"] = waiver_reason
                    buckets["waived_cots_collisions"].append(waived_entry)
                    continue
                if strict_1to1_interference_waivers:
                    w_match = _match_strict_1to1_interference_waiver(entry, strict_1to1_interference_waivers)
                    if w_match is not None:
                        waived_entry = dict(entry)
                        waived_entry["bucket"] = bucket
                        waived_entry["waiver_reason"] = w_match["reason"]
                        waived_entry["dirty_volume_mm3"] = w_match["dirty_volume_mm3"]
                        waived_entry["max_allowed_mm3"] = w_match["max_allowed_mm3"]
                        buckets["waived_strict_1to1_interferences"].append(waived_entry)
                        continue
            buckets[bucket].append(entry)

    return {
        "batches": executed_batches,
        "checked_bodies": len(checked_indices) if focus_set is None else len(body_records),
        "skipped_disjoint_aabb": telemetry["skipped_disjoint_aabb"],
        "skipped_baseline_pairs": telemetry["skipped_baseline_pairs"],
        "check_errors": local_errors,
        **buckets,
    }


def _parse_strict_1to1_overrides(brief: Optional[dict]) -> set:
    """Parse `brief['strict_1to1_overrides']` (list of str/dict or dict) into lowercase part-name tokens."""
    strict_overrides = set()
    if not isinstance(brief, dict):
        return strict_overrides
    raw_overrides = brief.get("strict_1to1_overrides")
    if isinstance(raw_overrides, dict):
        for k in raw_overrides.keys():
            sk = str(k or "").strip().lower()
            if sk:
                strict_overrides.add(sk)
    elif isinstance(raw_overrides, (list, tuple, set)):
        for ov in raw_overrides:
            if isinstance(ov, str):
                s = ov.strip().lower()
                if s:
                    strict_overrides.add(s)
                    if ":" in s:
                        strict_overrides.add(s.split(":", 1)[0].strip())
            elif isinstance(ov, dict):
                s = str(ov.get("part") or ov.get("name") or "").strip().lower()
                if s:
                    strict_overrides.add(s)
    return strict_overrides


def _static_dfm_scan(
    root,
    brief: Optional[dict],
    *,
    focus_part_names: Optional[Sequence[str]] = None,
    body_records: Optional[list] = None,
) -> list:
    """Run deterministic FDM overhang/cavity/bottom-fillet and CNC tight-internal-corner B-Rep DFM checks from `brief['parts']`."""
    if not brief or not brief.get("parts") or adsk is None:
        return []
    st_ns = getattr(getattr(adsk, "core", None), "SurfaceTypes", None)
    if st_ns is None:
        return []
    parts = brief.get("parts", {})
    strict_overrides = _parse_strict_1to1_overrides(brief)
    focus_set = set(focus_part_names) if focus_part_names else None
    findings = []
    plane_type = st_ns.PlaneSurfaceType
    cyl_type = st_ns.CylinderSurfaceType
    torus_type = st_ns.TorusSurfaceType

    def _scan_body(body, part_name: str, spec: dict):
        proc = spec.get("process")
        ax_raw = spec.get("primary_axis")
        if not ax_raw or proc not in ("fdm", "cnc"):
            return
        up = adsk.core.Vector3D.create(float(ax_raw[0]), float(ax_raw[1]), float(ax_raw[2]))
        if up.length < 1e-9:
            return
        up.normalize()
        up_t = (up.x, up.y, up.z)
        waived_1to1 = (part_name.lower() in strict_overrides) or bool(spec.get("waive_fdm_overhangs", False))
        # Build orthonormal frame (u1, u2, up) for face span projections
        ref = (1.0, 0.0, 0.0) if abs(up.x) < 0.9 else (0.0, 1.0, 0.0)
        u1 = adsk.core.Vector3D.create(
            up.y * ref[2] - up.z * ref[1],
            up.z * ref[0] - up.x * ref[2],
            up.x * ref[1] - up.y * ref[0],
        )
        u1.normalize()
        u2 = up.crossProduct(u1)
        u2.normalize()

        # Part-frame z_min along print_z
        bb = body.boundingBox
        corners = [
            (x, y, z)
            for x in (bb.minPoint.x * 10.0, bb.maxPoint.x * 10.0)
            for y in (bb.minPoint.y * 10.0, bb.maxPoint.y * 10.0)
            for z in (bb.minPoint.z * 10.0, bb.maxPoint.z * 10.0)
        ]
        z_min_mm = min(c[0] * up.x + c[1] * up.y + c[2] * up.z for c in corners)

        faces = body.faces
        if proc == "fdm":
            # SINGLE `body.faces` pass: collect upward planar faces + evaluate downward faces simultaneously,
            # deferring only small down-facing planar sacrificial-CB candidates until `up_planar_faces` is complete!
            up_planar_faces = []
            deferred_cb_candidates = []
            bottom_fillet_hits = 0
            for fi in range(faces.count):
                f = faces.item(fi)
                st = f.geometry.surfaceType
                pt = f.pointOnFace
                ok, fn = f.evaluator.getNormalAtPoint(pt)
                if not ok:
                    continue
                fn.normalize()
                dot_up = fn.dotProduct(up)
                if st == plane_type and dot_up > 0.95:
                    zu = (pt.x * up.x + pt.y * up.y + pt.z * up.z) * 10.0
                    up_planar_faces.append((
                        zu,
                        (pt.x * u1.x + pt.y * u1.y + pt.z * u1.z) * 10.0,
                        (pt.x * u2.x + pt.y * u2.y + pt.z * u2.z) * 10.0,
                    ))
                    continue
                if dot_up >= -0.05:
                    continue

                # Face centroid & span perpendicular to print_z
                fbb = f.boundingBox
                fcorners = [
                    (x, y, z)
                    for x in (fbb.minPoint.x * 10.0, fbb.maxPoint.x * 10.0)
                    for y in (fbb.minPoint.y * 10.0, fbb.maxPoint.y * 10.0)
                    for z in (fbb.minPoint.z * 10.0, fbb.maxPoint.z * 10.0)
                ]
                u1_vals = [c[0] * u1.x + c[1] * u1.y + c[2] * u1.z for c in fcorners]
                u2_vals = [c[0] * u2.x + c[1] * u2.y + c[2] * u2.z for c in fcorners]
                span_u = max(u1_vals) - min(u1_vals)
                span_v = max(u2_vals) - min(u2_vals)
                z_face_mm = (pt.x * up.x + pt.y * up.y + pt.z * up.z) * 10.0
                area_mm2 = float(f.area) * 100.0
                centroid_mm = [round(pt.x * 10.0, 2), round(pt.y * 10.0, 2), round(pt.z * 10.0, 2)]

                is_cyl_bore = (st == cyl_type)
                bore_dia_mm = (adsk.core.Cylinder.cast(f.geometry).radius * 20.0) if is_cyl_bore else 0.0

                if st == plane_type and dot_up < -0.95 and max(span_u, span_v) <= 14.0:
                    cu1 = 0.5 * (min(u1_vals) + max(u1_vals))
                    cu2 = 0.5 * (min(u2_vals) + max(u2_vals))
                    deferred_cb_candidates.append((
                        (fn.x, fn.y, fn.z), z_face_mm, area_mm2, (span_u, span_v), cu1, cu2, centroid_mm,
                    ))
                else:
                    ov = classify_fdm_face_overhang(
                        (fn.x, fn.y, fn.z),
                        up_t,
                        z_face_mm,
                        z_min_mm,
                        area_mm2,
                        (span_u, span_v),
                        is_sacrificial_cb=False,
                        waived_1to1=waived_1to1,
                        is_cylindrical_bore=is_cyl_bore,
                        bore_dia_mm=bore_dia_mm,
                    )
                    if ov is not None:
                        ov["part"] = part_name
                        ov["centroid_mm"] = centroid_mm
                        findings.append(ov)

                if st != plane_type or dot_up >= -0.95:
                    continue
                # Down-facing Print-Z face: check adjacent edges for convex fillet/torus overhangs
                edges = f.edges
                for ei in range(edges.count):
                    e = edges.item(ei)
                    if e.faces.count != 2:
                        continue
                    other = e.faces.item(1) if e.faces.item(0) == f else e.faces.item(0)
                    ost = other.geometry.surfaceType
                    if ost in (cyl_type, torus_type):
                        p_e = e.pointOnEdge
                        ok_o, on = other.evaluator.getNormalAtPoint(p_e)
                        if ok_o:
                            on.normalize()
                            if on.dotProduct(fn) > 0.95:
                                bottom_fillet_hits += 1

            # Resolve deferred sacrificial-counterbore candidates in pure Python against completed `up_planar_faces`
            for fn_t, z_face_mm, area_mm2, spans_t, cu1, cu2, centroid_mm in deferred_cb_candidates:
                is_sacrificial_cb = False
                for zu, uu1, uu2 in up_planar_faces:
                    dz = zu - z_face_mm
                    if 0.08 <= dz <= 0.45 and math.hypot(uu1 - cu1, uu2 - cu2) <= 2.5:
                        is_sacrificial_cb = True
                        break
                ov = classify_fdm_face_overhang(
                    fn_t,
                    up_t,
                    z_face_mm,
                    z_min_mm,
                    area_mm2,
                    spans_t,
                    is_sacrificial_cb=is_sacrificial_cb,
                    waived_1to1=waived_1to1,
                    is_cylindrical_bore=False,
                    bore_dia_mm=0.0,
                )
                if ov is not None:
                    ov["part"] = part_name
                    ov["centroid_mm"] = centroid_mm
                    findings.append(ov)

            if bottom_fillet_hits > 0:
                findings.append({
                    "part": part_name,
                    "kind": "fdm_down_facing_fillet",
                    "severity": "ADVISORY" if waived_1to1 else "FAIL",
                    "waived_1to1": bool(waived_1to1),
                    "count": bottom_fillet_hits,
                    "msg": f"{bottom_fillet_hits} tangent fillet edge(s) on down-facing (-print_z) face(s); use 45° chamfer on print-bed face or waive in brief['strict_1to1_overrides'].",
                })
        elif proc == "cnc":
            tool_r = float(spec.get("tool_radius_mm", 1.5))
            min_r = tool_r + 0.25
            tight_radii = []
            for fi in range(faces.count):
                f = faces.item(fi)
                if f.geometry.surfaceType != cyl_type:
                    continue
                cyl = adsk.core.Cylinder.cast(f.geometry)
                if abs(cyl.axis.dotProduct(up)) < 0.95:
                    continue
                r_mm = cyl.radius * 10.0
                if r_mm >= min_r - 1e-3:
                    continue
                pt = f.pointOnFace
                ok, fn = f.evaluator.getNormalAtPoint(pt)
                if not ok:
                    continue
                v = adsk.core.Vector3D.create(pt.x - cyl.origin.x, pt.y - cyl.origin.y, pt.z - cyl.origin.z)
                proj = v.dotProduct(cyl.axis)
                rad = adsk.core.Vector3D.create(v.x - proj * cyl.axis.x, v.y - proj * cyl.axis.y, v.z - proj * cyl.axis.z)
                if rad.length > 1e-9 and fn.dotProduct(rad) < 0.0:
                    if f.edges.count >= 4:
                        tight_radii.append(round(r_mm, 2))
            if tight_radii:
                findings.append({
                    "part": part_name,
                    "kind": "cnc_tight_internal_corner",
                    "severity": "ADVISORY",
                    "min_found_mm": min(tight_radii),
                    "required_mm": round(min_r, 2),
                    "msg": f"Concave vertical corner R={min(tight_radii):.2f} mm < tool_R+0.25 ({min_r:.2f} mm).",
                })

    if body_records is not None:
        first_occ_for_comp: Dict[str, str] = {}
        for rec in body_records:
            if not rec.get("is_custom", False):
                continue
            b = rec["body"]
            if rec.get("top") == "Root":
                bname = getattr(b, "name", "")
                if focus_set is not None and bname not in focus_set and getattr(root, "name", "") not in focus_set:
                    continue
                spec = parts.get(bname) or parts.get(getattr(root, "name", ""))
                if spec:
                    _scan_body(b, bname, spec)
                continue
            cname = str(rec.get("comp") or str(rec.get("top") or "").split(":")[0])
            top_base = str(rec.get("top") or "").split(":")[0]
            if focus_set is not None and cname not in focus_set and top_base not in focus_set:
                continue
            spec = parts.get(cname) or parts.get(top_base)
            if not spec:
                continue
            occ_key = str(rec.get("path", "")).rsplit("/", 1)[0]
            prev = first_occ_for_comp.get(cname)
            if prev is None:
                first_occ_for_comp[cname] = occ_key
            elif prev != occ_key:
                continue
            _scan_body(b, cname, spec)
        return findings

    seen_comps = set()
    for occ in _walk_custom_occs(root, visible_only=True):
        comp = occ.component
        cname = comp.name
        if cname in seen_comps:
            continue
        if focus_set is not None and cname not in focus_set and occ.name.split(":")[0] not in focus_set:
            continue
        spec = parts.get(cname) or parts.get(occ.name.split(":")[0])
        if spec:
            seen_comps.add(cname)
            comp_bodies = comp.bRepBodies
            for bi in range(comp_bodies.count):
                b = comp_bodies.item(bi)
                if b.isSolid and b.isVisible and not _is_ref_or_placeholder(b.name, cname, _body_material_name(b)):
                    _scan_body(b, cname, spec)
    for bi in range(root.bRepBodies.count):
        b = root.bRepBodies.item(bi)
        if b.isSolid and b.isVisible and not _is_ref_or_placeholder(b.name, root.name, _body_material_name(b)):
            if focus_set is not None and b.name not in focus_set and root.name not in focus_set:
                continue
            spec = parts.get(b.name) or parts.get(root.name)
            if spec:
                _scan_body(b, b.name, spec)
    return findings



from _audit_report import (
    build_concise_report,
    classify_cleanup_triage,
    forensic_triage,
)


def _collect_live_cylinders_for_coaxial(
    root,
    *,
    focus_bboxes_cm: Optional[Sequence[Any]] = None,
    focus_parts: Optional[Sequence[str]] = None,
    body_records: Optional[list] = None,
    bbox_pad_cm: float = 0.5,
) -> Tuple[List[dict], List[dict]]:
    """Extract world-space cylindrical bores/fasteners (optionally AABB-pruned or reusing `body_records`)."""
    if adsk is None:
        return [], []
    cyl_type = adsk.core.SurfaceTypes.CylinderSurfaceType
    custom_cyls: List[dict] = []
    cots_cyls: List[dict] = []

    focus_parts_set: Optional[set] = None
    if focus_parts is not None:
        focus_parts_set = set()
        for p in focus_parts:
            s = str(p or "").strip()
            if s:
                focus_parts_set.add(s)
                focus_parts_set.add(s.split(":")[0])
        if not focus_parts_set:
            return [], []

    def _in_focus_parts(name: str) -> bool:
        if focus_parts_set is None:
            return False
        return (name in focus_parts_set) or (name.split(":")[0] in focus_parts_set)

    norm_focus_bbs: Optional[List[Tuple[float, float, float, float, float, float]]] = None
    if focus_bboxes_cm is not None:
        if len(focus_bboxes_cm) == 6 and all(isinstance(v, (int, float)) for v in focus_bboxes_cm):
            norm_focus_bbs = [tuple(float(v) for v in focus_bboxes_cm)]  # type: ignore[arg-type]
        else:
            norm_focus_bbs = [
                tuple(float(v) for v in bb)  # type: ignore[misc]
                for bb in focus_bboxes_cm
                if bb is not None and len(bb) == 6
            ]

    def _bb_overlaps_focus(bb_cm) -> bool:
        if norm_focus_bbs is None:
            return True
        return any(_bboxes_overlap(bb_cm, fbb, pad_cm=bbox_pad_cm) for fbb in norm_focus_bbs)

    def _scan_body(body, part_name: str, is_cots: bool):
        faces = body.faces
        seen_axes = []
        for fi in range(faces.count):
            f = faces.item(fi)
            if f.geometry.surfaceType != cyl_type:
                continue
            cyl = adsk.core.Cylinder.cast(f.geometry)
            dia_mm = cyl.radius * 20.0
            if dia_mm < 1.2 or dia_mm > 35.0:
                continue
            ax = cyl.axis
            ax.normalize()
            ori = cyl.origin
            ox, oy, oz = ori.x * 10.0, ori.y * 10.0, ori.z * 10.0
            ux, uy, uz = ax.x, ax.y, ax.z
            # On custom parts, require internal concave bores (surface normal points toward cylinder axis)
            try:
                p_on = f.pointOnFace
                ok_n, fn = f.evaluator.getNormalAtPoint(p_on)
                if ok_n:
                    vx, vy, vz = p_on.x * 10.0 - ox, p_on.y * 10.0 - oy, p_on.z * 10.0 - oz
                    pr = vx * ux + vy * uy + vz * uz
                    rx, ry, rz = vx - pr * ux, vy - pr * uy, vz - pr * uz
                    radial_dot = rx * fn.x + ry * fn.y + rz * fn.z
                    if not is_cots and radial_dot > 0.0:
                        continue  # External boss or convex fillet on custom part, not a bore!
            except Exception:
                pass
            # Compute face boundingBox ONCE and reuse for BOTH circumferential area check & axial span
            fbb = f.boundingBox
            corners = [
                (x * 10.0 - ox, y * 10.0 - oy, z * 10.0 - oz)
                for x in (fbb.minPoint.x, fbb.maxPoint.x)
                for y in (fbb.minPoint.y, fbb.maxPoint.y)
                for z in (fbb.minPoint.z, fbb.maxPoint.z)
            ]
            projs = [c[0] * ux + c[1] * uy + c[2] * uz for c in corners]
            s0, s1 = min(projs), max(projs)
            cyl_len_mm = s1 - s0
            if cyl_len_mm < 0.8:
                continue
            try:
                full_area_mm2 = math.pi * dia_mm * max(cyl_len_mm, 0.1)
                if full_area_mm2 > 0.0 and (float(f.area) * 100.0) / full_area_mm2 < 0.45:
                    continue  # Partial-arc (<162 deg) blend/fillet face
            except Exception:
                pass
            # Deduplicate split cylinder halves on the same body
            dup = False
            for prev in seen_axes:
                if abs(prev[0] - dia_mm) < 0.05 and abs(prev[1][0] * ux + prev[1][1] * uy + prev[1][2] * uz) > 0.998:
                    dx, dy, dz = ox - prev[2][0], oy - prev[2][1], oz - prev[2][2]
                    pr = dx * ux + dy * uy + dz * uz
                    if math.sqrt((dx - pr * ux) ** 2 + (dy - pr * uy) ** 2 + (dz - pr * uz) ** 2) < 0.05:
                        dup = True
                        break
            if dup:
                continue
            seen_axes.append((dia_mm, (ux, uy, uz), (ox, oy, oz)))
            rec = {
                "part": part_name,
                "body": body.name,
                "origin_mm": (ox, oy, oz),
                "axis": (ux, uy, uz),
                "dia_mm": dia_mm,
                "axial_span_mm": (s0, s1),
                "is_cots": is_cots,
            }
            if is_cots:
                cots_cyls.append(rec)
            else:
                custom_cyls.append(rec)

    if body_records is not None:
        if norm_focus_bbs is None and focus_parts_set is not None:
            derived = []
            for rec in body_records:
                occ_name = str(rec.get("occ_name") or rec.get("top") or "")
                comp_name = str(rec.get("comp") or occ_name.split(":")[0])
                if _in_focus_parts(occ_name) or _in_focus_parts(comp_name):
                    bb = rec.get("bbox")
                    if bb is not None and len(bb) == 6:
                        derived.append(tuple(float(v) for v in bb))
            if derived:
                norm_focus_bbs = derived
        for rec in body_records:
            is_cots = not bool(rec.get("is_custom", True))
            occ_name = str(rec.get("occ_name") or rec.get("top") or "")
            comp_name = str(rec.get("comp") or occ_name.split(":")[0])
            pname = occ_name if is_cots else comp_name
            if is_cots and not HARDWARE_LEAF_RE.search(pname):
                continue
            if norm_focus_bbs is not None and not (_in_focus_parts(pname) or _in_focus_parts(occ_name)):
                bb = rec.get("bbox")
                if bb is not None and not _bb_overlaps_focus(bb):
                    continue
            _scan_body(rec["body"], pname, is_cots)
        return custom_cyls, cots_cyls

    # Derive `norm_focus_bbs` from `focus_parts` if caller passed `focus_parts` without `focus_bboxes_cm`
    def _iter_tree_top_down():
        root_occs = getattr(root, "occurrences", None)
        if root_occs is not None and root_occs.count > 0:
            def _walk(occ, parent_is_cots: bool):
                if not occ.isVisible or not occ.isLightBulbOn:
                    return
                is_cots = parent_is_cots or bool(getattr(occ, "isReferencedComponent", False)) or _has_comp_tag(occ.component, "local_cots_fallback")
                pname = occ.name if is_cots else occ.component.name
                if norm_focus_bbs is not None and not (_in_focus_parts(pname) or _in_focus_parts(occ.name)):
                    occ_bb_raw = getattr(occ, "boundingBox", None)
                    if occ_bb_raw is not None:
                        try:
                            if not _bb_overlaps_focus(_bbox_tuple(occ_bb_raw)):
                                return
                        except Exception:
                            pass
                yield occ, is_cots, pname
                children = getattr(occ, "childOccurrences", None)
                if children is not None:
                    for ci in range(children.count):
                        yield from _walk(children.item(ci), is_cots)

            for oi in range(root_occs.count):
                yield from _walk(root_occs.item(oi), False)
            return

        all_occs = getattr(root, "allOccurrences", None)
        if all_occs is not None:
            for oi in range(all_occs.count):
                occ = all_occs.item(oi)
                if not occ.isVisible or not occ.isLightBulbOn:
                    continue
                is_cots = _is_cots_occ(occ)
                pname = occ.name if is_cots else occ.component.name
                if norm_focus_bbs is not None and not (_in_focus_parts(pname) or _in_focus_parts(occ.name)):
                    occ_bb_raw = getattr(occ, "boundingBox", None)
                    if occ_bb_raw is not None:
                        try:
                            if not _bb_overlaps_focus(_bbox_tuple(occ_bb_raw)):
                                continue
                        except Exception:
                            pass
                yield occ, is_cots, pname

    if norm_focus_bbs is None and focus_parts_set is not None:
        derived = []
        for occ, _is_cots, pname in _iter_tree_top_down():
            if _in_focus_parts(pname) or _in_focus_parts(occ.name):
                occ_bb_raw = getattr(occ, "boundingBox", None)
                if occ_bb_raw is not None:
                    try:
                        derived.append(_bbox_tuple(occ_bb_raw))
                        continue
                    except Exception:
                        pass
                for bi in range(occ.bRepBodies.count):
                    b = occ.bRepBodies.item(bi)
                    if b.isSolid and b.isVisible:
                        derived.append(_bbox_tuple(b.boundingBox))
        if derived:
            norm_focus_bbs = derived

    for occ, is_cots, pname in _iter_tree_top_down():
        if is_cots and not HARDWARE_LEAF_RE.search(pname):
            continue
        is_focus = _in_focus_parts(pname) or _in_focus_parts(occ.name)
        for bi in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(bi)
            if not (b.isSolid and b.isVisible):
                continue
            if norm_focus_bbs is not None and not is_focus:
                try:
                    if not _bb_overlaps_focus(_bbox_tuple(b.boundingBox)):
                        continue
                except Exception:
                    pass
            _scan_body(b, pname, is_cots)
    return custom_cyls, cots_cyls

_WASHER_NAME_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:washers?|DIN[\s_-]*(?:125|127|9021)|ISO[\s_-]*(?:7089|7090|7093))(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_NUT_INSERT_STANDOFF_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:nuts?|nylocs?|lock[\s_-]*nuts?|hex[\s_-]*nuts?|"
    r"DIN[\s_-]*(?:934|985)|ISO[\s_-]*(?:4032|4035)|inserts?|heat[\s_-]*set|standoffs?)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_PCB_BODY_NAME_RE = re.compile(r"(?:pcb|lidar|camera|board|scout|pdb)", re.IGNORECASE)
_FASTENER_METRIC_D_RE = re.compile(r"(?<![A-Za-z0-9])M(1\.6|2\.5|2|3|4|5|6|8|10|12)(?![0-9.])", re.IGNORECASE)


def _surface_type_ids() -> Tuple[int, int]:
    st_ns = getattr(getattr(adsk, "core", None), "SurfaceTypes", None)
    plane_t = int(getattr(st_ns, "PlaneSurfaceType", 0)) if st_ns is not None else 0
    cyl_t = int(getattr(st_ns, "CylinderSurfaceType", 1)) if st_ns is not None else 1
    return plane_t, cyl_t


def _cast_cylinder_geom(geom):
    cyl_cls = getattr(getattr(adsk, "core", None), "Cylinder", None)
    if cyl_cls is not None and hasattr(cyl_cls, "cast"):
        try:
            casted = cyl_cls.cast(geom)
            if casted is not None:
                return casted
        except Exception:
            pass
    if hasattr(geom, "radius") and hasattr(geom, "axis") and hasattr(geom, "origin"):
        return geom
    return None


def _face_unit_normal(face, pt=None) -> Optional[Tuple[float, float, float]]:
    """Read unit normal `(nx, ny, nz)` from a B-Rep face via `evaluator.getNormalAtPoint` or planar `geometry.normal`."""
    try:
        ev = getattr(face, "evaluator", None)
        p = pt if pt is not None else getattr(face, "pointOnFace", None)
        if ev is not None and p is not None and hasattr(ev, "getNormalAtPoint"):
            ok, fn = ev.getNormalAtPoint(p)
            if ok and fn is not None:
                mag = math.sqrt(float(fn.x) ** 2 + float(fn.y) ** 2 + float(fn.z) ** 2)
                if mag > 1e-9:
                    return (float(fn.x) / mag, float(fn.y) / mag, float(fn.z) / mag)
    except Exception:
        pass
    try:
        geom = getattr(face, "geometry", None)
        n = getattr(geom, "normal", None) if geom is not None else None
        if n is not None:
            mag = math.sqrt(float(n.x) ** 2 + float(n.y) ** 2 + float(n.z) ** 2)
            if mag > 1e-9:
                return (float(n.x) / mag, float(n.y) / mag, float(n.z) / mag)
    except Exception:
        pass
    return None


def _orthonormal_frame(u: Tuple[float, float, float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    ux, uy, uz = u
    ref = (1.0, 0.0, 0.0) if abs(ux) < 0.9 else (0.0, 1.0, 0.0)
    e1x = uy * ref[2] - uz * ref[1]
    e1y = uz * ref[0] - ux * ref[2]
    e1z = ux * ref[1] - uy * ref[0]
    m1 = math.sqrt(e1x * e1x + e1y * e1y + e1z * e1z)
    e1 = (e1x / m1, e1y / m1, e1z / m1)
    e2 = (
        uy * e1[2] - uz * e1[1],
        uz * e1[0] - ux * e1[2],
        ux * e1[1] - uy * e1[0],
    )
    return e1, e2


def _project_bbox_cm_on_axis(
    bb_cm: Sequence[float],
    origin_mm: Tuple[float, float, float],
    u: Tuple[float, float, float],
    e1: Tuple[float, float, float],
    e2: Tuple[float, float, float],
) -> Tuple[float, float, float, float]:
    """Project a cm 3D bbox onto axis `(origin_mm, u)` and perpendicular frame `(e1, e2)` -> `(s_min, s_max, r_min, r_max)` in mm."""
    ox, oy, oz = origin_mm
    xs = (float(bb_cm[0]) * 10.0 - ox, float(bb_cm[3]) * 10.0 - ox)
    ys = (float(bb_cm[1]) * 10.0 - oy, float(bb_cm[4]) * 10.0 - oy)
    zs = (float(bb_cm[2]) * 10.0 - oz, float(bb_cm[5]) * 10.0 - oz)
    s_vals = []
    u1_vals = []
    u2_vals = []
    r_max = 0.0
    for dx in xs:
        for dy in ys:
            for dz in zs:
                s_vals.append(dx * u[0] + dy * u[1] + dz * u[2])
                c1 = dx * e1[0] + dy * e1[1] + dz * e1[2]
                c2 = dx * e2[0] + dy * e2[1] + dz * e2[2]
                u1_vals.append(c1)
                u2_vals.append(c2)
                r = math.hypot(c1, c2)
                if r > r_max:
                    r_max = r
    du1 = max(0.0, min(u1_vals), -max(u1_vals))
    du2 = max(0.0, min(u2_vals), -max(u2_vals))
    return min(s_vals), max(s_vals), math.hypot(du1, du2), r_max


def _is_root_bolt_record(rec: dict, baseline_occurrences: Optional[set] = None) -> bool:
    """True when `rec` represents a non-baseline root bolt/screw fastener (excluding washers, nuts, inserts, standoffs)."""
    if baseline_occurrences and _rec_is_baseline(rec, baseline_occurrences):
        return False
    top = str(rec.get("top") or "")
    occ_name = str(rec.get("occ_name") or "")
    comp = str(rec.get("comp") or "")
    top_leaf = top.rsplit("+", 1)[-1].split(":", 1)[0].strip()
    occ_base = occ_name.split(":", 1)[0].strip()
    check_label = top_leaf if (top and top != "Root") else (occ_base or comp)
    if not check_label:
        return False
    if _WASHER_NAME_RE.search(check_label) or _NUT_INSERT_STANDOFF_RE.search(check_label):
        return False
    return _is_standard_fastener_name(check_label)


def _extract_fastener_geometry(body, label: str) -> Optional[dict]:
    """Resolve `(axis_u, seat_mm, head_od_mm, shank_d_mm, nominal_d_mm, shank_len_mm)` from a fastener body's B-Rep faces."""
    faces = getattr(body, "faces", None)
    if faces is None or int(getattr(faces, "count", 0) or 0) == 0:
        return None
    plane_type, cyl_type = _surface_type_ids()

    cyls = []
    planes = []
    for fi in range(int(faces.count)):
        try:
            f = faces.item(fi)
            geom = getattr(f, "geometry", None)
            if geom is None:
                continue
            st = getattr(geom, "surfaceType", None)
            fbb = _body_bbox_tuple_safe(f)
        except Exception:
            continue
        if st == cyl_type:
            cyl = _cast_cylinder_geom(geom)
            if cyl is None or fbb is None:
                continue
            try:
                dia_mm = float(cyl.radius) * 20.0
                ax = cyl.axis
                alen = math.sqrt(float(ax.x) ** 2 + float(ax.y) ** 2 + float(ax.z) ** 2)
                if alen < 1e-9 or not (0.8 <= dia_mm <= 35.0):
                    continue
                u = (float(ax.x) / alen, float(ax.y) / alen, float(ax.z) / alen)
                ori = cyl.origin
                ori_mm = (float(ori.x) * 10.0, float(ori.y) * 10.0, float(ori.z) * 10.0)
            except Exception:
                continue
            e1, e2 = _orthonormal_frame(u)
            s0, s1, _, _ = _project_bbox_cm_on_axis(fbb, ori_mm, u, e1, e2)
            cyls.append((dia_mm, u, ori_mm, s0, s1, s1 - s0, fbb))
        elif st == plane_type:
            pt = getattr(f, "pointOnFace", None)
            fn = _face_unit_normal(f, pt)
            if fn is not None and pt is not None:
                try:
                    planes.append((fn, (float(pt.x) * 10.0, float(pt.y) * 10.0, float(pt.z) * 10.0), fbb))
                except Exception:
                    pass

    if not cyls:
        return None

    # Dominant fastener axis = axis of longest cylinder
    dom = max(cyls, key=lambda c: c[5])
    u0 = dom[1]
    axis_pt = dom[2]
    e1, e2 = _orthonormal_frame(u0)

    # Group coaxial cylinders by diameter (0.05 mm bucket) and merge axial spans along u0
    by_dia: Dict[float, List[float]] = {}
    for dia_mm, cu, cori, _s0, _s1, _ln, fbb in cyls:
        dot = abs(cu[0] * u0[0] + cu[1] * u0[1] + cu[2] * u0[2])
        if dot < 0.995:
            continue
        dx, dy, dz = cori[0] - axis_pt[0], cori[1] - axis_pt[1], cori[2] - axis_pt[2]
        proj = dx * u0[0] + dy * u0[1] + dz * u0[2]
        d_perp = math.sqrt((dx - proj * u0[0]) ** 2 + (dy - proj * u0[1]) ** 2 + (dz - proj * u0[2]) ** 2)
        if d_perp > 0.25:
            continue
        s0, s1, _, _ = _project_bbox_cm_on_axis(fbb, axis_pt, u0, e1, e2)
        d_key = round(dia_mm * 20.0) / 20.0
        cur = by_dia.get(d_key)
        if cur is None:
            by_dia[d_key] = [s0, s1]
        else:
            cur[0] = min(cur[0], s0)
            cur[1] = max(cur[1], s1)

    if not by_dia:
        return None

    m_nom = _FASTENER_METRIC_D_RE.search(str(label or ""))
    nominal_d_mm = float(m_nom.group(1)) if m_nom else None

    sorted_diams = sorted(by_dia.keys())
    head_od_mm: Optional[float] = None
    h0 = h1 = 0.0
    shank_d_mm: Optional[float] = None
    k0 = k1 = 0.0

    if len(sorted_diams) >= 2 and sorted_diams[-1] >= sorted_diams[0] * 1.12:
        head_od_mm = sorted_diams[-1]
        h0, h1 = by_dia[head_od_mm]
        shank_cands = []
        for d in sorted_diams:
            if d >= head_od_mm * 0.92:
                continue
            s0, s1 = by_dia[d]
            outside_len = max(0.0, h0 - s0) + max(0.0, s1 - h1)
            nom_penalty = abs(d - nominal_d_mm) if nominal_d_mm is not None else 0.0
            shank_cands.append((outside_len, -nom_penalty, s1 - s0, d, s0, s1))
        if not shank_cands:
            return None
        best = max(shank_cands)
        shank_d_mm, k0, k1 = best[3], best[4], best[5]
    else:
        # Single-cylinder fastener (e.g. hex bolt with planar hex flats): infer head end from full body bbox
        shank_d_mm = sorted_diams[-1]
        k0, k1 = by_dia[shank_d_mm]
        body_bb = _body_bbox_tuple_safe(body)
        if body_bb is None:
            return None
        b0, b1, _, br_max = _project_bbox_cm_on_axis(body_bb, axis_pt, u0, e1, e2)
        if (k0 - b0) > max(0.5, b1 - k1):
            h0, h1 = b0, k0
        elif (b1 - k1) > 0.5:
            h0, h1 = k1, b1
        else:
            return None
        head_od_mm = max(br_max * 2.0, shank_d_mm * 1.5)

    # Orient unit vector u so head is on negative side (h_mid < k_mid) and shank points along +u
    u = u0
    if 0.5 * (k0 + k1) < 0.5 * (h0 + h1):
        u = (-u0[0], -u0[1], -u0[2])
        h0, h1 = -h1, -h0
        k0, k1 = -k1, -k0

    # Refine head seating plane s_seat from perpendicular planar faces near the head/shank junction
    s_seat = h1
    best_seat_err = 999.0
    for fn, pt_mm, _fbb in planes:
        if abs(fn[0] * u[0] + fn[1] * u[1] + fn[2] * u[2]) < 0.99:
            continue
        sp = (pt_mm[0] - axis_pt[0]) * u[0] + (pt_mm[1] - axis_pt[1]) * u[1] + (pt_mm[2] - axis_pt[2]) * u[2]
        if (h0 + 0.1) <= sp <= (k0 + 1.0):
            err = abs(sp - h1)
            if err < best_seat_err:
                best_seat_err = err
                s_seat = sp

    shank_len_mm = k1 - s_seat
    if shank_d_mm < 0.8 or head_od_mm <= shank_d_mm * 1.05 or shank_len_mm < 0.8:
        return None

    seat_mm = (
        axis_pt[0] + s_seat * u[0],
        axis_pt[1] + s_seat * u[1],
        axis_pt[2] + s_seat * u[2],
    )
    return {
        "axis_u": u,
        "seat_mm": seat_mm,
        "head_od_mm": round(head_od_mm, 3),
        "shank_d_mm": round(shank_d_mm, 3),
        "nominal_d_mm": round(nominal_d_mm if nominal_d_mm is not None else shank_d_mm, 3),
        "shank_len_mm": round(shank_len_mm, 3),
    }


def _point_in_bbox_cm(pt_cm: Tuple[float, float, float], bb_cm: Sequence[float], pad_cm: float = 0.005) -> bool:
    return (
        float(bb_cm[0]) - pad_cm <= pt_cm[0] <= float(bb_cm[3]) + pad_cm
        and float(bb_cm[1]) - pad_cm <= pt_cm[1] <= float(bb_cm[4]) + pad_cm
        and float(bb_cm[2]) - pad_cm <= pt_cm[2] <= float(bb_cm[5]) + pad_cm
    )


def audit_fastener_stackup(
    design,
    *,
    body_records: Optional[list] = None,
    brief: Optional[dict] = None,
) -> dict:
    """Audit root fasteners for planar head bearing seat, >=0.50 mm bearing ledge, PCB shank termination, and >=1.0D thread engagement."""
    root = getattr(design, "rootComponent", None)
    if root is None:
        return {"checked": 0, "issues": [], "verdict": "PASS"}

    eff_brief = brief if brief is not None else _read_design_brief(design)
    _, base_occs = _parse_baseline_scope(eff_brief)

    if body_records is None:
        dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
        try:
            body_records = _collect_all_solids(root, dummy, compute_volume=False)
        except Exception:
            return {"checked": 0, "issues": [], "verdict": "PASS"}
    if not body_records:
        return {"checked": 0, "issues": [], "verdict": "PASS"}

    plane_type, cyl_type = _surface_type_ids()
    outside_enum = getattr(
        getattr(getattr(adsk, "fusion", None), "PointContainment", None),
        "PointOutsidePointContainment",
        2,
    )
    pt3d_cls = getattr(getattr(adsk, "core", None), "Point3D", None)

    checked = 0
    issues: List[dict] = []

    for f_idx, frec in enumerate(body_records):
        if not _is_root_bolt_record(frec, base_occs):
            continue
        flabel = str(frec.get("occ_name") or frec.get("top") or frec.get("path") or f"Fastener_{f_idx}")
        fbody = frec.get("body")
        if fbody is None:
            continue
        geom = _extract_fastener_geometry(fbody, flabel)
        if geom is None:
            continue

        checked += 1
        u = geom["axis_u"]
        seat_mm = geom["seat_mm"]
        head_od_mm = geom["head_od_mm"]
        head_r = head_od_mm * 0.5
        shank_d_mm = geom["shank_d_mm"]
        shank_r = shank_d_mm * 0.5
        nominal_d_mm = geom["nominal_d_mm"]
        shank_len_mm = geom["shank_len_mm"]
        e1, e2 = _orthonormal_frame(u)
        f_gkey = _rec_group_key(frec)

        # 1. Detect washer occurrence sitting at the head seating plane
        has_washer = False
        seat_planes = [0.0]
        for o_idx, orec in enumerate(body_records):
            if o_idx == f_idx or _rec_group_key(orec) == f_gkey:
                continue
            olabel = f"{orec.get('top', '')} {orec.get('occ_name', '')} {orec.get('comp', '')} {orec.get('path', '')}"
            if not _WASHER_NAME_RE.search(olabel):
                continue
            obb = orec.get("bbox") or _body_bbox_tuple_safe(orec.get("body"))
            if obb is None:
                continue
            ws0, ws1, wr_min, _ = _project_bbox_cm_on_axis(obb, seat_mm, u, e1, e2)
            if wr_min <= head_r + 0.5 and ws0 <= 0.30 and ws1 >= -0.30:
                has_washer = True
                if 0.10 <= ws1 <= 3.5:
                    seat_planes.append(ws1)

        s_seat_lo = min(seat_planes) - 0.15
        s_seat_hi = max(seat_planes) + 0.15

        # 2. Check A: Clamped neighbor planar bearing face + radial bearing ledge
        evaluated_seating_faces = 0
        has_planar_bearing_face = False
        seating_neighbor_names: List[str] = []
        best_bore: Optional[Tuple[float, float, str]] = None  # (axial_dist_to_seat, bore_d_mm, neighbor_path)

        for o_idx, orec in enumerate(body_records):
            if o_idx == f_idx or _rec_group_key(orec) == f_gkey:
                continue
            olabel = f"{orec.get('top', '')} {orec.get('occ_name', '')} {orec.get('comp', '')} {orec.get('path', '')}"
            if _WASHER_NAME_RE.search(olabel):
                continue
            obody = orec.get("body")
            obb = orec.get("bbox") or _body_bbox_tuple_safe(obody)
            if obody is None or obb is None:
                continue
            bs0, bs1, br_min, _ = _project_bbox_cm_on_axis(obb, seat_mm, u, e1, e2)
            if br_min > head_r + 0.25 or bs1 < s_seat_lo - 0.1 or bs0 > s_seat_hi + 1.0:
                continue
            ofaces = getattr(obody, "faces", None)
            if ofaces is None or int(getattr(ofaces, "count", 0) or 0) == 0:
                continue
            opath = str(orec.get("path") or orec.get("occ_name") or orec.get("comp") or "Part")
            for fi in range(int(ofaces.count)):
                try:
                    f = ofaces.item(fi)
                    fgeom = getattr(f, "geometry", None)
                    if fgeom is None:
                        continue
                    st = getattr(fgeom, "surfaceType", None)
                    fbb = _body_bbox_tuple_safe(f)
                except Exception:
                    continue
                if fbb is None:
                    continue
                fs0, fs1, fr_min, fr_max = _project_bbox_cm_on_axis(fbb, seat_mm, u, e1, e2)

                # Seating face adjacency check (within 0.15 mm axially and overlapping radially)
                if fr_min <= head_r + 0.15 and any((fs0 <= sc + 0.15 and fs1 >= sc - 0.15) for sc in seat_planes):
                    pt = getattr(f, "pointOnFace", None)
                    fn = _face_unit_normal(f, pt)
                    if fn is not None or st != plane_type:
                        evaluated_seating_faces += 1
                        if opath not in seating_neighbor_names:
                            seating_neighbor_names.append(opath)
                    if st == plane_type and fn is not None:
                        dot_ax = abs(fn[0] * u[0] + fn[1] * u[1] + fn[2] * u[2])
                        if dot_ax >= 0.99 and fr_max > shank_r:
                            if pt is not None:
                                try:
                                    s_face = (
                                        (float(pt.x) * 10.0 - seat_mm[0]) * u[0]
                                        + (float(pt.y) * 10.0 - seat_mm[1]) * u[1]
                                        + (float(pt.z) * 10.0 - seat_mm[2]) * u[2]
                                    )
                                except Exception:
                                    s_face = 0.5 * (fs0 + fs1)
                            else:
                                s_face = 0.5 * (fs0 + fs1)
                            if any(abs(s_face - sc) <= 0.15 for sc in seat_planes):
                                has_planar_bearing_face = True

                # Coaxial clearance bore below the seating plane (on shank side)
                if st == cyl_type:
                    cyl = _cast_cylinder_geom(fgeom)
                    if cyl is None:
                        continue
                    try:
                        bore_d = float(cyl.radius) * 20.0
                        cax = cyl.axis
                        calen = math.sqrt(float(cax.x) ** 2 + float(cax.y) ** 2 + float(cax.z) ** 2)
                        if calen < 1e-9:
                            continue
                        cu = (float(cax.x) / calen, float(cax.y) / calen, float(cax.z) / calen)
                        if abs(cu[0] * u[0] + cu[1] * u[1] + cu[2] * u[2]) < 0.99:
                            continue
                        cori = cyl.origin
                        dx = float(cori.x) * 10.0 - seat_mm[0]
                        dy = float(cori.y) * 10.0 - seat_mm[1]
                        dz = float(cori.z) * 10.0 - seat_mm[2]
                        pr = dx * u[0] + dy * u[1] + dz * u[2]
                        d_perp = math.sqrt((dx - pr * u[0]) ** 2 + (dy - pr * u[1]) ** 2 + (dz - pr * u[2]) ** 2)
                    except Exception:
                        continue
                    if d_perp > 0.50:
                        continue
                    if not (0.85 * shank_d_mm <= bore_d <= head_od_mm * 2.0):
                        continue
                    for sc in seat_planes:
                        if fs1 > sc + 0.25 and fs0 <= sc + 1.0:
                            dist_s = abs(fs0 - sc)
                            if best_bore is None or dist_s < best_bore[0]:
                                best_bore = (dist_s, bore_d, opath)

        if evaluated_seating_faces > 0 and not has_planar_bearing_face:
            issues.append({
                "fastener": flabel,
                "kind": "non_planar_bearing_seat",
                "severity": "fail",
                "target_body": seating_neighbor_names[0] if seating_neighbor_names else "",
                "head_od_mm": head_od_mm,
                "detail": (
                    f"Fastener '{flabel}' has no perpendicular planar bearing face "
                    f"(|dot(n, axis)| >= 0.99 within 0.15 mm of head seat) on clamped neighbor "
                    f"{seating_neighbor_names[:2]}."
                ),
            })

        if best_bore is not None and not has_washer:
            _, bore_d_mm, bore_part = best_bore
            ledge_mm = round((head_od_mm - bore_d_mm) * 0.5, 3)
            if ledge_mm < 0.50 - 1e-6:
                issues.append({
                    "fastener": flabel,
                    "kind": "insufficient_bearing_ledge",
                    "severity": "fail",
                    "target_body": bore_part,
                    "head_od_mm": head_od_mm,
                    "bore_d_mm": round(bore_d_mm, 3),
                    "ledge_mm": ledge_mm,
                    "min_ledge_mm": 0.50,
                    "detail": (
                        f"Fastener '{flabel}' radial head bearing ledge is {ledge_mm:.2f} mm "
                        f"(< 0.50 mm min; head OD={head_od_mm:.2f} mm over Ø{bore_d_mm:.2f} mm bore in '{bore_part}', no washer)."
                    ),
                })

        # 3. Check B: Shank tip PCB termination & threaded engagement depth (>= 1.0 * nominal_d_mm)
        tip_mm = (
            seat_mm[0] + shank_len_mm * u[0],
            seat_mm[1] + shank_len_mm * u[1],
            seat_mm[2] + shank_len_mm * u[2],
        )
        tip_cm = (tip_mm[0] * 0.1, tip_mm[1] * 0.1, tip_mm[2] * 0.1)

        has_tip_thread_hw = False
        for o_idx, orec in enumerate(body_records):
            if o_idx == f_idx or _rec_group_key(orec) == f_gkey:
                continue
            olabel = f"{orec.get('top', '')} {orec.get('occ_name', '')} {orec.get('comp', '')} {orec.get('path', '')}"
            if not _NUT_INSERT_STANDOFF_RE.search(olabel):
                continue
            obb = orec.get("bbox") or _body_bbox_tuple_safe(orec.get("body"))
            if obb is None:
                continue
            ns0, ns1, nr_min, _ = _project_bbox_cm_on_axis(obb, seat_mm, u, e1, e2)
            if nr_min <= shank_r + 1.0 and ns0 <= shank_len_mm + 1.5 and ns1 >= shank_len_mm - 1.5:
                has_tip_thread_hw = True
                break

        if not has_tip_thread_hw:
            for o_idx, orec in enumerate(body_records):
                if o_idx == f_idx or _rec_group_key(orec) == f_gkey:
                    continue
                olabel = f"{orec.get('top', '')} {orec.get('occ_name', '')} {orec.get('comp', '')} {orec.get('path', '')}"
                if _NUT_INSERT_STANDOFF_RE.search(olabel) or not _PCB_BODY_NAME_RE.search(olabel):
                    continue
                obody = orec.get("body")
                obb = orec.get("bbox") or _body_bbox_tuple_safe(obody)
                if obody is None or obb is None:
                    continue
                if not _point_in_bbox_cm(tip_cm, obb, pad_cm=0.005):
                    continue
                ps0, ps1, pr_min, _ = _project_bbox_cm_on_axis(obb, seat_mm, u, e1, e2)
                if pr_min > shank_r + 0.15 or not (ps0 + 0.05 < shank_len_mm <= ps1 + 0.10):
                    continue
                inside_pcb = True
                if hasattr(obody, "pointContainment") and pt3d_cls is not None:
                    try:
                        pc = obody.pointContainment(pt3d_cls.create(tip_cm[0], tip_cm[1], tip_cm[2]))
                        if pc == outside_enum:
                            inside_pcb = False
                    except Exception:
                        pass
                if inside_pcb:
                    opath = str(orec.get("path") or orec.get("occ_name") or orec.get("comp") or "PCB")
                    issues.append({
                        "fastener": flabel,
                        "kind": "shank_terminates_in_pcb",
                        "severity": "fail",
                        "target_body": opath,
                        "tip_mm": [round(tip_mm[0], 2), round(tip_mm[1], 2), round(tip_mm[2], 2)],
                        "detail": (
                            f"Fastener '{flabel}' shank tip at {[round(c, 2) for c in tip_mm]} mm "
                            f"terminates inside PCB/board body '{opath}' with no threaded standoff/nut/insert."
                        ),
                    })
                    break

        # Measurable threaded engagement depth into receiving tapped/nut/insert body
        tap_lo = 0.70 * nominal_d_mm
        tap_hi = 0.92 * nominal_d_mm
        size_key = f"M{nominal_d_mm:g}"
        if size_key in ISO_METRIC_BORE_SPECS:
            t_lo, t_hi = ISO_METRIC_BORE_SPECS[size_key]["tap_drill"]
            tap_lo = min(tap_lo, t_lo - 0.05)
            tap_hi = max(tap_hi, t_hi + 0.05)

        engagements: List[Tuple[float, str]] = []
        for o_idx, orec in enumerate(body_records):
            if o_idx == f_idx or _rec_group_key(orec) == f_gkey:
                continue
            olabel = f"{orec.get('top', '')} {orec.get('occ_name', '')} {orec.get('comp', '')} {orec.get('path', '')}"
            if _WASHER_NAME_RE.search(olabel):
                continue
            obody = orec.get("body")
            obb = orec.get("bbox") or _body_bbox_tuple_safe(obody)
            if obody is None or obb is None:
                continue
            bs0, bs1, br_min, _ = _project_bbox_cm_on_axis(obb, seat_mm, u, e1, e2)
            if br_min > shank_r + 0.60 or bs1 <= 0.0 or bs0 >= shank_len_mm:
                continue
            opath = str(orec.get("path") or orec.get("occ_name") or orec.get("comp") or "Receiver")
            is_thread_hw = bool(_NUT_INSERT_STANDOFF_RE.search(olabel))

            bore_eng_spans: List[Tuple[float, float]] = []
            ofaces = getattr(obody, "faces", None)
            if ofaces is not None and int(getattr(ofaces, "count", 0) or 0) > 0:
                for fi in range(int(ofaces.count)):
                    try:
                        f = ofaces.item(fi)
                        fgeom = getattr(f, "geometry", None)
                        if fgeom is None or getattr(fgeom, "surfaceType", None) != cyl_type:
                            continue
                        cyl = _cast_cylinder_geom(fgeom)
                        fbb = _body_bbox_tuple_safe(f)
                        if cyl is None or fbb is None:
                            continue
                        bore_d = float(cyl.radius) * 20.0
                        cax = cyl.axis
                        calen = math.sqrt(float(cax.x) ** 2 + float(cax.y) ** 2 + float(cax.z) ** 2)
                        if calen < 1e-9:
                            continue
                        cu = (float(cax.x) / calen, float(cax.y) / calen, float(cax.z) / calen)
                        if abs(cu[0] * u[0] + cu[1] * u[1] + cu[2] * u[2]) < 0.99:
                            continue
                        cori = cyl.origin
                        dx = float(cori.x) * 10.0 - seat_mm[0]
                        dy = float(cori.y) * 10.0 - seat_mm[1]
                        dz = float(cori.z) * 10.0 - seat_mm[2]
                        pr = dx * u[0] + dy * u[1] + dz * u[2]
                        d_perp = math.sqrt((dx - pr * u[0]) ** 2 + (dy - pr * u[1]) ** 2 + (dz - pr * u[2]) ** 2)
                        if d_perp > 0.50:
                            continue
                        cs0, cs1, _, _ = _project_bbox_cm_on_axis(fbb, seat_mm, u, e1, e2)
                    except Exception:
                        continue
                    if cs1 <= 0.0 or cs0 >= shank_len_mm:
                        continue
                    is_tapped_face = (
                        (tap_lo <= bore_d <= tap_hi)
                        or bool(getattr(f, "is_threaded", False))
                        or bool(getattr(obody, "has_internal_thread", False))
                        or (is_thread_hw and bore_d <= nominal_d_mm * 1.05)
                    )
                    if is_tapped_face:
                        bore_eng_spans.append((cs0, cs1))

            if bore_eng_spans:
                t0 = min(s[0] for s in bore_eng_spans)
                t1 = max(s[1] for s in bore_eng_spans)
                eng = max(0.0, min(shank_len_mm, t1) - max(0.0, t0))
                if eng > 0.01:
                    engagements.append((eng, opath))
            elif is_thread_hw:
                eng = max(0.0, min(shank_len_mm, bs1) - max(0.0, bs0))
                if eng > 0.01:
                    engagements.append((eng, opath))

        if engagements:
            total_eng = round(sum(e[0] for e in engagements), 3)
            min_req = round(1.0 * nominal_d_mm, 3)
            if total_eng < min_req - 1e-4:
                recv_body = engagements[-1][1]
                issues.append({
                    "fastener": flabel,
                    "kind": "insufficient_thread_engagement",
                    "severity": "fail",
                    "target_body": recv_body,
                    "engagement_mm": total_eng,
                    "nominal_d_mm": nominal_d_mm,
                    "min_required_mm": min_req,
                    "detail": (
                        f"Fastener '{flabel}' thread engagement into '{recv_body}' is {total_eng:.2f} mm "
                        f"(< 1.0D = {min_req:.2f} mm for nominal Ø{nominal_d_mm:g} mm)."
                    ),
                })

    verdict = "FAIL" if any(i.get("severity") == "fail" for i in issues) else "PASS"
    return {
        "checked": checked,
        "issues": issues,
        "verdict": verdict,
    }


from _audit_hygiene import (
    _NON_FASTENER_HOLE_PREFIXES,
    _NON_FASTENER_NAME_TOKENS,
    _FASTENER_HOLE_NAME_TOKENS,
    _LIP_COMBINE_PREFIXES,
    _AUX_BODY_PREFIXES,
    _FUSION_COMP_INSERT_NAME_RE,
    _parse_baseline_scope,
    _matches_baseline_occ,
    _rec_is_baseline,
    _is_fusion_native_comp_insert_name,
    _canonical_plane_sig_with_sign,
    _canonical_plane_sig,
    _sketch_plane_sig_with_sign,
    _sketch_plane_sig,
    _iter_extrude_profiles,
    _extrude_extent_sig,
    _extrude_fastener_circle_diameters_mm,
    _feature_faces_metrics,
    _collect_custom_components_recursive,
    _count_budget_features,
    _PIN_UNPIN_RE,
    _BLUEPRINT_FACE_ID_RE,
    _SUSPICIOUS_SHIM_RE,
    _LATE_ASSEMBLY_GROUP_TOKENS,
    _EARLY_INFRA_GROUP_TOKENS,
    _is_late_assembly_group,
    _is_early_infra_group,
    _is_non_canonical_assembly_rig,
    audit_parameter_bindings,
    _find_unused_master_datums,
    _check_body_appearance_override,
    TIMELINE_HYGIENE_LIST_KEYS,
    audit_timeline_hygiene,
)


def _match_cots_collision_waiver(
    entry: dict,
    involves_custom: bool,
    waived_cots_collisions: Optional[Sequence[dict]],
) -> Optional[str]:
    """Match a COTS-vs-COTS collision against explicit pre-existing Dirty waivers; NEVER waives custom geometry."""
    if involves_custom or not waived_cots_collisions:
        return None
    b1 = str(entry.get("body1") or "")
    b2 = str(entry.get("body2") or "")
    t1 = str(entry.get("top1") or "")
    t2 = str(entry.get("top2") or "")
    vol = float(entry.get("volume_mm3") or 0.0)

    t1_toks = _entity_path_tokens(b1, t1)
    t2_toks = _entity_path_tokens(b2, t2)

    for w in waived_cots_collisions:
        if not isinstance(w, dict):
            continue
        if w.get("preexisting_dirty") is False:
            continue
        reason = str(w.get("reason") or "").strip()
        if not reason:
            continue
        s1 = str(w.get("body1") or w.get("top1") or w.get("part1") or "").strip()
        s2 = str(w.get("body2") or w.get("top2") or w.get("part2") or "").strip()
        if not s1 or not s2:
            continue
        pair_ok = (
            (_selector_matches_tokens(s1, t1_toks) and _selector_matches_tokens(s2, t2_toks))
            or (_selector_matches_tokens(s1, t2_toks) and _selector_matches_tokens(s2, t1_toks))
        )
        if not pair_ok:
            continue
        max_v = w.get("max_volume_mm3")
        if max_v is not None and vol > float(max_v):
            continue
        dirty_v = w.get("dirty_volume_mm3")
        if dirty_v is not None and vol > (float(dirty_v) * 1.15 + 0.5):
            continue
        return reason
    return None


def _scan_out_of_date_references(
    doc: Any,
    active_remove_names: Optional[Sequence[str]] = None,
) -> List[dict]:
    """Scan `doc.allDocumentReferences` (direct + nested) for `isOutOfDate == True` X-Refs."""
    if doc is None:
        return []
    doc_name = str(getattr(doc, "name", "") or "")
    refs = None
    for attr_name in ("allDocumentReferences", "documentReferences"):
        try:
            cand = getattr(doc, attr_name, None)
            if cand is not None:
                refs = cand
                break
        except Exception:
            continue
    if refs is None:
        return []

    remove_names_low = [str(n).lower() for n in (active_remove_names or ()) if n]
    seen = set()
    stale: List[dict] = []
    try:
        cnt = int(refs.count) if hasattr(refs, "count") else len(refs)
    except Exception:
        return []

    for i in range(cnt):
        try:
            ref = refs.item(i) if hasattr(refs, "item") else refs[i]
        except Exception:
            continue
        try:
            if not bool(getattr(ref, "isOutOfDate", False)):
                continue
        except Exception:
            continue

        ref_doc_name = ""
        try:
            rd = getattr(ref, "referencedDocument", None)
            if rd is not None:
                ref_doc_name = str(getattr(rd, "name", "") or "")
        except Exception:
            pass
        df = None
        df_id = None
        latest_ver = None
        try:
            df = getattr(ref, "dataFile", None)
            if df is not None:
                if not ref_doc_name:
                    ref_doc_name = str(getattr(df, "name", "") or "")
                df_id = str(getattr(df, "id", "") or "") or None
                lv = getattr(df, "latestVersionNumber", None)
                if lv is not None:
                    latest_ver = int(lv)
        except Exception:
            pass

        parent_name = doc_name
        try:
            pd = getattr(ref, "parentDocument", None)
            if pd is not None:
                pn = str(getattr(pd, "name", "") or "")
                if pn:
                    parent_name = pn
        except Exception:
            pass

        ver = None
        try:
            v = getattr(ref, "version", None)
            if v is not None:
                ver = int(v)
        except Exception:
            pass

        is_direct = (not doc_name) or (parent_name == doc_name)
        dedup_key = (parent_name, ref_doc_name, ver)
        if dedup_key in seen:
            continue
        seen.add(dedup_key)

        ref_low = ref_doc_name.lower()
        hidden_by_remove = bool(
            is_direct and ref_low and any(ref_low in rn for rn in remove_names_low)
        )
        stale.append({
            "referenced_document": ref_doc_name or "<unnamed>",
            "parent_document": parent_name,
            "is_direct": is_direct,
            "version": ver,
            "latest_version": latest_ver,
            "data_file_id": df_id,
            "hidden_by_remove_feature": hidden_by_remove,
        })
    return stale


def _heal_stdio() -> None:
    try:
        from cad_sdk import heal_mcp_stdio
        heal_mcp_stdio()
    except Exception:
        pass


def audit(
    design,
    detailed: bool = False,
    interference_scope: str = "full",
    precollected: Optional[dict] = None,
    packet: Optional[dict] = None,
    waived_cots_collisions: Optional[Sequence[dict]] = None,
    waived_keepouts: Optional[Sequence[dict]] = None,
    strict_1to1_interference_waivers: Optional[Any] = None,
    strict_param_coverage: bool = False,
    require_brief: bool = False,
    require_explicit_materials: bool = False,
    stress_test_results: Optional[dict] = None,
) -> dict:
    """Run the in-process Principal-Engineer CAD audit and return a concise (default) or detailed report dict."""
    _heal_stdio()
    doc = design.parentDocument
    is_param = design.designType == adsk.fusion.DesignTypes.ParametricDesignType
    root = design.rootComponent
    try:
        is_saved = doc.dataFile is not None
    except Exception:
        is_saved = False

    brief = _read_design_brief(design)
    baseline_tl_end, baseline_occurrences = _parse_baseline_scope(brief)
    baseline_cots_findings: List[str] = []

    report = {
        "document": doc.name,
        "creation_id": doc.creationId,
        "saved_to_project": is_saved,
        "design_type": "Parametric" if is_param else "Direct",
        "units": design.unitsManager.defaultLengthUnits,
        "design_brief_declared": brief is not None,
        "user_parameters": [],
        "unused_user_parameters": [],
        "parameter_binding_audit": None,
        "semantic_param_mismatches": [],
        "suspicious_param_shims": [],
        "zero_fx_components": [],
        "unused_master_datums": [],
        "multiple_grounded_occurrences": [],
        "rule1_root_bodies": root.bRepBodies.count,
        "component_count": design.allComponents.count,
        "custom_materials_mass": [],
        "unassigned_default_material": [],
        "brief_material_mismatches": [],
        "brief_unmatched_custom_parts": [],
        "brief_stale_part_keys": [],
        "top_level_occurrences": [],
        "floating_occurrences": [],
        "unseated_hardware_occurrences": [],
        "clean_fingerprint": None,
        "hidden_occurrences": [],
        "hidden_custom_bodies": [],
        "sliver_or_surface_bodies": [],
        "timeline_count": 0,
        "timeline_leaf_count": 0,
        "timeline_groups": 0,
        "ungrouped_timeline_items": [],
        "duplicate_timeline_groups": [],
        "non_parametric_base_features": [],
        "imported_history_groups": {},
        "unhealthy_features": [],
        "imported_unhealthy_features": [],
        "banned_features": [],
        "parameterized_offset_faces": [],
        "snapshots": [],
        "move_or_copy_features": [],
        "kinematic_joints": [],
        "custom_scope": {
            "sketch_placement": {"BRepFace": 0, "OriginPlane": 0, "ConstructionPlane": 0, "Other": 0},
            "sketches_total": 0,
            "fully_constrained": 0,
            "fixed_sketch_entities": [],
            "spline_or_text_exempt": [],
            "unconstrained_sketches": [],
            "default_named": [],
            "offset_planes_per_comp": {},
            "feature_summary": {},
        },
        "checked_interference_bodies": 0,
        "interference_batches": 0,
        "interference_telemetry": {
            "skipped_disjoint_aabb": 0,
            "skipped_baseline_pairs": 0,
            "keepout_skipped_disjoint_aabb": 0,
            "keepout_skipped_baseline_pairs": 0,
        },
        "interferences": [],
        "fastener_crash_interferences": [],
        "fastener_stackup": None,
        "waived_cots_collisions": [],
        "waived_strict_1to1_interferences": [],
        "keepout_violations": [],
        "waived_keepout_violations": [],
        "keepout_zones_checked": 0,
        "intended_fit_candidates": [],
        "verified_hardware_fits_count": 0,
        "suspicious_fit_candidates": [],
        "internal_subassembly_overlaps": [],
        "coaxial_alignment": None,
        "clearance_checks": [],
        "clearance_violations": [],
        "out_of_date_references": [],
        "dfm_findings": [],
        "dfm_advisories": [],
        "check_errors": [],
        "verdict": "PASS",
        "fail_reasons": [],
        "new_design_fail_reasons": [],
        "baseline_cots_findings": baseline_cots_findings,
        "warnings": [],
    }
    cs = report["custom_scope"]

    # 1. Occurrences, anchoring, visibility & nested custom material/mass table (Medium accuracy cached per component)
    anchored = _anchored_top_occs(root)
    has_moving_names = False
    phys_cache = {}
    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        occ_is_baseline = bool(baseline_occurrences) and _matches_baseline_occ(occ.name, baseline_occurrences)
        if MOVING_KEYWORD_RE.search(occ.name) and not occ_is_baseline:
            has_moving_names = True
        if not occ.isLightBulbOn or not occ.isVisible:
            if not _is_ref_or_placeholder(occ.name, getattr(occ.component, "name", "")):
                if occ_is_baseline:
                    baseline_cots_findings.append(f"Baseline occurrence '{occ.name}' is hidden.")
                else:
                    report["hidden_occurrences"].append(occ.name)
            continue
        try:
            bb = occ.boundingBox
            occ_bb_mm = {
                "min": [round(bb.minPoint.x * 10, 2), round(bb.minPoint.y * 10, 2), round(bb.minPoint.z * 10, 2)],
                "max": [round(bb.maxPoint.x * 10, 2), round(bb.maxPoint.y * 10, 2), round(bb.maxPoint.z * 10, 2)],
            }
        except Exception:
            occ_bb_mm = None
        is_anchored = (_safe_entity_token(occ) or id(occ)) in anchored
        report["top_level_occurrences"].append({
            "name": occ.name,
            "linked": occ.isReferencedComponent,
            "grounded": occ.isGrounded,
            "anchored": is_anchored,
            "direct_bodies": occ.bRepBodies.count,
            "child_occs": occ.childOccurrences.count,
            "bbox_mm": occ_bb_mm,
        })
        if not is_anchored:
            if occ_is_baseline:
                baseline_cots_findings.append(f"Baseline occurrence '{occ.name}' is not anchored to root.")
            else:
                report["floating_occurrences"].append(occ.name)

    # R7: Walk ALL visible nested custom occurrences top-down (pruning linked/local COTS subtrees)
    live_custom_part_names: List[str] = []
    seen_custom_part_names = set()
    brief_parts = brief.get("parts", {}) if (isinstance(brief, dict) and isinstance(brief.get("parts"), dict)) else {}
    matched_brief_keys = set()

    for occ in _walk_custom_occs(root, visible_only=True):
        occ_bodies = getattr(occ, "bRepBodies", None)
        if occ_bodies is None or occ_bodies.count == 0:
            continue
        comp = occ.component
        cname = comp.name
        occ_fp = str(getattr(occ, "fullPathName", None) or occ.name or "")
        occ_is_baseline = bool(baseline_occurrences) and (
            _matches_baseline_occ(occ.name, baseline_occurrences)
            or _matches_baseline_occ(cname, baseline_occurrences)
            or any(_matches_baseline_occ(seg, baseline_occurrences) for seg in occ_fp.split("+"))
        )
        mat = getattr(comp, "material", None)
        mname = mat.name if mat else "None"
        ctok = _safe_entity_token(comp) or id(comp)
        cached_pp = phys_cache.get(ctok)
        if cached_pp is None:
            try:
                pp = comp.getPhysicalProperties(adsk.fusion.CalculationAccuracy.MediumCalculationAccuracy)
            except Exception:
                pp = getattr(comp, "physicalProperties", None)
            if pp is not None:
                cached_pp = (round(pp.mass * 1000.0, 2), pp.centerOfMass.copy())
            else:
                cached_pp = (0.0, None)
            phys_cache[ctok] = cached_pp
        mass_g, local_com = cached_pp
        if local_com is not None:
            com = local_com.copy()
            t2 = getattr(occ, "transform2", None)
            if t2 is not None:
                com.transformBy(t2)
            com_mm = [round(com.x * 10.0, 2), round(com.y * 10.0, 2), round(com.z * 10.0, 2)]
        else:
            com_mm = [0.0, 0.0, 0.0]
        report["custom_materials_mass"].append({
            "component": cname,
            "material": mname,
            "mass_g": mass_g,
            "com_mm": com_mm,
        })
        if occ_is_baseline:
            if mname == "Steel":
                baseline_cots_findings.append(f"Baseline occurrence '{occ.name}' has default 'Steel' material.")
            continue
        is_ref_part = _is_ref_or_placeholder(cname, occ.name, mname)
        if mname == "Steel" and not is_ref_part and cname not in report["unassigned_default_material"]:
            report["unassigned_default_material"].append(cname)
        if not is_ref_part and cname not in seen_custom_part_names:
            seen_custom_part_names.add(cname)
            live_custom_part_names.append(cname)
            if brief_parts:
                occ_base = occ.name.split(":")[0]
                matched_key = cname if cname in brief_parts else (occ_base if occ_base in brief_parts else None)
                if matched_key is not None:
                    matched_brief_keys.add(matched_key)
                    pspec = brief_parts[matched_key]
                    if isinstance(pspec, dict) and pspec.get("material"):
                        expected_mat = str(pspec["material"]).strip()
                        actual_mat = mname.strip()
                        if actual_mat.lower() != expected_mat.lower() and expected_mat.lower() not in actual_mat.lower():
                            report["brief_material_mismatches"].append({
                                "component": cname,
                                "expected_material": expected_mat,
                                "actual_material": actual_mat,
                            })
                else:
                    report["brief_unmatched_custom_parts"].append(cname)

    # Also match single-part Root bodies against brief_parts before computing stale keys
    if brief_parts:
        for bi in range(root.bRepBodies.count):
            rb = root.bRepBodies.item(bi)
            rb_name = getattr(rb, "name", "") or ""
            if rb_name in brief_parts:
                matched_brief_keys.add(rb_name)
        if getattr(root, "name", "") in brief_parts and root.bRepBodies.count > 0:
            matched_brief_keys.add(root.name)
        for bk in brief_parts.keys():
            if bk not in matched_brief_keys:
                report["brief_stale_part_keys"].append(bk)

    # Kinematic joint summary across root and all sub-assembly components
    seen_joint_keys = set()
    joint_comps = []
    seen_jcomp_ids = set()

    def _add_jcomp(c) -> None:
        if c is None:
            return
        cid = id(c)
        if cid not in seen_jcomp_ids:
            seen_jcomp_ids.add(cid)
            joint_comps.append(c)

    _add_jcomp(root)
    all_comps_for_joints = getattr(design, "allComponents", None)
    if all_comps_for_joints is not None:
        for ci in range(all_comps_for_joints.count):
            _add_jcomp(all_comps_for_joints.item(ci))

    def _walk_occ_comps(occ_coll) -> None:
        if occ_coll is None:
            return
        for oi in range(occ_coll.count):
            o = occ_coll.item(oi)
            _add_jcomp(getattr(o, "component", None))
            _walk_occ_comps(getattr(o, "childOccurrences", None))

    _walk_occ_comps(getattr(root, "occurrences", None))

    for jcomp in joint_comps:
        jc_name = getattr(jcomp, "name", "") or "Root"
        is_root_jcomp = jcomp is root
        for coll_name in ("joints", "asBuiltJoints"):
            coll = getattr(jcomp, coll_name, None)
            if coll is None:
                continue
            for ji in range(coll.count):
                j = coll.item(ji)
                if bool(getattr(j, "isSuppressed", False)):
                    continue
                jtok = _safe_entity_token(j) or id(j)
                if jtok in seen_joint_keys:
                    continue
                seen_joint_keys.add(jtok)
                jm = getattr(j, "jointMotion", None)
                mtype = jm.objectType.split("::")[-1] if jm else "Unknown"
                if "Rigid" not in mtype:
                    o1 = getattr(j, "occurrenceOne", None)
                    o2 = getattr(j, "occurrenceTwo", None)
                    jentry = {
                        "name": j.name,
                        "motion": mtype,
                        "pair": f"{o1.name if o1 else jc_name} <-> {o2.name if o2 else jc_name}",
                    }
                    if not is_root_jcomp:
                        jentry["component"] = jc_name
                    report["kinematic_joints"].append(jentry)

    # 2. Parameters & Timeline audit (single timeline walk cached for audit_timeline_hygiene!)
    timeline_cache: Optional[dict] = None
    active_remove_item_names: List[str] = []
    if is_param:
        user_param_names = set()
        ups = design.userParameters
        for i in range(ups.count):
            p = ups.item(i)
            user_param_names.add(p.name)
            report["user_parameters"].append({"name": p.name, "expr": p.expression, "comment": p.comment})
            if p.dependentParameters.count == 0:
                report["unused_user_parameters"].append(p.name)

        tl = design.timeline
        report["timeline_count"] = tl.count
        report["timeline_groups"] = tl.timelineGroups.count
        report["duplicate_timeline_groups"] = _detect_duplicate_timeline_groups(tl)
        imported = _imported_group_names(tl, design=design)
        report["imported_history_groups"] = imported
        feat_counts = Counter()
        offset_planes = Counter()
        tl_index_by_tok: Dict[str, int] = {}
        hygiene_global_unhealthy: List[dict] = []
        custom_tl_items: List[Tuple[str, str, Optional[str], str, bool, Optional[str]]] = []
        group_first_leaf_idx: Dict[str, int] = {}
        group_last_leaf_idx: Dict[str, int] = {}
        master_datum_toks: set = set()
        master_datum_names: set = set()
        baseline_tl_unhealthy = 0
        baseline_tl_ungrouped = 0

        for loc, item, grp_name in _iter_timeline(tl):
            tl_idx = report["timeline_leaf_count"]  # 0-based leaf index matching int(loc)
            report["timeline_leaf_count"] += 1
            if grp_name is not None:
                if grp_name not in group_first_leaf_idx:
                    group_first_leaf_idx[grp_name] = report["timeline_leaf_count"]
                group_last_leaf_idx[grp_name] = tl_idx
            try:
                ent = item.entity
            except Exception:
                ent = None
            tok = _safe_entity_token(ent)
            if tok:
                tl_index_by_tok[tok] = report["timeline_leaf_count"]
            etype = ent.objectType.split("::")[-1] if ent else "Unknown"
            in_custom_scope = grp_name not in imported
            is_baseline_tl = (baseline_tl_end > 0 and tl_idx < baseline_tl_end)
            try:
                _it_name_rm = str(getattr(item, "name", "") or "")
                if not bool(getattr(item, "isSuppressed", False)) and (
                    etype == "RemoveFeature" or "removeinstance" in _it_name_rm.lower()
                ):
                    active_remove_item_names.append(_it_name_rm)
            except Exception:
                pass

            hs = int(item.healthState)
            if hs not in (0, 3):
                if is_baseline_tl:
                    baseline_tl_unhealthy += 1
                    report["imported_unhealthy_features"].append({
                        "loc": loc,
                        "group": grp_name,
                        "name": item.name,
                        "type": etype,
                        "state": HEALTH_LABELS.get(hs, str(hs)),
                        "message": item.errorOrWarningMessage,
                        "baseline": True,
                    })
                else:
                    target = "unhealthy_features" if in_custom_scope else "imported_unhealthy_features"
                    report[target].append({
                        "loc": loc,
                        "group": grp_name,
                        "name": item.name,
                        "type": etype,
                        "state": HEALTH_LABELS.get(hs, str(hs)),
                        "message": item.errorOrWarningMessage,
                    })
                    if in_custom_scope:
                        hygiene_global_unhealthy.append({
                            "loc": loc,
                            "group": grp_name,
                            "name": getattr(item, "name", ""),
                            "type": etype,
                            "health": hs,
                            "message": getattr(item, "errorOrWarningMessage", ""),
                        })

            if not in_custom_scope:
                continue

            if is_baseline_tl:
                if grp_name is None and getattr(item, "parentGroup", None) is None:
                    baseline_tl_ungrouped += 1
                continue

            iname_raw = str(getattr(item, "name", "") or "")
            pg_is_none = (grp_name is None and getattr(item, "parentGroup", None) is None)
            custom_tl_items.append((loc, iname_raw, grp_name, etype, pg_is_none, tok))
            if grp_name and "master" in str(grp_name).lower() and "datum" in str(grp_name).lower():
                if tok:
                    master_datum_toks.add(tok)
                if iname_raw.strip():
                    master_datum_names.add(iname_raw.strip())

            if pg_is_none:
                report["ungrouped_timeline_items"].append({"loc": loc, "name": item.name, "type": etype})

            feat_counts[etype] += 1
            if DEFAULT_NAME_RE.match(item.name or ""):
                cs["default_named"].append({"loc": loc, "name": item.name, "type": etype})

            # Banned vs context-aware direct edits
            if etype == "Snapshot":
                report["snapshots"].append({"loc": loc, "name": item.name})
            elif etype in _ALWAYS_BANNED_DIRECT_EDIT_TYPES:
                report["banned_features"].append({
                    "loc": loc, "type": etype, "name": item.name,
                    "reason": f"{etype} banned on custom geometry — fix upstream sketch/feature.",
                })
            elif etype == "OffsetFacesFeature" and ent:
                of = adsk.fusion.OffsetFacesFeature.cast(ent)
                try:
                    expr = of.distance.expression if (of and of.distance) else ""
                    val_mm = abs(float(of.distance.value) * 10.0) if (of and of.distance) else 999.0
                except Exception:
                    expr = ""
                    val_mm = 999.0
                uses_fx = not user_param_names.isdisjoint(_IDENT_RE.findall(expr))
                if uses_fx and val_mm <= 1.0 + 1e-4:
                    report["parameterized_offset_faces"].append({
                        "loc": loc, "name": item.name, "expr": expr, "mm": round(val_mm, 3),
                    })
                else:
                    report["banned_features"].append({
                        "loc": loc, "type": etype, "name": item.name,
                        "reason": f"Unparameterized or >1.0 mm OffsetFaces (expr={expr!r}, {val_mm:.2f} mm) — encode clearance at source.",
                    })
            elif etype in ("MoveFeature", "CopyPasteBody"):
                report["move_or_copy_features"].append({"loc": loc, "type": etype, "name": item.name})
            elif etype == "BaseFeature":
                comp = getattr(ent, "parentComponent", None) if ent else None
                is_exempt = comp is not None and (
                    _has_comp_tag(comp, "local_cots_fallback") or _has_comp_tag(comp, "organic_seed_fallback")
                )
                if not is_exempt:
                    report["non_parametric_base_features"].append({
                        "loc": loc,
                        "name": item.name,
                        "component": comp.name if comp else "Root",
                    })
            elif etype == "ConstructionPlane" and ent:
                cp = adsk.fusion.ConstructionPlane.cast(ent)
                if cp and cp.definition and cp.definition.objectType.endswith("OffsetConstructionPlaneDefinition"):
                    cname = cp.component.name if cp.component else "Root"
                    offset_planes[cname] += 1
            elif etype == "Sketch" and ent:
                sk = adsk.fusion.Sketch.cast(ent)
                if not sk:
                    continue
                path = f"{sk.parentComponent.name if sk.parentComponent else 'Root'}/{sk.name}"
                cs["sketches_total"] += 1
                cs["sketch_placement"][_sketch_placement(sk)] += 1
                fixed_n = _check_fixed_sketch_entities(sk)
                if fixed_n > 0:
                    cs["fixed_sketch_entities"].append({"sketch": path, "fixed_count": fixed_n})
                try:
                    has_exempt = (
                        sk.sketchCurves.sketchFittedSplines.count > 0
                        or sk.sketchTexts.count > 0
                    )
                except Exception:
                    has_exempt = False
                try:
                    constrained = bool(sk.isFullyConstrained)
                except Exception:
                    constrained = False
                if constrained:
                    cs["fully_constrained"] += 1
                elif has_exempt:
                    cs["spline_or_text_exempt"].append(path)
                else:
                    cs["unconstrained_sketches"].append(path)

        if baseline_tl_ungrouped > 0:
            baseline_cots_findings.append(
                f"{baseline_tl_ungrouped} pre-existing ungrouped baseline timeline item(s) (< baseline_tl_end={baseline_tl_end}) excluded."
            )
        if baseline_tl_unhealthy > 0:
            baseline_cots_findings.append(
                f"{baseline_tl_unhealthy} pre-existing unhealthy baseline timeline item(s) (< baseline_tl_end={baseline_tl_end})."
            )
        cs["feature_summary"] = dict(feat_counts.most_common())
        cs["offset_planes_per_comp"] = dict(offset_planes)
        timeline_cache = {
            "imported": imported,
            "tl_index_by_tok": tl_index_by_tok,
            "tl_leaf_count": report["timeline_leaf_count"],
            "global_unhealthy": hygiene_global_unhealthy,
            "ungrouped_items": list(report["ungrouped_timeline_items"]),
            "custom_tl_items": custom_tl_items,
            "group_first_leaf_idx": group_first_leaf_idx,
            "group_last_leaf_idx": group_last_leaf_idx,
            "master_datum_toks": master_datum_toks,
            "master_datum_names": master_datum_names,
            "baseline_tl_end": baseline_tl_end,
            "baseline_occurrences": set(baseline_occurrences),
        }
        # R4 + R5: Per-part fx binding floor & semantic parameter role lint
        if ups.count > 0:
            pb = audit_parameter_bindings(design, baseline_occurrences=baseline_occurrences)
            report["parameter_binding_audit"] = pb
            report["semantic_param_mismatches"] = pb["semantic_param_mismatches"]
            report["suspicious_param_shims"] = pb["suspicious_param_shims"]
            report["zero_fx_components"] = pb["zero_fx_components"]

    # 3. Exact zero-intra-COTS B-Rep interference (occurrence-AABB + sweep-and-prune + Jordan-Brouwer cavity filter)
    keepout_records = []
    if precollected and precollected.get("body_records") is not None:
        records = precollected["body_records"]
        # R25: Upgrade precollected records inside top-level organizational containers so intra-container pairs are checked
        org_containers = {
            root_occs.item(oi).name
            for oi in range(root_occs.count)
            if _is_org_container_occ(root_occs.item(oi))
        }
        if org_containers:
            for rec in records:
                if rec.get("group_key"):
                    continue
                if rec.get("top") in org_containers and "+" in str(rec.get("path") or ""):
                    occ_segs = str(rec["path"]).split("/", 1)[0].split("+")
                    if len(occ_segs) >= 2:
                        gk = "+".join(occ_segs[:2])
                        rec["group_key"] = gk
                        rec["top"] = gk
        keepout_records = list(precollected.get("keepout_records") or [])
        if precollected.get("hidden_custom_bodies"):
            report["hidden_custom_bodies"].extend(precollected["hidden_custom_bodies"])
        if precollected.get("sliver_or_surface_bodies"):
            report["sliver_or_surface_bodies"].extend(precollected["sliver_or_surface_bodies"])
    else:
        records = _collect_all_solids(root, report, keepout_out=keepout_records)

    if baseline_occurrences:
        kept_hidden_bodies = []
        for hb in report["hidden_custom_bodies"]:
            occ_seg = str(hb).split("/", 1)[0]
            if _matches_baseline_occ(occ_seg, baseline_occurrences) or any(
                _matches_baseline_occ(seg, baseline_occurrences) for seg in occ_seg.split("+")
            ):
                baseline_cots_findings.append(f"Baseline hidden body '{hb}' excluded.")
            else:
                kept_hidden_bodies.append(hb)
        report["hidden_custom_bodies"] = kept_hidden_bodies

        kept_slivers = []
        for sl in report["sliver_or_surface_bodies"]:
            bpath = str(sl.get("body", "") if isinstance(sl, dict) else sl)
            occ_seg = bpath.split("/", 1)[0]
            if _matches_baseline_occ(occ_seg, baseline_occurrences) or any(
                _matches_baseline_occ(seg, baseline_occurrences) for seg in occ_seg.split("+")
            ):
                baseline_cots_findings.append(f"Baseline sliver/surface '{bpath}' excluded.")
            else:
                kept_slivers.append(sl)
        report["sliver_or_surface_bodies"] = kept_slivers

    report["keepout_zones_checked"] = len(keepout_records)
    ko_telemetry: Dict[str, int] = {"skipped_disjoint_aabb": 0, "skipped_baseline_pairs": 0}
    try:
        report["keepout_violations"] = check_keepout_violations(
            design,
            records,
            keepout_records,
            waived_keepouts=waived_keepouts,
            waived_out=report["waived_keepout_violations"],
            errors_out=report["check_errors"],
            baseline_occurrences=baseline_occurrences,
            telemetry_out=ko_telemetry,
        )
    except Exception as e:
        report["keepout_violations"] = []
        report["check_errors"].append({"check": "keepout_analysis", "error": str(e)})
    report["interference_telemetry"]["keepout_skipped_disjoint_aabb"] = ko_telemetry["skipped_disjoint_aabb"]
    report["interference_telemetry"]["keepout_skipped_baseline_pairs"] = ko_telemetry["skipped_baseline_pairs"]
    try:
        ci_res = check_interferences(
            design,
            interference_scope=interference_scope,
            body_records=records,
            strict_1to1_interference_waivers=strict_1to1_interference_waivers,
            waived_cots_collisions=waived_cots_collisions,
            baseline_occurrences=baseline_occurrences,
            errors_out=report["check_errors"],
        )
        report["checked_interference_bodies"] = ci_res["checked_bodies"]
        report["interference_batches"] = ci_res["batches"]
        report["interference_telemetry"]["skipped_disjoint_aabb"] = int(ci_res.get("skipped_disjoint_aabb", 0) or 0)
        report["interference_telemetry"]["skipped_baseline_pairs"] = int(ci_res.get("skipped_baseline_pairs", 0) or 0)
        if ci_res.get("skipped_baseline_pairs", 0) > 0:
            baseline_cots_findings.append(
                f"Skipped {ci_res['skipped_baseline_pairs']} intra-baseline COTS interference pair(s)."
            )
        for bk in (
            "interferences",
            "fastener_crash_interferences",
            "intended_fit_candidates",
            "internal_subassembly_overlaps",
            "waived_cots_collisions",
            "waived_strict_1to1_interferences",
        ):
            report[bk].extend(ci_res.get(bk) or ())
    except Exception as e:
        report["check_errors"].append({"check": "interference_analysis", "error": str(e)})
        report["warnings"].append(f"Interference check failed (fail-closed): {e}")

    # 3a. Mechanical fastener stack-up check (bearing face planarity, radial ledge, PCB tip termination, thread engagement)
    try:
        report["fastener_stackup"] = audit_fastener_stackup(design, body_records=records, brief=brief)
    except Exception as e:
        report["fastener_stackup"] = {"checked": 0, "issues": [], "verdict": "PASS"}
        report["check_errors"].append({"check": "fastener_stackup", "error": str(e)})

    # 3b. Enforce declared `brief["clearances"]`, seated hardware contact-graph check & static DFM scan
    _mm_mgr = adsk.core.Application.get().measureManager if adsk is not None else None

    def _measure_rec_dist_cm(r1, r2):
        if _mm_mgr is None:
            return None
        res = _mm_mgr.measureMinimumDistance(r1["body"], r2["body"])
        return float(res.value) if res is not None else None

    try:
        raw_unseated = find_unseated_hardware(
            records,
            measure_min_dist_cm=_measure_rec_dist_cm,
            pad_cm=0.05,
            errors_out=report["check_errors"],
        )
        if baseline_occurrences:
            kept_unseated = []
            for u in raw_unseated:
                uocc = str(u.get("occurrence") or "")
                upath = str(u.get("path") or "").split("/", 1)[0]
                if _matches_baseline_occ(uocc, baseline_occurrences) or _matches_baseline_occ(upath, baseline_occurrences):
                    baseline_cots_findings.append(f"Baseline unseated hardware '{uocc}' excluded.")
                else:
                    kept_unseated.append(u)
            report["unseated_hardware_occurrences"] = kept_unseated
        else:
            report["unseated_hardware_occurrences"] = raw_unseated
    except Exception as e:
        report["unseated_hardware_occurrences"] = []
        report["check_errors"].append({"check": "unseated_hardware", "error": str(e)})
    custom_recs = [r for r in records if r.get("is_custom")]
    report["clean_fingerprint"] = _compute_clean_fingerprint_from_records(
        doc.name,
        doc.creationId,
        report["timeline_count"],
        custom_recs,
    )

    # Partition intended_fit_candidates into verified coaxial fits vs suspicious fits
    verified_fits = 0
    suspicious_fits = []
    for fit in report["intended_fit_candidates"]:
        ov_frac = float(fit.get("overlap_frac") or 0.0)
        if ov_frac <= 0.18:
            verified_fits += 1
        else:
            suspicious_fits.append(fit)
    report["verified_hardware_fits_count"] = verified_fits
    report["suspicious_fit_candidates"] = suspicious_fits

    # Coaxial alignment matrix across custom bores & COTS fasteners (reusing already-collected `records`)
    try:
        c_cyls, hw_cyls = _collect_live_cylinders_for_coaxial(root, body_records=records)
        report["coaxial_alignment"] = build_coaxial_alignment_matrix(c_cyls, cots_cylinders=hw_cyls)
    except Exception as e:
        report["coaxial_alignment"] = None
        report["check_errors"].append({"check": "coaxial_alignment", "error": str(e)})

    try:
        clr_checks, clr_violations = _evaluate_brief_clearances(root, brief)
    except Exception as e:
        clr_checks, clr_violations = [], []
        report["check_errors"].append({"check": "brief_clearances", "error": str(e)})
    report["clearance_checks"] = clr_checks
    report["clearance_violations"] = clr_violations
    report["dfm_findings"] = _static_dfm_scan(root, brief, body_records=records)

    # R31: Always preserve waived/advisory DFM findings in `dfm_advisories` and flag blanket 100% overrides
    dfm_advisories = [
        dict(f)
        for f in report["dfm_findings"]
        if f.get("waived_1to1") or f.get("severity") == "ADVISORY"
    ]
    strict_overrides_set = _parse_strict_1to1_overrides(brief)
    if strict_overrides_set and live_custom_part_names:
        covered_parts = []
        for pname in live_custom_part_names:
            pspec = brief_parts.get(pname) if isinstance(brief_parts, dict) else None
            if (pname.lower() in strict_overrides_set) or (
                isinstance(pspec, dict) and bool(pspec.get("waive_fdm_overhangs", False))
            ):
                covered_parts.append(pname)
        if len(covered_parts) == len(live_custom_part_names):
            dfm_advisories.append({
                "kind": "blanket_strict_1to1_override",
                "severity": "ADVISORY",
                "covered_parts": sorted(covered_parts),
                "total_custom_parts": len(live_custom_part_names),
                "msg": (
                    f"strict_1to1_overrides blankets 100% of custom parts "
                    f"({len(covered_parts)}/{len(live_custom_part_names)}); verify per-part waivers are genuinely Dirty-baseline 1:1 geometry."
                ),
            })
    report["dfm_advisories"] = dfm_advisories

    report["timeline_hygiene"] = (
        audit_timeline_hygiene(design, packet=packet, check_global=True, timeline_cache=timeline_cache)
        if is_param
        else {"verdict": "PASS", "reasons": []}
    )
    report["unused_master_datums"] = list((report["timeline_hygiene"] or {}).get("unused_master_datums") or [])
    report["multiple_grounded_occurrences"] = list((report["timeline_hygiene"] or {}).get("multiple_grounded_occurrences") or [])
    # Flag default-named custom solid bodies (e.g. "Body1") in cs["default_named"]
    for rec in records:
        if rec.get("is_custom") and not (baseline_occurrences and _rec_is_baseline(rec, baseline_occurrences)):
            body_obj = rec.get("body")
            bname = str(getattr(body_obj, "name", "") or rec.get("path", "").rsplit("/", 1)[-1])
            if bname and DEFAULT_NAME_RE.match(bname):
                cs["default_named"].append(f"{rec.get('occ_name', '')}/{bname}")

    report["out_of_date_references"] = _scan_out_of_date_references(doc, active_remove_item_names)

    # 4. Harmonized FAIL gates (both structured `failures` with remediation + summary `fail_reasons` + partitioned `new_design_fail_reasons`)
    fr = report["fail_reasons"]
    new_fr = report["new_design_fail_reasons"]
    failures = []
    custom_group_keys = {_rec_group_key(r) for r in records if r.get("is_custom") and not (baseline_occurrences and _rec_is_baseline(r, baseline_occurrences))}

    def _entry_is_baseline_only(entry: dict) -> bool:
        t1 = str(entry.get("top1") or str(entry.get("body1") or "").split("/", 1)[0])
        t2 = str(entry.get("top2") or str(entry.get("body2") or "").split("/", 1)[0])
        if baseline_occurrences and _matches_baseline_occ(t1, baseline_occurrences) and _matches_baseline_occ(t2, baseline_occurrences):
            return True
        if (t1 not in custom_group_keys) and (t2 not in custom_group_keys):
            # Neither body is a custom part; check if both are baseline/COTS (e.g. pre-existing COTS-vs-COTS)
            if baseline_occurrences and (_matches_baseline_occ(t1, baseline_occurrences) or _matches_baseline_occ(t2, baseline_occurrences)):
                return True
        return False

    def _fail(check_id: str, measured, limit, summary: str, remediation: str, *, is_new_design: bool = True):
        fr.append(summary)
        if is_new_design:
            new_fr.append(summary)
        else:
            baseline_cots_findings.append(summary)
        failures.append({
            "check_id": check_id,
            "measured": measured,
            "limit": limit,
            "remediation": remediation,
        })

    if not is_param:
        _fail("design_type_parametric", "Direct", "Parametric",
              "Design is Direct Modeling, not Parametric.",
              "Enable Design History (ParametricDesignType).")
    if report["unhealthy_features"]:
        n = len(report["unhealthy_features"])
        _fail("timeline_health", n, 0,
              f"{n} unhealthy custom timeline item(s).",
              "Repair Warning/Error timeline nodes and verify with sdk.assert_healthy().")
    if report["out_of_date_references"]:
        n = len(report["out_of_date_references"])
        sample = [
            f"{r['referenced_document']} (v{r['version']} in {r['parent_document']}"
            f"{', RemoveInstance-hidden' if r.get('hidden_by_remove_feature') else ''})"
            for r in report["out_of_date_references"][:4]
        ]
        _fail("out_of_date_references", n, 0,
              f"{n} out-of-date linked X-Ref(s): {sample}.",
              "Run cad_cleanup.update_out_of_date_references(design) (temporarily suppressing matching RemoveInstance features when needed; update & save stale nested child X-Ref docs first).")
    if report["timeline_leaf_count"] >= 6 and report["ungrouped_timeline_items"]:
        n = len(report["ungrouped_timeline_items"])
        sample = [u["name"] for u in report["ungrouped_timeline_items"][:6]]
        _fail("ungrouped_timeline", n, 0,
              f"{n} ungrouped custom timeline item(s): {sample}.",
              "Group contiguous features with sdk.safe_group_timeline(..., collapse=True); fold 1-item tail nodes into adjacent group.")
    if report["duplicate_timeline_groups"]:
        n = len(report["duplicate_timeline_groups"])
        _fail("duplicate_timeline_groups", n, 0,
              f"{n} duplicate/overlapping TimelineGroup(s): {report['duplicate_timeline_groups'][:4]}.",
              "Remove duplicate/overlapping timeline groups so each feature belongs to one group.")
    if report["non_parametric_base_features"]:
        n = len(report["non_parametric_base_features"])
        sample = [b["name"] for b in report["non_parametric_base_features"][:6]]
        _fail("non_parametric_base_features", n, 0,
              f"{n} non-parametric BaseFeature(s): {sample}.",
              "Rebuild custom solids parametrically via sketches and sdk.* verbs.")
    if report["banned_features"]:
        n = len(report["banned_features"])
        _fail("banned_direct_edits", n, 0,
              f"{n} banned direct-edit feature(s) (DeleteFace/DirectEdit/ReplaceFace or unparameterized/>1mm OffsetFaces).",
              "Fix upstream sketches/features; use sdk.add_interlocking_lip() or sdk.offset_faces_param() (<=1mm fx-bound).")
    if report["snapshots"]:
        n = len(report["snapshots"])
        _fail("position_snapshots", n, 0,
              f"{n} Position Snapshot(s) found.",
              "Delete Snapshots; model at Identity and wire sdk.add_as_built_joint() in Assembly Joints.")
    if report["interferences"]:
        n = len(report["interferences"])
        all_base_only = all(_entry_is_baseline_only(e) for e in report["interferences"])
        _fail("solid_interferences", n, 0,
              f"{n} cross-component solid interference(s).",
              "Resolve collisions at driving sketch/stack-up parameter and verify via sdk.assert_clearance().",
              is_new_design=not all_base_only)
    if report["fastener_crash_interferences"]:
        n = len(report["fastener_crash_interferences"])
        all_base_only = all(_entry_is_baseline_only(e) for e in report["fastener_crash_interferences"])
        _fail("fastener_crashes", n, 0,
              f"{n} fastener/hardware crash(es) (>25% vol or un-drilled wall).",
              "Drill clearance/counterbore/tapped holes via sdk.add_*_holes() or fix stack-up length.",
              is_new_design=not all_base_only)
    fs = report.get("fastener_stackup") or {}
    fs_fails = [i for i in (fs.get("issues") or []) if i.get("severity") == "fail"]
    if fs_fails:
        n = len(fs_fails)
        sample = [f"{i.get('fastener')}:{i.get('kind')}" for i in fs_fails[:5]]
        _fail("fastener_stackup", n, 0,
              f"{n} fastener stack-up violation(s): {sample}.",
              "Ensure every bolt head seats on a perpendicular planar face with >=0.50 mm radial bearing ledge (or washer), never terminates inside a PCB, and achieves >=1.0D thread engagement.")
    if report["keepout_violations"]:
        n = len(report["keepout_violations"])
        sample = [f"{k['intruder']}->{k['keepout']} ({k['volume_mm3']} mm3)" for k in report["keepout_violations"][:4]]
        _fail("keepout_violations", n, 0,
              f"{n} keep-out/no-go/cutaway zone intrusion(s): {sample}.",
              "Relieve intruding solid geometry outside KEEP_OUT / NO GO / CUTAWAY / FOV volumes.")
    if report["clearance_violations"]:
        n = len(report["clearance_violations"])
        _fail("brief_clearances", n, 0,
              f"{n} DesignBrief clearance violation(s): {report['clearance_violations'][:4]}.",
              "Adjust driving fx clearance parameter until measureMinimumDistance passes.")
    if cs["fixed_sketch_entities"]:
        n = len(cs["fixed_sketch_entities"])
        _fail("fixed_sketch_cheats", n, 0,
              f"Banned isFixed=True in {n} sketch(es).",
              "Remove isFixed=True, constrain to Level-0/1 datums, verify via sdk.finish_sketch().")
    if cs["unconstrained_sketches"]:
        n = len(cs["unconstrained_sketches"])
        _fail("unconstrained_sketches", n, 0,
              f"{n} unconstrained custom sketch(es): {cs['unconstrained_sketches'][:6]}.",
              "Fully constrain sketches with H/V, coincident, and fx dims (sdk.finish_sketch()).")
    if report["floating_occurrences"]:
        n = len(report["floating_occurrences"])
        _fail("floating_occurrences", n, 0,
              f"{n} floating occurrence(s).",
              "Ground base chassis and anchor all occurrences via Joints/AsBuiltJoints/RigidGroups.")
    if report["unseated_hardware_occurrences"]:
        n = len(report["unseated_hardware_occurrences"])
        sample = [u["occurrence"] for u in report["unseated_hardware_occurrences"][:6]]
        _fail("unseated_hardware_occurrences", n, 0,
              f"{n} unseated hardware occ(s) (>0.5 mm from structure): {sample}.",
              "Re-place linked hardware via sdk.rehydrate_cots_manifest() or seat fasteners onto mating faces.")
    if report["hidden_occurrences"] or report["hidden_custom_bodies"]:
        nh = len(report["hidden_occurrences"]) + len(report["hidden_custom_bodies"])
        _fail("hidden_geometry", nh, 0,
              f"{len(report['hidden_occurrences'])} hidden occ(s) and {len(report['hidden_custom_bodies'])} hidden custom body(ies).",
              "Unhide active parts or remove obsolete bodies (prefix keep-outs with REF_/KEEP_OUT_).")
    if report["rule1_root_bodies"] > 0 and root.occurrences.count >= 1:
        _fail("rule1_root_bodies", report["rule1_root_bodies"], 0,
              f"Rule #1: {report['rule1_root_bodies']} stray Root body(ies) in multi-part assembly.",
              "Promote Root bodies via sdk.promote_body_to_component() before adding fasteners/joints.")
    if report["sliver_or_surface_bodies"]:
        n = len(report["sliver_or_surface_bodies"])
        _fail("sliver_or_surface_bodies", n, 0,
              f"{n} micro-sliver (<10 mm³) or open surface body(ies).",
              "Fix cut/split alignment or prefix construction surfaces with SRF_.")
    if report["brief_material_mismatches"]:
        n = len(report["brief_material_mismatches"])
        sample = [f"{m['component']}: {m['actual_material']} != {m['expected_material']}" for m in report["brief_material_mismatches"][:4]]
        _fail("brief_material_mismatch", n, 0,
              f"{n} material mismatch(es) vs DesignBrief: {sample}.",
              "Assign materials via sdk.assign_material(..., strict=True).")
    if report["brief_unmatched_custom_parts"] or report["brief_stale_part_keys"]:
        n = len(report["brief_unmatched_custom_parts"]) + len(report["brief_stale_part_keys"])
        _fail("brief_part_name_mismatch", n, 0,
              f"DesignBrief['parts'] mismatch: unmatched live custom parts={report['brief_unmatched_custom_parts'][:4]}, stale brief keys={report['brief_stale_part_keys'][:4]}.",
              "Keep DesignBrief['parts'] keys synchronized with live custom component names so DFM/material gates never silently skip renamed parts.")
    if report["semantic_param_mismatches"]:
        n = len(report["semantic_param_mismatches"])
        sample = [f"{m['component']}:{m['user_param']}->{m['created_by_type']}({m['role']})" for m in report["semantic_param_mismatches"][:4]]
        _fail("semantic_param_mismatches", n, 0,
              f"{n} semantic fx parameter role mismatch(es): {sample}.",
              "Bind fillet params only to fillet/radius roles, chamfer params only to chamfer roles, and wall_t only to structural thickness/extrude roles.")
    if strict_param_coverage and report["zero_fx_components"]:
        n = len(report["zero_fx_components"])
        _fail("zero_fx_components", n, 0,
              f"{n} custom component(s) have 0 fx-bound model parameters: {report['zero_fx_components'][:6]}.",
              "Drive key custom-part dimensions from userParameters via fx expressions.")
    hard_dfm = [f for f in report["dfm_findings"] if f.get("severity") == "FAIL"]
    if hard_dfm:
        n = len(hard_dfm)
        sample = [f"{f.get('part')}:{f.get('kind')}" for f in hard_dfm[:4]]
        _fail("fdm_air_bridged_or_overhang", n, 0,
              f"{n} FDM printability failure(s): {sample}.",
              "Remove elevated horizontal ceilings / >45° overhangs (45° ramps, print-Z split, or 0.2 mm sacrificial CB) or waive in brief['strict_1to1_overrides'].")
    coax = report.get("coaxial_alignment") or {}
    if coax.get("misaligned_count", 0) > 0:
        n = coax["misaligned_count"]
        sample = coax.get("misaligned_pairs", [])[:3]
        _fail("coaxial_hole_misalignment", n, 0,
              f"{n} misaligned coaxial bore/fastener pair(s) (0.05..2.5 mm): {sample}.",
              "Project mating bolt centers from one driver sketch/face so bores align <=0.05 mm.")
    hyg = report.get("timeline_hygiene") or {}
    if hyg.get("expanded_groups"):
        n = len(hyg["expanded_groups"])
        _fail("expanded_timeline_groups", n, 0,
              f"{n} expanded TimelineGroup(s): {[g['name'] for g in hyg['expanded_groups'][:6]]}.",
              "Collapse every TimelineGroup via sdk.safe_group_timeline(..., collapse=True).")
    if hyg.get("coplanar_duplicate_cuts"):
        n = len(hyg["coplanar_duplicate_cuts"])
        _fail("coplanar_duplicate_extrudes", n, 0,
              f"{n} redundant coplanar sketch+extrude group(s): {[(c['component'], c['features'][:3]) for c in hyg['coplanar_duplicate_cuts'][:4]]}.",
              "Consolidate coplanar same-depth profiles into ONE sketch and ONE extrude.")
    if hyg.get("extruded_fastener_holes"):
        n = len(hyg["extruded_fastener_holes"])
        sample = [h["component"] + "/" + h["feature"] for h in hyg["extruded_fastener_holes"][:5]]
        _fail("extruded_fastener_holes", n, 0,
              f"{n} extruded circular fastener/CB hole feature(s): {sample}.",
              "Replace circular cut extrudes with native HoleFeatures (sdk.add_simple_holes / add_counterbored_holes / add_tapped_holes).")
    if hyg.get("hand_modeled_fasteners"):
        n = len(hyg["hand_modeled_fasteners"])
        sample = [h["component"] for h in hyg["hand_modeled_fasteners"][:5]]
        _fail("hand_modeled_fasteners", n, 0,
              f"{n} hand-modeled standard fastener component(s): {sample}.",
              "Insert standard fasteners from Fusion's 'Standard Components' library via sdk.insert_standard_fastener(...), or waive genuinely custom hardware via sdk.tag_component(comp, 'custom_fastener', reason) / brief['parts'][name]['custom_fastener'].")
    if hyg.get("duplicate_construction_planes"):
        n = len(hyg["duplicate_construction_planes"])
        _fail("duplicate_construction_planes", n, 0,
              f"{n} duplicate coplanar ConstructionPlane set(s): {[(d['component'], d['planes'][:3]) for d in hyg['duplicate_construction_planes'][:4]]}.",
              "Delete duplicate coplanar ConstructionPlanes and reuse one datum or start_offset_expr.")
    if hyg.get("high_plane_ratio_components"):
        n = len(hyg["high_plane_ratio_components"])
        _fail("construction_plane_spam", n, 0,
              f"{n} component(s) exceed local ConstructionPlane budget: {[(h['component'], h['construction_planes'], h['plane_limit']) for h in hyg['high_plane_ratio_components'][:4]]}.",
              "Sketch on Origin planes, Master Datums, BRepFaces, or use extrude start_offset_expr instead of per-feature offset planes.")
    if hyg.get("mirror_duplicate_features"):
        n = len(hyg["mirror_duplicate_features"])
        _fail("mirror_duplicate_features", n, 0,
              f"{n} asymmetric mirror-duplicate feature pair(s): {[(m['component'], m['features']) for m in hyg['mirror_duplicate_features'][:4]]}.",
              "Model one half and mirror with sdk.mirror_features(...) or use one symmetric sketch.")
    if hyg.get("aux_cutter_combines"):
        n = len(hyg["aux_cutter_combines"])
        sample = [a["component"] + "/" + a["feature"] for a in hyg["aux_cutter_combines"][:4]]
        _fail("aux_cutter_combines", n, 0,
              f"{n} single-body auxiliary-cutter CombineFeature(s): {sample}.",
              "Replace throwaway cutter-body CombineFeature hacks with chamfers, drafts, or clean sketch profiles.")
    if hyg.get("feature_budget_exceeded"):
        n = len(hyg["feature_budget_exceeded"])
        sample = [f"{f['component']}:{f['clean_features']}>{f['limit']}" for f in hyg["feature_budget_exceeded"][:4]]
        _fail("feature_budget_exceeded", n, 0,
              f"{n} component(s) exceed feature budget: {sample}.",
              "Consolidate coplanar sketches, mirror symmetric features, and avoid per-feature offset planes.")
    if hyg.get("timeline_group_order_violations"):
        n = len(hyg["timeline_group_order_violations"])
        sample = [(v["group"], v["appears_after"]) for v in hyg["timeline_group_order_violations"][:4]]
        _fail("timeline_group_order_violations", n, 0,
              f"{n} custom-part timeline group(s) appear after assembly/COTS stage: {sample}.",
              "Order timeline groups: Master Datums -> Sub-Assemblies -> Custom Parts -> Purchased Hardware -> Assembly Fasteners -> Assembly Joints.")
    if hyg.get("pin_unpin_transients"):
        n = len(hyg["pin_unpin_transients"])
        sample = [p["name"] for p in hyg["pin_unpin_transients"][:5]]
        _fail("pin_unpin_transients", n, 0,
              f"{n} Pin/Unpin transient timeline item(s): {sample}.",
              "Keep at most 1 grounded base occurrence pin inside its group; remove Unpin and extra Pin transients.")
    if hyg.get("multiple_grounded_occurrences"):
        n = len(hyg["multiple_grounded_occurrences"])
        _fail("multiple_grounded_occurrences", n, 1,
              f"{n} grounded root occurrence(s) (max 1): {hyg['multiple_grounded_occurrences'][:5]}.",
              "Ground ONLY the single base occurrence and anchor all other occurrences via RigidGroup / AsBuiltJoint / Joint.")
    if hyg.get("untrimmed_timeline_names"):
        n = len(hyg["untrimmed_timeline_names"])
        sample = [u["name"] for u in hyg["untrimmed_timeline_names"][:5]]
        _fail("untrimmed_timeline_names", n, 0,
              f"{n} timeline/group name(s) have leading/trailing whitespace: {sample}.",
              "Trim leading and trailing spaces from all timeline group and feature names.")
    if hyg.get("non_canonical_group_names"):
        n = len(hyg["non_canonical_group_names"])
        sample = [g["name"] for g in hyg["non_canonical_group_names"][:4]]
        _fail("non_canonical_group_names", n, 0,
              f"{n} non-canonical timeline group name(s): {sample}.",
              "Rename 'Assembly Rig' to canonical 'Assembly Joints'.")
    if hyg.get("blueprint_face_id_names"):
        n = len(hyg["blueprint_face_id_names"])
        sample = [b["name"] for b in hyg["blueprint_face_id_names"][:5]]
        _fail("blueprint_face_id_names", n, 0,
              f"{n} feature/timeline name(s) expose raw blueprint face IDs (F##): {sample}.",
              "Use semantic engineering feature names instead of raw blueprint face IDs.")
    if hyg.get("feature_name_type_mismatches"):
        n = len(hyg["feature_name_type_mismatches"])
        sample = [f"{m['component']}/{m['feature']}" for m in hyg["feature_name_type_mismatches"][:4]]
        _fail("feature_name_type_mismatches", n, 0,
              f"{n} feature name vs type mismatch(es): {sample}.",
              "Use native ChamferFeature/FilletFeature or explicitly annotate emulated cuts with 'Emul'/'Cut'.")
    if hyg.get("body_appearance_overrides"):
        n = len(hyg["body_appearance_overrides"])
        sample = [f"{a['component']}/{a['body']}" for a in hyg["body_appearance_overrides"][:4]]
        _fail("body_appearance_overrides", n, 0,
              f"{n} custom body(ies) override material appearance: {sample}.",
              "Clear body-level appearance overrides so bodies inherit their assigned physical material appearance.")
    if report["check_errors"]:
        n = len(report["check_errors"])
        sample = [f"{ce['check']}: {ce['error'][:80]}" for ce in report["check_errors"][:4]]
        _fail("audit_check_errors", n, 0,
              f"{n} core audit check(s) raised runtime errors (fail-closed): {sample}.",
              "Inspect failing geometry/API exception and re-run audit until every check executes cleanly.")
    if report["suspicious_fit_candidates"]:
        n = len(report["suspicious_fit_candidates"])
        sample = [f"{s.get('body1')} vs {s.get('body2')} ({s.get('overlap_frac')})" for s in report["suspicious_fit_candidates"][:4]]
        _fail("suspicious_fit_candidates", n, 0,
              f"{n} suspicious hardware fit overlap(s) (>18% overlap fraction): {sample}.",
              "Verify clearance/tap hole sizing or seat hardware accurately so unintended overlap is eliminated.")
    if require_brief and not report["design_brief_declared"]:
        _fail("missing_design_brief", 0, 1,
              "DesignBrief is missing (required for sign-off).",
              "Call sdk.declare_brief() in Stage 0 with parts, materials, processes, and clearances.")
    if require_explicit_materials and report["unassigned_default_material"]:
        n = len(report["unassigned_default_material"])
        _fail("unassigned_default_material", n, 0,
              f"{n} custom part(s) still have default 'Steel' material: {report['unassigned_default_material'][:6]}.",
              "Assign explicit physical materials via sdk.assign_material(..., strict=True).")
    if isinstance(stress_test_results, dict):
        st_verdict = str(stress_test_results.get("verdict") or "").upper()
        st_fails = stress_test_results.get("failures") or stress_test_results.get("failed_cases") or []
        if (st_verdict and st_verdict != "PASS") or st_fails:
            _fail("param_stress_test_failed", len(st_fails) or st_verdict, 0,
                  f"Parameter stress test failed (verdict={st_verdict or 'FAIL'}, failures={len(st_fails)}).",
                  "Fix fragile sketch/feature dependencies so ±15% parameter sweeps regenerate cleanly.")
    report["failures"] = failures

    # 5. Harmonized WARN list
    w = report["warnings"]
    if not report["design_brief_declared"]:
        w.append("No DesignBrief persisted (call sdk.declare_brief in Stage 0).")
    if report["dfm_findings"]:
        w.append(f"{len(report['dfm_findings'])} static B-Rep DFM finding(s).")
    if any(a.get("kind") == "blanket_strict_1to1_override" for a in report["dfm_advisories"]):
        w.append("strict_1to1_overrides blankets 100% of custom parts; verify per-part waivers.")
    if cs["default_named"]:
        w.append(f"{len(cs['default_named'])} default-named timeline/body item(s).")
    if report["parameterized_offset_faces"]:
        w.append(f"{len(report['parameterized_offset_faces'])} parameterized OffsetFaces clearance(s).")
    if report["intended_fit_candidates"]:
        w.append(f"{len(report['intended_fit_candidates'])} hardware fit overlap(s) — confirm thread/insert/press fit.")
    if report["move_or_copy_features"]:
        w.append(f"{len(report['move_or_copy_features'])} custom MoveFeature/CopyPasteBody item(s).")
    if report["unused_user_parameters"]:
        w.append(f"{len(report['unused_user_parameters'])} unused fx param(s): {report['unused_user_parameters'][:8]}.")
    if report["suspicious_param_shims"]:
        w.append(f"{len(report['suspicious_param_shims'])} fx expression(s) contain >=3-decimal shim offsets.")
    if (not strict_param_coverage) and report["zero_fx_components"]:
        w.append(f"{len(report['zero_fx_components'])} custom component(s) have 0 fx-bound parameters: {report['zero_fx_components'][:6]}.")
    if report["unused_master_datums"]:
        w.append(f"{len(report['unused_master_datums'])} unused root Master Datum plane(s): {[d['name'] for d in report['unused_master_datums'][:6]]}.")
    if report["unassigned_default_material"]:
        w.append(f"Default 'Steel' on custom part(s): {report['unassigned_default_material']}.")
    if has_moving_names and not report["kinematic_joints"]:
        w.append("Moving-part names present with 0 non-rigid kinematic joints.")
    if report["imported_history_groups"]:
        w.append(f"{len(report['imported_history_groups'])} local-insert history group(s); prefer linked inserts.")
    if report["imported_unhealthy_features"]:
        msg = f"{len(report['imported_unhealthy_features'])} unhealthy item(s) in imported COTS history."
        w.append(msg)
        if not any("unhealthy" in f and "baseline" in f for f in baseline_cots_findings):
            baseline_cots_findings.append(msg)
    if report["waived_cots_collisions"]:
        msg = f"{len(report['waived_cots_collisions'])} pre-existing COTS-vs-COTS collision(s) waived."
        w.append(msg)
        baseline_cots_findings.append(msg)
    if report["waived_strict_1to1_interferences"]:
        w.append(f"{len(report['waived_strict_1to1_interferences'])} Dirty-baseline 1:1 interference(s) waived.")
    if report["waived_keepout_violations"]:
        w.append(f"{len(report['waived_keepout_violations'])} keep-out zone intrusion(s) waived.")

    if fr:
        report["verdict"] = "FAIL"
    report["cleanup_triage"] = classify_cleanup_triage(report)
    if not detailed:
        concise = build_concise_report(report)
        concise["cleanup_triage"] = report["cleanup_triage"]
        return concise
    return report




def run(_context: str = "", detailed: bool = False):
    _heal_stdio()
    app = adsk.core.Application.get()
    doc = app.activeDocument
    if not doc:
        print(json.dumps({"error": "No active document"}, separators=(",", ":")))
        return
    design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    if not design:
        print(json.dumps({"error": "Active document is not a Fusion Design"}, separators=(",", ":")))
        return
    out = audit(design, detailed=detailed)
    print(json.dumps(out, separators=(",", ":")))

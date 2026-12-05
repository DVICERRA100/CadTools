"""
Read-only Principal-Engineer Autodesk Fusion CAD auditor (v2 — harmonized with cad_sdk & fusion-cad-review).

Execute inside Fusion via MCP (`readOnly: true`) or Fusion Scripts & Add-ins.
Outputs bounded, actionable JSON covering:
  1. Persisted DesignBrief (`design.attributes`) & per-component material/mass table
  2. Timeline health across every leaf (including inside collapsed timeline groups) + banned Snapshots/DeleteFace/unparameterized OffsetFaces
  3. 3-Bucket BBox-prefiltered B-Rep interference check (zero [:3] dense-PCB truncation! Fixed FIT_RE excluding structural nouns + volume gate catching buried screws!)
  4. Sketch hygiene: `isFixed = True` cheat ban, unconstrained custom sketches, offset-plane stack check (replaces harmful >=75% BRepFace quota)
  5. Assembly hygiene: Rule #1 stray root bodies on multi-part, floating occurrences, hidden occurrences & hidden custom solid bodies, micro-slivers & open surfaces, unused fx params, kinematic joint summary
"""

from __future__ import annotations

import json
import math
import re
from collections import Counter, defaultdict, deque
from typing import Any, Dict, List, Optional, Sequence, Tuple

from _geom_math import (
    compute_clean_fingerprint_from_records as _compute_clean_fingerprint_from_records,
    is_cots_occ as _is_cots_occ,
)

try:
    from _geom_math import walk_custom_occs as _gm_walk_custom_occs
except ImportError:
    _gm_walk_custom_occs = None


def _walk_custom_occs(root, *, visible_only: bool = True):
    """
    Top-down custom occurrence walker that stops immediately at linked COTS
    (`occ.isReferencedComponent`) or `local_cots_fallback` subtrees without ever
    descending through `root.allOccurrences` into large linked COTS assemblies.
    """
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
    r"(housing|bracket|mount|plate|link|arm|cover|carrier|shell|flange|block|frame|gearbox|spreader|shroud|chassis)",
    re.IGNORECASE,
)
REF_PREFIX_RE = re.compile(r"^(REF_|ENV_|KEEP_OUT_|SRF_)", re.IGNORECASE)
MOVING_KEYWORD_RE = re.compile(r"(link|arm|gear|rotor|carrier|pivot|crank|rocker|lever|hinge)", re.IGNORECASE)
_IDENT_RE = re.compile(r"[A-Za-z_]\w*")


def _iter_timeline(tl):
    """Yield `(loc, item, grp_name)` for every leaf timeline item, handling BOTH collapsed AND expanded groups."""
    for i in range(tl.count):
        item = tl.item(i)
        if item.isGroup:
            grp = adsk.fusion.TimelineGroup.cast(item)
            for k in range(grp.count):
                yield f"{i}.{k}", grp.item(k), grp.name
        else:
            pg = getattr(item, "parentGroup", None)
            yield str(i), item, (pg.name if pg is not None else None)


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
    if has_base_feature or re.search(r"\bv\d+\b", gname):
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
                tok = getattr(ent, "entityToken", None) if ent is not None else None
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
) -> list:
    """
    Fast (<20 ms) contact-graph seated hardware check:
      1. Ignores `REF_`/`KEEP_OUT_`/`ENV_`/`SRF_` reference bodies.
      2. Seeds a BFS with all structural (non-hardware-leaf) solid bodies.
      3. Traverses candidate contact edges (`+0.5 mm` padded-AABB prefilter + lazy exact
         `measure_min_dist_cm(r_u, r_v) <= 0.5 mm` verification on candidate AABB edges to
         defeat diagonal-link AABB false negatives!).
      4. Flags any hardware/fastener occurrence disconnected from the structural component graph
         (so `Bolt -> Washer -> Bushing -> Link` PASSES, while mid-air rigidly-jointed bolts FAIL!).
    """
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
                except Exception:
                    d_cm = None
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


def _collect_all_solids(
    root,
    report,
    *,
    scope_bbox_cm: Optional[Sequence[float]] = None,
    pad_cm: float = 0.005,
    live_bbox_names: Optional[set] = None,
    compute_volume: bool = True,
):
    """
    Collect ALL visible solid bodies recursively WITHOUT arbitrary [:3] dense-component truncation,
    plus detect hidden custom solid bodies, micro-slivers (<10 mm³), and stray open surfaces.
    Computes `b.volume` eagerly only for custom bodies (needed for sliver detection) when
    `compute_volume=True`; linked COTS volumes are evaluated lazily only if an interference actually occurs.

    When `scope_bbox_cm` is provided, top-level and child occurrences whose `boundingBox` does not
    overlap `scope_bbox_cm` (+ `pad_cm`) are pruned BEFORE descending (occurrences matching
    `live_bbox_names` always bypass `occ.boundingBox` pruning so freshly mutated components never
    miss a move due to lazy Fusion `occ.boundingBox` caching).
    """
    records = []  # list of dict(body, top, comp, occ_name, path, bbox, vol_mm3, is_hw_leaf, is_custom)
    scope_bb = tuple(float(v) for v in scope_bbox_cm) if scope_bbox_cm is not None else None
    live_set = set(live_bbox_names) if live_bbox_names is not None else None

    def _matches_live(occ) -> bool:
        if not live_set:
            return False
        oname = getattr(occ, "name", "") or ""
        cname = getattr(getattr(occ, "component", None), "name", "") or ""
        return (oname in live_set) or (oname.split(":")[0] in live_set) or (cname in live_set)

    def _add(b, top_name, comp_path, occ_name, is_custom_comp, force_include: bool = False, eager_vol: bool = True):
        if not b.isSolid:
            if is_custom_comp and not REF_PREFIX_RE.match(b.name):
                report["sliver_or_surface_bodies"].append({
                    "body": f"{comp_path}/{b.name}",
                    "kind": "open_surface",
                })
            return
        if not b.isVisible:
            if is_custom_comp and not REF_PREFIX_RE.match(b.name):
                report["hidden_custom_bodies"].append(f"{comp_path}/{b.name}")
            return
        bb = _bbox_tuple(b.boundingBox)
        if scope_bb is not None and not force_include and not _bboxes_overlap(bb, scope_bb, pad_cm=pad_cm):
            return
        vol_mm3 = None
        if is_custom_comp and compute_volume and eager_vol:
            vol_mm3 = round(b.volume * 1000.0, 3)
            if 0.0 < vol_mm3 < 10.0 and not REF_PREFIX_RE.match(b.name):
                report["sliver_or_surface_bodies"].append({
                    "body": f"{comp_path}/{b.name}",
                    "kind": "micro_sliver",
                    "volume_mm3": vol_mm3,
                })
        is_hw = _is_hardware_leaf(comp_path, b.name, top_name)
        comp_leaf = str(comp_path).rsplit("/", 1)[-1].split(":")[0]
        records.append({
            "body": b,
            "top": top_name,
            "comp": comp_leaf,
            "occ_name": occ_name,
            "path": f"{comp_path}/{b.name}",
            "bbox": bb,
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
            "is_custom": is_custom_comp,
        })

    root_bodies = root.bRepBodies
    root_is_live = bool(live_set and ("Root" in live_set or getattr(root, "name", "") in live_set))
    for bi in range(root_bodies.count):
        _add(root_bodies.item(bi), "Root", root.name, "Root", True, force_include=root_is_live)

    def _walk(occ, top_name, parent_is_cots: bool = False, parent_is_live: bool = False):
        if not occ.isLightBulbOn or not occ.isVisible:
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
            _add(bodies.item(bi), top_name, cname, occ.name, is_custom, force_include=is_live)
        children = occ.childOccurrences
        for ci in range(children.count):
            _walk(children.item(ci), top_name, is_cots, is_live)

    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        _walk(occ, occ.name, False, False)

    return records


def _anchored_top_occs(root):
    ROOT = "__root__"
    adj = defaultdict(set)

    def _node(o):
        if o is None:
            return ROOT
        top = _top_level_occ(o)
        return top.entityToken if top is not None else ROOT

    def _link(a, b):
        if a != b:
            adj[a].add(b)
            adj[b].add(a)

    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        if occ.isGrounded:
            _link(ROOT, occ.entityToken)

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
    """
    Pure-Python 3-Bucket interference classifier (unit-testable).
    Returns (bucket_name, entry_dict):
      - 'internal_subassembly_overlaps'
      - 'interferences' (hard structural solid collision)
      - 'fastener_crash_interferences' (buried screw / un-drilled wall >25% or >25 mm³ on small hw)
      - 'intended_fit_candidates' (small thread/heat-set/press overlap to confirm)
    """
    entry = {
        "body1": m1["path"],
        "body2": m2["path"],
        "top1": m1["top"],
        "top2": m2["top"],
        "volume_mm3": round(vol_mm3, 3),
    }
    if m1["top"] == m2["top"]:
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


def _find_cross_top_pairs(records: list, pad_cm: float = 0.005, custom_only: bool = False) -> list:
    """
    Pure-Python occurrence-AABB gate + X-axis sweep-and-prune returning all cross-`top`
    candidate index pairs `(i, j)` (`i < j`) whose 3D bounding boxes overlap.
    When `custom_only=True`, only keeps pairs where at least one side is a custom body.
    """
    if len(records) < 2:
        return []
    # 1. Aggregate AABB per top-level occurrence to reject disjoint assemblies in O(T^2)
    top_bboxes = {}
    for rec in records:
        t = rec["top"]
        b = rec["bbox"]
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
    for a_i in range(len(top_names)):
        ta = top_names[a_i]
        ba = top_bboxes[ta]
        for b_i in range(a_i + 1, len(top_names)):
            tb = top_names[b_i]
            if _bboxes_overlap(ba, top_bboxes[tb], pad_cm=pad_cm):
                overlapping_tops.add((ta, tb) if ta < tb else (tb, ta))
    if not overlapping_tops:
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
        ta = ra["top"]
        ca = ra.get("is_custom", True)
        for pos_b in range(pos_a + 1, n):
            ib = order[pos_b]
            rb = records[ib]
            bb = rb["bbox"]
            if bb[0] > ax_max:
                break
            tb = rb["top"]
            if ta == tb:
                continue
            key = (ta, tb) if ta < tb else (tb, ta)
            if key not in overlapping_tops:
                continue
            if custom_only and not (ca or rb.get("is_custom", True)):
                continue
            if not (ba[4] + pad_cm < bb[1] or bb[4] + pad_cm < ba[1]
                    or ba[5] + pad_cm < bb[2] or bb[5] + pad_cm < ba[2]):
                pairs.append((ia, ib) if ia < ib else (ib, ia))
    return pairs


def _bbox_vol(b) -> float:
    return max(0.0, b[3] - b[0]) * max(0.0, b[4] - b[1]) * max(0.0, b[5] - b[2])


def _hollow_cavity_prune(records: list, pairs: list, hub_threshold: int = 8, pad_cm: float = 0.005) -> list:
    """
    Exact Jordan-Brouwer hollow-cavity filter for high-degree hub bodies (e.g., an enclosure shell
    whose AABB wraps a 100-part COTS PCB). If a strictly smaller body B misses every face AABB of
    hub A AND a point on B's boundary is strictly outside A (`PointOutsidePointContainment`),
    then A and B are provably disjoint solids and need not enter `analyzeInterference`.
    """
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
    """
    Pure-Python greedy multipartite packer: covers EVERY candidate pair `(i, j)` in a minimal
    number of batches such that NO batch ever contains two bodies sharing the same `top`
    occurrence (eliminating O(K^2) intra-COTS Boolean work inside Fusion's `analyzeInterference`).
    """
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
        used_tops = {records[seed[0]]["top"], records[seed[1]]["top"]}

        # Expand batch with vertices connected to current batch whose `top` is unused
        changed = True
        while changed:
            changed = False
            best_v = None
            best_hits = 0
            candidates = set()
            for u in batch:
                candidates.update(adj[u])
            for v in candidates:
                if v in batch or records[v]["top"] in used_tops:
                    continue
                hits = sum(1 for u in batch if u in adj[v])
                if hits > best_hits:
                    best_hits = hits
                    best_v = v
            if best_v is not None:
                batch.add(best_v)
                used_tops.add(records[best_v]["top"])
                changed = True

        # Pack any remaining disjoint cross-top pairs into the same Fusion call (0 intra-top risk)
        for u, v in list(rem):
            if u in batch and v in batch:
                continue
            tu, tv = records[u]["top"], records[v]["top"]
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
    """
    Build a 1-pass `{name_lower: entity}` lookup index matching `_resolve_entity_by_name`
    priority (exact fullPathName, top-level occurrences, nested occurrences, root bodies)
    so `_evaluate_brief_clearances()` resolves every clearance spec in O(1).
    """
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
    "M3":   {"tap_drill": (2.40, 2.65), "clearance": (3.10, 3.70)},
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
    """
    Pure-Python deterministic FDM overhang & air-bridged cavity classifier.
    Evaluates a single face in the part's Print-Z frame (`up` unit vector):
      1. Build-plate faces (`z_face_mm <= z_min_mm + 0.30`) -> None (supported by bed).
      2. Elevated down-facing horizontal planar faces (`dot(n, up) < -0.95`):
         - Exempts thin sacrificial counterbore bridges (`is_sacrificial_cb=True` or `min_span <= 0.35 mm`).
         - Otherwise flags `fdm_air_bridged_cavity` (`severity='FAIL'` when `area >= 15 mm²` and
           `min_span >= 3.0 mm` unless `waived_1to1=True`, which downgrades to `'ADVISORY'`).
      3. Steep non-horizontal overhangs (`-0.95 <= dot(n, up) < -cos(max_overhang_deg)`):
         - Exempts small horizontal cylindrical bores (`<= 4.5 mm`) and faces `< 5.0 mm²`.
         - Otherwise flags `fdm_steep_overhang` (`severity='ADVISORY'` or `'FAIL'` if `area >= 25 mm²`
           and angle > `max_overhang_deg + 10°` and not `waived_1to1`).
    """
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

    # Exempt small horizontal cylindrical bores (<= 4.5 mm) BEFORE Branch 1 so a top-crown
    # pointOnFace sample (dot < -0.95) does not falsely trigger `fdm_air_bridged_cavity`.
    if is_cylindrical_bore and 0.0 < float(bore_dia_mm) <= 4.5:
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
    """
    Pure-Python cross-part coaxial hole & fastener alignment checker.
    Each record in `cylinders` / `cots_cylinders` must have:
      `{part, body, origin_mm: (x,y,z), axis: (ax,ay,az), dia_mm: float, axial_span_mm: (s0, s1), is_cots?: bool}`
    Checks every cross-part parallel pair (`|dot(a1, a2)| >= 0.998`) whose axial spans are within
    `max_axial_gap_mm` and perpendicular axis distance `d_perp <= max_search_mm`:
      - `d_perp <= aligned_tol_mm` -> `aligned_pairs`
      - `aligned_tol_mm < d_perp <= max_search_mm` -> `misaligned_pairs` (FAIL!) with exact radial error & delta XYZ.
    When `focus_parts` is provided, only evaluates pairs where at least one cylinder belongs to `focus_parts`.
    """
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
    """
    Pure-Python fastener-to-bore fit classifier:
      - Parses metric screw designation (`M2`, `M2.5`, `M3`, `M4`, `M5`, `M6`) from `fastener_name`.
      - If `bore_dia_mm` falls in ISO tap-drill range AND `not has_thread_feature` -> `MISSING_THREAD_FEATURE` (FAIL).
      - If coaxial (`<= 0.08 mm`) & low overlap (`<= 0.18`) with thread or insert fit -> `VERIFIED_HARDWARE_FIT`.
      - If `bore_dia_mm` falls in clearance range -> `VERIFIED_CLEARANCE_HOLE`.
      - Otherwise -> `SUSPICIOUS_FIT`.
    """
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
    """
    Two-phase AABB-pruned body collector for scoped `check_interferences(focus_tops=...)`:
      1. Collect focus bodies FIRST and compute their union AABB (`focus_bbox`).
      2. Prune disjoint non-focus top-level & child occurrences via `occ.boundingBox` BEFORE
         descending, and skip eager `b.volume` for non-focus bodies until actually needed.
    Falls back to `_collect_all_solids()` only if no top-level occ / Root matched `focus_set`
    (e.g. when `focus_set` names a deeply nested child component).
    """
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
        comp_leaf = str(comp_path).rsplit("/", 1)[-1].split(":")[0]
        return {
            "body": b,
            "top": top_name,
            "comp": comp_leaf,
            "occ_name": occ_name,
            "path": f"{comp_path}/{b.name}",
            "bbox": bb,
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
            "is_custom": is_custom_comp,
        }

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
            bb = _bbox_tuple(b.boundingBox)
            if prune_bb is not None and not _bboxes_overlap(bb, prune_bb, pad_cm=pad_cm):
                continue
            dest.append(_make_rec(b, top_name, cname, occ.name, is_custom, bb, eager_vol=eager_vol))
        children = occ.childOccurrences
        for ci in range(children.count):
            _walk_collect(children.item(ci), top_name, dest, is_cots, prune_bb, eager_vol)

    # Phase 1: Collect focus bodies FIRST
    matched_focus_container = False
    root_is_focus = _matches_name("Root", getattr(root, "name", "") or "")
    if root_is_focus:
        matched_focus_container = True
        root_bodies = root.bRepBodies
        for bi in range(root_bodies.count):
            b = root_bodies.item(bi)
            if b.isSolid and b.isVisible:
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
            bb = _bbox_tuple(b.boundingBox)
            if _bboxes_overlap(bb, focus_bbox, pad_cm=pad_cm):
                other_records.append(_make_rec(b, "Root", root.name, "Root", True, bb, eager_vol=False))

    for occ in non_focus_top_occs:
        _walk_collect(occ, occ.name, other_records, False, prune_bb=focus_bbox, eager_vol=False)

    return focus_records + other_records


def check_interferences(
    design,
    *,
    focus_tops: Optional[Sequence[str]] = None,
    interference_scope: str = "full",
    body_records: Optional[list] = None,
) -> dict:
    """
    Shared zero-intra-top B-Rep interference engine used by full `audit()`, fast `< 30 ms`
    per-part `verify_part_gate()`, and moving-only `run_kinematic_sweep()`.
    When `focus_tops` is supplied (iterable of top-level occurrence names / component names),
    ONLY checks pairs where at least one body belongs to `focus_tops`!
    """
    root = design.rootComponent
    focus_set = set(focus_tops) if focus_tops is not None else None
    if body_records is None:
        if focus_set is not None:
            body_records = _collect_scoped_solids_for_focus(root, focus_set, pad_cm=0.005) if focus_set else []
        else:
            sliver_dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            body_records = _collect_all_solids(root, sliver_dummy)

    if focus_set is not None:
        # Filter to pairs touching `focus_set` via focus_idxs x (focus_idxs U other_idxs)
        def _in_focus(rec: dict) -> bool:
            top = str(rec.get("top") or "")
            comp = str(rec.get("comp") or top.split(":")[0])
            return (top in focus_set) or (top.split(":")[0] in focus_set) or (comp in focus_set)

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
            ti = ri["top"]
            bi = ri["bbox"]
            for b in range(a + 1, nf):
                j = focus_idxs[b]
                rj = body_records[j]
                if ti == rj["top"]:
                    continue
                if _bboxes_overlap(bi, rj["bbox"], pad_cm=0.005):
                    edges.append((i, j) if i < j else (j, i))
            for j in other_idxs:
                rj = body_records[j]
                if ti == rj["top"]:
                    continue
                if _bboxes_overlap(bi, rj["bbox"], pad_cm=0.005):
                    edges.append((i, j) if i < j else (j, i))
        edges = _hollow_cavity_prune(body_records, edges)
        batches = _pack_zero_intra_top_batches(body_records, edges)
    else:
        cand_pairs = _find_cross_top_pairs(body_records, custom_only=(interference_scope == "custom_vs_all"))
        cand_pairs = _hollow_cavity_prune(body_records, cand_pairs)
        batches = _pack_zero_intra_top_batches(body_records, cand_pairs)

    meta_by_tok = {}
    for rec in body_records:
        b = rec["body"]
        meta_by_tok[b.entityToken] = rec
        nat = getattr(b, "nativeObject", None)
        if nat is not None:
            meta_by_tok.setdefault(nat.entityToken, rec)

    buckets: Dict[str, list] = {
        "interferences": [],
        "fastener_crash_interferences": [],
        "intended_fit_candidates": [],
        "internal_subassembly_overlaps": [],
    }
    seen_pairs = set()
    for batch in batches:
        if len(batch) < 2:
            continue
        check_col = adsk.core.ObjectCollection.create()
        for idx in batch:
            check_col.add(body_records[idx]["body"])
        inter_in = design.createInterferenceInput(check_col)
        inter_in.areCoincidentFacesIncluded = False
        results = design.analyzeInterference(inter_in)
        if results is None:
            continue
        for ri in range(results.count):
            r = results.item(ri)
            t1 = getattr(r.entityOne, "entityToken", "")
            t2 = getattr(r.entityTwo, "entityToken", "")
            pkey = (t1, t2) if t1 <= t2 else (t2, t1)
            if pkey in seen_pairs:
                continue
            seen_pairs.add(pkey)
            vol_mm3 = round(r.interferenceBody.volume * 1000.0, 3) if r.interferenceBody else 0.0
            if vol_mm3 <= 0.01:
                continue
            m1 = meta_by_tok.get(t1)
            m2 = meta_by_tok.get(t2)
            if m1 is None or m2 is None:
                continue
            bucket, entry = classify_interference_pair(m1, m2, vol_mm3)
            buckets[bucket].append(entry)

    return {
        "batches": len(batches),
        "checked_bodies": len(body_records),
        **buckets,
    }


def _static_dfm_scan(
    root,
    brief: Optional[dict],
    *,
    focus_part_names: Optional[Sequence[str]] = None,
    body_records: Optional[list] = None,
) -> list:
    """
    Fast deterministic post-build B-Rep DFM audit driven by `brief['parts']`:
      - FDM: flags convex fillets/toroids on down-facing faces, elevated air-bridged horizontal
        cavities/ceilings (`fdm_air_bridged_cavity`), and steep >45° overhangs (`fdm_steep_overhang`)
      - CNC: flags concave vertical cylindrical corners tighter than `tool_radius_mm + 0.25 mm`
    """
    if not brief or not brief.get("parts") or adsk is None:
        return []
    parts = brief.get("parts", {})
    strict_overrides = set()
    for ov in (brief.get("strict_1to1_overrides") or []):
        if isinstance(ov, str):
            strict_overrides.add(ov.lower())
        elif isinstance(ov, dict):
            strict_overrides.add(str(ov.get("part") or ov.get("name") or "").lower())
    focus_set = set(focus_part_names) if focus_part_names else None
    findings = []
    plane_type = adsk.core.SurfaceTypes.PlaneSurfaceType
    cyl_type = adsk.core.SurfaceTypes.CylinderSurfaceType
    torus_type = adsk.core.SurfaceTypes.TorusSurfaceType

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
                    "severity": "ADVISORY",
                    "count": bottom_fillet_hits,
                    "msg": f"{bottom_fillet_hits} tangent fillet edge(s) on down-facing (-print_z) face(s); verify 45° chamfer vs intentional print-proven geometry.",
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
                if b.isSolid and b.isVisible:
                    _scan_body(b, cname, spec)
    for bi in range(root.bRepBodies.count):
        b = root.bRepBodies.item(bi)
        if b.isSolid and b.isVisible:
            if focus_set is not None and b.name not in focus_set and root.name not in focus_set:
                continue
            spec = parts.get(b.name) or parts.get(root.name)
            if spec:
                _scan_body(b, b.name, spec)
    return findings


def build_concise_report(report: dict) -> dict:
    """
    Produce a bounded, token-efficient summary (~3-6 KB instead of 60+ KB) that caps
    verbose finding lists (`failures`, `warnings`, `interferences`, `fastener_crash_interferences`,
    `clearance_checks`, `dfm_findings`, and diagnostic samples) with `*_total_count` metadata
    and a `truncated` indicator while prioritizing hard failures ahead of advisories/passes.
    Call `audit_design.audit(design, detailed=True)` when full drill-down lists are needed.
    """
    cs = report.get("custom_scope", {})

    failures_all = list(report.get("failures", []))
    warnings_all = list(report.get("warnings", []))
    interferences_all = list(report.get("interferences", []))
    crashes_all = list(report.get("fastener_crash_interferences", []))
    clearances_all = list(report.get("clearance_checks", []))
    dfm_all = list(report.get("dfm_findings", []))

    # Prioritize failing/unresolved clearances and FAIL-severity DFM findings before caps
    clearances_prioritized = sorted(
        clearances_all,
        key=lambda c: (0 if isinstance(c, dict) and c.get("status") != "PASS" else 1),
    )
    dfm_prioritized = sorted(
        dfm_all,
        key=lambda d: (0 if isinstance(d, dict) and d.get("severity") == "FAIL" else 1),
    )

    cap_failures = 15
    cap_warnings = 15
    cap_interferences = 15
    cap_crashes = 15
    cap_clearances = 20
    cap_dfm = 15

    unhealthy_all = report.get("unhealthy_features", [])
    ungrouped_all = report.get("ungrouped_timeline_items", [])
    fixed_sk_all = cs.get("fixed_sketch_entities", [])
    unconstrained_all = cs.get("unconstrained_sketches", [])
    floating_all = report.get("floating_occurrences", [])
    unseated_all = report.get("unseated_hardware_occurrences", [])
    hidden_occs_all = report.get("hidden_occurrences", [])
    hidden_bodies_all = report.get("hidden_custom_bodies", [])
    slivers_all = report.get("sliver_or_surface_bodies", [])
    mats_all = report.get("custom_materials_mass", [])
    joints_all = report.get("kinematic_joints", [])
    intended_all = report.get("intended_fit_candidates", [])
    suspicious_all = report.get("suspicious_fit_candidates", [])

    truncated = (
        len(failures_all) > cap_failures
        or len(warnings_all) > cap_warnings
        or len(interferences_all) > cap_interferences
        or len(crashes_all) > cap_crashes
        or len(clearances_all) > cap_clearances
        or len(dfm_all) > cap_dfm
        or len(unhealthy_all) > 15
        or len(ungrouped_all) > 15
        or len(fixed_sk_all) > 15
        or len(unconstrained_all) > 10
        or len(floating_all) > 10
        or len(unseated_all) > 15
        or len(hidden_occs_all) > 10
        or len(hidden_bodies_all) > 10
        or len(slivers_all) > 10
        or len(mats_all) > 20
        or len(joints_all) > 15
        or len(intended_all) > 8
        or len(suspicious_all) > 12
    )

    return {
        "response_format": "concise",
        "truncated": truncated,
        "verdict": report["verdict"],
        "document": report["document"],
        "creation_id": report["creation_id"],
        "saved_to_project": report["saved_to_project"],
        "design_type": report["design_type"],
        "units": report["units"],
        "design_brief_declared": report["design_brief_declared"],
        "counts": {
            "components": report["component_count"],
            "top_level_occurrences": len(report["top_level_occurrences"]),
            "rule1_root_bodies": report["rule1_root_bodies"],
            "timeline_items": report["timeline_count"],
            "timeline_leaves": report["timeline_leaf_count"],
            "timeline_groups": report["timeline_groups"],
            "ungrouped_timeline_items": len(ungrouped_all),
            "duplicate_timeline_groups": len(report.get("duplicate_timeline_groups", [])),
            "non_parametric_base_features": len(report.get("non_parametric_base_features", [])),
            "user_parameters": len(report["user_parameters"]),
            "sketches_custom": cs.get("sketches_total", 0),
            "sketches_constrained": cs.get("fully_constrained", 0),
            "checked_interference_bodies": report["checked_interference_bodies"],
            "interference_batches": report.get("interference_batches", 0),
            "kinematic_joints": len(joints_all),
        },
        "failures": failures_all[:cap_failures],
        "failures_total_count": len(failures_all),
        "fail_reasons": report.get("fail_reasons", []),
        "warnings": warnings_all[:cap_warnings],
        "warnings_total_count": len(warnings_all),
        "interferences": interferences_all[:cap_interferences],
        "interferences_total_count": len(interferences_all),
        "fastener_crash_interferences": crashes_all[:cap_crashes],
        "fastener_crash_interferences_total_count": len(crashes_all),
        "clearance_checks": clearances_prioritized[:cap_clearances],
        "clearance_checks_total_count": len(clearances_all),
        "dfm_findings": dfm_prioritized[:cap_dfm],
        "dfm_findings_total_count": len(dfm_all),
        "unhealthy_features": unhealthy_all[:15],
        "ungrouped_timeline_items": ungrouped_all[:15],
        "banned_features": report["banned_features"],
        "snapshots": report["snapshots"],
        "fixed_sketch_entities": fixed_sk_all[:15],
        "unconstrained_sketches_sample": unconstrained_all[:10],
        "floating_occurrences_sample": floating_all[:10],
        "unseated_hardware_occurrences": unseated_all[:15],
        "clean_fingerprint": report.get("clean_fingerprint"),
        "hidden_occurrences": hidden_occs_all[:10],
        "hidden_custom_bodies": hidden_bodies_all[:10],
        "sliver_or_surface_bodies": slivers_all[:10],
        "custom_materials_mass": mats_all[:20],
        "kinematic_joints": joints_all[:15],
        "intended_fit_candidates_count": len(intended_all),
        "intended_fit_candidates_sample": intended_all[:8],
        "verified_hardware_fits_count": report.get("verified_hardware_fits_count", 0),
        "suspicious_fit_candidates": suspicious_all[:12],
        "brief_material_mismatches": report.get("brief_material_mismatches", []),
        "coaxial_alignment": report.get("coaxial_alignment"),
        "sketch_placement": cs.get("sketch_placement", {}),
        "offset_planes_per_comp": cs.get("offset_planes_per_comp", {}),
        "note": "Concise default view. Call audit_design.run(_context, detailed=True) for exhaustive lists.",
    }


def _collect_live_cylinders_for_coaxial(
    root,
    *,
    focus_bboxes_cm: Optional[Sequence[Any]] = None,
    focus_parts: Optional[Sequence[str]] = None,
    body_records: Optional[list] = None,
    bbox_pad_cm: float = 0.5,
) -> Tuple[List[dict], List[dict]]:
    """
    Extract lightweight world-space cylindrical faces on visible custom & COTS bodies
    for coaxial alignment checks.

    - Reuses `body_records` directly when supplied (zero extra occurrence-tree walk).
    - Prunes non-overlapping occurrences/bodies against `focus_bboxes_cm` (+ `bbox_pad_cm`,
      default 0.5 cm = 5 mm) when supplied, or derives focus AABBs from `focus_parts`.
    - Computes `f.boundingBox` ONCE per cylindrical face (reused for both sweep check & axial span).
    """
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


def audit(
    design,
    detailed: bool = False,
    interference_scope: str = "full",
    precollected: Optional[dict] = None,
) -> dict:
    """
    Run the Principal-Engineer CAD audit in-process and return the report dict.
    `interference_scope`: 'full' (all cross-top pairs, Stage 5 default) or 'custom_vs_all' (fast mid-build).
    `precollected`: optional dict `{body_records: [...]}` reused by `sdk.full_signoff_bundle()`.
    """
    doc = design.parentDocument
    is_param = design.designType == adsk.fusion.DesignTypes.ParametricDesignType
    root = design.rootComponent
    try:
        is_saved = doc.dataFile is not None
    except Exception:
        is_saved = False

    brief = None
    attr = design.attributes.itemByName(ATTR_GROUP, ATTR_BRIEF)
    if attr and attr.value:
        try:
            brief = json.loads(attr.value)
        except Exception:
            brief = None

    report = {
        "document": doc.name,
        "creation_id": doc.creationId,
        "saved_to_project": is_saved,
        "design_type": "Parametric" if is_param else "Direct",
        "units": design.unitsManager.defaultLengthUnits,
        "design_brief_declared": brief is not None,
        "user_parameters": [],
        "unused_user_parameters": [],
        "rule1_root_bodies": root.bRepBodies.count,
        "component_count": design.allComponents.count,
        "custom_materials_mass": [],
        "unassigned_default_material": [],
        "brief_material_mismatches": [],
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
        "interferences": [],
        "fastener_crash_interferences": [],
        "intended_fit_candidates": [],
        "verified_hardware_fits_count": 0,
        "suspicious_fit_candidates": [],
        "internal_subassembly_overlaps": [],
        "coaxial_alignment": None,
        "clearance_checks": [],
        "clearance_violations": [],
        "dfm_findings": [],
        "verdict": "PASS",
        "fail_reasons": [],
        "warnings": [],
    }
    cs = report["custom_scope"]

    # 1. Occurrences, anchoring, visibility & custom material/mass table (Medium accuracy cached per component)
    anchored = _anchored_top_occs(root)
    has_moving_names = False
    phys_cache = {}
    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        if MOVING_KEYWORD_RE.search(occ.name):
            has_moving_names = True
        if not occ.isLightBulbOn or not occ.isVisible:
            if not REF_PREFIX_RE.match(occ.name):
                report["hidden_occurrences"].append(occ.name)
            continue
        bb = occ.boundingBox
        is_anchored = occ.entityToken in anchored
        report["top_level_occurrences"].append({
            "name": occ.name,
            "linked": occ.isReferencedComponent,
            "grounded": occ.isGrounded,
            "anchored": is_anchored,
            "direct_bodies": occ.bRepBodies.count,
            "child_occs": occ.childOccurrences.count,
            "bbox_mm": {
                "min": [round(bb.minPoint.x * 10, 2), round(bb.minPoint.y * 10, 2), round(bb.minPoint.z * 10, 2)],
                "max": [round(bb.maxPoint.x * 10, 2), round(bb.maxPoint.y * 10, 2), round(bb.maxPoint.z * 10, 2)],
            },
        })
        if not is_anchored:
            report["floating_occurrences"].append(occ.name)
        if not occ.isReferencedComponent and occ.bRepBodies.count > 0:
            comp = occ.component
            mat = comp.material
            mname = mat.name if mat else "None"
            ctok = comp.entityToken
            cached_pp = phys_cache.get(ctok)
            if cached_pp is None:
                try:
                    pp = comp.getPhysicalProperties(adsk.fusion.CalculationAccuracy.MediumCalculationAccuracy)
                except Exception:
                    pp = comp.physicalProperties
                cached_pp = (round(pp.mass * 1000.0, 2), pp.centerOfMass.copy())
                phys_cache[ctok] = cached_pp
            mass_g, local_com = cached_pp
            com = local_com.copy()
            com.transformBy(occ.transform2)
            report["custom_materials_mass"].append({
                "component": comp.name,
                "material": mname,
                "mass_g": mass_g,
                "com_mm": [round(com.x * 10.0, 2), round(com.y * 10.0, 2), round(com.z * 10.0, 2)],
            })
            if mname == "Steel":
                report["unassigned_default_material"].append(comp.name)

    # Walk ALL visible custom occurrences top-down (pruning linked COTS subtrees) to enforce `brief["parts"][p]["material"]`
    if brief and brief.get("parts"):
        seen_mat_comps = set()
        brief_parts = brief.get("parts", {})
        for occ in _walk_custom_occs(root, visible_only=True):
            if occ.bRepBodies.count == 0:
                continue
            comp = occ.component
            cname = comp.name
            if cname in seen_mat_comps:
                continue
            seen_mat_comps.add(cname)
            pspec = brief_parts.get(cname) or brief_parts.get(occ.name.split(":")[0])
            if pspec and pspec.get("material"):
                expected_mat = str(pspec["material"]).strip()
                actual_mat = (comp.material.name if comp.material else "None").strip()
                if actual_mat.lower() != expected_mat.lower() and expected_mat.lower() not in actual_mat.lower():
                    report["brief_material_mismatches"].append({
                        "component": cname,
                        "expected_material": expected_mat,
                        "actual_material": actual_mat,
                    })

    # Kinematic joint summary
    for coll in (root.joints, root.asBuiltJoints):
        for ji in range(coll.count):
            j = coll.item(ji)
            jm = j.jointMotion
            mtype = jm.objectType.split("::")[-1] if jm else "Unknown"
            if "Rigid" not in mtype:
                report["kinematic_joints"].append({
                    "name": j.name,
                    "motion": mtype,
                    "pair": f"{j.occurrenceOne.name if j.occurrenceOne else 'Root'} <-> {j.occurrenceTwo.name if j.occurrenceTwo else 'Root'}",
                })

    # 2. Parameters & Timeline audit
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

        for loc, item, grp_name in _iter_timeline(tl):
            report["timeline_leaf_count"] += 1
            try:
                ent = item.entity
            except Exception:
                ent = None
            etype = ent.objectType.split("::")[-1] if ent else "Unknown"
            in_custom_scope = grp_name not in imported

            hs = int(item.healthState)
            if hs not in (0, 3):
                target = "unhealthy_features" if in_custom_scope else "imported_unhealthy_features"
                report[target].append({
                    "loc": loc,
                    "group": grp_name,
                    "name": item.name,
                    "type": etype,
                    "state": HEALTH_LABELS.get(hs, str(hs)),
                    "message": item.errorOrWarningMessage,
                })

            if not in_custom_scope:
                continue

            if grp_name is None and getattr(item, "parentGroup", None) is None:
                report["ungrouped_timeline_items"].append({"loc": loc, "name": item.name, "type": etype})

            feat_counts[etype] += 1
            if DEFAULT_NAME_RE.match(item.name or ""):
                cs["default_named"].append({"loc": loc, "name": item.name, "type": etype})

            # Banned vs context-aware direct edits
            if etype == "Snapshot":
                report["snapshots"].append({"loc": loc, "name": item.name})
            elif etype == "DeleteFaceFeature":
                report["banned_features"].append({
                    "loc": loc, "type": etype, "name": item.name,
                    "reason": "DeleteFace banned on custom geometry — fix upstream sketch/feature.",
                })
            elif etype == "OffsetFacesFeature" and ent:
                of = adsk.fusion.OffsetFacesFeature.cast(ent)
                expr = of.distance.expression if (of and of.distance) else ""
                val_mm = abs(of.distance.value * 10.0) if (of and of.distance) else 999.0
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

        cs["feature_summary"] = dict(feat_counts.most_common())
        cs["offset_planes_per_comp"] = dict(offset_planes)

    # 3. Exact zero-intra-COTS B-Rep interference (occurrence-AABB + sweep-and-prune + Jordan-Brouwer cavity filter)
    if precollected and precollected.get("body_records") is not None:
        records = precollected["body_records"]
        if precollected.get("hidden_custom_bodies"):
            report["hidden_custom_bodies"].extend(precollected["hidden_custom_bodies"])
        if precollected.get("sliver_or_surface_bodies"):
            report["sliver_or_surface_bodies"].extend(precollected["sliver_or_surface_bodies"])
    else:
        records = _collect_all_solids(root, report)
    cand_pairs = _find_cross_top_pairs(records, custom_only=(interference_scope == "custom_vs_all"))
    cand_pairs = _hollow_cavity_prune(records, cand_pairs)
    batches = _pack_zero_intra_top_batches(records, cand_pairs)

    checked_indices = {idx for batch in batches for idx in batch}
    report["checked_interference_bodies"] = len(checked_indices)
    report["interference_batches"] = len(batches)

    if batches:
        meta_by_tok = {}
        for idx in checked_indices:
            rec = records[idx]
            b = rec["body"]
            meta_by_tok[b.entityToken] = rec
            nat = getattr(b, "nativeObject", None)
            if nat is not None:
                meta_by_tok.setdefault(nat.entityToken, rec)
        seen_result_pairs = set()
        try:
            for batch in batches:
                if len(batch) < 2:
                    continue
                check_col = adsk.core.ObjectCollection.create()
                for idx in batch:
                    check_col.add(records[idx]["body"])
                inter_in = design.createInterferenceInput(check_col)
                inter_in.areCoincidentFacesIncluded = False
                results = design.analyzeInterference(inter_in)
                if results is None:
                    continue
                for ri in range(results.count):
                    r = results.item(ri)
                    t1 = getattr(r.entityOne, "entityToken", "")
                    t2 = getattr(r.entityTwo, "entityToken", "")
                    pkey = (t1, t2) if t1 <= t2 else (t2, t1)
                    if pkey in seen_result_pairs:
                        continue
                    seen_result_pairs.add(pkey)
                    vol_mm3 = round(r.interferenceBody.volume * 1000.0, 3) if r.interferenceBody else 0.0
                    if vol_mm3 <= 0.01:
                        continue
                    m1 = meta_by_tok.get(t1)
                    m2 = meta_by_tok.get(t2)
                    if m1 is None or m2 is None:
                        continue
                    bucket, entry = classify_interference_pair(m1, m2, vol_mm3)
                    report[bucket].append(entry)
        except Exception as e:
            report["warnings"].append(f"Interference check skipped: {e}")

    # 3b. Enforce declared `brief["clearances"]`, seated hardware contact-graph check & static DFM scan
    _mm_mgr = adsk.core.Application.get().measureManager if adsk is not None else None

    def _measure_rec_dist_cm(r1, r2):
        if _mm_mgr is None:
            return None
        res = _mm_mgr.measureMinimumDistance(r1["body"], r2["body"])
        return float(res.value) if res is not None else None

    report["unseated_hardware_occurrences"] = find_unseated_hardware(
        records,
        measure_min_dist_cm=_measure_rec_dist_cm,
        pad_cm=0.05,
    )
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
    except Exception:
        report["coaxial_alignment"] = None

    clr_checks, clr_violations = _evaluate_brief_clearances(root, brief)
    report["clearance_checks"] = clr_checks
    report["clearance_violations"] = clr_violations
    report["dfm_findings"] = _static_dfm_scan(root, brief, body_records=records)

    # 4. Harmonized FAIL gates (both structured `failures` with remediation + summary `fail_reasons`)
    fr = report["fail_reasons"]
    failures = []

    def _fail(check_id: str, measured, limit, summary: str, remediation: str):
        fr.append(summary)
        failures.append({
            "check_id": check_id,
            "measured": measured,
            "limit": limit,
            "remediation": remediation,
        })

    if not is_param:
        _fail("design_type_parametric", "Direct", "Parametric",
              "Design is Direct Modeling, not Parametric.",
              "Enable Design History (ParametricDesignType) before building geometry.")
    if report["unhealthy_features"]:
        n = len(report["unhealthy_features"])
        _fail("timeline_health", n, 0,
              f"{n} unhealthy custom timeline item(s).",
              "Roll back or repair each Warning/Error timeline node before proceeding; use sdk.assert_healthy().")
    if report["timeline_leaf_count"] >= 6 and report["ungrouped_timeline_items"]:
        n = len(report["ungrouped_timeline_items"])
        sample = [u["name"] for u in report["ungrouped_timeline_items"][:6]]
        _fail("ungrouped_timeline", n, 0,
              f"{n} ungrouped custom timeline item(s) left dangling outside timeline groups: {sample}.",
              "Group contiguous custom features into collapsed, human-legible timeline groups (e.g. 'Master Datums', 'Purchased Hardware', '<Part Name>', 'Assembly Joints') with sdk.safe_group_timeline(..., collapse=True). (Fusion forbids 1-item groups, so fold any single trailing node into its adjacent group.)")
    if report["duplicate_timeline_groups"]:
        n = len(report["duplicate_timeline_groups"])
        _fail("duplicate_timeline_groups", n, 0,
              f"{n} duplicate or overlapping TimelineGroup definition(s): {report['duplicate_timeline_groups'][:4]}.",
              "Remove duplicate/overlapping timeline groups so every custom feature belongs to exactly one clean, human-legible timeline group.")
    if report["non_parametric_base_features"]:
        n = len(report["non_parametric_base_features"])
        sample = [b["name"] for b in report["non_parametric_base_features"][:6]]
        _fail("non_parametric_base_features", n, 0,
              f"{n} non-parametric custom BaseFeature node(s) found: {sample}.",
              "Rebuild custom solid geometry parametrically via sketches and sdk.* verbs (only exempt approved organic seeds or local COTS fallbacks).")
    if report["banned_features"]:
        n = len(report["banned_features"])
        _fail("banned_direct_edits", n, 0,
              f"{n} banned direct-edit feature(s) (DeleteFace or unparameterized/>1mm OffsetFaces).",
              "Fix upstream sketches/features instead of DeleteFace; use sdk.add_interlocking_lip() or sdk.offset_faces_param() (<= 1.0 mm fx-bound).")
    if report["snapshots"]:
        n = len(report["snapshots"])
        _fail("position_snapshots", n, 0,
              f"{n} Position Snapshot(s) found — model in-place at Identity and use Joints/AsBuiltJoints.",
              "Delete Snapshots; keep custom components at Identity in Stages 1-3 and wire sdk.add_as_built_joint() in the Assembly Joints group.")
    if report["interferences"]:
        n = len(report["interferences"])
        _fail("solid_interferences", n, 0,
              f"{n} cross-component solid interference(s).",
              "Resolve every solid collision at the driving sketch/stack-up parameter and verify with sdk.assert_clearance().")
    if report["fastener_crash_interferences"]:
        n = len(report["fastener_crash_interferences"])
        _fail("fastener_crashes", n, 0,
              f"{n} gross fastener/hardware crash(es) (>25% volume or un-drilled solid collision).",
              "Drill proper clearance/counterbore/tapped holes via sdk.add_simple_holes() / sdk.add_counterbored_holes() or fix stack-up length.")
    if report["clearance_violations"]:
        n = len(report["clearance_violations"])
        _fail("brief_clearances", n, 0,
              f"{n} declared DesignBrief clearance violation(s): {report['clearance_violations'][:4]}.",
              "Adjust the driving fx clearance/stack-up parameter until every declared clearance passes measureMinimumDistance.")
    if cs["fixed_sketch_entities"]:
        n = len(cs["fixed_sketch_entities"])
        _fail("fixed_sketch_cheats", n, 0,
              f"Banned isFixed=True cheat found in {n} sketch(es).",
              "Remove isFixed=True and constrain sketch entities to Level-0/1 datums, then verify with sdk.finish_sketch().")
    if cs["unconstrained_sketches"]:
        n = len(cs["unconstrained_sketches"])
        _fail("unconstrained_sketches", n, 0,
              f"{n} unconstrained custom sketch(es): {cs['unconstrained_sketches'][:6]}.",
              "Add H/V, coincident, and fx-driven dimensions until sk.isFullyConstrained == True (validate via sdk.finish_sketch()).")
    if report["floating_occurrences"]:
        n = len(report["floating_occurrences"])
        _fail("floating_occurrences", n, 0,
              f"{n} floating occurrence(s) not anchored to ground.",
              "Ground the base chassis (occ.isGrounded = True) and connect every occurrence via Joints/AsBuiltJoints/RigidGroups.")
    if report["unseated_hardware_occurrences"]:
        n = len(report["unseated_hardware_occurrences"])
        sample = [u["occurrence"] for u in report["unseated_hardware_occurrences"][:6]]
        _fail("unseated_hardware_occurrences", n, 0,
              f"{n} unseated hardware/fastener occurrence(s) disconnected (>0.5 mm) from structural component graph: {sample}.",
              "Re-place linked hardware via sdk.rehydrate_cots_manifest() (never raw addExistingComponent) or seat fasteners onto their mating faces.")
    if report["hidden_occurrences"] or report["hidden_custom_bodies"]:
        nh = len(report["hidden_occurrences"]) + len(report["hidden_custom_bodies"])
        _fail("hidden_geometry", nh, 0,
              f"{len(report['hidden_occurrences'])} hidden occurrence(s) and {len(report['hidden_custom_bodies'])} hidden custom solid body(ies) skipped by interference check.",
              "Unhide active parts or remove obsolete bodies (prefix intentional keep-out/reference geometry with REF_/KEEP_OUT_).")
    if report["rule1_root_bodies"] > 0 and root.occurrences.count >= 1:
        _fail("rule1_root_bodies", report["rule1_root_bodies"], 0,
              f"Rule #1: {report['rule1_root_bodies']} stray unpromoted body(ies) left in Root of a multi-part assembly.",
              "Promote finished Root bodies via sdk.promote_body_to_component() in Master Shell BEFORE adding fasteners or joints.")
    if report["sliver_or_surface_bodies"]:
        n = len(report["sliver_or_surface_bodies"])
        _fail("sliver_or_surface_bodies", n, 0,
              f"{n} micro-sliver (<10 mm³) or stray open surface body(ies).",
              "Fix cut/split alignment so no sliver bodies remain, or prefix intentional construction surfaces with SRF_.")
    if report["brief_material_mismatches"]:
        n = len(report["brief_material_mismatches"])
        sample = [f"{m['component']}: {m['actual_material']} != {m['expected_material']}" for m in report["brief_material_mismatches"][:4]]
        _fail("brief_material_mismatch", n, 0,
              f"{n} custom component(s) do not match declared DesignBrief material: {sample}.",
              "Assign calibrated physical materials via sdk.assign_material(comp, mat, fallback_base=..., density_g_cm3=..., strict=True).")
    hard_dfm = [f for f in report["dfm_findings"] if f.get("severity") == "FAIL"]
    if hard_dfm:
        n = len(hard_dfm)
        sample = [f"{f.get('part')}:{f.get('kind')}" for f in hard_dfm[:4]]
        _fail("fdm_air_bridged_or_overhang", n, 0,
              f"{n} hard FDM printability failure(s) (air-bridged cavity or steep overhang): {sample}.",
              "Eliminate elevated horizontal pocket ceilings / >45° overhangs (use 45° ramps, print-Z split, or 0.2 mm sacrificial CB bridges) or explicitly record print-proven parts in brief['strict_1to1_overrides'].")
    coax = report.get("coaxial_alignment") or {}
    if coax.get("misaligned_count", 0) > 0:
        n = coax["misaligned_count"]
        sample = coax.get("misaligned_pairs", [])[:3]
        _fail("coaxial_hole_misalignment", n, 0,
              f"{n} misaligned cross-part coaxial bore/fastener pair(s) (0.05..2.5 mm offset): {sample}.",
              "Project mating bolt centers from one driver sketch/face so cross-part bores align to <= 0.05 mm.")
    report["failures"] = failures

    # 5. Harmonized WARN list
    w = report["warnings"]
    if not report["design_brief_declared"]:
        w.append("No DesignBrief persisted in design.attributes (call sdk.declare_brief in Stage 0).")
    if report["dfm_findings"]:
        w.append(f"{len(report['dfm_findings'])} static B-Rep DFM finding(s) — review `dfm_findings` against process rules.")
    if cs["default_named"]:
        w.append(f"{len(cs['default_named'])} default-named custom timeline item(s) (MINOR hygiene).")
    # Offset-plane stack anti-pattern check (replaces harmful >=75% BRepFace hard FAIL)
    for cname, cnt in cs["offset_planes_per_comp"].items():
        if cnt > 3:
            w.append(f"Offset-plane stack in '{cname}': {cnt} offset ConstructionPlanes (>3); prefer BRepFace or Master Skeleton.")
    if cs["sketches_total"] >= 4 and (cs["sketch_placement"]["ConstructionPlane"] / cs["sketches_total"]) > 0.35:
        w.append(
            f"High ConstructionPlane sketch ratio ({cs['sketch_placement']['ConstructionPlane']}/{cs['sketches_total']} > 35%); "
            "verify planes are justified Midplanes/At-Angle/Datums."
        )
    if report["parameterized_offset_faces"]:
        w.append(f"{len(report['parameterized_offset_faces'])} parameterized OffsetFaces mating-lip clearance(s) (verify each follows Combine Cut / SplitBody).")
    if report["intended_fit_candidates"]:
        w.append(f"{len(report['intended_fit_candidates'])} hardware fit overlap(s) — confirm each is a real thread/heat-set/press fit.")
    if report["move_or_copy_features"]:
        w.append(f"{len(report['move_or_copy_features'])} custom MoveFeature/CopyPasteBody item(s) — prefer Component instancing & Joints.")
    if report["unused_user_parameters"]:
        w.append(f"{len(report['unused_user_parameters'])} unused fx user parameter(s): {report['unused_user_parameters'][:8]}.")
    if report["unassigned_default_material"]:
        w.append(f"Default 'Steel' material still assigned to custom part(s): {report['unassigned_default_material']} (assign calibrated material for true mass/CG).")
    if has_moving_names and not report["kinematic_joints"]:
        w.append("Assembly contains moving-part names (link/arm/gear/rotor) but has 0 non-rigid kinematic joints (cannot sweep stroke).")
    if report["imported_history_groups"]:
        w.append(f"{len(report['imported_history_groups'])} local-insert history group(s) — prefer linked inserts in a saved document.")
    if report["imported_unhealthy_features"]:
        w.append(f"{len(report['imported_unhealthy_features'])} unhealthy item(s) inside imported COTS source history.")

    if fr:
        report["verdict"] = "FAIL"
    report["cleanup_triage"] = classify_cleanup_triage(report)
    if not detailed:
        concise = build_concise_report(report)
        concise["cleanup_triage"] = report["cleanup_triage"]
        return concise
    return report


def classify_cleanup_triage(report: dict) -> dict:
    """
    Deterministic Cleanup Triage Classifier (pure-Python, offline unit-testable).
    Decides between:
      - `CLEAN`: already passes all structural/parametric gates (no rewrite needed).
      - `SURGICAL_REWRITE`: localized hygiene/feature issues safe to fix on a copy.
      - `CLEAN_SHEET_REMASTER`: architectural debt makes in-place surgery riskier/slower
        than building a clean parametric sibling file and proving 7-layer CAD parity.
    """
    hard_triggers = []
    surgical_targets = []

    if report.get("design_type") != "Parametric":
        hard_triggers.append("direct_modeling_no_timeline")

    imported_groups = report.get("imported_history_groups") or {}
    imported_leaves = sum(imported_groups.values()) if isinstance(imported_groups, dict) else 0
    if imported_leaves >= 25 or len(imported_groups) >= 3:
        hard_triggers.append(f"unlinked_cots_history_bloat({len(imported_groups)} groups, {imported_leaves} leaves)")
    elif imported_groups:
        surgical_targets.append(f"replace_{len(imported_groups)}_local_cots_import_with_linked")

    snaps = report.get("snapshots") or []
    moves = report.get("move_or_copy_features") or []
    if snaps:
        hard_triggers.append(f"position_snapshots({len(snaps)})")
    if len(moves) >= 2:
        hard_triggers.append(f"multiple_move_or_copy_features({len(moves)})")
    elif moves:
        surgical_targets.append(f"replace_{len(moves)}_move_or_copy_feature")

    dup_grps = report.get("duplicate_timeline_groups") or []
    if dup_grps:
        hard_triggers.append(f"duplicate_or_overlapping_timeline_groups({len(dup_grps)})")

    base_feats = report.get("non_parametric_base_features") or []
    if base_feats:
        hard_triggers.append(f"non_parametric_base_features({len(base_feats)})")

    rule1 = int(report.get("rule1_root_bodies", 0) or 0)
    top_occs = report.get("top_level_occurrences") or []
    if rule1 > 0 and len(top_occs) >= 1:
        hard_triggers.append(f"rule1_stray_root_bodies({rule1})")

    banned = report.get("banned_features") or []
    if len(banned) >= 3:
        hard_triggers.append(f"widespread_banned_direct_edits({len(banned)})")
    elif banned:
        surgical_targets.append(f"remove_{len(banned)}_banned_direct_edits")

    cs = report.get("custom_scope") or {}
    unhealthy = report.get("unhealthy_features") or []
    unconstrained = cs.get("unconstrained_sketches") or []
    fixed_sk = cs.get("fixed_sketch_entities") or []
    sk_total = int(cs.get("sketches_total", 0) or 0)
    floating = report.get("floating_occurrences") or []
    interferences = report.get("interferences") or []
    crashes = report.get("fastener_crash_interferences") or []
    ungrouped = report.get("ungrouped_timeline_items") or []
    hidden_occs = report.get("hidden_occurrences") or []
    hidden_bodies = report.get("hidden_custom_bodies") or []
    slivers = report.get("sliver_or_surface_bodies") or []
    user_params = report.get("user_parameters") or []
    default_named = cs.get("default_named") or []

    # High unconstrained sketch fraction or widespread timeline red/yellow
    if len(unhealthy) >= 5:
        hard_triggers.append(f"widespread_unhealthy_features({len(unhealthy)})")
    elif unhealthy:
        surgical_targets.append(f"repair_{len(unhealthy)}_unhealthy_features")

    if sk_total >= 4 and (len(unconstrained) / max(1, sk_total)) >= 0.50:
        hard_triggers.append(f"majority_unconstrained_sketches({len(unconstrained)}/{sk_total})")
    elif unconstrained:
        surgical_targets.append(f"constrain_{len(unconstrained)}_sketches")

    if fixed_sk:
        if len(fixed_sk) >= 3:
            hard_triggers.append(f"widespread_isFixed_cheats({len(fixed_sk)})")
        else:
            surgical_targets.append(f"replace_{len(fixed_sk)}_isFixed_sketches")

    if sk_total >= 4 and len(user_params) == 0:
        hard_triggers.append("zero_fx_parameters_on_complex_model")

    if floating:
        surgical_targets.append(f"anchor_{len(floating)}_floating_occurrences")
    if interferences or crashes:
        surgical_targets.append(f"resolve_{len(interferences)}_interferences_{len(crashes)}_crashes")
    if ungrouped and int(report.get("timeline_leaf_count", 0) or 0) >= 6:
        surgical_targets.append(f"group_{len(ungrouped)}_ungrouped_timeline_items")
    if hidden_occs or hidden_bodies:
        surgical_targets.append(f"triage_{len(hidden_occs)}_hidden_occs_{len(hidden_bodies)}_hidden_bodies")
    if slivers:
        surgical_targets.append(f"clean_{len(slivers)}_slivers_or_surfaces")
    if len(default_named) >= 10:
        surgical_targets.append(f"rename_{len(default_named)}_default_features")

    failures = report.get("failures") or []
    if hard_triggers:
        verdict = "CLEAN_SHEET_REMASTER"
    elif failures or surgical_targets:
        verdict = "SURGICAL_REWRITE"
    else:
        verdict = "CLEAN"

    return {
        "verdict": verdict,
        "hard_triggers": hard_triggers,
        "surgical_targets": surgical_targets,
        "metrics": {
            "timeline_leaves": int(report.get("timeline_leaf_count", 0) or 0),
            "imported_cots_leaves": imported_leaves,
            "user_parameters": len(user_params),
            "sketches_total": sk_total,
            "unconstrained_sketches": len(unconstrained),
            "unhealthy_custom": len(unhealthy),
            "snapshots": len(snaps),
            "move_or_copy": len(moves),
            "banned_features": len(banned),
            "base_features": len(base_feats),
            "interferences": len(interferences),
            "fastener_crashes": len(crashes),
            "hidden_items": len(hidden_occs) + len(hidden_bodies),
        },
    }


def forensic_triage(design, report=None) -> dict:
    """Run (or reuse) full audit and return deterministic CLEAN / SURGICAL_REWRITE / CLEAN_SHEET_REMASTER triage."""
    rep = report if report is not None else audit(design, detailed=True)
    return rep.get("cleanup_triage") or classify_cleanup_triage(rep)


def run(_context: str = "", detailed: bool = False):
    app = adsk.core.Application.get()
    doc = app.activeDocument
    if not doc:
        print(json.dumps({"error": "No active document"}))
        return
    design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    if not design:
        print(json.dumps({"error": "Active document is not a Fusion Design"}))
        return
    out = audit(design, detailed=detailed)
    print(json.dumps(out, separators=(",", ":")))

"""
Read-only Principal-Engineer Autodesk Fusion CAD auditor (v2 — harmonized with cad_sdk & fusion-cad-review).

Execute inside Fusion via MCP (`readOnly: true`) or Fusion Scripts & Add-ins.
Outputs bounded, actionable JSON covering:
  1. Persisted DesignBrief (`design.attributes`) & per-component material/mass table
  2. Timeline health across every leaf (including inside GRP_ groups) + banned Snapshots/DeleteFace/unparameterized OffsetFaces
  3. 3-Bucket BBox-prefiltered B-Rep interference check (zero [:3] dense-PCB truncation! Fixed FIT_RE excluding structural nouns + volume gate catching buried screws!)
  4. Sketch hygiene: `isFixed = True` cheat ban, unconstrained custom sketches, offset-plane stack check (replaces harmful >=75% BRepFace quota)
  5. Assembly hygiene: Rule #1 stray root bodies on multi-part, floating occurrences, hidden occurrences & hidden custom solid bodies, micro-slivers & open surfaces, unused fx params, kinematic joint summary
"""

from __future__ import annotations

import json
import re
from collections import Counter, defaultdict, deque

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


def _iter_timeline(tl):
    for i in range(tl.count):
        item = tl.item(i)
        if item.isGroup:
            grp = adsk.fusion.TimelineGroup.cast(item)
            for k in range(grp.count):
                yield f"{i}.{k}", grp.item(k), grp.name
        else:
            yield str(i), item, None


def _imported_group_names(tl):
    names = {}
    for i in range(tl.count):
        item = tl.item(i)
        if not item.isGroup:
            continue
        grp = adsk.fusion.TimelineGroup.cast(item)
        if grp.name.startswith("GRP_") or grp.count == 0:
            continue
        try:
            first = grp.item(0).entity
        except Exception:
            first = None
        if first is not None and first.objectType.endswith("Occurrence"):
            names[grp.name] = grp.count
    return names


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


def _collect_all_solids(root, report):
    """
    Collect ALL visible solid bodies recursively WITHOUT arbitrary [:3] dense-component truncation,
    plus detect hidden custom solid bodies, micro-slivers (<10 mm³), and stray open surfaces.
    """
    records = []  # list of dict(body, top, path, bbox, vol_mm3, is_hw_leaf)

    def _add(b, top_name, comp_path, is_custom_comp):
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
        vol_mm3 = round(b.volume * 1000.0, 3)
        if is_custom_comp and 0.0 < vol_mm3 < 10.0 and not REF_PREFIX_RE.match(b.name):
            report["sliver_or_surface_bodies"].append({
                "body": f"{comp_path}/{b.name}",
                "kind": "micro_sliver",
                "volume_mm3": vol_mm3,
            })
        is_hw = _is_hardware_leaf(comp_path, b.name, top_name)
        records.append({
            "body": b,
            "top": top_name,
            "path": f"{comp_path}/{b.name}",
            "bbox": _bbox_tuple(b.boundingBox),
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
        })

    for bi in range(root.bRepBodies.count):
        _add(root.bRepBodies.item(bi), "Root", root.name, True)

    def _walk(occ, top_name):
        if not occ.isLightBulbOn or not occ.isVisible:
            return
        is_custom = not occ.isReferencedComponent
        cname = occ.component.name
        for bi in range(occ.bRepBodies.count):
            _add(occ.bRepBodies.item(bi), top_name, cname, is_custom)
        for ci in range(occ.childOccurrences.count):
            _walk(occ.childOccurrences.item(ci), top_name)

    for oi in range(root.occurrences.count):
        occ = root.occurrences.item(oi)
        _walk(occ, occ.name)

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
        adj[a].add(b)
        adj[b].add(a)

    for oi in range(root.occurrences.count):
        occ = root.occurrences.item(oi)
        if occ.isGrounded:
            _link(ROOT, occ.entityToken)
    def _iter_seq(c):
        if hasattr(c, "count") and hasattr(c, "item"):
            return (c.item(k) for k in range(c.count))
        return iter(c)

    for coll_name in ("joints", "asBuiltJoints", "allJoints", "allAsBuiltJoints", "allAssemblyConstraints"):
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
    for rg_name in ("rigidGroups", "allRigidGroups"):
        try:
            rg_coll = getattr(root, rg_name, None)
        except Exception:
            rg_coll = None
        if rg_coll is None:
            continue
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
    for i in range(sk.sketchPoints.count):
        pt = sk.sketchPoints.item(i)
        if pt == sk.originPoint or getattr(pt, "isReference", False) or getattr(pt, "isLinked", False):
            continue
        if pt.isFixed:
            cnt += 1
    for i in range(sk.sketchCurves.count):
        cv = sk.sketchCurves.item(i)
        if getattr(cv, "isReference", False) or getattr(cv, "isLinked", False):
            continue
        if cv.isFixed:
            cnt += 1
    return cnt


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
    min_vol = max(min(m1["vol_mm3"], m2["vol_mm3"]), 1e-3)
    frac = vol_mm3 / min_vol
    if frac > 0.25 or (vol_mm3 > 25.0 and min_vol < 600.0):
        entry["overlap_frac"] = round(frac, 3)
        return ("fastener_crash_interferences", entry)
    return ("intended_fit_candidates", entry)


def build_concise_report(report: dict) -> dict:
    """
    Produce a bounded, token-efficient summary (~3-6 KB instead of 60+ KB) that retains
    100% of structured `failures` (with `remediation`), every critical interference/crash,
    every banned feature & snapshot, and capped samples of warnings/diagnostics.
    Call `run(_context, detailed=True)` when full drill-down lists are needed.
    """
    cs = report.get("custom_scope", {})
    return {
        "response_format": "concise",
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
            "user_parameters": len(report["user_parameters"]),
            "sketches_custom": cs.get("sketches_total", 0),
            "sketches_constrained": cs.get("fully_constrained", 0),
            "checked_interference_bodies": report["checked_interference_bodies"],
            "kinematic_joints": len(report["kinematic_joints"]),
        },
        "failures": report.get("failures", []),
        "fail_reasons": report.get("fail_reasons", []),
        "warnings": report.get("warnings", []),
        "interferences": report["interferences"],
        "fastener_crash_interferences": report["fastener_crash_interferences"],
        "unhealthy_features": report["unhealthy_features"][:15],
        "banned_features": report["banned_features"],
        "snapshots": report["snapshots"],
        "fixed_sketch_entities": cs.get("fixed_sketch_entities", [])[:15],
        "unconstrained_sketches_sample": cs.get("unconstrained_sketches", [])[:10],
        "floating_occurrences_sample": report["floating_occurrences"][:10],
        "hidden_occurrences": report["hidden_occurrences"][:10],
        "hidden_custom_bodies": report["hidden_custom_bodies"][:10],
        "sliver_or_surface_bodies": report["sliver_or_surface_bodies"][:10],
        "custom_materials_mass": report["custom_materials_mass"][:20],
        "kinematic_joints": report["kinematic_joints"][:15],
        "intended_fit_candidates_count": len(report["intended_fit_candidates"]),
        "intended_fit_candidates_sample": report["intended_fit_candidates"][:8],
        "sketch_placement": cs.get("sketch_placement", {}),
        "offset_planes_per_comp": cs.get("offset_planes_per_comp", {}),
        "note": "Concise default view. Call audit_design.run(_context, detailed=True) for exhaustive occurrence/parameter/default-name lists.",
    }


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
        "top_level_occurrences": [],
        "floating_occurrences": [],
        "hidden_occurrences": [],
        "hidden_custom_bodies": [],
        "sliver_or_surface_bodies": [],
        "timeline_count": 0,
        "timeline_leaf_count": 0,
        "timeline_groups": 0,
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
        "interferences": [],
        "fastener_crash_interferences": [],
        "intended_fit_candidates": [],
        "internal_subassembly_overlaps": [],
        "verdict": "PASS",
        "fail_reasons": [],
        "warnings": [],
    }
    cs = report["custom_scope"]

    # 1. Occurrences, anchoring, visibility & custom material/mass table
    anchored = _anchored_top_occs(root)
    has_moving_names = False
    for oi in range(root.occurrences.count):
        occ = root.occurrences.item(oi)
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
            mat = occ.component.material
            mname = mat.name if mat else "None"
            try:
                pp = occ.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
            except Exception:
                pp = occ.physicalProperties
            mass_g = round(pp.mass * 1000.0, 2)
            com = pp.centerOfMass
            report["custom_materials_mass"].append({
                "component": occ.component.name,
                "material": mname,
                "mass_g": mass_g,
                "com_mm": [round(com.x * 10.0, 2), round(com.y * 10.0, 2), round(com.z * 10.0, 2)],
            })
            if mname == "Steel":
                report["unassigned_default_material"].append(occ.component.name)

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
        for i in range(design.userParameters.count):
            p = design.userParameters.item(i)
            user_param_names.add(p.name)
            report["user_parameters"].append({"name": p.name, "expr": p.expression, "comment": p.comment})
            if p.dependentParameters.count == 0:
                report["unused_user_parameters"].append(p.name)

        tl = design.timeline
        report["timeline_count"] = tl.count
        report["timeline_groups"] = tl.timelineGroups.count
        imported = _imported_group_names(tl)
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
                uses_fx = any(re.search(rf"\b{re.escape(pn)}\b", expr) for pn in user_param_names)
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

    # 3. BBox-prefiltered B-Rep interference across ALL visible solids (zero [:3] truncation!)
    records = _collect_all_solids(root, report)
    # Include only bodies whose 3D bbox overlaps at least one body from a DIFFERENT top-level occurrence
    candidate_indices = set()
    n_rec = len(records)
    for i in range(n_rec):
        ri = records[i]
        for j in range(i + 1, n_rec):
            rj = records[j]
            if ri["top"] == rj["top"]:
                continue
            if _bboxes_overlap(ri["bbox"], rj["bbox"]):
                candidate_indices.add(i)
                candidate_indices.add(j)

    check_col = adsk.core.ObjectCollection.create()
    meta_by_tok = {}
    for idx in sorted(candidate_indices):
        rec = records[idx]
        b = rec["body"]
        check_col.add(b)
        meta_by_tok[b.entityToken] = rec
        nat = getattr(b, "nativeObject", None)
        if nat is not None:
            meta_by_tok.setdefault(nat.entityToken, rec)
    report["checked_interference_bodies"] = check_col.count

    if check_col.count >= 2:
        try:
            inter_in = design.createInterferenceInput(check_col)
            inter_in.areCoincidentFacesIncluded = False
            results = design.analyzeInterference(inter_in)
            if results is None:
                report["warnings"].append("analyzeInterference returned None (skipped).")
            else:
                for ri in range(results.count):
                    r = results.item(ri)
                    vol_mm3 = round(r.interferenceBody.volume * 1000.0, 3) if r.interferenceBody else 0.0
                    if vol_mm3 <= 0.01:
                        continue
                    m1 = meta_by_tok.get(getattr(r.entityOne, "entityToken", ""))
                    m2 = meta_by_tok.get(getattr(r.entityTwo, "entityToken", ""))
                    if m1 is None or m2 is None:
                        continue
                    bucket, entry = classify_interference_pair(m1, m2, vol_mm3)
                    report[bucket].append(entry)
        except Exception as e:
            report["warnings"].append(f"Interference check skipped: {e}")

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
    if report["banned_features"]:
        n = len(report["banned_features"])
        _fail("banned_direct_edits", n, 0,
              f"{n} banned direct-edit feature(s) (DeleteFace or unparameterized/>1mm OffsetFaces).",
              "Fix upstream sketches/features instead of DeleteFace; use sdk.add_interlocking_lip() or sdk.offset_faces_param() (<= 1.0 mm fx-bound).")
    if report["snapshots"]:
        n = len(report["snapshots"])
        _fail("position_snapshots", n, 0,
              f"{n} Position Snapshot(s) found — model in-place at Identity and use Joints/AsBuiltJoints.",
              "Delete Snapshots; keep custom components at Identity in Stages 1-3 and wire sdk.add_as_built_joint() in GRP_N-1.")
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
    if report["hidden_occurrences"] or report["hidden_custom_bodies"]:
        nh = len(report["hidden_occurrences"]) + len(report["hidden_custom_bodies"])
        _fail("hidden_geometry", nh, 0,
              f"{len(report['hidden_occurrences'])} hidden occurrence(s) and {len(report['hidden_custom_bodies'])} hidden custom solid body(ies) skipped by interference check.",
              "Unhide active parts or remove obsolete bodies (prefix intentional keep-out/reference geometry with REF_/KEEP_OUT_).")
    if report["rule1_root_bodies"] > 0 and root.occurrences.count >= 1:
        _fail("rule1_root_bodies", report["rule1_root_bodies"], 0,
              f"Rule #1: {report['rule1_root_bodies']} stray unpromoted body(ies) left in Root of a multi-part assembly.",
              "Promote finished Root bodies via sdk.promote_body_to_component() in GRP_03 BEFORE adding fasteners or joints.")
    if report["sliver_or_surface_bodies"]:
        n = len(report["sliver_or_surface_bodies"])
        _fail("sliver_or_surface_bodies", n, 0,
              f"{n} micro-sliver (<10 mm³) or stray open surface body(ies).",
              "Fix cut/split alignment so no sliver bodies remain, or prefix intentional construction surfaces with SRF_.")
    report["failures"] = failures

    # 5. Harmonized WARN list
    w = report["warnings"]
    if not report["design_brief_declared"]:
        w.append("No DesignBrief persisted in design.attributes (call sdk.declare_brief in Stage 0).")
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
    out = report if detailed else build_concise_report(report)
    print(json.dumps(out, indent=2))

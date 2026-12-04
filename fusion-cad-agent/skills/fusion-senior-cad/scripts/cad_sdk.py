"""
Poka-Yoke Guarded Python SDK for Principal-Engineer CAD in Autodesk Fusion.

Single source of truth for Fusion modeling verbs, persisted DesignBrief contracts
(`design.attributes`), process-aware DFM guards (FDM Print-Z overhang ban, CNC tool-R
and bottom-fillet guards), fx-bound offsets, pre-fastener component promotion guards,
closed-loop kinematic rigging, 5-pose sweeps, and 4-invariant parameter stress tests.

Import from disk inside Fusion scripts (never paste drifting copies):

    import sys, os, importlib
    p = os.path.expanduser("~/.cursor/skills/fusion-senior-cad/scripts")
    if p not in sys.path:
        sys.path.insert(0, p)
    import cad_sdk as sdk
    importlib.reload(sdk)

All user-facing lengths are millimeters (mm) and converted to Fusion's cm kernel units
internally. Errors follow the 1-step self-correction format: what failed, measured vs.
required values, and the exact corrective sdk call.
"""

from __future__ import annotations

import json
import math
import os
import struct
import subprocess
from typing import Callable, Iterable, Optional, Sequence

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # Allow pure-Python unit tests outside Fusion's embedded runtime
    adsk = None  # type: ignore

from shape2d import (  # noqa: E402
    Circle,
    Intersect,
    Polygon,
    Rect,
    Shape2D,
    Slot,
    Subtract,
    TangentHull,
    Union,
    Xor,
    compose_sketch_profiles,
    compute_outer_bitangents,
    find_interior_point_in_rings,
    find_largest_profile,
    find_profile_containing,
    render_svg,
)

MM = 0.1  # 1 mm = 0.1 cm in Fusion's internal kernel
ATTR_GROUP = "senior_cad"
ATTR_BRIEF = "design_brief"

VALID_PROCESSES = ("fdm", "cnc", "sls", "sla", "sheet_metal", "injection_mold", "cots")
VALID_ARCHS = ("pattern_a_master_split", "pattern_b_skeleton", "pattern_c_sheet_metal", "hybrid")


class CADRuleError(RuntimeError):
    """Base error for deterministic CAD invariant violations."""


class DFMViolationError(CADRuleError):
    """Raised when a feature violates the declared manufacturing process DFM rules."""


class SequenceViolationError(CADRuleError):
    """Raised when a modeling step violates Gold-Standard timeline causality."""


# ---------------------------------------------------------------------------
# Session safety, DesignBrief persistence & staging
# ---------------------------------------------------------------------------

def assert_active_document(expected_creation_id: str) -> adsk.core.Document:
    """Refuse to edit if the user switched Fusion tabs since Stage 0."""
    doc = adsk.core.Application.get().activeDocument
    if doc is None or doc.creationId != expected_creation_id:
        name = doc.name if doc else None
        raise SequenceViolationError(
            f"Active document '{name}' does not match session creationId '{expected_creation_id}'. "
            "Stop and ask the user to switch back to the target tab before mutating geometry."
        )
    return doc


def document_is_saved(doc: adsk.core.Document) -> bool:
    """True once the document is saved to a Fusion project (required for linked inserts)."""
    try:
        return doc.dataFile is not None
    except Exception:
        return False


def validate_brief(brief: dict) -> dict:
    """Validate a Pre-CAD Principal Engineer Brief dict (pure Python, unit-testable)."""
    if not isinstance(brief, dict):
        raise CADRuleError("brief must be a dict.")
    arch = brief.get("architecture")
    if arch not in VALID_ARCHS:
        raise CADRuleError(
            f"Invalid brief['architecture']={arch!r}. Must be one of {VALID_ARCHS}. "
            "Pass a valid architecture to sdk.declare_brief(design, brief)."
        )
    up = brief.get("up_axis")
    if not (isinstance(up, (list, tuple)) and len(up) == 3):
        raise CADRuleError(
            f"brief['up_axis'] must be a 3-element unit vector like [0, 1, 0] or [0, 0, 1]; got {up!r}."
        )
    parts = brief.get("parts")
    if not isinstance(parts, dict) or not parts:
        raise CADRuleError(
            "brief['parts'] must map each custom component name to {process, material, primary_axis}. "
            "Declare per-part process & orientation (including both post-split halves) before Feature #1."
        )
    for pname, spec in parts.items():
        if not isinstance(spec, dict):
            raise CADRuleError(f"Part '{pname}' spec must be a dict.")
        proc = spec.get("process")
        if proc not in VALID_PROCESSES:
            raise CADRuleError(
                f"Part '{pname}' has invalid process={proc!r}. Valid processes: {VALID_PROCESSES}."
            )
        ax = spec.get("primary_axis")
        if proc in ("fdm", "cnc", "injection_mold") and not (isinstance(ax, (list, tuple)) and len(ax) == 3):
            raise CADRuleError(
                f"Part '{pname}' ({proc}) requires 'primary_axis' (FDM Print-Z / CNC Setup-Z / Mold Pull vector)."
            )
    return brief


def declare_brief(design: adsk.fusion.Design, brief: dict) -> dict:
    """
    Persist the Pre-CAD Principal Engineer Brief directly in `design.attributes` so every
    downstream sdk verb, checkpoint, and independent `fusion-cad-review` audit reads the
    exact same manufacturing & clearance contract.

    Required keys in `brief`:
      - up_axis: [0, 1, 0] or [0, 0, 1]
      - architecture: one of VALID_ARCHS
      - parts: {
            "<PartName>": {
                "process": "fdm" | "cnc" | "sls" | "sla" | "sheet_metal" | "injection_mold",
                "material": "PA6-CF" | "Aluminum 6061" | ...,
                "primary_axis": [nx, ny, nz],   # FDM Print-Z (upward from bed) / CNC Setup-Z / Mold Pull
                "tool_radius_mm": 1.5875,       # optional (CNC default 1.5 mm -> min R 1.75 mm)
            }
        }
      - clearances: [{"a": "PartA", "b": "PartB", "min_mm": 0.15, "reason": "..."}] (optional)
      - param_roles: {"wall_t": "calibration", "clevis_gap": "stackup", "pose_hip": "pose"} (optional)
    """
    validate_brief(brief)
    payload = json.dumps(brief, sort_keys=True)
    design.attributes.add(ATTR_GROUP, ATTR_BRIEF, payload)
    return brief


def load_brief(design: adsk.fusion.Design) -> Optional[dict]:
    """Read the persisted DesignBrief from `design.attributes`, or None if undeclared."""
    attr = design.attributes.itemByName(ATTR_GROUP, ATTR_BRIEF)
    if attr is None or not attr.value:
        return None
    try:
        return json.loads(attr.value)
    except Exception:
        return None


def _part_spec(design: adsk.fusion.Design, comp_or_body) -> Optional[dict]:
    brief = load_brief(design)
    if not brief:
        return None
    parts = brief.get("parts", {})
    names = []
    if hasattr(comp_or_body, "name"):
        names.append(comp_or_body.name)
    if hasattr(comp_or_body, "parentComponent") and comp_or_body.parentComponent:
        names.append(comp_or_body.parentComponent.name)
    for n in names:
        if n in parts:
            return parts[n]
        base = n.split(":")[0]
        if base in parts:
            return parts[base]
    return None


def begin_stage(design: adsk.fusion.Design) -> int:
    """Record the timeline marker before a build stage so failures roll back cleanly."""
    tl = design.timeline
    tl.moveToEnd()
    return tl.markerPosition


def rollback_stage(design: adsk.fusion.Design, marker: int) -> None:
    """Undo every timeline item created after `marker` without closing the document."""
    tl = design.timeline
    tl.markerPosition = marker
    tl.deleteAllAfterMarker()
    tl.moveToEnd()


def iter_timeline_leaves(tl: adsk.fusion.Timeline):
    """Yield (location, TimelineObject) for every non-group item, descending into groups."""
    for i in range(tl.count):
        item = tl.item(i)
        if item.isGroup:
            grp = adsk.fusion.TimelineGroup.cast(item)
            for k in range(grp.count):
                yield f"{i}.{k}", grp.item(k)
        else:
            yield str(i), item


def unhealthy_timeline_items(design: adsk.fusion.Design) -> list:
    """Return every timeline item not Healthy/Suppressed, including items inside groups."""
    ok_states = (
        adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState,
        adsk.fusion.FeatureHealthStates.SuppressedFeatureHealthState,
    )
    bad = []
    for loc, item in iter_timeline_leaves(design.timeline):
        if item.healthState not in ok_states:
            bad.append({
                "loc": loc,
                "name": item.name,
                "state": int(item.healthState),
                "message": item.errorOrWarningMessage,
            })
    return bad


# ---------------------------------------------------------------------------
# Parameters, components, hardware & materials
# ---------------------------------------------------------------------------

def ensure_user_param(
    design: adsk.fusion.Design,
    name: str,
    expr: str,
    units: Optional[str] = None,
    comment: str = "",
) -> adsk.fusion.UserParameter:
    """Create or update an fx User Parameter (`units=None` infers '' for pure numbers, 'deg' for deg, 'mm' else)."""
    if units is None:
        s = expr.strip()
        if s.endswith("deg") or s.endswith("rad"):
            units = "deg" if s.endswith("deg") else "rad"
        else:
            try:
                float(s)
                units = ""
            except ValueError:
                units = "mm"
    up = design.userParameters.itemByName(name)
    if up:
        up.expression = expr
        if comment:
            up.comment = comment
        return up
    return design.userParameters.add(name, adsk.core.ValueInput.createByString(expr), units, comment)


def create_component(parent_comp: adsk.fusion.Component, name: str) -> adsk.fusion.Occurrence:
    """Create a named Component at Identity transform (returns Occurrence; use `.component` for modeling)."""
    occ = parent_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def instance_component(
    parent_comp: adsk.fusion.Component,
    existing_comp: adsk.fusion.Component,
    transform: Optional[adsk.core.Matrix3D] = None,
) -> adsk.fusion.Occurrence:
    """Instantiate a repeated part (bushing, planet gear, bracket) instead of CopyPasteBodies + Move."""
    return parent_comp.occurrences.addExistingComponent(
        existing_comp, transform or adsk.core.Matrix3D.create()
    )


def assign_material(comp: adsk.fusion.Component, material_names: Sequence[str]) -> Optional[str]:
    """Assign the first matching physical material from Fusion's material libraries so mass/CG are truthful."""
    app = adsk.core.Application.get()
    for lib_i in range(app.materialLibraries.count):
        lib = app.materialLibraries.item(lib_i)
        for mname in material_names:
            mat = lib.materials.itemByName(mname)
            if mat is not None:
                comp.material = mat
                return mat.name
    return None


def insert_cots(
    parent_comp: adsk.fusion.Component,
    data_file,
    transform: Optional[adsk.core.Matrix3D] = None,
    linked: bool = True,
) -> adsk.fusion.Occurrence:
    """Insert a linked COTS/sub-assembly occurrence (requires destination doc saved to project)."""
    doc = parent_comp.parentDesign.parentDocument
    if linked and not document_is_saved(doc):
        raise SequenceViolationError(
            "Linked insert requires the active document to be saved to a Fusion project first. "
            "Ask the user for save permission once, or pass linked=False and note imported history."
        )
    return parent_comp.occurrences.addByInsert(data_file, transform or adsk.core.Matrix3D.create(), linked)


def promote_body_to_component(
    body: adsk.fusion.BRepBody,
    name: Optional[str] = None,
) -> adsk.fusion.Occurrence:
    """
    Promote a Pattern-A master-model body to a Component (`body.createComponent()`).
    Hard sequence guard: refuses if any root Joint/AsBuiltJoint already references this body
    (late promotion breaks occurrence transforms and fastener references).
    """
    comp = body.parentComponent
    design = comp.parentDesign
    root = design.rootComponent
    if root.joints.count > 0 or root.asBuiltJoints.count > 0:
        # Check if any joint references root geometry (occurrenceOne/Two is None)
        for coll in (root.joints, root.asBuiltJoints):
            for ji in range(coll.count):
                j = coll.item(ji)
                if j.occurrenceOne is None or j.occurrenceTwo is None:
                    raise SequenceViolationError(
                        f"Cannot promote body '{body.name}' after root joint '{j.name}' already references Root geometry. "
                        "Gold-Standard rule: promote Pattern-A bodies at the end of GRP_03 BEFORE adding joints or fasteners."
                    )
    occ = body.createComponent()
    if name:
        occ.component.name = name
    return occ


def measure_cylinder_diameters(occ: adsk.fusion.Occurrence, min_mm: float = 0.5, max_mm: float = 200.0) -> list:
    """Return sorted unique cylindrical diameters (mm) on an inserted COTS occurrence."""
    dias = set()
    bodies = [occ.bRepBodies.item(i) for i in range(occ.bRepBodies.count)]
    for ci in range(occ.childOccurrences.count):
        child = occ.childOccurrences.item(ci)
        bodies += [child.bRepBodies.item(i) for i in range(child.bRepBodies.count)]
    for b in bodies:
        for fi in range(b.faces.count):
            g = b.faces.item(fi).geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType:
                d = round(adsk.core.Cylinder.cast(g).radius * 2.0 / MM, 3)
                if min_mm <= d <= max_mm:
                    dias.add(d)
    return sorted(dias)


def has_internal_joints(occ: adsk.fusion.Occurrence) -> bool:
    """True if an occurrence (or descendant) owns Joints, AsBuiltJoints, or RigidGroups."""
    comp = occ.component
    if comp.joints.count > 0 or comp.asBuiltJoints.count > 0 or comp.rigidGroups.count > 0:
        return True
    for i in range(occ.childOccurrences.count):
        if has_internal_joints(occ.childOccurrences.item(i)):
            return True
    return False


# ---------------------------------------------------------------------------
# Health, clearance & geometry assertions
# ---------------------------------------------------------------------------

def assert_healthy(feature, label: Optional[str] = None):
    """Fail fast on silent Fusion compute warnings/errors (handles AsBuiltJoint/RigidGroup via timelineObject)."""
    holder = feature if hasattr(feature, "healthState") else getattr(feature, "timelineObject", None)
    if holder is None:
        raise TypeError(f"Cannot read health of {type(feature).__name__}.")
    if holder.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
        name = label or getattr(feature, "name", type(feature).__name__)
        msg = getattr(holder, "errorOrWarningMessage", "")
        raise CADRuleError(
            f"Feature '{name}' compute unhealthy (state={int(holder.healthState)}): {msg}. "
            "Fix the upstream sketch/extents/participantBodies before proceeding."
        )
    return feature


def finish_sketch(
    sketch: adsk.fusion.Sketch,
    require_constrained: bool = True,
    allow_spline_or_text: bool = True,
) -> adsk.fusion.Sketch:
    """
    Mandatory sketch gate:
      1. Verifies solver health (no silent 'Failed to solve').
      2. Bans `isFixed = True` cheats on custom sketch points/curves (projected/origin points exempt).
      3. Verifies `isFullyConstrained == True` (exempts analytical splines and SketchText when allowed).
    """
    assert_healthy(sketch, sketch.name)

    fixed_pts = []
    for i in range(sketch.sketchPoints.count):
        pt = sketch.sketchPoints.item(i)
        if pt == sketch.originPoint:
            continue
        if getattr(pt, "isReference", False) or getattr(pt, "isLinked", False):
            continue
        if pt.isFixed:
            fixed_pts.append(i)
    fixed_curves = []
    for i in range(sketch.sketchCurves.count):
        cv = sketch.sketchCurves.item(i)
        if getattr(cv, "isReference", False) or getattr(cv, "isLinked", False):
            continue
        if cv.isFixed:
            fixed_curves.append(i)
    if fixed_pts or fixed_curves:
        raise CADRuleError(
            f"Sketch '{sketch.name}' uses banned isFixed=True on {len(fixed_pts)} point(s) and "
            f"{len(fixed_curves)} curve(s). Remove isFixed and constrain properly to Level-0/1 datums "
            "using geometric constraints and fx dimensions."
        )

    if require_constrained and not sketch.isFullyConstrained:
        has_exempt = False
        if allow_spline_or_text:
            try:
                has_exempt = (
                    sketch.sketchCurves.sketchFittedSplines.count > 0
                    or sketch.sketchTexts.count > 0
                )
            except Exception:
                has_exempt = False
        if not has_exempt:
            raise CADRuleError(
                f"Sketch '{sketch.name}' is under-constrained (isFullyConstrained=False). "
                "Add missing datum constraints/dimensions (e.g., H/V on all 4 rectangle edges, "
                "MidPoint/Coincident to Origin or projected edges, or fx pose_* angle for skeletons)."
            )
    return sketch


# Backwards-compatible alias
assert_sketch_healthy = finish_sketch


def assert_bbox(entity, expected_min_mm, expected_max_mm, tol_mm: float = 0.25):
    """Verify a body's or occurrence's axis-aligned bounding box (mm); pass None for unchecked bounds."""
    bb = entity.boundingBox
    actual_min = (bb.minPoint.x / MM, bb.minPoint.y / MM, bb.minPoint.z / MM)
    actual_max = (bb.maxPoint.x / MM, bb.maxPoint.y / MM, bb.maxPoint.z / MM)
    for axis, exp_lo, act_lo, exp_hi, act_hi in zip(
        ("X", "Y", "Z"), expected_min_mm, actual_min, expected_max_mm, actual_max
    ):
        if (exp_lo is not None and abs(act_lo - exp_lo) > tol_mm) or (
            exp_hi is not None and abs(act_hi - exp_hi) > tol_mm
        ):
            raise CADRuleError(
                f"'{entity.name}' bbox mismatch on {axis}: got [{act_lo:.2f}, {act_hi:.2f}] mm, "
                f"expected [{exp_lo}, {exp_hi}] mm (±{tol_mm} mm)."
            )
    return entity


def measure_min_distance(design: adsk.fusion.Design, ent1, ent2) -> float:
    """Return exact minimum 3D Euclidean distance (mm) between two bodies/faces/occurrences."""
    res = adsk.core.Application.get().measureManager.measureMinimumDistance(ent1, ent2)
    return round(res.value / MM, 4)


def assert_clearance(
    design: adsk.fusion.Design,
    ent1,
    ent2,
    min_mm: float,
    max_mm: Optional[float] = None,
    label: str = "",
) -> float:
    """
    Prevent '0.00 mm zero-clearance welds' that pass analyzeInterference while fusing on FDM/SLS.
    Asserts `min_mm <= measure_min_distance(ent1, ent2) <= max_mm`.
    """
    d = measure_min_distance(design, ent1, ent2)
    tag = label or f"{getattr(ent1, 'name', 'ent1')} <-> {getattr(ent2, 'name', 'ent2')}"
    if d < min_mm - 1e-4:
        raise DFMViolationError(
            f"Clearance violation on '{tag}': measured {d:.3f} mm < required min {min_mm:.3f} mm. "
            "Increase the source fx clearance parameter (e.g., clr_slip / clr_seam / clevis_clr) so parts do not weld/bind."
        )
    if max_mm is not None and d > max_mm + 1e-4:
        raise DFMViolationError(
            f"Excessive gap on '{tag}': measured {d:.3f} mm > max {max_mm:.3f} mm. "
            "Tighten the source stack-up expression."
        )
    return d


# ---------------------------------------------------------------------------
# Semantic face & edge selection
# ---------------------------------------------------------------------------

def find_planar_face(
    body: adsk.fusion.BRepBody,
    normal=(0.0, 0.0, 1.0),
    mode: str = "max",
    target_coord_mm: Optional[float] = None,
    near_pt_mm=None,
    tol_dot: float = 0.995,
    coord_tol_mm: float = 0.25,
) -> adsk.fusion.BRepFace:
    """
    Semantically select a planar BRepFace on `body` (axis-agnostic for Y-up and Z-up).
    IMPORTANT: `mode='max'` ALWAYS means furthest in the `normal` direction (e.g., for bottom
    face with normal=(0,-1,0), `mode='max'` picks the lowest Y face!).
    """
    n_vec = adsk.core.Vector3D.create(float(normal[0]), float(normal[1]), float(normal[2]))
    n_vec.normalize()

    candidates = []
    for i in range(body.faces.count):
        f = body.faces.item(i)
        if f.geometry.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType:
            continue
        pt = f.pointOnFace
        ok, fn = f.evaluator.getNormalAtPoint(pt)
        if not ok:
            continue
        fn.normalize()
        if fn.dotProduct(n_vec) < tol_dot:
            continue
        coord_mm = (pt.x * n_vec.x + pt.y * n_vec.y + pt.z * n_vec.z) / MM
        if mode == "target" and target_coord_mm is not None:
            if abs(coord_mm - target_coord_mm) > coord_tol_mm:
                continue
        c = f.centroid
        pt_dist = 0.0
        if near_pt_mm is not None:
            dx = (c.x / MM) - near_pt_mm[0]
            dy = (c.y / MM) - near_pt_mm[1]
            dz = (c.z / MM) - near_pt_mm[2]
            pt_dist = (dx * dx + dy * dy + dz * dz) ** 0.5
        candidates.append((f, coord_mm, f.area, pt_dist))

    if not candidates:
        raise CADRuleError(
            f"No planar face found on '{body.name}' matching normal={normal}, mode={mode}, "
            f"target_coord_mm={target_coord_mm}. Check up_axis and verify the body bbox first."
        )

    if mode == "max":
        candidates.sort(key=lambda item: (round(item[1], 3), -item[3], item[2]), reverse=True)
    elif mode == "min":
        candidates.sort(key=lambda item: (-round(item[1], 3), -item[3], item[2]), reverse=True)
    elif mode == "target" and target_coord_mm is not None:
        candidates.sort(key=lambda item: (abs(item[1] - target_coord_mm), item[3], -item[2]))
    elif mode == "largest":
        candidates.sort(key=lambda item: (item[2], -item[3]), reverse=True)
    else:
        raise ValueError(f"Unsupported mode: {mode!r}. Use 'max', 'min', 'target', or 'largest'.")

    return candidates[0][0]


def _edge_is_concave(edge: adsk.fusion.BRepEdge) -> Optional[bool]:
    """
    Return True if a BRepEdge is concave (internal corner), False if convex, None if undetermined.
    Uses Fusion's exact native `BRepBody.concaveEdges` / `BRepBody.convexEdges` dihedral topology
    first (accurate even on C-shaped/non-convex faces!), falling back to face-normal heuristic.
    """
    try:
        body = edge.body
        if body is not None:
            tok = edge.entityToken
            cc = body.concaveEdges
            if cc is not None:
                for i in range(cc.count):
                    if cc.item(i).entityToken == tok:
                        return True
            cv = body.convexEdges
            if cv is not None:
                for i in range(cv.count):
                    if cv.item(i).entityToken == tok:
                        return False
    except Exception:
        pass
    if edge.faces.count != 2:
        return None
    f0, f1 = edge.faces.item(0), edge.faces.item(1)
    p = edge.pointOnEdge
    ok0, n0 = f0.evaluator.getNormalAtPoint(p)
    ok1, n1 = f1.evaluator.getNormalAtPoint(p)
    if not (ok0 and ok1):
        return None
    n0.normalize()
    n1.normalize()
    c1 = f1.centroid
    v01 = adsk.core.Vector3D.create(c1.x - p.x, c1.y - p.y, c1.z - p.z)
    if v01.length < 1e-9:
        return None
    v01.normalize()
    return v01.dotProduct(n0) > 0.02


def find_edges(
    body: adsk.fusion.BRepBody,
    axis_parallel=None,
    convex_only: bool = False,
    concave_only: bool = False,
    min_len_mm: float = 0.0,
    max_len_mm: float = 1e9,
    circle_radius_mm: Optional[tuple] = None,
    near_pt_mm=None,
    max_dist_mm: Optional[float] = None,
    tol_dot: float = 0.98,
) -> adsk.core.ObjectCollection:
    """Semantically select BRepEdges by direction, convexity, length, circle radius, or proximity."""
    col = adsk.core.ObjectCollection.create()
    ax = None
    if axis_parallel is not None:
        ax = adsk.core.Vector3D.create(*[float(v) for v in axis_parallel])
        ax.normalize()

    for i in range(body.edges.count):
        e = body.edges.item(i)
        g = e.geometry
        if g is None:
            continue
        length_mm = e.length / MM
        if not (min_len_mm <= length_mm <= max_len_mm):
            continue

        if circle_radius_mm is not None:
            if g.curveType != adsk.core.Curve3DTypes.Circle3DCurveType:
                continue
            c = adsk.core.Circle3D.cast(g)
            r = c.radius / MM
            if not (circle_radius_mm[0] <= r <= circle_radius_mm[1]):
                continue
            if ax is not None:
                cn = c.normal.copy()
                cn.normalize()
                if abs(cn.dotProduct(ax)) < tol_dot:
                    continue
        elif ax is not None:
            if g.curveType != adsk.core.Curve3DTypes.Line3DCurveType:
                continue
            p1, p2 = e.startVertex.geometry, e.endVertex.geometry
            v = adsk.core.Vector3D.create(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z)
            if v.length < 1e-9:
                continue
            v.normalize()
            if abs(v.dotProduct(ax)) < tol_dot:
                continue

        if convex_only or concave_only:
            is_conc = _edge_is_concave(e)
            if is_conc is None:
                continue
            if concave_only and not is_conc:
                continue
            if convex_only and is_conc:
                continue

        if near_pt_mm is not None and max_dist_mm is not None:
            p = e.pointOnEdge
            d = (((p.x / MM) - near_pt_mm[0]) ** 2 + ((p.y / MM) - near_pt_mm[1]) ** 2 + ((p.z / MM) - near_pt_mm[2]) ** 2) ** 0.5
            if d > max_dist_mm:
                continue

        col.add(e)
    return col


def find_nearest_edge(
    body: adsk.fusion.BRepBody,
    pt_mm: Sequence[float],
    max_dist_mm: float = 1e9,
) -> adsk.fusion.BRepEdge:
    """Deterministically pick the single BRepEdge on `body` closest to `pt_mm` (mm)."""
    target = adsk.core.Point3D.create(pt_mm[0] * MM, pt_mm[1] * MM, pt_mm[2] * MM)
    best = None
    best_d = max_dist_mm
    for i in range(body.edges.count):
        e = body.edges.item(i)
        p = e.pointOnEdge
        d_mm = p.distanceTo(target) / MM
        if d_mm < best_d:
            best_d = d_mm
            best = e
    if best is None:
        raise CADRuleError(f"No BRepEdge found on '{body.name}' within {max_dist_mm} mm of {pt_mm}.")
    return best


def find_tangent_chain(
    seed_edge_or_body,
    near_pt_mm: Optional[Sequence[float]] = None,
) -> adsk.core.ObjectCollection:
    """
    Use Fusion's native `BRepEdge.tangentiallyConnectedEdges` ("Tangent Select") to grab
    an entire smooth curved edge chain around a dogleg, S-curve, or contoured housing.
    Pass either a `BRepEdge` directly OR `(body, near_pt_mm)`.
    """
    if hasattr(seed_edge_or_body, "tangentiallyConnectedEdges"):
        seed = seed_edge_or_body
    else:
        if near_pt_mm is None:
            raise CADRuleError("find_tangent_chain(body, near_pt_mm=...) requires `near_pt_mm` when passed a BRepBody.")
        seed = find_nearest_edge(seed_edge_or_body, near_pt_mm)
    chain = seed.tangentiallyConnectedEdges
    if chain is None or chain.count == 0:
        col = adsk.core.ObjectCollection.create()
        col.add(seed)
        return col
    return chain


def find_face_loop_edges(
    face: adsk.fusion.BRepFace,
    loop: str = "outer",
    convex_only: bool = False,
    concave_only: bool = False,
) -> adsk.core.ObjectCollection:
    """
    Deterministically collect edges from Fusion's native `face.loops`:
      - loop='outer': entire outer perimeter of a curved link, cover, or pocket floor
      - loop='inner': all interior hole/cutout boundary loops on `face`
      - loop='all': both outer and inner loops
    Optionally filter by `convex_only` or `concave_only`.
    """
    if loop not in ("outer", "inner", "all"):
        raise CADRuleError(f"Invalid loop={loop!r}. Use 'outer', 'inner', or 'all'.")
    col = adsk.core.ObjectCollection.create()
    seen = set()
    for li in range(face.loops.count):
        lp = face.loops.item(li)
        if loop == "outer" and not lp.isOuter:
            continue
        if loop == "inner" and lp.isOuter:
            continue
        for ei in range(lp.edges.count):
            e = lp.edges.item(ei)
            tok = getattr(e, "entityToken", id(e))
            if tok in seen:
                continue
            if convex_only or concave_only:
                is_conc = _edge_is_concave(e)
                if is_conc is None:
                    continue
                if concave_only and not is_conc:
                    continue
                if convex_only and is_conc:
                    continue
            seen.add(tok)
            col.add(e)
    if col.count == 0:
        raise CADRuleError(
            f"find_face_loop_edges(loop={loop!r}, convex_only={convex_only}, concave_only={concave_only}) "
            "matched 0 edges on face."
        )
    return col


def find_nearest_face(
    body: adsk.fusion.BRepBody,
    pt_mm: Sequence[float],
    surface_type: Optional[str] = None,
) -> adsk.fusion.BRepFace:
    """Pick the BRepFace on `body` closest to `pt_mm` (optional `surface_type`: 'plane'|'cylinder'|'cone'|'torus'|'nurbs')."""
    type_map = {
        "plane": adsk.core.SurfaceTypes.PlaneSurfaceType,
        "cylinder": adsk.core.SurfaceTypes.CylinderSurfaceType,
        "cone": adsk.core.SurfaceTypes.ConeSurfaceType,
        "torus": adsk.core.SurfaceTypes.TorusSurfaceType,
        "nurbs": adsk.core.SurfaceTypes.NurbsSurfaceType,
    }
    want_type = type_map.get(surface_type) if surface_type else None
    target = adsk.core.Point3D.create(pt_mm[0] * MM, pt_mm[1] * MM, pt_mm[2] * MM)
    best = None
    best_d = 1e9
    for i in range(body.faces.count):
        f = body.faces.item(i)
        if want_type is not None and f.geometry.surfaceType != want_type:
            continue
        d_mm = f.centroid.distanceTo(target) / MM
        if d_mm < best_d:
            best_d = d_mm
            best = f
    if best is None:
        raise CADRuleError(f"No face found on '{body.name}' matching surface_type={surface_type!r} near {pt_mm}.")
    return best


def _brep_entity_type(kind: str):
    m = {
        "face": adsk.fusion.BRepEntityTypes.BRepFaceEntityType,
        "edge": adsk.fusion.BRepEntityTypes.BRepEdgeEntityType,
        "body": adsk.fusion.BRepEntityTypes.BRepBodyEntityType,
        "vertex": adsk.fusion.BRepEntityTypes.BRepVertexEntityType,
    }
    if kind not in m:
        raise CADRuleError(f"Invalid entity_type={kind!r}. Choose from {tuple(m.keys())}.")
    return m[kind]


def find_brep_near_point(
    comp: adsk.fusion.Component,
    pt_mm: Sequence[float],
    entity_type: str = "face",
    tol_mm: float = 0.5,
) -> adsk.core.ObjectCollection:
    """Native Fusion `Component.findBRepUsingPoint` (sorted nearest-first)."""
    pt = adsk.core.Point3D.create(pt_mm[0] * MM, pt_mm[1] * MM, pt_mm[2] * MM)
    hits = comp.findBRepUsingPoint(pt, _brep_entity_type(entity_type), tol_mm * MM, True)
    if hits is None or hits.count == 0:
        raise CADRuleError(f"find_brep_near_point({entity_type!r}, {pt_mm}, tol={tol_mm} mm) matched 0 entities.")
    return hits


def find_brep_by_ray(
    comp: adsk.fusion.Component,
    origin_mm: Sequence[float],
    dir_xyz: Sequence[float],
    entity_type: str = "face",
    tol_mm: float = -1.0,
) -> adsk.core.ObjectCollection:
    """Native Fusion `Component.findBRepUsingRay` (returns entities pierced along ray, nearest-first)."""
    pt = adsk.core.Point3D.create(origin_mm[0] * MM, origin_mm[1] * MM, origin_mm[2] * MM)
    vec = adsk.core.Vector3D.create(float(dir_xyz[0]), float(dir_xyz[1]), float(dir_xyz[2]))
    vec.normalize()
    hits = comp.findBRepUsingRay(pt, vec, _brep_entity_type(entity_type), tol_mm * MM if tol_mm > 0 else -1.0, True)
    if hits is None or hits.count == 0:
        raise CADRuleError(f"find_brep_by_ray({entity_type!r}, origin={origin_mm}, dir={dir_xyz}) matched 0 entities.")
    return hits


# ---------------------------------------------------------------------------
# Sketches & fx-bound offsets
# ---------------------------------------------------------------------------

def sketch_on_face(
    comp: adsk.fusion.Component,
    face: adsk.fusion.BRepFace,
    name: str,
    project_edges: bool = False,
    occurrence: Optional[adsk.fusion.Occurrence] = None,
) -> adsk.fusion.Sketch:
    """Create a named sketch on a planar BRepFace (uses addWithoutEdges by default)."""
    sketches = comp.sketches
    if project_edges:
        sk = sketches.add(face, occurrence) if occurrence else sketches.add(face)
    else:
        sk = sketches.addWithoutEdges(face, occurrence) if occurrence else sketches.addWithoutEdges(face)
    sk.name = name
    return sk


def project_and_offset(
    sketch: adsk.fusion.Sketch,
    source_entity,
    offset_expr: str,
    direction_pt_model_mm,
    make_source_construction: bool = True,
):
    """
    Project a BRepFace/BRepEdge into `sketch`, offset it, and BIND the created
    SketchOffsetDimension to `offset_expr` (e.g. 'wall_t', 'clr_slip', '3 mm') so
    parametric stress tests actually drive the offset!
    """
    if not isinstance(offset_expr, str) or not offset_expr.strip():
        raise CADRuleError(
            f"project_and_offset requires an expression string (e.g. 'wall_t' or 'clr_slip'), got {offset_expr!r}."
        )
    design = sketch.parentComponent.parentDesign
    eval_cm = design.unitsManager.evaluateExpression(offset_expr, "cm")
    if abs(eval_cm) < 1e-6:
        raise CADRuleError(f"offset_expr='{offset_expr}' evaluated to 0 mm; provide a non-zero expression.")

    projected = sketch.project(source_entity)
    curves = adsk.core.ObjectCollection.create()
    for i in range(projected.count):
        ent = projected.item(i)
        if isinstance(ent, adsk.fusion.SketchCurve):
            if make_source_construction:
                ent.isConstruction = True
            curves.add(ent)
    if curves.count == 0:
        raise CADRuleError(f"Projection onto '{sketch.name}' yielded zero SketchCurves.")

    p = direction_pt_model_mm
    dir_pt = sketch.modelToSketchSpace(adsk.core.Point3D.create(p[0] * MM, p[1] * MM, p[2] * MM))
    dir_pt.z = 0.0

    dims_before = sketch.sketchDimensions.count
    offset_curves = sketch.offset(curves, dir_pt, abs(eval_cm))
    mag_expr = offset_expr.strip()
    if mag_expr.startswith("-"):
        mag_expr = mag_expr[1:].strip()
    for di in range(dims_before, sketch.sketchDimensions.count):
        dim = sketch.sketchDimensions.item(di)
        if dim.parameter is not None:
            # Preserve the exact sign Fusion chose toward `dir_pt` while binding the magnitude expression
            sign_prefix = "-" if dim.parameter.value < 0 else ""
            dim.parameter.expression = f"{sign_prefix}({mag_expr})"
    return offset_curves


def select_profiles_bounded_by(sketch: adsk.fusion.Sketch, curves) -> adsk.core.ObjectCollection:
    """Return every profile whose loops are made exclusively of `curves`."""
    tokens = {c.entityToken for c in curves}
    col = adsk.core.ObjectCollection.create()
    for i in range(sketch.profiles.count):
        pr = sketch.profiles.item(i)
        owned = True
        for li in range(pr.profileLoops.count):
            loop = pr.profileLoops.item(li)
            for ci in range(loop.profileCurves.count):
                if loop.profileCurves.item(ci).sketchEntity.entityToken not in tokens:
                    owned = False
                    break
            if not owned:
                break
        if owned:
            col.add(pr)
    if col.count == 0:
        raise CADRuleError(
            f"No closed profile on '{sketch.name}' is bounded only by the supplied curves. "
            "Check that endpoints are Coincident and curves form a closed loop."
        )
    return col


def select_profile_by_centroid(
    sketch: adsk.fusion.Sketch,
    target_model_mm,
    max_dist_mm: Optional[float] = None,
) -> adsk.fusion.Profile:
    """Select the profile whose centroid is closest to `target_model_mm`."""
    if sketch.profiles.count == 0:
        raise CADRuleError(f"Sketch '{sketch.name}' has no closed profiles.")
    p = target_model_mm
    p_sk = sketch.modelToSketchSpace(adsk.core.Point3D.create(p[0] * MM, p[1] * MM, p[2] * MM))
    p_sk.z = 0.0
    best_prof, best_d_cm = None, 1e9
    for i in range(sketch.profiles.count):
        pr = sketch.profiles.item(i)
        d = pr.areaProperties().centroid.distanceTo(p_sk)
        if d < best_d_cm:
            best_d_cm, best_prof = d, pr
    if max_dist_mm is not None and (best_d_cm / MM) > max_dist_mm:
        raise CADRuleError(
            f"No profile on '{sketch.name}' within {max_dist_mm} mm of {target_model_mm} "
            f"(closest={best_d_cm / MM:.2f} mm)."
        )
    return best_prof


def select_profile_by_area(sketch: adsk.fusion.Sketch, mode: str = "largest") -> adsk.fusion.Profile:
    """Select a profile by area (only safe on sketches without auto-projected face edges)."""
    if sketch.profiles.count == 0:
        raise CADRuleError(f"Sketch '{sketch.name}' has no closed profiles.")
    profs = [
        (sketch.profiles.item(i), sketch.profiles.item(i).areaProperties().area)
        for i in range(sketch.profiles.count)
    ]
    profs.sort(key=lambda x: x[1], reverse=(mode == "largest"))
    return profs[0][0]


# ---------------------------------------------------------------------------
# Solid modeling verbs (Extrude, Revolve, Mirror, Split, Lip, Holes)
# ---------------------------------------------------------------------------

def direction_toward_body(
    sketch: adsk.fusion.Sketch,
    target_body: adsk.fusion.BRepBody,
    into_body: bool = True,
    sketch_occ: Optional[adsk.fusion.Occurrence] = None,
):
    """
    Compute Positive vs. Negative extent direction geometrically.
    1. If `sketch` sits directly on a planar BRepFace of `target_body`, use `-host_face_normal`
       directly (immune to hollow/U-channel/C-shape bounding-box-center traps!).
    2. Otherwise fall back to `(body_bbox_center - sketch_origin)`.
    """
    tr = sketch.transform.copy()
    if sketch_occ is not None:
        tr.transformBy(sketch_occ.transform2)
    sk_z = adsk.core.Vector3D.create(0.0, 0.0, 1.0)
    sk_z.transformBy(tr)
    sk_z.normalize()
    sk_org = adsk.core.Point3D.create(0.0, 0.0, 0.0)
    sk_org.transformBy(tr)

    # Prefer exact host face normal when sketch is coplanar with a planar face of target_body
    for fi in range(target_body.faces.count):
        f = target_body.faces.item(fi)
        if f.geometry.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType:
            continue
        ok, fn = f.evaluator.getNormalAtPoint(f.pointOnFace)
        if not ok:
            continue
        fn.normalize()
        if abs(fn.dotProduct(sk_z)) > 0.998:
            p = f.pointOnFace
            plane_dist = abs((sk_org.x - p.x) * fn.x + (sk_org.y - p.y) * fn.y + (sk_org.z - p.z) * fn.z)
            if plane_dist < 1e-4:
                # Outward normal is fn -> inward into body is -fn
                inward_dot = sk_z.dotProduct(adsk.core.Vector3D.create(-fn.x, -fn.y, -fn.z))
                positive_goes_into = inward_dot > 0.0
                use_pos = positive_goes_into if into_body else (not positive_goes_into)
                return (
                    adsk.fusion.ExtentDirections.PositiveExtentDirection
                    if use_pos
                    else adsk.fusion.ExtentDirections.NegativeExtentDirection
                )

    bb = target_body.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
    to_body = adsk.core.Vector3D.create(cx - sk_org.x, cy - sk_org.y, cz - sk_org.z)
    dot = sk_z.dotProduct(to_body)
    if abs(dot) < 1e-6:
        raise CADRuleError(
            f"Sketch '{sketch.name}' lies on a midplane of '{target_body.name}'; pass direction explicitly."
        )
    positive_goes_into = dot > 0.0
    use_pos = positive_goes_into if into_body else (not positive_goes_into)
    return (
        adsk.fusion.ExtentDirections.PositiveExtentDirection
        if use_pos
        else adsk.fusion.ExtentDirections.NegativeExtentDirection
    )


def _auto_cut_direction(profile, operation, participant_bodies, sketch_occ=None):
    if participant_bodies and operation == adsk.fusion.FeatureOperations.CutFeatureOperation:
        sk = profile.item(0).parentSketch if isinstance(profile, adsk.core.ObjectCollection) else profile.parentSketch
        return direction_toward_body(sk, list(participant_bodies)[0], into_body=True, sketch_occ=sketch_occ)
    return adsk.fusion.ExtentDirections.PositiveExtentDirection


def extrude_to_face(
    comp: adsk.fusion.Component,
    profile,
    target_face: adsk.fusion.BRepFace,
    operation=None,
    name: Optional[str] = None,
    participant_bodies=None,
    direction=None,
    sketch_occ: Optional[adsk.fusion.Occurrence] = None,
    is_chained: bool = False,
) -> adsk.fusion.ExtrudeFeature:
    """Extrude associatively up to a mating BRepFace (`ToEntityExtentDefinition`, `is_chained=False` by default so extrudes never stop early on chained pocket floors)."""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    ext_in = comp.features.extrudeFeatures.createInput(profile, operation)
    ext_in.setOneSideExtent(
        adsk.fusion.ToEntityExtentDefinition.create(target_face, bool(is_chained)),
        direction or _auto_cut_direction(profile, operation, participant_bodies, sketch_occ),
    )
    if participant_bodies:
        ext_in.participantBodies = list(participant_bodies)
    feat = comp.features.extrudeFeatures.add(ext_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def extrude_through_all(
    comp: adsk.fusion.Component,
    profile,
    operation=None,
    direction=None,
    name: Optional[str] = None,
    participant_bodies=None,
    sketch_occ: Optional[adsk.fusion.Occurrence] = None,
) -> adsk.fusion.ExtrudeFeature:
    """ThroughAll extrude scoped to `participant_bodies`."""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    ext_in = comp.features.extrudeFeatures.createInput(profile, operation)
    ext_in.setOneSideExtent(
        adsk.fusion.ThroughAllExtentDefinition.create(),
        direction or _auto_cut_direction(profile, operation, participant_bodies, sketch_occ),
    )
    if participant_bodies:
        ext_in.participantBodies = list(participant_bodies)
    feat = comp.features.extrudeFeatures.add(ext_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def extrude_distance(
    comp: adsk.fusion.Component,
    profile,
    expr: str,
    operation=None,
    name: Optional[str] = None,
    participant_bodies=None,
    direction=None,
    start_offset_expr: Optional[str] = None,
    sketch_occ: Optional[adsk.fusion.Occurrence] = None,
) -> adsk.fusion.ExtrudeFeature:
    """Extrude by an fx expression (with optional parameterized `start_offset_expr`) and assert health."""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    ext_in = comp.features.extrudeFeatures.createInput(profile, operation)
    if start_offset_expr:
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByString(start_offset_expr)
        )
    ext_in.setOneSideExtent(
        adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString(expr)),
        direction if direction is not None else _auto_cut_direction(profile, operation, participant_bodies, sketch_occ),
    )
    if participant_bodies:
        ext_in.participantBodies = list(participant_bodies)
    feat = comp.features.extrudeFeatures.add(ext_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def revolve_profile(
    comp: adsk.fusion.Component,
    profile,
    axis,
    angle_expr: str = "360 deg",
    operation=None,
    name: Optional[str] = None,
    participant_bodies=None,
) -> adsk.fusion.RevolveFeature:
    """Create a parametric RevolveFeature (shafts, pulleys, bearing housings, bushings)."""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    rev_in = comp.features.revolveFeatures.createInput(profile, axis, operation)
    rev_in.setAngleExtent(False, adsk.core.ValueInput.createByString(angle_expr))
    if participant_bodies:
        rev_in.participantBodies = list(participant_bodies)
    feat = comp.features.revolveFeatures.add(rev_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def cut_constant_wall_pocket(
    comp: adsk.fusion.Component,
    body: adsk.fusion.BRepBody,
    host_face: adsk.fusion.BRepFace,
    wall_t_expr: str,
    depth_expr: str,
    name: str = "POCKET_WeightRelief",
    floor_fillet_expr: Optional[str] = None,
):
    """
    Leaf constant-wall silhouette pocket idiom (e.g. I-beam/C-channel dogleg weight relief):
      1. Sketch on `host_face` (`addWithoutEdges`)
      2. Project `host_face` outer silhouette & offset inward by `wall_t_expr` (fx-bound!)
      3. Cut inward by `depth_expr` scoped strictly to `body`
      4. Optionally apply Tier-2 concave floor root fillet via `find_face_loop_edges` + `apply_fillet`
    Returns `(sketch, cut_feature, floor_face)`.
    """
    sk = sketch_on_face(comp, host_face, f"SK_{name}")
    c = host_face.centroid
    # Project face boundary and offset INWARD toward host_face centroid (verify area < host_face.area!)
    dir_pt_mm = (c.x / MM, c.y / MM, c.z / MM)
    dims_before = sk.sketchDimensions.count
    project_and_offset(sk, host_face, str(wall_t_expr), dir_pt_mm)
    prof = find_largest_profile(sk)
    if prof.areaProperties().area >= host_face.area * 0.99:
        # Direction flipped outward (e.g. centroid outside concave face); negate offset dim so it moves inward!
        for di in range(dims_before, sk.sketchDimensions.count):
            dim = sk.sketchDimensions.item(di)
            if dim.parameter is not None:
                e = dim.parameter.expression.strip()
                dim.parameter.expression = e[1:].strip() if e.startswith("-") else f"-({e})"
        prof = find_largest_profile(sk)
    if prof.areaProperties().area >= host_face.area * 0.99:
        raise CADRuleError(
            f"cut_constant_wall_pocket('{name}'): offset profile area ({prof.areaProperties().area:.2f} cm²) "
            f"is not smaller than host face ({host_face.area:.2f} cm²)."
        )
    cut_feat = extrude_distance(
        comp,
        prof,
        depth_expr,
        operation=adsk.fusion.FeatureOperations.CutFeatureOperation,
        name=f"EX_{name}",
        participant_bodies=[body],
    )
    # Identify newly created pocket floor face (parallel to host_face, offset inward)
    floor_face = None
    try:
        for i in range(cut_feat.endFaces.count):
            ef = cut_feat.endFaces.item(i)
            if ef.geometry.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType:
                floor_face = ef
                break
    except Exception:
        floor_face = None
    if floor_fillet_expr and floor_face is not None:
        # Capture floor normal & coordinate before fillet replaces the BRepFace handle
        _, fn = floor_face.evaluator.getNormalAtPoint(floor_face.pointOnFace)
        fn.normalize()
        fc = floor_face.centroid
        f_coord_mm = (fc.x * fn.x + fc.y * fn.y + fc.z * fn.z) / MM
        edges = find_face_loop_edges(floor_face, loop="outer", concave_only=True)
        apply_fillet(comp, edges, floor_fillet_expr, name=f"FL_{name}_Floor")
        # Re-acquire live post-fillet floor face handle!
        try:
            floor_face = find_planar_face(body, (fn.x, fn.y, fn.z), mode="target", target_coord_mm=f_coord_mm)
        except Exception:
            floor_face = None
    return sk, cut_feat, floor_face


def loft_profiles(
    comp: adsk.fusion.Component,
    profiles: Sequence,
    operation=None,
    is_solid: bool = True,
    guide_rails: Optional[Sequence] = None,
    centerline=None,
    name: Optional[str] = None,
) -> adsk.fusion.LoftFeature:
    """Create a guarded LoftFeature across 2+ profiles (with optional guide rails / centerline)."""
    if len(profiles) < 2:
        raise CADRuleError("loft_profiles requires at least 2 profiles.")
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    loft_in = comp.features.loftFeatures.createInput(operation)
    loft_in.isSolid = bool(is_solid)
    for p in profiles:
        loft_in.loftSections.add(p)
    if guide_rails:
        for rail in guide_rails:
            loft_in.centerLineOrRails.addRail(rail)
    elif centerline is not None:
        loft_in.centerLineOrRails.addCenterLine(centerline)
    feat = comp.features.loftFeatures.add(loft_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def sweep_profile(
    comp: adsk.fusion.Component,
    profile,
    path_curves,
    is_chained: bool = True,
    operation=None,
    name: Optional[str] = None,
) -> adsk.fusion.SweepFeature:
    """Create a guarded SweepFeature along chained sketch/BRep curves."""
    if operation is None:
        operation = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    path = comp.features.createPath(path_curves, bool(is_chained))
    sw_in = comp.features.sweepFeatures.createInput(profile, path, operation)
    feat = comp.features.sweepFeatures.add(sw_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def shell_body(
    comp: adsk.fusion.Component,
    open_faces: Sequence[adsk.fusion.BRepFace],
    thickness_expr: str,
    direction: str = "inside",
    name: Optional[str] = None,
) -> adsk.fusion.ShellFeature:
    """Create a guarded fx-bound ShellFeature (open_faces removed, uniform wall `thickness_expr`)."""
    col = adsk.core.ObjectCollection.create()
    for f in open_faces:
        col.add(f)
    sh_in = comp.features.shellFeatures.createInput(col, False)
    val = adsk.core.ValueInput.createByString(thickness_expr)
    if direction == "inside":
        sh_in.insideThickness = val
    elif direction == "outside":
        sh_in.outsideThickness = val
    else:
        raise CADRuleError(f"shell_body direction must be 'inside' or 'outside'; got {direction!r}.")
    feat = comp.features.shellFeatures.add(sh_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def apply_draft(
    comp: adsk.fusion.Component,
    plane_or_axis,
    faces: Sequence[adsk.fusion.BRepFace],
    angle_expr: str,
    is_tangent_chain: bool = True,
    name: Optional[str] = None,
) -> adsk.fusion.DraftFeature:
    """Apply a guarded DraftFeature (required BEFORE fillets & Shell on injection-molded/cast parts)."""
    col = adsk.core.ObjectCollection.create()
    for f in faces:
        col.add(f)
    dr_in = comp.features.draftFeatures.createInput(col, plane_or_axis, bool(is_tangent_chain))
    dr_in.setSingleAngle(False, adsk.core.ValueInput.createByString(angle_expr))
    feat = comp.features.draftFeatures.add(dr_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def circular_pattern_features(
    comp: adsk.fusion.Component,
    entities: Sequence,
    axis,
    qty_expr: str,
    angle_expr: str = "360 deg",
    name: Optional[str] = None,
) -> adsk.fusion.CircularPatternFeature:
    """Create a guarded CircularPatternFeature (uses string/fx expressions, zero raw createByReal)."""
    col = adsk.core.ObjectCollection.create()
    for e in entities:
        col.add(e)
    cp_in = comp.features.circularPatternFeatures.createInput(col, axis)
    cp_in.quantity = adsk.core.ValueInput.createByString(str(qty_expr))
    cp_in.totalAngle = adsk.core.ValueInput.createByString(str(angle_expr))
    cp_in.isSymmetric = False
    feat = comp.features.circularPatternFeatures.add(cp_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def mirror_features(
    comp: adsk.fusion.Component,
    entities: Sequence,
    mirror_plane,
    name: Optional[str] = None,
    combine_bodies: bool = True,
) -> adsk.fusion.MirrorFeature:
    """Atomically mirror bodies OR a feature group (e.g., pocket + its Tier-2 fillets/chamfers)."""
    col = adsk.core.ObjectCollection.create()
    for ent in entities:
        col.add(ent)
    m_in = comp.features.mirrorFeatures.createInput(col, mirror_plane)
    try:
        m_in.isCombine = combine_bodies
    except Exception:
        pass
    feat = comp.features.mirrorFeatures.add(m_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def split_body(
    comp: adsk.fusion.Component,
    body: adsk.fusion.BRepBody,
    splitting_tool,
    name: Optional[str] = None,
    extend_tool: bool = True,
) -> adsk.fusion.SplitBodyFeature:
    """Split a Pattern-A master shell cleanly along a datum plane or surface."""
    sb_in = comp.features.splitBodyFeatures.createInput(body, splitting_tool, extend_tool)
    feat = comp.features.splitBodyFeatures.add(sb_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


# ---------------------------------------------------------------------------
# Process-aware DFM-guarded Fillets, Chamfers, & Interlocking Lips
# ---------------------------------------------------------------------------

def _iter_collection(edges):
    if isinstance(edges, adsk.core.ObjectCollection):
        return [edges.item(i) for i in range(edges.count)]
    return list(edges)


def _as_collection(items) -> adsk.core.ObjectCollection:
    if isinstance(items, adsk.core.ObjectCollection):
        return items
    col = adsk.core.ObjectCollection.create()
    for x in items:
        col.add(x)
    return col


def _check_fillet_dfm(comp: adsk.fusion.Component, edge_list: list, radius_expr: str) -> None:
    """Enforce declared FDM Print-Z down-facing ban and CNC tool-R / bottom-fillet guards at call time."""
    if not edge_list:
        raise CADRuleError("apply_fillet called with empty edge set.")
    design = comp.parentDesign
    body = edge_list[0].body
    spec = _part_spec(design, body) or _part_spec(design, comp)
    if not spec:
        return
    proc = spec.get("process")
    ax_raw = spec.get("primary_axis")
    if not ax_raw:
        return
    up = adsk.core.Vector3D.create(*[float(v) for v in ax_raw])
    up.normalize()
    r_mm = design.unitsManager.evaluateExpression(radius_expr, "cm") / MM

    if proc == "fdm":
        # Ban filleting ANY down-facing horizontal edge (build-plate OR internal bridge underside!)
        for e in edge_list:
            if e.faces.count != 2:
                continue
            p = e.pointOnEdge
            for fi in range(2):
                ok, n = e.faces.item(fi).evaluator.getNormalAtPoint(p)
                if ok:
                    n.normalize()
                    if n.dotProduct(up) < -0.95:
                        # Down-facing horizontal face meets another face -> check if convex overhang
                        is_conc = _edge_is_concave(e)
                        if is_conc is False:
                            raise DFMViolationError(
                                f"FDM Print-Z violation on '{body.name}': attempted R={r_mm:.2f} mm fillet on a "
                                "down-facing horizontal edge (build plate or internal bridge overhang, normal = -print_z). "
                                "Filleted bottom overhangs curl/droop. Use sdk.apply_chamfer(..., '1 mm') at 45° instead."
                            )
    elif proc == "cnc":
        tool_r = float(spec.get("tool_radius_mm", 1.5))
        min_r = tool_r + 0.25
        for e in edge_list:
            g = e.geometry
            is_conc = _edge_is_concave(e)
            if is_conc is True and g and g.curveType == adsk.core.Curve3DTypes.Line3DCurveType:
                p1, p2 = e.startVertex.geometry, e.endVertex.geometry
                v = adsk.core.Vector3D.create(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z)
                if v.length > 1e-9:
                    v.normalize()
                    if abs(v.dotProduct(up)) > 0.95 and r_mm < min_r - 1e-3:
                        raise DFMViolationError(
                            f"CNC tool-radius violation on '{body.name}': internal vertical corner R={r_mm:.2f} mm "
                            f"< min {min_r:.2f} mm (tool_radius {tool_r:.2f} mm + 0.25 mm). Increase fillet radius."
                        )
            # Warn/block convex external bottom fillets (expensive ball-endmill 3D surfacing)
            if is_conc is False and e.faces.count == 2:
                p = e.pointOnEdge
                for fi in range(2):
                    ok, n = e.faces.item(fi).evaluator.getNormalAtPoint(p)
                    if ok:
                        n.normalize()
                        if n.dotProduct(up) < -0.95 and r_mm >= 0.8:
                            raise DFMViolationError(
                                f"CNC setup-cost violation on '{body.name}': convex external bottom fillet "
                                f"R={r_mm:.2f} mm forces 3D ball-endmill surfacing. Use sdk.apply_chamfer(..., '0.5 mm') instead."
                            )


def apply_fillet(
    comp: adsk.fusion.Component,
    edges,
    radius_expr: str,
    name: Optional[str] = None,
    tangent_chain: bool = True,
    allow_override: bool = False,
) -> adsk.fusion.FilletFeature:
    """Process-aware FilletFeature wrapper (checks FDM Print-Z & CNC tool-R rules before adding)."""
    edge_list = _iter_collection(edges)
    if not allow_override:
        _check_fillet_dfm(comp, edge_list, radius_expr)
    fl_in = comp.features.filletFeatures.createInput()
    fl_in.addConstantRadiusEdgeSet(
        _as_collection(edge_list),
        adsk.core.ValueInput.createByString(radius_expr),
        tangent_chain,
    )
    feat = comp.features.filletFeatures.add(fl_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def apply_rule_fillet(
    comp: adsk.fusion.Component,
    targets,
    radius_expr: str,
    between_targets=None,
    topology: str = "all",
    name: Optional[str] = None,
) -> adsk.fusion.FilletFeature:
    """
    Topology-resilient native Fusion Rule Fillet targeting Features or Faces (survives
    edge-ID changes during parametric stress tests).
    `topology`: 'all' | 'rounds' (convex) | 'fillets' (concave).
    """
    topo_map = {
        "all": adsk.fusion.RuleFilletTopologyTypes.RoundsAndFilletsRuleFilletTopologyType,
        "rounds": adsk.fusion.RuleFilletTopologyTypes.RoundsOnlyRuleFilletTopologyType,
        "fillets": adsk.fusion.RuleFilletTopologyTypes.FilletsOnlyRuleFilletTopologyType,
    }
    if topology not in topo_map:
        raise CADRuleError(f"Invalid topology={topology!r}. Use 'all', 'rounds', or 'fillets'.")
    rf_in = comp.features.filletFeatures.createRuleFilletInput()
    r_val = adsk.core.ValueInput.createByString(radius_expr)
    rf_in.radius = r_val
    rf_in.topologyType = topo_map[topology]
    if between_targets is not None:
        rf_in.setByBetweenFacesOrFeatures(list(targets), list(between_targets))
    else:
        rf_in.setByAllEdges(list(targets))
    feat = comp.features.filletFeatures.addRuleFillet(rf_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def apply_chamfer(
    comp: adsk.fusion.Component,
    edges,
    dist_expr: str,
    name: Optional[str] = None,
    tangent_chain: bool = False,
    dist2_expr: Optional[str] = None,
    angle_expr: Optional[str] = None,
    is_flipped: bool = False,
) -> adsk.fusion.ChamferFeature:
    """Expression-driven equal, two-distance, or distance-and-angle ChamferFeature wrapper."""
    col = _as_collection(_iter_collection(edges))
    if col.count == 0:
        raise CADRuleError("apply_chamfer called with empty edge set.")
    ch_in = comp.features.chamferFeatures.createInput2()
    if angle_expr:
        ch_in.chamferEdgeSets.addDistanceAndAngleChamferEdgeSet(
            col,
            adsk.core.ValueInput.createByString(dist_expr),
            adsk.core.ValueInput.createByString(angle_expr),
            bool(is_flipped),
            tangent_chain,
        )
    elif dist2_expr:
        ch_in.chamferEdgeSets.addTwoDistancesChamferEdgeSet(
            col,
            adsk.core.ValueInput.createByString(dist_expr),
            adsk.core.ValueInput.createByString(dist2_expr),
            bool(is_flipped),
            tangent_chain,
        )
    else:
        ch_in.chamferEdgeSets.addEqualDistanceChamferEdgeSet(
            col,
            adsk.core.ValueInput.createByString(dist_expr),
            tangent_chain,
        )
    feat = comp.features.chamferFeatures.add(ch_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def add_web(
    comp: adsk.fusion.Component,
    curves,
    thickness_expr: str,
    target_body: Optional[adsk.fusion.BRepBody] = None,
    depth_expr: Optional[str] = None,
    is_symmetric: bool = True,
    extend_curves: bool = True,
    name: Optional[str] = None,
):
    """Native Fusion WebFeature (internal stiffening grid automatically terminating at curved walls)."""
    col = _as_collection(curves if isinstance(curves, (list, tuple)) else [curves])
    w_in = comp.features.webFeatures.createInput(
        col, adsk.core.ValueInput.createByString(thickness_expr)
    )
    w_in.isSymmetric = bool(is_symmetric)
    w_in.isExtended = bool(extend_curves)
    if target_body is not None:
        w_in.targetBody = target_body
    if depth_expr:
        w_in.setDepthExtent(adsk.core.ValueInput.createByString(depth_expr))
    else:
        w_in.setToNextExtent()
    feat = comp.features.webFeatures.add(w_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def add_rib(
    comp: adsk.fusion.Component,
    curves,
    thickness_expr: str,
    target_body: Optional[adsk.fusion.BRepBody] = None,
    depth_expr: Optional[str] = None,
    is_symmetric: bool = True,
    name: Optional[str] = None,
):
    """Native Fusion RibFeature (structural gussets terminating cleanly into curved/angled walls)."""
    col = _as_collection(curves if isinstance(curves, (list, tuple)) else [curves])
    r_in = comp.features.ribFeatures.createInput(
        col, adsk.core.ValueInput.createByString(thickness_expr)
    )
    r_in.isSymmetric = bool(is_symmetric)
    if target_body is not None:
        r_in.targetBody = target_body
    if depth_expr:
        r_in.setDepthExtent(adsk.core.ValueInput.createByString(depth_expr))
    else:
        r_in.setToNextExtent()
    feat = comp.features.ribFeatures.add(r_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def measure_angle_deg(design: adsk.fusion.Design, geom1, geom2, geom3=None) -> float:
    """Measure angle in degrees via native Fusion `MeasureManager.measureAngle` (e.g. transmission angle μ)."""
    mm_mgr = adsk.core.Application.get().measureManager
    res = mm_mgr.measureAngle(geom1, geom2, geom3) if geom3 is not None else mm_mgr.measureAngle(geom1, geom2)
    return math.degrees(res.value)


def combine_cut_keep_tools(
    comp: adsk.fusion.Component,
    target_body: adsk.fusion.BRepBody,
    tool_bodies: Sequence[adsk.fusion.BRepBody],
    name: Optional[str] = None,
) -> adsk.fusion.CombineFeature:
    """Boolean Cut keeping tool bodies intact (first half of the interlocking alignment-lip idiom)."""
    tools = _as_collection(tool_bodies)
    cb_in = comp.features.combineFeatures.createInput(target_body, tools)
    cb_in.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    cb_in.isKeepToolBodies = True
    feat = comp.features.combineFeatures.add(cb_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def offset_faces_param(
    comp: adsk.fusion.Component,
    faces,
    clr_param_name: str,
    sign: int = -1,
    name: Optional[str] = None,
) -> adsk.fusion.OffsetFacesFeature:
    """
    Strictly scoped, parameterized OffsetFaces (ONLY for <= 1.0 mm mating-lip clearances
    immediately after Combine Cut / SplitBody). Refuses raw literals or offsets > 1.0 mm.
    """
    design = comp.parentDesign
    up = design.userParameters.itemByName(clr_param_name)
    if up is None:
        raise CADRuleError(
            f"offset_faces_param requires an existing fx User Parameter name (got {clr_param_name!r}). "
            "Declare e.g. sdk.ensure_user_param(design, 'clr_seam', '0.15 mm') first."
        )
    val_mm = abs(up.value / MM)
    if val_mm > 1.0 + 1e-4:
        raise CADRuleError(
            f"offset_faces_param('{clr_param_name}') = {val_mm:.2f} mm exceeds the 1.0 mm mating-clearance cap. "
            "Do not use OffsetFaces to resize geometry — fix the source sketch/extrude instead."
        )
    expr = f"-{clr_param_name}" if sign < 0 else clr_param_name
    of_in = comp.features.offsetFacesFeatures.createInput(
        _as_collection(_iter_collection(faces)),
        adsk.core.ValueInput.createByString(expr),
    )
    feat = comp.features.offsetFacesFeatures.add(of_in)
    feat.name = name or f"OF_{clr_param_name}_Clr"
    return assert_healthy(feat, feat.name)


def add_interlocking_lip(
    comp: adsk.fusion.Component,
    male_body: adsk.fusion.BRepBody,
    female_body: adsk.fusion.BRepBody,
    clr_param_name: str,
    name_prefix: str = "Lip",
) -> tuple:
    """
    Atomic Pattern-A interlocking alignment-lip idiom:
      1. Snapshot female_body face tokens
      2. Combine Cut (Keep Tools = True) carving exact female pocket from male lip
      3. Apply parameterized OffsetFaces (`-clr_param_name`, <= 1.0 mm) to the newly carved pocket walls
    """
    before_tokens = {female_body.faces.item(i).entityToken for i in range(female_body.faces.count)}
    cb = combine_cut_keep_tools(comp, female_body, [male_body], name=f"CB_{name_prefix}_Cut")
    new_faces = [
        female_body.faces.item(i)
        for i in range(female_body.faces.count)
        if female_body.faces.item(i).entityToken not in before_tokens
    ]
    if not new_faces:
        raise CADRuleError(
            f"add_interlocking_lip('{name_prefix}'): Combine Cut created 0 new pocket faces on '{female_body.name}'. "
            "Verify male lip overlaps female_body before calling add_interlocking_lip."
        )
    of = offset_faces_param(comp, new_faces, clr_param_name, sign=-1, name=f"OF_{name_prefix}_Clr")
    return cb, of


# ---------------------------------------------------------------------------
# Native HoleFeature wrappers (direction & volume-drop verified)
# ---------------------------------------------------------------------------

def _align_hole_direction(h_in, sketch: adsk.fusion.Sketch, drill_dir_xyz) -> None:
    sk_z = adsk.core.Vector3D.create(0.0, 0.0, 1.0)
    sk_z.transformBy(sketch.transform)
    sk_z.normalize()
    td = adsk.core.Vector3D.create(*[float(v) for v in drill_dir_xyz])
    td.normalize()
    if (-sk_z.dotProduct(td)) < 0.0:
        h_in.isDefaultDirection = False


def _verify_hole_cut(feat: adsk.fusion.HoleFeature, bodies, before_vol: float, name: str) -> adsk.fusion.HoleFeature:
    assert_healthy(feat, name)
    if bodies:
        after_vol = sum(b.volume for b in bodies)
        if after_vol >= before_vol - 1e-7:
            raise CADRuleError(
                f"HoleFeature '{name}' removed 0 volume from target bodies (drilled into air!). "
                "Pass drill_dir_xyz pointing INTO the body or flip is_default_direction."
            )
    return feat


def add_simple_holes(
    comp: adsk.fusion.Component,
    sketch_points: Sequence[adsk.fusion.SketchPoint],
    hole_dia_expr: str,
    depth_expr: Optional[str] = None,
    name: Optional[str] = None,
    participant_bodies=None,
    drill_dir_xyz=None,
) -> adsk.fusion.HoleFeature:
    """Create a native simple HoleFeature and verify it actually removes material."""
    pts = _as_collection(sketch_points)
    bodies = list(participant_bodies) if participant_bodies else []
    before_vol = sum(b.volume for b in bodies)
    h_in = comp.features.holeFeatures.createSimpleInput(adsk.core.ValueInput.createByString(hole_dia_expr))
    h_in.setPositionBySketchPoints(pts)
    if depth_expr:
        h_in.setDistanceExtent(adsk.core.ValueInput.createByString(depth_expr))
    else:
        h_in.setAllExtent(adsk.fusion.ExtentDirections.PositiveExtentDirection)
    if drill_dir_xyz is not None and sketch_points:
        _align_hole_direction(h_in, sketch_points[0].parentSketch, drill_dir_xyz)
    if bodies:
        h_in.participantBodies = bodies
    feat = comp.features.holeFeatures.add(h_in)
    if name:
        feat.name = name
    return _verify_hole_cut(feat, bodies, before_vol, name or feat.name)


def add_counterbored_holes(
    comp: adsk.fusion.Component,
    sketch_points: Sequence[adsk.fusion.SketchPoint],
    hole_dia_expr: str,
    cb_dia_expr: str,
    cb_depth_expr: str,
    depth_expr: Optional[str] = None,
    name: Optional[str] = None,
    participant_bodies=None,
    drill_dir_xyz=None,
    screw_head_od_mm: Optional[float] = None,
) -> adsk.fusion.HoleFeature:
    """
    Create a native counterbored HoleFeature, verifying material removal AND (on FDM parts
    when `screw_head_od_mm` is supplied) refusing zero-clearance counterbores (< +0.3 mm).
    """
    design = comp.parentDesign
    if screw_head_od_mm is not None:
        cb_mm = design.unitsManager.evaluateExpression(cb_dia_expr, "cm") / MM
        spec = _part_spec(design, comp)
        min_clr = 0.30 if (spec and spec.get("process") == "fdm") else 0.15
        if cb_mm - screw_head_od_mm < min_clr - 1e-4:
            raise DFMViolationError(
                f"Counterbore '{name or cb_dia_expr}' Ø{cb_mm:.2f} mm leaves only {cb_mm - screw_head_od_mm:.2f} mm "
                f"clearance on Ø{screw_head_od_mm:.2f} mm head (min required: +{min_clr:.2f} mm). Increase cb_dia_expr."
            )

    pts = _as_collection(sketch_points)
    bodies = list(participant_bodies) if participant_bodies else []
    before_vol = sum(b.volume for b in bodies)
    h_in = comp.features.holeFeatures.createCounterboreInput(
        adsk.core.ValueInput.createByString(hole_dia_expr),
        adsk.core.ValueInput.createByString(cb_dia_expr),
        adsk.core.ValueInput.createByString(cb_depth_expr),
    )
    h_in.setPositionBySketchPoints(pts)
    if depth_expr:
        h_in.setDistanceExtent(adsk.core.ValueInput.createByString(depth_expr))
    else:
        h_in.setAllExtent(adsk.fusion.ExtentDirections.PositiveExtentDirection)
    if drill_dir_xyz is not None and sketch_points:
        _align_hole_direction(h_in, sketch_points[0].parentSketch, drill_dir_xyz)
    if bodies:
        h_in.participantBodies = bodies
    feat = comp.features.holeFeatures.add(h_in)
    if name:
        feat.name = name
    return _verify_hole_cut(feat, bodies, before_vol, name or feat.name)


# ---------------------------------------------------------------------------
# Assembly, Hardware Ownership, Kinematics, Sweeps, & Stress Testing
# ---------------------------------------------------------------------------

def safe_group_timeline(design_or_tl, start_idx: int, end_idx: int, name: str):
    """Create a named GRP_ TimelineGroup over [start_idx, end_idx]; accepts Design or Timeline."""
    tl = design_or_tl.timeline if hasattr(design_or_tl, "timeline") else design_or_tl
    end_idx = min(end_idx, tl.markerPosition - 1)
    if end_idx < start_idx:
        return None
    nested = [tl.item(i).name for i in range(start_idx, end_idx + 1) if tl.item(i).isGroup]
    if nested:
        raise SequenceViolationError(
            f"Cannot create '{name}' over [{start_idx}, {end_idx}]: overlaps existing group(s) {nested}."
        )
    if end_idx == start_idx:
        return None
    g = tl.timelineGroups.add(start_idx, end_idx)
    g.name = name
    return g


def mate_coaxial_rigid(
    parent_comp: adsk.fusion.Component,
    moving_occ: adsk.fusion.Occurrence,
    moving_circle_edge: adsk.fusion.BRepEdge,
    target_circle_edge: adsk.fusion.BRepEdge,
    name: str,
    axis_vec,
    expect_centroid_sign: Optional[int] = None,
    anchor_pt_mm=None,
) -> adsk.fusion.Joint:
    """
    Create a coaxial Rigid Joint between two circular edges.
    When `expect_centroid_sign` (+1 or -1) is provided for asymmetric parts (screws, inserts),
    verifies head/shank orientation and flips once if inverted. Pass `expect_centroid_sign=None`
    for axially symmetric parts (bearings, plain washers, symmetric spacers).
    """
    jg1 = adsk.fusion.JointGeometry.createByCurve(moving_circle_edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
    jg2 = adsk.fusion.JointGeometry.createByCurve(target_circle_edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
    ji = parent_comp.joints.createInput(jg1, jg2)
    ji.setAsRigidJointMotion()
    j = parent_comp.joints.add(ji)
    j.name = name

    if expect_centroid_sign is not None:
        ax = adsk.core.Vector3D.create(*[float(v) for v in axis_vec])
        ax.normalize()
        if anchor_pt_mm is None:
            c = adsk.core.Circle3D.cast(target_circle_edge.geometry).center
            anchor = (c.x / MM, c.y / MM, c.z / MM)
        else:
            anchor = anchor_pt_mm

        def _side() -> float:
            bb = moving_occ.boundingBox
            mid = (
                0.5 * (bb.minPoint.x + bb.maxPoint.x) / MM,
                0.5 * (bb.minPoint.y + bb.maxPoint.y) / MM,
                0.5 * (bb.minPoint.z + bb.maxPoint.z) / MM,
            )
            return (mid[0] - anchor[0]) * ax.x + (mid[1] - anchor[1]) * ax.y + (mid[2] - anchor[2]) * ax.z

        s = _side()
        if abs(s) >= 0.05 and s * expect_centroid_sign < 0.0:
            j.isFlipped = not j.isFlipped
            adsk.doEvents()
            if _side() * expect_centroid_sign < 0.0:
                raise CADRuleError(
                    f"Joint '{name}' lands on wrong side in both orientations; check selected circular edges."
                )
    return assert_healthy(j, name)


def add_as_built_joint(
    root: adsk.fusion.Component,
    occ1: adsk.fusion.Occurrence,
    occ2: adsk.fusion.Occurrence,
    motion: str,
    name: str,
    pivot_edge: Optional[adsk.fusion.BRepEdge] = None,
    min_deg: Optional[float] = None,
    max_deg: Optional[float] = None,
) -> adsk.fusion.AsBuiltJoint:
    """
    Create a zero-Snapshot AsBuiltJoint ('rigid' | 'revolute' | 'cylindrical' | 'slider').
    For non-rigid joints, pass `pivot_edge` (actual circular bore BRepEdge, never hardcoded XYZ!).
    """
    geom = (
        adsk.fusion.JointGeometry.createByCurve(pivot_edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
        if pivot_edge is not None
        else None
    )
    ab_in = root.asBuiltJoints.createInput(occ1, occ2, geom)
    if motion == "rigid":
        ab_in.setAsRigidJointMotion()
    elif motion == "revolute":
        if geom is None:
            raise CADRuleError(f"Revolute AsBuiltJoint '{name}' requires pivot_edge (circular BRepEdge).")
        ab_in.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    elif motion == "cylindrical":
        if geom is None:
            raise CADRuleError(f"Cylindrical AsBuiltJoint '{name}' requires pivot_edge (circular BRepEdge).")
        ab_in.setAsCylindricalJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    elif motion == "slider":
        if geom is None:
            raise CADRuleError(f"Slider AsBuiltJoint '{name}' requires pivot_edge.")
        ab_in.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    else:
        raise ValueError(f"Unsupported motion={motion!r}. Use 'rigid', 'revolute', 'cylindrical', or 'slider'.")
    j = root.asBuiltJoints.add(ab_in)
    j.name = name
    if motion == "revolute" and (min_deg is not None or max_deg is not None):
        rm = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        if rm:
            if min_deg is not None:
                rm.rotationLimits.isMinimumValueEnabled = True
                rm.rotationLimits.minimumValue = math.radians(min_deg)
            if max_deg is not None:
                rm.rotationLimits.isMaximumValueEnabled = True
                rm.rotationLimits.maximumValue = math.radians(max_deg)
    return assert_healthy(j, name)


def rig_planar_loop(
    root: adsk.fusion.Component,
    frame_occ: adsk.fusion.Occurrence,
    pivot_specs: Sequence[tuple],
) -> list:
    """
    Rig a closed planar 4-bar linkage WITHOUT 3D Grübler over-constraint:
      - Grounds `frame_occ`
      - Wires the first N-1 pivots as `Revolute` and the final closing pivot as `Cylindrical`
        (releasing the single redundant axial DOF so Fusion's solver never locks up!)
    `pivot_specs`: [(occ1, occ2, bore_edge, name, min_deg, max_deg), ...]
    """
    if len(pivot_specs) < 3:
        raise CADRuleError("rig_planar_loop requires at least 3 pivots.")
    frame_occ.isGrounded = True
    joints = []
    for idx, spec in enumerate(pivot_specs):
        occ1, occ2, bore_edge, name = spec[:4]
        min_d = spec[4] if len(spec) > 4 else None
        max_d = spec[5] if len(spec) > 5 else None
        motion = "cylindrical" if idx == len(pivot_specs) - 1 else "revolute"
        joints.append(add_as_built_joint(root, occ1, occ2, motion, name, bore_edge, min_d, max_d))
    return joints


def sweep_joint_and_check(
    design: adsk.fusion.Design,
    joint,
    deltas_deg: Sequence[float],
    check_fn: Callable[[float], None],
) -> None:
    """
    Step a Revolute joint across 5+ poses (e.g. 0%, 25%, 50%, 75%, 100% of stroke),
    running `check_fn(delta_deg)` (interference + clearance) at each pose, then restore nominal.
    """
    rm = adsk.fusion.RevoluteJointMotion.cast(joint.jointMotion)
    if rm is None:
        raise CADRuleError(f"Joint '{joint.name}' is not a RevoluteJointMotion.")
    nominal = rm.rotationValue
    try:
        for d in deltas_deg:
            rm.rotationValue = nominal + math.radians(d)
            adsk.doEvents()
            check_fn(d)
    finally:
        rm.rotationValue = nominal
        adsk.doEvents()


def stress_test_param(
    design: adsk.fusion.Design,
    name: str,
    delta_expr: str,
    checks: Optional[Callable[[], None]] = None,
) -> None:
    """
    4-Invariant parametric stress test:
      0. Refuses to perturb `pose_*` parameters once 3D joints exist (use sweep_joint_and_check instead).
      1. Zero new unhealthy timeline items (both bumped & restored).
      2. Identical solid body count per component (catches silent body splits/collapses).
      3. Optional `checks()` (interferences + clearances) passes at bumped value.
      4. Clean restoration to nominal expression.
    """
    root = design.rootComponent
    if name.startswith("pose_") and (root.joints.count > 0 or root.asBuiltJoints.count > 0):
        raise SequenceViolationError(
            f"Refusing to stress-test build-pose parameter '{name}' after 3D joints exist (causes double-rotation). "
            "Test dimensional/clearance knobs here and sweep motion via sdk.sweep_joint_and_check()."
        )
    param = design.userParameters.itemByName(name)
    if param is None:
        raise CADRuleError(f"User parameter '{name}' not found in design.userParameters.")

    def _body_counts():
        return {
            design.allComponents.item(i).name: design.allComponents.item(i).bRepBodies.count
            for i in range(design.allComponents.count)
        }

    nominal = param.expression
    before_counts = _body_counts()
    try:
        param.expression = f"({nominal}) + {delta_expr}"
        adsk.doEvents()
        bad = unhealthy_timeline_items(design)
        if bad:
            raise CADRuleError(f"Stress test '{name} + {delta_expr}' broke timeline: {bad}")
        after_counts = _body_counts()
        if after_counts != before_counts:
            raise CADRuleError(
                f"Stress test '{name} + {delta_expr}' changed body counts: before={before_counts}, after={after_counts}"
            )
        if checks:
            checks()
    finally:
        param.expression = nominal
        adsk.doEvents()
    remaining = unhealthy_timeline_items(design)
    if remaining:
        raise CADRuleError(f"Timeline unhealthy after restoring '{name}': {remaining}")


def stress_test_params_batch(
    design: adsk.fusion.Design,
    deltas_by_name: dict,
    checks: Optional[Callable[[], None]] = None,
) -> None:
    """
    Atomic multi-parameter worst-case stack-up stress test using native `Design.modifyParameters`
    (evaluates all bumped knobs in ONE compute cycle, checks 4 invariants, and restores atomically).
    """
    root = design.rootComponent
    has_joints = root.joints.count > 0 or root.asBuiltJoints.count > 0
    params, bumped_vals, orig_vals = [], [], []
    for name, delta_expr in deltas_by_name.items():
        if name.startswith("pose_") and has_joints:
            raise SequenceViolationError(f"Refusing to batch stress-test pose param '{name}' after joints exist.")
        p = design.userParameters.itemByName(name)
        if p is None:
            raise CADRuleError(f"User parameter '{name}' not found.")
        params.append(p)
        orig_vals.append(adsk.core.ValueInput.createByString(p.expression))
        bumped_vals.append(adsk.core.ValueInput.createByString(f"({p.expression}) + {delta_expr}"))

    def _body_counts():
        return {
            design.allComponents.item(i).name: design.allComponents.item(i).bRepBodies.count
            for i in range(design.allComponents.count)
        }

    before_counts = _body_counts()
    try:
        ok = design.modifyParameters(params, bumped_vals)
        adsk.doEvents()
        if not ok:
            raise CADRuleError(f"Design.modifyParameters returned False for {deltas_by_name}.")
        bad = unhealthy_timeline_items(design)
        if bad:
            raise CADRuleError(f"Batch stress test {deltas_by_name} broke timeline: {bad}")
        after_counts = _body_counts()
        if after_counts != before_counts:
            raise CADRuleError(f"Batch stress test changed body counts: before={before_counts}, after={after_counts}")
        if checks:
            checks()
    finally:
        design.modifyParameters(params, orig_vals)
        adsk.doEvents()
    remaining = unhealthy_timeline_items(design)
    if remaining:
        raise CADRuleError(f"Timeline unhealthy after restoring batch {list(deltas_by_name.keys())}: {remaining}")


def capture_section_view(
    design: adsk.fusion.Design,
    cut_plane,
    path: str,
    offset_mm: float = 0.0,
    flip: bool = False,
    width: int = 640,
    height: int = 640,
    anti_aliased: bool = True,
) -> str:
    """
    Create a temporary hatched `SectionAnalysis`, save a fast fitted image (.jpg or .png),
    and ALWAYS clean up via `sa.deleteMe()` + restore original camera in `finally`.
    (Requires non-readOnly script context; use during Stage 3/5 verification.)
    """
    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    sa_in = design.analyses.sectionAnalyses.createInput(cut_plane, offset_mm * MM)
    sa_in.isHatchShown = True
    if flip:
        sa_in.flip()
    sa = design.analyses.sectionAnalyses.add(sa_in)
    try:
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.isFitView = True
        vp.camera = cam
        opts = adsk.core.SaveImageFileOptions.create(path)
        opts.width = width
        opts.height = height
        opts.isAntiAliased = anti_aliased
        vp.saveAsImageFileWithOptions(opts)
    finally:
        try:
            sa.deleteMe()
        except Exception:
            pass
        vp.camera = orig_cam
    return path


def _stitch_bmp_grid(
    bmp_paths: Sequence[str],
    out_bmp: str,
    cols: int = 2,
    divider_bgr: tuple = (70, 70, 70),
) -> tuple:
    """
    Pure-Python (zero external dependency) grid stitcher for uncompressed BMP tiles of equal size.
    Writes a bottom-up BMP with subtle 2px dividers between quadrants and returns `(width, height)`.
    """
    if not bmp_paths:
        raise ValueError("bmp_paths must be non-empty")

    parsed = []
    for p in bmp_paths:
        with open(p, "rb") as f:
            d = f.read()
        off = struct.unpack_from("<I", d, 10)[0]
        w, h = struct.unpack_from("<ii", d, 18)
        bpp = struct.unpack_from("<H", d, 28)[0] // 8
        top_down = h < 0
        h = abs(h)
        row_stride = ((w * bpp + 3) // 4) * 4
        rows = [d[off + r * row_stride : off + r * row_stride + w * bpp] for r in range(h)]
        if not top_down:
            rows.reverse()
        parsed.append((w, h, bpp, rows))

    w, h, bpp, _ = parsed[0]
    for tw, th, tbpp, _ in parsed[1:]:
        if (tw, th, tbpp) != (w, h, bpp):
            raise ValueError(f"Mismatched BMP tile geometry: {(tw, th, tbpp)} vs {(w, h, bpp)}")

    cols = max(1, min(cols, len(parsed)))
    grid_rows = (len(parsed) + cols - 1) // cols
    W, H = w * cols, h * grid_rows
    bg_px = parsed[0][3][0][:bpp]
    blank_tile = [bg_px * w for _ in range(h)]
    div_px = bytes(list(divider_bgr) + ([255] if bpp == 4 else []))[:bpp]
    div_row = div_px * W

    out_rows = []
    for gr in range(grid_rows):
        row_tiles = []
        for gc in range(cols):
            idx = gr * cols + gc
            row_tiles.append(parsed[idx][3] if idx < len(parsed) else blank_tile)
        for r in range(h):
            line = bytearray()
            for gc, tile_rows in enumerate(row_tiles):
                seg = bytearray(tile_rows[r])
                if gc > 0:
                    seg[0:bpp] = div_px
                if gc < cols - 1:
                    seg[(w - 1) * bpp : w * bpp] = div_px
                line.extend(seg)
            out_rows.append(bytes(line))
        if gr < grid_rows - 1:
            out_rows[-1] = div_row
        if gr > 0:
            out_rows[gr * h] = div_row

    pad = (4 - (W * bpp) % 4) % 4
    pad_b = b"\x00" * pad
    pixel_data = b"".join(row + pad_b for row in reversed(out_rows))
    file_size = 54 + len(pixel_data)
    hdr = struct.pack("<2sIHHI", b"BM", file_size, 0, 0, 54)
    dib = struct.pack("<IiiHHIIiiII", 40, W, H, 1, bpp * 8, 0, len(pixel_data), 2835, 2835, 0, 0)
    with open(out_bmp, "wb") as f:
        f.write(hdr + dib + pixel_data)
    return (W, H)


def capture_views(
    path_prefix: str,
    up_axis=(0.0, 1.0, 0.0),
    width: int = 640,
    height: int = 640,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    fmt: str = "jpg",
    anti_aliased: bool = True,
    disable_sections: bool = False,
) -> list:
    """
    Save tightly framed viewport captures (defaults: square 640x640 JPEG, ~15 ms/view —
    ~40x faster and ~4x fewer vision tokens than wide 1600x1000 PNGs), ALWAYS restoring
    original camera, hidden occurrences, and section analyses in `finally`.

    Valid `views` keys: `"iso"`, `"iso_rear_bottom"`, `"front"`, `"side"`, `"top"`.
    """
    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    des = adsk.fusion.Design.cast(app.activeProduct)

    saved_vis = []
    if hide_occs:
        for o in hide_occs:
            saved_vis.append((o, o.isLightBulbOn))
            o.isLightBulbOn = False

    saved_secs = []
    if disable_sections and des is not None:
        for sa in des.analyses.sectionAnalyses:
            saved_secs.append((sa, sa.isLightBulbOn))
            sa.isLightBulbOn = False

    ux, uy, uz = up_axis
    up = adsk.core.Vector3D.create(ux, uy, uz)
    ref = adsk.core.Vector3D.create(1.0, 0.0, 0.0) if abs(ux) < 0.9 else adsk.core.Vector3D.create(0.0, 0.0, 1.0)
    h1 = up.crossProduct(ref)
    h1.normalize()
    h2 = up.crossProduct(h1)
    h2.normalize()

    def _dir(a, b, c):
        v = adsk.core.Vector3D.create(
            h1.x * a + h2.x * b + up.x * c,
            h1.y * a + h2.y * b + up.y * c,
            h1.z * a + h2.z * b + up.z * c,
        )
        v.normalize()
        return v

    all_dirs = {
        "iso": _dir(1, 1, 1),
        "iso_rear_bottom": _dir(-1, -1, -1),
        "front": _dir(0, 1, 0),
        "side": _dir(1, 0, 0),
        "top": _dir(0, 0, 1),
    }
    ext = fmt.lstrip(".").lower()
    paths = []
    try:
        for label in views:
            if label not in all_dirs:
                raise ValueError(f"Unknown view '{label}'. Valid: {sorted(all_dirs.keys())}")
            d = all_dirs[label]
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.target = adsk.core.Point3D.create(0, 0, 0)
            cam.eye = adsk.core.Point3D.create(d.x * 100.0, d.y * 100.0, d.z * 100.0)
            cam.upVector = h2 if abs(d.dotProduct(up)) > 0.99 else up
            cam.isFitView = True
            vp.camera = cam
            path = f"{path_prefix}_{label}.{ext}"
            opts = adsk.core.SaveImageFileOptions.create(path)
            opts.width = width
            opts.height = height
            opts.isAntiAliased = anti_aliased
            if not vp.saveAsImageFileWithOptions(opts):
                raise CADRuleError(f"Failed to save viewport image '{path}'.")
            paths.append(path)
    finally:
        for o, was_on in saved_vis:
            o.isLightBulbOn = was_on
        for sa, was_on in saved_secs:
            sa.isLightBulbOn = was_on
        vp.camera = orig_cam
    return paths


def capture_contact_sheet(
    out_path: str,
    up_axis=(0.0, 1.0, 0.0),
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    tile_size: int = 480,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    anti_aliased: bool = True,
    disable_sections: bool = False,
    jpeg_quality: int = 82,
    keep_tiles: bool = False,
) -> str:
    """
    Capture 2 (1x2 strip) or 4 (2x2 grid) tightly framed square views and stitch them into
    ONE single compact JPEG contact sheet (~110 ms total, 1 Read call instead of 4).
    Uses macOS `/usr/bin/sips` + stdlib BMP stitching (zero pip deps) with PIL fallback.
    """
    base, ext = os.path.splitext(out_path)
    if not ext:
        out_path = base + ".jpg"
    tile_prefix = f"{base}__tile"
    tile_paths = capture_views(
        tile_prefix,
        up_axis=up_axis,
        width=tile_size,
        height=tile_size,
        hide_occs=hide_occs,
        views=views,
        fmt="jpg",
        anti_aliased=anti_aliased,
        disable_sections=disable_sections,
    )
    if len(tile_paths) == 1:
        os.replace(tile_paths[0], out_path)
        return out_path

    cols = 2
    sips_bin = "/usr/bin/sips"
    stitched = False
    tmp_files = []
    try:
        if os.path.exists(sips_bin):
            bmps = [f"{tile_prefix}_{i}.bmp" for i in range(len(tile_paths))]
            tmp_files.extend(bmps)
            procs = [
                subprocess.Popen(
                    [sips_bin, "-s", "format", "bmp", src, "--out", dst],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                for src, dst in zip(tile_paths, bmps)
            ]
            if all(p.wait() == 0 for p in procs):
                sheet_bmp = f"{tile_prefix}_sheet.bmp"
                tmp_files.append(sheet_bmp)
                _stitch_bmp_grid(bmps, sheet_bmp, cols=cols)
                fmt_out = "png" if out_path.lower().endswith(".png") else "jpeg"
                cmd = [sips_bin, "-s", "format", fmt_out]
                if fmt_out == "jpeg":
                    cmd += ["-s", "formatOptions", str(jpeg_quality)]
                cmd += [sheet_bmp, "--out", out_path]
                subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
                stitched = True
        if not stitched:
            try:
                from PIL import Image  # type: ignore

                imgs = [Image.open(p).convert("RGB") for p in tile_paths]
                rows = (len(imgs) + cols - 1) // cols
                sheet = Image.new("RGB", (tile_size * cols, tile_size * rows), imgs[0].getpixel((0, 0)))
                for idx, im in enumerate(imgs):
                    sheet.paste(im, ((idx % cols) * tile_size, (idx // cols) * tile_size))
                sheet.save(out_path, quality=jpeg_quality)
                stitched = True
            except Exception:
                pass
    finally:
        for p in tmp_files:
            if os.path.exists(p):
                os.remove(p)
        if stitched and not keep_tiles:
            for p in tile_paths:
                if os.path.exists(p):
                    os.remove(p)

    return out_path if stitched else tile_paths[0]

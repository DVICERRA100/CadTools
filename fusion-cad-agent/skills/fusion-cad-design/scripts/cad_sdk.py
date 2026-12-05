"""
Poka-Yoke Guarded Python SDK for Principal-Engineer CAD in Autodesk Fusion.

Single source of truth for Fusion modeling verbs, persisted DesignBrief contracts
(`design.attributes`), process-aware DFM guards (FDM Print-Z overhang ban, CNC tool-R
and bottom-fillet guards), fx-bound offsets, pre-fastener component promotion guards,
closed-loop kinematic rigging, 5-pose sweeps, and 4-invariant parameter stress tests.

Import from disk inside Fusion scripts (never paste drifting copies):

    import sys, os
    p = os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts")
    if p not in sys.path:
        sys.path.insert(0, p)
    import cad_sdk as sdk  # skip importlib.reload unless editing cad_sdk.py itself

All user-facing lengths are millimeters (mm) and converted to Fusion's cm kernel units
internally. Errors follow the 1-step self-correction format: what failed, measured vs.
required values, and the exact corrective sdk call.
"""

from __future__ import annotations

from contextlib import contextmanager
import glob
import inspect
import json
import math
import os
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from _cg_render import (
    _load_macos_cg,
    _stitch_bmp_grid,
    _stitch_images_cg,
    _stitch_tiles,
)
from _geom_math import (
    iter_timeline_leaves as _gm_iter_timeline_leaves,
    matrix_pose_delta as _matrix_pose_delta,
    orthonormalize_rigid_4x4 as _orthonormalize_rigid_4x4,
    restore_ui_glyphs as _restore_ui_glyphs,
    suppress_ui_glyphs as _suppress_ui_glyphs,
)

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # Allow pure-Python unit tests outside Fusion's embedded runtime
    adsk = None  # type: ignore

_SHAPE2D_EXPORTS = frozenset({
    "Circle",
    "Intersect",
    "Loop2D",
    "Polygon",
    "Rect",
    "RoundedPoly",
    "RoundedRect",
    "Shape2D",
    "Slot",
    "Subtract",
    "TangentHull",
    "Union",
    "Xor",
    "compose_sketch_profiles",
    "compute_outer_bitangents",
    "find_interior_point_in_rings",
    "find_largest_profile",
    "find_profile_containing",
    "render_svg",
})
_SHAPE2D_MOD = None


def _get_shape2d():
    global _SHAPE2D_MOD
    if _SHAPE2D_MOD is None:
        import shape2d as _s2d
        _SHAPE2D_MOD = _s2d
    return _SHAPE2D_MOD


_PARITY_EXPORTS = frozenset({
    "extract_forensic_packet",
    "verify_cad_parity",
    "capture_locked_ortho_views",
    "compose_parity_triptych",
    "classify_xor_lump",
    "compute_t_eff_mm",
})

_COMPILER_EXPORTS = frozenset({
    "checkpoint",
    "compile_part",
    "compile_parts",
    "anchor_rehydrated_cots",
    "rig_joints_from_packet",
    "assemble_from_packet",
})

_EDIT_EXPORTS = frozenset({
    "inspect_edit_target",
    "edit_at_timeline_node",
    "edit_timeline_nodes",
    "apply_timeline_edit",
    "plan_parameter_edit",
    "detect_fixed_depth_hole_risks",
})


def __getattr__(name: str):
    if name in _SHAPE2D_EXPORTS:
        return getattr(_get_shape2d(), name)
    if name in _PARITY_EXPORTS:
        import cad_parity as _cp
        return getattr(_cp, name)
    if name in _COMPILER_EXPORTS:
        import cad_compiler as _cc
        return getattr(_cc, name)
    if name in _EDIT_EXPORTS:
        import cad_edit as _ce
        return getattr(_ce, name)
    if name in ("forensic_triage", "classify_cleanup_triage"):
        import audit_design as _ad
        return getattr(_ad, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


_BRIEF_CACHE: dict = {}
_DATAFILE_CACHE: Dict[Tuple[str, str], Any] = {}
_MAT_LIB_CACHE: Dict[Tuple[int, str], Any] = {}
_CACHE_ADSK_ID: Optional[int] = None
_LAST_FIND_EDGES_DIAG: Optional[dict] = None


def _sync_adsk_caches() -> None:
    """Reset runtime-bound caches whenever the `adsk` module binding changes (e.g. unit-test mocks)."""
    global _CACHE_ADSK_ID
    cur_id = id(adsk)
    if _CACHE_ADSK_ID != cur_id:
        _DATAFILE_CACHE.clear()
        _MAT_LIB_CACHE.clear()
        _CACHE_ADSK_ID = cur_id


def _call_with_supported_kwargs(fn, *args, **optional_kwargs):
    """Forward only keyword arguments accepted by `fn`'s signature (safe across mocks and versions)."""
    try:
        sig = inspect.signature(fn)
        params = sig.parameters
        has_varkw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values())
        kw = optional_kwargs if has_varkw else {k: v for k, v in optional_kwargs.items() if k in params}
    except (ValueError, TypeError):
        kw = {}
    return fn(*args, **kw)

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

def ctx() -> Tuple[Any, Any, Any, Any]:
    """Return `(app, doc, design, root)` for boilerplate-free Fusion scripts."""
    app = adsk.core.Application.get()
    doc = getattr(app, "activeDocument", None)
    prod = getattr(app, "activeProduct", None)
    design_cls = getattr(getattr(adsk, "fusion", None), "Design", None)
    if design_cls is not None and hasattr(design_cls, "cast"):
        design = design_cls.cast(prod)
    else:
        design = prod
    root = getattr(design, "rootComponent", None) if design is not None else None
    return app, doc, design, root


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


def inspect_open_docs() -> list:
    """Safely summarize all open Fusion documents (tolerates non-parametric direct-modeling tabs)."""
    app = adsk.core.Application.get()
    active = app.activeDocument
    out = []
    for i in range(app.documents.count):
        d = app.documents.item(i)
        des = adsk.fusion.Design.cast(d.products.itemByProductType("DesignProductType"))
        is_param = bool(des is not None and des.designType == adsk.fusion.DesignTypes.ParametricDesignType)
        params = {}
        units = None
        comps = []
        if des is not None:
            try:
                units = des.unitsManager.defaultLengthUnits
            except Exception:
                pass
            if is_param:
                for pi in range(des.userParameters.count):
                    up = des.userParameters.item(pi)
                    params[up.name] = up.expression
            try:
                comps = [o.name for o in des.rootComponent.occurrences]
            except Exception:
                pass
        out.append({
            "name": d.name,
            "creationId": d.creationId,
            "isActive": d == active,
            "isSaved": document_is_saved(d),
            "isParametric": is_param,
            "units": units,
            "params": params,
            "components": comps,
        })
    return out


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
    cid = getattr(getattr(design, "parentDocument", None), "creationId", None)
    if cid:
        _BRIEF_CACHE[cid] = (payload, brief)
    return brief


def load_brief(design: adsk.fusion.Design) -> Optional[dict]:
    """Read the persisted DesignBrief from `design.attributes` (cached by `(creationId, payload)`)."""
    attr = design.attributes.itemByName(ATTR_GROUP, ATTR_BRIEF)
    if attr is None or not attr.value:
        return None
    raw = attr.value
    cid = getattr(getattr(design, "parentDocument", None), "creationId", None)
    cached = _BRIEF_CACHE.get(cid) if cid else None
    if cached is not None and cached[0] == raw:
        return cached[1]
    try:
        parsed = json.loads(raw)
        if cid:
            _BRIEF_CACHE[cid] = (raw, parsed)
        return parsed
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


def _session_state_path(creation_id: str) -> str:
    """Return a sanitized `/tmp/cad_session_<cid>.json` path safe against traversal."""
    raw = str(creation_id or "").strip()
    if not raw:
        raise CADRuleError("creation_id must be a non-empty string for session state.")
    safe = "".join(ch if (ch.isalnum() or ch in ("-", "_")) else "_" for ch in raw)[:96]
    safe = safe.strip("_") or "session"
    return os.path.join("/tmp", f"cad_session_{safe}.json")


def save_session_state(
    creation_id: str,
    *,
    up_axis: Optional[Sequence[float]] = None,
    params: Optional[Dict[str, Any]] = None,
    completed_parts: Optional[Sequence[str]] = None,
    last_clean_fingerprint: Optional[dict] = None,
    extra: Optional[Dict[str, Any]] = None,
) -> str:
    """
    Persist lightweight compaction-resilient session state (~300-600 bytes compact JSON)
    to `/tmp/cad_session_<cid>.json` using an atomic write-and-replace.
    """
    import time as _time

    cid = str(creation_id or "").strip()
    path = _session_state_path(cid)
    payload: Dict[str, Any] = {
        "creation_id": cid,
        "up_axis": [float(v) for v in up_axis] if up_axis is not None else None,
        "params": dict(params) if params is not None else {},
        "completed_parts": list(completed_parts) if completed_parts is not None else [],
        "last_clean_fingerprint": last_clean_fingerprint,
        "updated_at": round(_time.time(), 1),
    }
    if extra:
        for k, v in extra.items():
            if k not in payload:
                payload[k] = v

    tmp_path = f"{path}.tmp"
    with open(tmp_path, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, separators=(",", ":"))
    os.replace(tmp_path, path)
    return path


def load_session_state(
    creation_id: str,
    *,
    validate_id: bool = True,
) -> Optional[dict]:
    """
    Load compaction-resilient session state from `/tmp/cad_session_<cid>.json`.
    Returns the state dict, or `None` if missing, unreadable, corrupt, or `creation_id` mismatches.
    """
    try:
        cid = str(creation_id or "").strip()
        path = _session_state_path(cid)
    except Exception:
        return None
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
    except Exception:
        return None
    if not isinstance(data, dict):
        return None
    if validate_id and str(data.get("creation_id") or "") != cid:
        return None
    return data


def begin_stage(design: adsk.fusion.Design) -> int:
    """Record the timeline marker before a build stage so failures roll back cleanly."""
    tl = design.timeline
    tl.moveToEnd()
    return tl.markerPosition


def rollback_stage(design: adsk.fusion.Design, marker: int) -> None:
    """Undo every timeline item created after `marker` without closing the document."""
    tl = design.timeline
    if marker < tl.count:
        tl.markerPosition = marker
        tl.deleteAllAfterMarker()
    tl.moveToEnd()


@contextmanager
def stage(expected_creation_id: str):
    """
    Transactional stage context manager: verifies active document identity, snapshots the
    timeline marker, yields `(doc, design, root)`, and auto-rolls back on any exception.
    Recognized by `fusion-cad-guard` in place of manual `assert_active_document` boilerplate.
    """
    doc = assert_active_document(expected_creation_id)
    design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    if design is None:
        raise CADRuleError("Active document is not a Fusion Design.")
    marker = begin_stage(design)
    try:
        yield doc, design, design.rootComponent
    except Exception:
        rollback_stage(design, marker)
        raise


def tag_component(comp: adsk.fusion.Component, tag_name: str, value: str = "1") -> None:
    """
    Tag a component with a persistent `senior_cad` attribute (e.g., `local_cots_fallback` for
    isolated local-only STEP COTS or `organic_seed_fallback` for user-approved T-Spline/Mesh seeds).
    Recognized by `audit_design.py`, `cad_parity.py`, and `cad_sdk.py`.
    """
    if not tag_name or not tag_name.strip():
        raise CADRuleError("tag_component requires a non-empty tag_name.")
    comp.attributes.add(ATTR_GROUP, tag_name.strip(), str(value))


def _doc_immutability_fingerprint(doc: adsk.core.Document) -> tuple:
    """Capture (isModified, timeline_count, total_all_comp_bodies, occ_count, user_params_hash)."""
    try:
        des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
        if des is None:
            return (bool(doc.isModified), -1, -1, -1, "")
        is_param = des.designType == adsk.fusion.DesignTypes.ParametricDesignType
        tl_cnt = des.timeline.count if is_param else -1
        rc = des.rootComponent
        o_cnt = rc.occurrences.count if rc else -1
        total_bodies = 0
        try:
            for ci in range(des.allComponents.count):
                c = des.allComponents.item(ci)
                if getattr(c, "parentDesign", None) == des:
                    total_bodies += c.bRepBodies.count
        except Exception:
            total_bodies = rc.bRepBodies.count if rc else -1
        param_sig = ""
        if is_param:
            try:
                ups = des.userParameters
                pairs = sorted((ups.item(i).name, ups.item(i).expression) for i in range(ups.count))
                param_sig = "|".join(f"{k}={v}" for k, v in pairs)
            except Exception:
                param_sig = ""
        return (bool(doc.isModified), tl_cnt, total_bodies, o_cnt, param_sig)
    except Exception:
        return (None, -1, -1, -1, "")


@contextmanager
def cleanup_stage(clean_creation_id: str, dirty_creation_id: str):
    """
    Transactional Clean-Sheet / Cleanup stage context manager:
      1. Refuses `clean_creation_id == dirty_creation_id` (Dirty source is strictly read-only!).
      2. Snapshots Dirty document's `(isModified, timeline.count, total_bodies, occs, params)` before entry.
      3. Verifies active document is `clean_creation_id` and snapshots Clean timeline marker.
      4. Rolls back Clean on exception AND asserts Dirty is still open and byte-identical in `finally`.
    Recognized by `fusion-cad-guard` in place of `sdk.stage(...)`.
    """
    if not clean_creation_id or not dirty_creation_id:
        raise CADRuleError("cleanup_stage requires both clean_creation_id and dirty_creation_id.")
    if clean_creation_id == dirty_creation_id:
        raise CADRuleError(
            "CLEANUP_ISOLATION_VIOLATION: clean_creation_id == dirty_creation_id. "
            "Never mutate the original Dirty source document — work only in a clean sibling/copy."
        )
    app = adsk.core.Application.get()
    dirty_doc = None
    dirty_name = dirty_creation_id
    for i in range(app.documents.count):
        d = app.documents.item(i)
        if getattr(d, "creationId", None) == dirty_creation_id:
            dirty_doc = d
            dirty_name = getattr(d, "name", dirty_creation_id)
            break
    dirty_before = _doc_immutability_fingerprint(dirty_doc) if dirty_doc is not None else None

    doc = assert_active_document(clean_creation_id)
    design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    if design is None:
        raise CADRuleError("Active clean document is not a Fusion Design.")
    marker = begin_stage(design)
    try:
        yield doc, design, design.rootComponent
    except Exception:
        rollback_stage(design, marker)
        raise
    finally:
        if dirty_doc is not None:
            still_open = None
            for i in range(app.documents.count):
                d = app.documents.item(i)
                if getattr(d, "creationId", None) == dirty_creation_id:
                    still_open = d
                    break
            if still_open is None:
                raise CADRuleError(
                    f"DIRTY_DOCUMENT_MUTATED: Dirty source '{dirty_name}' was closed during cleanup_stage!"
                )
            dirty_after = _doc_immutability_fingerprint(still_open)
            if dirty_after != dirty_before:
                raise CADRuleError(
                    f"DIRTY_DOCUMENT_MUTATED: Dirty source '{dirty_name}' changed during cleanup_stage! "
                    f"before={dirty_before}, after={dirty_after}"
                )


def save_new_clean_document(
    clean_doc: adsk.core.Document,
    name: str,
    folder,
    dirty_creation_id: str,
) -> bool:
    """
    Save a brand-new, never-previously-saved Clean document to a Fusion project folder
    so linked COTS (`insert_cots(..., linked=True)`) can be inserted cleanly.
    Hard-refuses to save the Dirty document, overwrite any already-saved document, or collide
    with an existing file of the same name in `folder`!
    """
    if not dirty_creation_id:
        raise CADRuleError("save_new_clean_document requires dirty_creation_id for isolation verification.")
    if getattr(clean_doc, "creationId", None) == dirty_creation_id:
        raise CADRuleError("REFUSED: Attempted to save the original Dirty source document.")
    if document_is_saved(clean_doc):
        raise CADRuleError(
            f"REFUSED: Document '{clean_doc.name}' is already saved (dataFile exists). "
            "save_new_clean_document only performs initial saveAs on a brand-new unsaved clean document."
        )
    if folder is None:
        raise CADRuleError("save_new_clean_document requires a valid target DataFolder (got None).")
    clean_name = (name or "").strip()
    if not clean_name:
        raise CADRuleError("save_new_clean_document requires a non-empty document name.")
    # Prevent overwriting any existing file with the same name in the destination folder
    dfs = getattr(folder, "dataFiles", None)
    if dfs is not None:
        target_low = clean_name.lower()
        for i in range(dfs.count):
            existing = dfs.item(i)
            if (getattr(existing, "name", "") or "").strip().lower() == target_low:
                raise CADRuleError(
                    f"REFUSED: Folder already contains a file named '{existing.name}'. "
                    "Choose a unique Clean document name to avoid overwriting existing data."
                )
    return bool(clean_doc.saveAs(clean_name, folder, "Clean parametric re-master (initial save for linked COTS)", ""))


@contextmanager
def edit_sketch(
    sketch: adsk.fusion.Sketch,
    require_constrained: bool = False,
    allow_spline_or_text: bool = True,
):
    """
    Pause Fusion's 2D constraint solver & profile builder (`isComputeDeferred = True`) during
    multi-entity sketch authoring so the solver runs ONCE on exit instead of per line/dimension.
    Optionally validates with `finish_sketch()` on clean exit.
    """
    was_deferred = sketch.isComputeDeferred
    sketch.isComputeDeferred = True
    try:
        yield sketch
    finally:
        sketch.isComputeDeferred = was_deferred
    if require_constrained:
        finish_sketch(sketch, require_constrained=True, allow_spline_or_text=allow_spline_or_text)


def iter_timeline_leaves(tl: adsk.fusion.Timeline):
    """Yield (location, TimelineObject) for every non-group item, descending into groups cleanly (deduping expanded groups)."""
    for pos, (item, grp) in enumerate(_gm_iter_timeline_leaves(tl)):
        if grp is not None:
            loc = f"{getattr(grp, 'name', 'grp')}.{pos}"
        else:
            try:
                loc = str(item.index)
            except Exception:
                loc = str(pos)
        yield loc, item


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

def _infer_param_units(expr: str, units: Optional[str]) -> str:
    if units is not None:
        return units
    s = expr.strip()
    if s.endswith("deg"):
        return "deg"
    if s.endswith("rad"):
        return "rad"
    try:
        float(s)
        return ""
    except ValueError:
        return "mm"


def ensure_user_param(
    design: adsk.fusion.Design,
    name: str,
    expr: str,
    units: Optional[str] = None,
    comment: str = "",
) -> adsk.fusion.UserParameter:
    """Create or update an fx User Parameter (`units=None` infers '' for pure numbers, 'deg' for deg, 'mm' else)."""
    u = _infer_param_units(expr, units)
    up = design.userParameters.itemByName(name)
    if up:
        if up.expression.strip() != expr.strip():
            up.expression = expr
        if comment:
            up.comment = comment
        return up
    return design.userParameters.add(name, adsk.core.ValueInput.createByString(expr), u, comment)


def ensure_user_params(design: adsk.fusion.Design, specs) -> dict:
    """
    Create missing fx User Parameters and update all changed existing parameters in ONE atomic
    `design.modifyParameters()` call (1 timeline recompute instead of K).
    `specs`: dict `{name: expr}` or `{name: (expr, comment)}` or `{name: (expr, units, comment)}`.
    """
    ups = design.userParameters
    out = {}
    mod_params, mod_vals = [], []
    for name, spec in specs.items():
        if isinstance(spec, str):
            expr, units, comment = spec, None, ""
        elif len(spec) == 2:
            expr, units, comment = str(spec[0]), None, str(spec[1])
        else:
            expr, units, comment = str(spec[0]), spec[1], str(spec[2])
        u = _infer_param_units(expr, units)
        up = ups.itemByName(name)
        if up is not None:
            if up.expression.strip() != expr.strip():
                mod_params.append(up)
                mod_vals.append(adsk.core.ValueInput.createByString(expr))
            if comment:
                up.comment = comment
            out[name] = up
        else:
            out[name] = ups.add(name, adsk.core.ValueInput.createByString(expr), u, comment)
    if mod_params:
        ok = design.modifyParameters(mod_params, mod_vals)
        if not ok:
            attempted = [p.name for p in mod_params]
            raise CADRuleError(
                f"Design.modifyParameters returned False while updating user parameters {attempted}. "
                "Check for syntax errors, unit mismatches, or circular parameter references."
            )
    return out


def create_component(
    parent_comp: adsk.fusion.Component,
    name: str,
    grounded: bool = False,
) -> adsk.fusion.Occurrence:
    """Create a named Component at Identity transform (returns Occurrence; use `.component` for modeling)."""
    occ = parent_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    if grounded:
        occ.isGrounded = True
    return occ


def instance_component(
    parent_comp: adsk.fusion.Component,
    existing_comp: adsk.fusion.Component,
    transform: Optional[adsk.core.Matrix3D] = None,
) -> adsk.fusion.Occurrence:
    """
    Instantiate a repeated LOCAL custom part (bushing, planet gear, bracket) instead of CopyPasteBodies + Move.
    Hard anti-bug guard: refuses external/linked COTS components because Fusion's `addExistingComponent()`
    composes the first occurrence's transform with `transform`, causing 40-100+ mm pose drift & 90 deg errors.
    For repeated linked COTS / fasteners, use `sdk.insert_cots()` or `sdk.rehydrate_cots_manifest()` instead!
    """
    parent_des = getattr(parent_comp, "parentDesign", None)
    comp_des = getattr(existing_comp, "parentDesign", None)
    if parent_des is not None and comp_des is not None and comp_des != parent_des:
        raise CADRuleError(
            f"instance_component() refused external/linked component '{existing_comp.name}': "
            "calling addExistingComponent() on an external COTS component composes the existing occurrence's "
            "transform with `transform` (causing severe pose drift & rotation bugs). "
            "Use `sdk.insert_cots(parent_comp, data_file, transform, linked=True)` or "
            "`sdk.rehydrate_cots_manifest(...)` instead."
        )
    # Also guard against external occurrences reachable from parent_comp
    try:
        for i in range(parent_comp.occurrences.count):
            occ = parent_comp.occurrences.item(i)
            if occ.component == existing_comp and occ.isReferencedComponent:
                raise CADRuleError(
                    f"instance_component() refused referenced COTS component '{existing_comp.name}'. "
                    "Use `sdk.insert_cots()` or `sdk.rehydrate_cots_manifest()` so every instance uses "
                    "`addByInsert(df, world_matrix, linked=True)` with zero transform composition."
                )
    except CADRuleError:
        raise
    except Exception:
        pass
    return parent_comp.occurrences.addExistingComponent(
        existing_comp, transform or adsk.core.Matrix3D.create()
    )


def _normalize_material_names(material_names) -> list:
    if isinstance(material_names, str):
        return [material_names]
    return list(material_names)


_MATERIAL_ALIASES = {
    "pa6-cf": ["PA6-CF", "Nylon 6/6", "Nylon 6", "Polyamide"],
    "pa12-cf": ["PA12-CF", "Nylon 12", "Nylon 6/6"],
    "tpu": ["TPU 95A", "TPU", "Thermoplastic Polyurethane", "Rubber, Soft", "Silicone"],
    "acetal": ["Acetal Resin, White", "Acetal", "POM", "Delrin"],
    "pom": ["Acetal Resin, White", "POM", "Delrin"],
    "delrin": ["Acetal Resin, White", "Delrin", "POM"],
    "petg": ["PETG", "PET Plastic", "ABS Plastic"],
    "pla": ["PLA", "ABS Plastic"],
    "abs": ["ABS Plastic", "ABS"],
    "pbt-gf30": ["PBT-GF30", "PBT", "ABS Plastic"],
    "pbt": ["PBT", "ABS Plastic"],
    "pvc": ["PVC", "ABS Plastic"],
    "aluminum 6061": ["Aluminum 6061", "Aluminum"],
    "7075": ["Aluminum 7075", "Aluminum 6061"],
}

_CUSTOM_MATERIAL_DENSITY_G_CM3 = {
    "pbt-gf30": 1.30,
    "pbt": 1.30,
    "pvc": 1.35,
}


def find_occ(
    root: adsk.fusion.Component,
    name: str,
    strict: bool = False,
) -> Optional[adsk.fusion.Occurrence]:
    """Find a top-level or nested Occurrence by exact name, component name, or prefix before `:`."""
    want = str(name or "").strip().lower()
    seen_names: List[str] = []
    seen_set = set()
    for coll in (root.occurrences, root.allOccurrences):
        for i in range(coll.count):
            occ = coll.item(i)
            on = (occ.name or "").strip().lower()
            cn = (occ.component.name or "").strip().lower()
            if want in (on, cn) or on.split(":")[0] == want:
                return occ
            if strict:
                label = occ.name or occ.component.name
                if label and label not in seen_set:
                    seen_set.add(label)
                    seen_names.append(label)
    if strict:
        total = len(seen_names)
        sample = seen_names[:25]
        suffix = f" ... (+{total - 25} more)" if total > 25 else ""
        raise CADRuleError(
            f"Occurrence '{name}' not found. Available occurrences ({total}): {sample}{suffix}."
        )
    return None


def find_body(
    root: adsk.fusion.Component,
    name: str,
    strict: bool = False,
) -> Optional[adsk.fusion.BRepBody]:
    """Find a visible solid BRepBody by body name or parent component name."""
    want = str(name or "").strip().lower()
    avail: List[str] = []
    avail_set = set()
    for bi in range(root.bRepBodies.count):
        b = root.bRepBodies.item(bi)
        if b.isSolid and b.isVisible:
            if (b.name or "").strip().lower() == want:
                return b
            if strict:
                lbl = f"Root/{b.name}"
                if lbl not in avail_set:
                    avail_set.add(lbl)
                    avail.append(lbl)
    for oi in range(root.allOccurrences.count):
        occ = root.allOccurrences.item(oi)
        if not occ.isVisible or not occ.isLightBulbOn:
            continue
        cn = (occ.component.name or "").strip().lower()
        for bi in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(bi)
            if not b.isSolid or not b.isVisible:
                continue
            if (b.name or "").strip().lower() == want or cn == want:
                return b
            if strict:
                lbl = f"{occ.component.name}/{b.name}"
                if lbl not in avail_set:
                    avail_set.add(lbl)
                    avail.append(lbl)
    if strict:
        total = len(avail)
        sample = avail[:25]
        suffix = f" ... (+{total - 25} more)" if total > 25 else ""
        raise CADRuleError(
            f"Visible solid body '{name}' not found. Available bodies ({total}): {sample}{suffix}."
        )
    return None


def _lookup_library_material(libs, mname: str):
    """Cached lookup of a read-only material handle in `app.materialLibraries` keyed by `(libs.count, name.lower())`."""
    _sync_adsk_caches()
    lib_count = int(libs.count)
    key = (lib_count, mname.strip().lower())
    if key in _MAT_LIB_CACHE:
        cached = _MAT_LIB_CACHE[key]
        try:
            if getattr(cached, "name", None):
                return cached
        except Exception:
            pass
        _MAT_LIB_CACHE.pop(key, None)
    for i in range(lib_count):
        mats = libs.item(i).materials
        mat = mats.itemByName(mname)
        if mat is not None:
            _MAT_LIB_CACHE[key] = mat
            return mat
    return None


def assign_material(
    comp: adsk.fusion.Component,
    material_names,
    *,
    fallback_base: Optional[str] = None,
    density_g_cm3: Optional[float] = None,
    strict: bool = False,
) -> Optional[str]:
    """
    Assign the first matching physical material from the document or Fusion's material libraries
    so mass/CG are truthful. Accepts a single string (`"PA6-CF"`) or a priority sequence.
      - Fast-returns immediately if `comp.material` already matches any target name (case-insensitive).
      - Checks `design.materials` (document-local custom materials) first, then loaded libraries
        (caching read-only library handles by `(libs.count, name.lower())`), then built-in R&D aliases.
      - If `fallback_base` is supplied (or an alias base is found when `density_g_cm3` is given),
        clones the base material into `design.materials` via `addByCopy(base, target_name)` with
        exact custom density so custom R&D materials preserve both name AND mass!
      - When `strict=True`, raises `CADRuleError` instead of silently returning `None`.
    """
    names = _normalize_material_names(material_names)
    primary_target = names[0] if names else None

    # 0. Fast-return immediately if component already has a matching material assigned
    cur_mat = getattr(comp, "material", None)
    cur_name = getattr(cur_mat, "name", None) if cur_mat is not None else None
    if cur_name and names:
        cur_low = cur_name.strip().lower()
        if any(cur_low == n.strip().lower() for n in names):
            return cur_name

    design = getattr(comp, "parentDesign", None)
    doc_mats = getattr(design, "materials", None)

    # 1. Check document-local custom materials first (never cached across documents)
    if doc_mats is not None:
        for mname in names:
            mat = doc_mats.itemByName(mname)
            if mat is not None:
                comp.material = mat
                return mat.name

    app = adsk.core.Application.get()
    libs = app.materialLibraries

    # 2. Exact match in loaded material libraries (caller priority order, cached by `(libs.count, name.lower())`)
    for mname in names:
        mat = _lookup_library_material(libs, mname)
        if mat is not None:
            comp.material = mat
            return mat.name

    # 3. Clone custom material with exact name & optional density from `fallback_base` or alias table
    base_candidates = []
    if fallback_base:
        base_candidates.append(fallback_base)
    for mname in names:
        for alias in _MATERIAL_ALIASES.get(mname.strip().lower(), []):
            if alias not in base_candidates:
                base_candidates.append(alias)

    base_mat = None
    for bname in base_candidates:
        m = _lookup_library_material(libs, bname)
        if m is not None:
            base_mat = m
            break

    if base_mat is not None:
        if density_g_cm3 is None and primary_target:
            density_g_cm3 = _CUSTOM_MATERIAL_DENSITY_G_CM3.get(primary_target.strip().lower())
        if primary_target and doc_mats is not None and (fallback_base is not None or density_g_cm3 is not None):
            try:
                cloned = doc_mats.addByCopy(base_mat, primary_target)
                if density_g_cm3 is not None:
                    prop = cloned.materialProperties.itemById("structural_Density")
                    if prop is None:
                        if strict:
                            raise CADRuleError(
                                f"assign_material(): cloned material '{primary_target}' has no 'structural_Density' property."
                            )
                    else:
                        fprop = (
                            adsk.core.FloatProperty.cast(prop)
                            if (adsk is not None and hasattr(adsk, "core") and hasattr(adsk.core, "FloatProperty"))
                            else None
                        ) or prop
                        # Fusion FloatProperty 'structural_Density' uses SI kg/m^3 (1 g/cm^3 = 1000.0 kg/m^3)!
                        fprop.value = float(density_g_cm3) * 1000.0
                comp.material = cloned
                return cloned.name
            except CADRuleError:
                raise
            except Exception as exc:
                if strict:
                    raise CADRuleError(
                        f"assign_material(): failed cloning/calibrating material '{primary_target}' from '{base_mat.name}': {exc}"
                    ) from exc
        comp.material = base_mat
        return base_mat.name

    if strict:
        raise CADRuleError(
            f"assign_material() could not resolve any material from {names!r} (fallback_base={fallback_base!r})."
        )
    return None


def apply_appearance(targets, appearance_names) -> Optional[str]:
    """Assign the first matching Fusion library appearance to a BRepBody/Component/Occurrence or sequence thereof."""
    app = adsk.core.Application.get()
    names = _normalize_material_names(appearance_names)
    tlist = list(targets) if isinstance(targets, (list, tuple)) else [targets]
    for lib_name in ("Fusion Appearance Library", "Fusion 360 Appearance Library"):
        lib = app.materialLibraries.itemByName(lib_name)
        if not lib:
            continue
        for name in names:
            ap = lib.appearances.itemByName(name)
            if ap is not None:
                applied = False
                for t in tlist:
                    try:
                        t.appearance = ap
                        applied = True
                    except Exception:
                        pass
                if applied:
                    return name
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


def _apply_hidden_child_paths(occ, hidden_child_paths: Sequence[str]) -> List[str]:
    """Replay relative `hidden_child_paths` (e.g. `['Top Gearbox:1']`) on a newly inserted occurrence."""
    hidden_applied = []
    for rel_path in (hidden_child_paths or []):
        segs = [s for s in str(rel_path).split("/") if s]
        cur = occ
        found = True
        for seg in segs:
            nxt = None
            ch = cur.childOccurrences
            for ci in range(ch.count):
                co = ch.item(ci)
                if co.name == seg or co.component.name == seg.split(":")[0]:
                    nxt = co
                    break
            if nxt is None:
                found = False
                break
            cur = nxt
        if found and cur is not occ:
            cur.isLightBulbOn = False
            hidden_applied.append(str(rel_path))
    return hidden_applied


def rehydrate_cots_manifest(
    parent_comp: adsk.fusion.Component,
    cots_manifest: Sequence[dict],
    *,
    filter_fn=None,
    pose_overrides: Optional[Dict[Any, Any]] = None,
    skip_occurrences: Optional[Sequence[str]] = None,
    resolve_data_file=None,
    pose_tol_mm: float = 0.01,
    pose_tol_deg: float = 0.01,
) -> dict:
    """
    Replay linked COTS occurrences from a forensic `cots_manifest` via `addByInsert(df, mat, True)`
    at exact `transform2_cm` (never `addExistingComponent`, eliminating double-transform bugs!):
      - Caches `DataFile` lookups via `resolve_data_file` or `app.data.findFileById` (+ active-project BFS fallback).
      - Applies optional `pose_overrides` keyed by manifest index (`int`), `occurrence` name, or `full_path`
        (value may be a 16-float cm matrix, `adsk.core.Matrix3D`, or `{"translation_mm": (x, y, z)}`).
      - Replays `hidden_child_paths` on every inserted occurrence (e.g. hiding superseded gearbox covers).
      - Self-asserts `<= pose_tol_mm` (default 0.01 mm) and `<= pose_tol_deg` (default 0.01 deg) pose parity!
      - Cleanly partitions unlinked local COTS (`unlinked_local_cots`) and skipped entries without crashing.
    """
    doc = parent_comp.parentDesign.parentDocument
    if not document_is_saved(doc):
        raise SequenceViolationError(
            "rehydrate_cots_manifest() requires the destination Clean document to be saved to a Fusion project first."
        )

    overrides = dict(pose_overrides or {})
    skip_set = set(skip_occurrences or ())

    def _default_resolve_df(df_info: dict):
        _sync_adsk_caches()
        fid = df_info.get("data_file_id")
        fname = df_info.get("name")
        app = adsk.core.Application.get()
        data = getattr(app, "data", None)
        proj = getattr(data, "activeProject", None) if data is not None else None
        proj_id = str(getattr(proj, "id", None) or getattr(proj, "name", None) or "")

        # 1. O(1) module-level cache hit (evict & re-fetch if Fusion proxy became stale)
        for lookup_tok in (fid, fname):
            if not lookup_tok:
                continue
            ckey = (proj_id, str(lookup_tok))
            if ckey in _DATAFILE_CACHE:
                cached = _DATAFILE_CACHE[ckey]
                try:
                    valid_id = getattr(cached, "id", None)
                except Exception:
                    valid_id = None
                if valid_id:
                    return cached
                _DATAFILE_CACHE.pop(ckey, None)

        df = None
        if fid and data is not None:
            try:
                df = data.findFileById(fid)
            except Exception:
                df = None
        if df is not None:
            cid = getattr(df, "id", None)
            cname = getattr(df, "name", None)
            if cid:
                _DATAFILE_CACHE[(proj_id, str(cid))] = df
            if cname:
                _DATAFILE_CACHE[(proj_id, str(cname))] = df
            if fid:
                _DATAFILE_CACHE[(proj_id, str(fid))] = df
            if fname:
                _DATAFILE_CACHE[(proj_id, str(fname))] = df
            return df

        if fname and proj is not None:
            # Single BFS across active project indexing EVERY cand.id and cand.name into _DATAFILE_CACHE
            try:
                q = [proj.rootFolder]
                qi = 0
                while qi < len(q):
                    fld = q[qi]
                    qi += 1
                    for fi in range(fld.dataFiles.count):
                        cand = fld.dataFiles.item(fi)
                        cid = getattr(cand, "id", None)
                        cname = getattr(cand, "name", None)
                        if cid:
                            _DATAFILE_CACHE[(proj_id, str(cid))] = cand
                        if cname:
                            _DATAFILE_CACHE[(proj_id, str(cname))] = cand
                        if df is None and ((fid and cid == fid) or (fname and cname == fname)):
                            df = cand
                    for si in range(fld.dataFolders.count):
                        q.append(fld.dataFolders.item(si))
            except Exception:
                pass
        return df

    resolver = resolve_data_file or _default_resolve_df

    inserted = []
    unlinked_local_cots = []
    skipped = []
    unresolved_linked = []

    for idx, entry in enumerate(cots_manifest):
        occ_name = entry.get("occurrence") or entry.get("component") or f"cots_{idx}"
        full_path = entry.get("full_path") or occ_name

        if occ_name in skip_set or full_path in skip_set:
            skipped.append({"index": idx, "occurrence": occ_name, "reason": "skip_occurrences"})
            continue
        if filter_fn is not None and not filter_fn(entry):
            skipped.append({"index": idx, "occurrence": occ_name, "reason": "filter_fn"})
            continue
        if not entry.get("is_visible", True):
            skipped.append({"index": idx, "occurrence": occ_name, "reason": "invisible_in_baseline"})
            continue

        if not entry.get("is_linked", False) or entry.get("is_local_fallback", False):
            unlinked_local_cots.append({
                "index": idx,
                "occurrence": occ_name,
                "component": entry.get("component"),
                "transform2_cm": entry.get("transform2_cm"),
                "reason": "unlinked_local_cots_rebuild_or_reinsert_manually",
            })
            continue

        df_info = entry.get("data_file") or {"name": entry.get("component")}
        df = resolver(df_info)
        if df is None:
            unresolved_linked.append({
                "index": idx,
                "occurrence": occ_name,
                "data_file": df_info,
            })
            continue

        base_arr = [float(v) for v in entry.get("transform2_cm", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])]
        ov = overrides.get(idx, overrides.get(occ_name, overrides.get(full_path)))
        if ov is not None:
            if hasattr(ov, "asArray"):
                target_arr = [float(v) for v in ov.asArray()]
            elif isinstance(ov, dict):
                target_arr = list(base_arr)
                if "transform2_cm" in ov:
                    target_arr = [float(v) for v in ov["transform2_cm"]]
                elif "translation_mm" in ov:
                    tx_mm, ty_mm, tz_mm = ov["translation_mm"]
                    target_arr[3] = float(tx_mm) / 10.0
                    target_arr[7] = float(ty_mm) / 10.0
                    target_arr[11] = float(tz_mm) / 10.0
                elif "delta_mm" in ov:
                    dx_mm, dy_mm, dz_mm = ov["delta_mm"]
                    target_arr[3] += float(dx_mm) / 10.0
                    target_arr[7] += float(dy_mm) / 10.0
                    target_arr[11] += float(dz_mm) / 10.0
            else:
                target_arr = [float(v) for v in ov]
        else:
            target_arr = base_arr

        target_arr = _orthonormalize_rigid_4x4(target_arr)
        mat = adsk.core.Matrix3D.create()
        mat.setWithArray(target_arr)
        occ = parent_comp.occurrences.addByInsert(df, mat, True)

        # Self-assert <= pose_tol_mm & <= pose_tol_deg pose parity!
        actual_arr = [float(v) for v in occ.transform2.asArray()]
        t_mm, r_deg = _matrix_pose_delta(target_arr, actual_arr)
        if t_mm > pose_tol_mm or r_deg > pose_tol_deg:
            raise CADRuleError(
                f"rehydrate_cots_manifest pose assertion FAILED for '{occ_name}' (-> '{occ.name}'): "
                f"delta={t_mm:.4f} mm / {r_deg:.4f} deg exceeds limit ({pose_tol_mm} mm / {pose_tol_deg} deg)."
            )

        hidden_applied = _apply_hidden_child_paths(occ, entry.get("hidden_child_paths") or [])
        inserted.append({
            "index": idx,
            "baseline_occurrence": occ_name,
            "occurrence": occ,
            "occurrence_name": occ.name,
            "pose_err_mm": round(t_mm, 5),
            "pose_err_deg": round(r_deg, 5),
            "override_applied": ov is not None,
            "hidden_children_applied": hidden_applied,
        })

    if unresolved_linked:
        raise CADRuleError(
            f"rehydrate_cots_manifest could not resolve {len(unresolved_linked)} linked DataFile(s): "
            f"{[u['occurrence'] for u in unresolved_linked[:6]]}."
        )

    return {
        "inserted_count": len(inserted),
        "unlinked_local_count": len(unlinked_local_cots),
        "skipped_count": len(skipped),
        "inserted": inserted,
        "occurrences": [item["occurrence"] for item in inserted],
        "unlinked_local_cots": unlinked_local_cots,
        "skipped": skipped,
    }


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
                        "Gold-Standard rule: promote Pattern-A bodies at the end of Master Shell BEFORE adding joints or fasteners."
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


def _describe_unconstrained_entities(sketch: adsk.fusion.Sketch, limit: int = 8) -> list:
    """Return compact human-readable mm descriptions of unconstrained sketch curves/points."""
    out = []
    try:
        curves = sketch.sketchCurves
        for i in range(curves.count):
            if len(out) >= limit:
                return out
            cv = curves.item(i)
            if getattr(cv, "isReference", False) or getattr(cv, "isLinked", False):
                continue
            if getattr(cv, "isFullyConstrained", True):
                continue
            ctype = cv.objectType.split("::")[-1].replace("Sketch", "")
            try:
                g = cv.geometry
                if hasattr(g, "startPoint") and hasattr(g, "endPoint"):
                    s, e = g.startPoint, g.endPoint
                    out.append(f"{ctype} ({s.x/MM:.1f},{s.y/MM:.1f})->({e.x/MM:.1f},{e.y/MM:.1f})")
                elif hasattr(g, "center") and hasattr(g, "radius"):
                    c = g.center
                    out.append(f"{ctype} @({c.x/MM:.1f},{c.y/MM:.1f}) R={g.radius/MM:.2f}")
                else:
                    out.append(ctype)
            except Exception:
                out.append(ctype)
        pts = sketch.sketchPoints
        orig = sketch.originPoint
        for i in range(pts.count):
            if len(out) >= limit:
                return out
            pt = pts.item(i)
            if pt == orig or getattr(pt, "isReference", False) or getattr(pt, "isLinked", False):
                continue
            if getattr(pt, "isFullyConstrained", True):
                continue
            g = pt.geometry
            out.append(f"Point ({g.x/MM:.1f},{g.y/MM:.1f})")
    except Exception:
        pass
    return out


def finish_sketch(
    sketch: adsk.fusion.Sketch,
    require_constrained: bool = True,
    allow_spline_or_text: bool = True,
) -> adsk.fusion.Sketch:
    """
    Mandatory sketch gate:
      1. Verifies solver health (no silent 'Failed to solve').
      2. Bans `isFixed = True` cheats on custom sketch points/curves (projected/origin points exempt).
      3. Verifies `isFullyConstrained == True` (exempts analytical splines and SketchText when allowed)
         and pinpoints exact unconstrained curves/points in mm on failure.
    """
    assert_healthy(sketch, sketch.name)

    fixed_pts = []
    pts = sketch.sketchPoints
    orig = sketch.originPoint
    for i in range(pts.count):
        pt = pts.item(i)
        if not pt.isFixed:
            continue
        if pt == orig or getattr(pt, "isReference", False) or getattr(pt, "isLinked", False):
            continue
        fixed_pts.append(i)
    fixed_curves = []
    curves = sketch.sketchCurves
    for i in range(curves.count):
        cv = curves.item(i)
        if not cv.isFixed:
            continue
        if getattr(cv, "isReference", False) or getattr(cv, "isLinked", False):
            continue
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
            free_list = _describe_unconstrained_entities(sketch)
            detail = f" Free entities (mm): {free_list}." if free_list else ""
            raise CADRuleError(
                f"Sketch '{sketch.name}' is under-constrained (isFullyConstrained=False).{detail} "
                "Add missing datum constraints/dimensions (e.g., H/V on all 4 rectangle edges, "
                "MidPoint/Coincident to Origin or projected edges, or fx pose_* angle for skeletons)."
            )
    return sketch


def add_hole_points(
    sketch: adsk.fusion.Sketch,
    points_xy: Sequence[tuple],
    design: Optional[adsk.fusion.Design] = None,
) -> list:
    """
    Add 100% constrained SketchPoints at `(x_val, y_val)` coordinates (mm floats or fx expression
    strings) in ONE deferred-solver pass — ready to pass straight to `add_simple_holes()` or
    `add_counterbored_holes()`.
    """
    s2d = _get_shape2d()
    des = design or sketch.parentComponent.parentDesign
    created = []
    with edit_sketch(sketch):
        sk_pts = sketch.sketchPoints
        for x_val, y_val in points_xy:
            xm = s2d.eval_mm(x_val, design=des)
            ym = s2d.eval_mm(y_val, design=des)
            sp = sk_pts.add(adsk.core.Point3D.create(xm * MM, ym * MM, 0.0))
            s2d._dim_point_to_origin(sketch, sp, x_val, y_val, xm, ym)
            created.append(sp)
    return created


def add_center_rect(
    sk: adsk.fusion.Sketch,
    cx_expr,
    cy_expr,
    w_expr,
    h_expr,
    *,
    construction: bool = False,
    design: Optional[adsk.fusion.Design] = None,
) -> list:
    """Draw a 100% constrained parametric rectangle centered at `(cx_expr, cy_expr)` of size `w_expr x h_expr`."""
    des = design or sk.parentComponent.parentDesign
    um = des.unitsManager
    _s = lambda v: v if isinstance(v, str) else f"{float(v):.6g} mm"
    cx_s, cy_s, w_s, h_s = _s(cx_expr), _s(cy_expr), _s(w_expr), _s(h_expr)
    cx = um.evaluateExpression(cx_s, "cm")
    cy = um.evaluateExpression(cy_s, "cm")
    w = um.evaluateExpression(w_s, "cm")
    h = um.evaluateExpression(h_s, "cm")

    lines = sk.sketchCurves.sketchLines
    gc = sk.geometricConstraints
    dims = sk.sketchDimensions

    p0 = adsk.core.Point3D.create(cx - w / 2.0, cy - h / 2.0, 0.0)
    p1 = adsk.core.Point3D.create(cx + w / 2.0, cy - h / 2.0, 0.0)
    p2 = adsk.core.Point3D.create(cx + w / 2.0, cy + h / 2.0, 0.0)
    p3 = adsk.core.Point3D.create(cx - w / 2.0, cy + h / 2.0, 0.0)

    l_bot = lines.addByTwoPoints(p0, p1)
    l_rgt = lines.addByTwoPoints(l_bot.endSketchPoint, p2)
    l_top = lines.addByTwoPoints(l_rgt.endSketchPoint, p3)
    l_lft = lines.addByTwoPoints(l_top.endSketchPoint, l_bot.startSketchPoint)

    gc.addHorizontal(l_bot)
    gc.addHorizontal(l_top)
    gc.addVertical(l_lft)
    gc.addVertical(l_rgt)

    dw = dims.addDistanceDimension(
        l_bot.startSketchPoint, l_bot.endSketchPoint,
        adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
        adsk.core.Point3D.create(cx, cy - h / 2.0 - 0.3, 0.0),
    )
    dw.parameter.expression = w_s

    dh = dims.addDistanceDimension(
        l_lft.startSketchPoint, l_lft.endSketchPoint,
        adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
        adsk.core.Point3D.create(cx - w / 2.0 - 0.3, cy, 0.0),
    )
    dh.parameter.expression = h_s

    origin_pt = sk.originPoint
    if abs(cx - w / 2.0) < 1e-6:
        gc.addVerticalPoints(origin_pt, l_lft.startSketchPoint)
    elif cx_s.strip() in ("0", "0 mm"):
        dx = dims.addDistanceDimension(
            origin_pt, l_lft.startSketchPoint,
            adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
            adsk.core.Point3D.create(cx - w / 4.0, cy - h / 2.0 - 0.6, 0.0),
        )
        dx.parameter.expression = f"({w_s}) / 2"
    else:
        dx = dims.addDistanceDimension(
            origin_pt, l_lft.startSketchPoint,
            adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
            adsk.core.Point3D.create((cx - w / 2.0) / 2.0, cy - h / 2.0 - 0.6, 0.0),
        )
        dx.parameter.expression = f"abs(({cx_s}) - ({w_s}) / 2)"

    if abs(cy - h / 2.0) < 1e-6:
        gc.addHorizontalPoints(origin_pt, l_bot.startSketchPoint)
    elif cy_s.strip() in ("0", "0 mm"):
        dy = dims.addDistanceDimension(
            origin_pt, l_bot.startSketchPoint,
            adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
            adsk.core.Point3D.create(cx - w / 2.0 - 0.6, cy - h / 4.0, 0.0),
        )
        dy.parameter.expression = f"({h_s}) / 2"
    else:
        dy = dims.addDistanceDimension(
            origin_pt, l_bot.startSketchPoint,
            adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
            adsk.core.Point3D.create(cx - w / 2.0 - 0.6, (cy - h / 2.0) / 2.0, 0.0),
        )
        dy.parameter.expression = f"abs(({cy_s}) - ({h_s}) / 2)"

    out = [l_bot, l_rgt, l_top, l_lft]
    if construction:
        for ln in out:
            ln.isConstruction = True
    return out


def add_concentric_circles(
    sk: adsk.fusion.Sketch,
    cx_expr,
    cy_expr,
    dia_exprs,
    *,
    construction: bool = False,
    design: Optional[adsk.fusion.Design] = None,
) -> list:
    """Draw 1+ concentric 100% constrained circles sharing one centerSketchPoint (zero over-constraints)."""
    des = design or sk.parentComponent.parentDesign
    um = des.unitsManager
    _s = lambda v: v if isinstance(v, str) else f"{float(v):.6g} mm"
    cx_s, cy_s = _s(cx_expr), _s(cy_expr)
    dias = [dia_exprs] if isinstance(dia_exprs, (str, int, float)) else list(dia_exprs)
    cx = um.evaluateExpression(cx_s, "cm")
    cy = um.evaluateExpression(cy_s, "cm")

    circles = sk.sketchCurves.sketchCircles
    dims = sk.sketchDimensions
    gc = sk.geometricConstraints
    origin_pt = sk.originPoint

    out = []
    anchor_pt = None
    for idx, d_raw in enumerate(dias):
        d_s = _s(d_raw)
        r = um.evaluateExpression(d_s, "cm") / 2.0
        if anchor_pt is None:
            c = circles.addByCenterRadius(adsk.core.Point3D.create(cx, cy, 0.0), r)
            anchor_pt = c.centerSketchPoint
            if abs(cx) < 1e-6 and abs(cy) < 1e-6:
                gc.addCoincident(origin_pt, anchor_pt)
            else:
                if abs(cx) < 1e-6:
                    gc.addVerticalPoints(origin_pt, anchor_pt)
                else:
                    dx = dims.addDistanceDimension(
                        origin_pt, anchor_pt,
                        adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
                        adsk.core.Point3D.create(cx / 2.0, cy - 0.25, 0.0),
                    )
                    dx.parameter.expression = f"abs({cx_s})"
                if abs(cy) < 1e-6:
                    gc.addHorizontalPoints(origin_pt, anchor_pt)
                else:
                    dy = dims.addDistanceDimension(
                        origin_pt, anchor_pt,
                        adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
                        adsk.core.Point3D.create(cx - 0.25, cy / 2.0, 0.0),
                    )
                    dy.parameter.expression = f"abs({cy_s})"
        else:
            c = circles.addByCenterRadius(anchor_pt, r)
        ang = 0.785 + 0.35 * idx
        dd = dims.addDiameterDimension(
            c, adsk.core.Point3D.create(cx + r * math.cos(ang), cy + r * math.sin(ang), 0.0)
        )
        dd.parameter.expression = d_s
        if construction:
            c.isConstruction = True
        out.append(c)
    return out


def add_hole_pattern(
    sk: adsk.fusion.Sketch,
    cx_expr,
    cy_expr,
    pitch_x_expr,
    pitch_y_expr,
    dia_expr=None,
    *,
    design: Optional[adsk.fusion.Design] = None,
) -> tuple:
    """
    Draw a 4-corner rectangular mounting/counterbore pattern built on a construction rectangle
    (zero Fusion H/V auto-inference over-constraints). Returns `(corner_points, circles)`.
    """
    des = design or sk.parentComponent.parentDesign
    l_bot, _l_rgt, l_top, _l_lft = add_center_rect(
        sk, cx_expr, cy_expr, pitch_x_expr, pitch_y_expr, construction=True, design=des
    )
    pts = [l_bot.startSketchPoint, l_bot.endSketchPoint, l_top.startSketchPoint, l_top.endSketchPoint]
    circles = []
    if dia_expr is not None:
        d_s = dia_expr if isinstance(dia_expr, str) else f"{float(dia_expr):.6g} mm"
        r = des.unitsManager.evaluateExpression(d_s, "cm") / 2.0
        for pt in pts:
            circles.append(sk.sketchCurves.sketchCircles.addByCenterRadius(pt, r))
        p0g = pts[0].geometry
        dd = sk.sketchDimensions.addDiameterDimension(
            circles[0], adsk.core.Point3D.create(p0g.x - 0.3, p0g.y - 0.3, 0.0)
        )
        dd.parameter.expression = d_s
        for c_other in circles[1:]:
            sk.geometricConstraints.addEqual(circles[0], c_other)
    return pts, circles


def add_camber_arc(
    sk: adsk.fusion.Sketch,
    cx_expr,
    cy_expr,
    d_in_expr,
    d_out_expr,
    theta_in_deg: float,
    theta_out_deg: float,
    r_sweep_mm: float,
    *,
    ccw_scoop: bool = True,
    design: Optional[adsk.fusion.Design] = None,
):
    """
    Draw a single 100% constrained (0 DOF) sweeping circular SketchArc between concentric
    construction circles `d_in_expr` and `d_out_expr` at angles `(theta_in_deg, theta_out_deg)`.
    Ideal for axial fan camber lofts and centrifugal squirrel-cage impeller vanes.
    """
    des = design or sk.parentComponent.parentDesign
    um = des.unitsManager
    _s = lambda v: v if isinstance(v, str) else f"{float(v):.6g} mm"
    cx_s, cy_s = _s(cx_expr), _s(cy_expr)
    din_s, dout_s = _s(d_in_expr), _s(d_out_expr)
    cx = um.evaluateExpression(cx_s, "cm")
    cy = um.evaluateExpression(cy_s, "cm")
    r_in_cm = um.evaluateExpression(din_s, "cm") / 2.0
    r_out_cm = um.evaluateExpression(dout_s, "cm") / 2.0
    r_sweep_cm = float(r_sweep_mm) / 10.0

    c_in, c_out = add_concentric_circles(sk, cx_s, cy_s, [din_s, dout_s], construction=True, design=des)
    ctr_pt = c_in.centerSketchPoint

    lines = sk.sketchCurves.sketchLines
    arcs = sk.sketchCurves.sketchArcs
    gc = sk.geometricConstraints
    dims = sk.sketchDimensions

    ref_x = lines.addByTwoPoints(ctr_pt, adsk.core.Point3D.create(cx + 1.0, cy, 0.0))
    ref_x.isConstruction = True
    gc.addHorizontal(ref_x)
    d_ref = dims.addDistanceDimension(
        ctr_pt, ref_x.endSketchPoint,
        adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
        adsk.core.Point3D.create(cx + 0.5, cy - 0.2, 0.0),
    )
    d_ref.parameter.expression = "10 mm"

    t_in = math.radians(theta_in_deg)
    t_out = math.radians(theta_out_deg)
    x0, y0 = cx + r_in_cm * math.cos(t_in), cy + r_in_cm * math.sin(t_in)
    x1, y1 = cx + r_out_cm * math.cos(t_out), cy + r_out_cm * math.sin(t_out)

    ray_in = lines.addByTwoPoints(ctr_pt, adsk.core.Point3D.create(x0, y0, 0.0))
    ray_in.isConstruction = True
    gc.addCoincident(ray_in.endSketchPoint, c_in)
    if abs(theta_in_deg) < 1e-6:
        gc.addHorizontal(ray_in)
    else:
        tm_i = 0.5 * t_in
        da_i = dims.addAngularDimension(
            ref_x, ray_in,
            adsk.core.Point3D.create(cx + 0.55 * r_in_cm * math.cos(tm_i), cy + 0.55 * r_in_cm * math.sin(tm_i), 0.0),
        )
        da_i.parameter.expression = f"{theta_in_deg} deg"

    ray_out = lines.addByTwoPoints(ctr_pt, adsk.core.Point3D.create(x1, y1, 0.0))
    ray_out.isConstruction = True
    gc.addCoincident(ray_out.endSketchPoint, c_out)
    tm_o = 0.5 * t_out
    da_o = dims.addAngularDimension(
        ref_x, ray_out,
        adsk.core.Point3D.create(cx + 0.65 * r_out_cm * math.cos(tm_o), cy + 0.65 * r_out_cm * math.sin(tm_o), 0.0),
    )
    da_o.parameter.expression = f"{theta_out_deg} deg"

    dx, dy = x1 - x0, y1 - y0
    chord = math.hypot(dx, dy)
    ul_x, ul_y = -dy / chord, dx / chord
    sagitta = r_sweep_cm - math.sqrt(max(1e-9, r_sweep_cm * r_sweep_cm - (chord * 0.5) ** 2))
    sign = -1.0 if ccw_scoop else 1.0
    mx = 0.5 * (x0 + x1) + sign * sagitta * ul_x
    my = 0.5 * (y0 + y1) + sign * sagitta * ul_y

    arc = arcs.addByThreePoints(
        ray_in.endSketchPoint,
        adsk.core.Point3D.create(mx, my, 0.0),
        ray_out.endSketchPoint,
    )
    dr = dims.addRadialDimension(arc, adsk.core.Point3D.create(mx + 0.25, my - 0.25, 0.0))
    dr.parameter.expression = f"{r_sweep_mm} mm"
    return arc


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


def _visible_solid_proxies(ent) -> Optional[list]:
    """If `ent` is an Occurrence containing non-solid/hidden construction bodies, return visible solid proxies."""
    occ = adsk.fusion.Occurrence.cast(ent) if (adsk is not None and hasattr(adsk, "fusion")) else None
    if occ is None:
        return None
    all_bodies = occ.bRepBodies
    has_non_solid_or_hidden = False
    solids = []
    for i in range(all_bodies.count):
        b = all_bodies.item(i)
        if not getattr(b, "isSolid", True) or not getattr(b, "isLightBulbOn", True):
            has_non_solid_or_hidden = True
        else:
            solids.append(b)
    if not has_non_solid_or_hidden or not solids:
        return None
    return solids


def measure_min_distance(design: adsk.fusion.Design, ent1, ent2, *, solid_only: bool = True) -> float:
    """Return exact minimum 3D Euclidean distance (mm) between two bodies/faces/occurrences (ignores hidden/open SRF_* bodies on Occurrences when solid_only=True)."""
    mmgr = adsk.core.Application.get().measureManager
    if solid_only:
        s1 = _visible_solid_proxies(ent1)
        s2 = _visible_solid_proxies(ent2)
        if s1 is not None or s2 is not None:
            l1 = s1 if s1 is not None else [ent1]
            l2 = s2 if s2 is not None else [ent2]
            best = 1e30
            for a in l1:
                for b in l2:
                    d = mmgr.measureMinimumDistance(a, b).value / MM
                    if d < best:
                        best = d
            return round(best, 4)
    res = mmgr.measureMinimumDistance(ent1, ent2)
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
    plane_type = adsk.core.SurfaceTypes.PlaneSurfaceType
    faces = body.faces

    candidates = []
    scanned_planar = []
    for i in range(faces.count):
        f = faces.item(i)
        g = f.geometry
        if g.surfaceType != plane_type:
            continue
        scanned_planar.append(f)
        # Fast-reject non-parallel planes before calling evaluator/pointOnFace/centroid/area
        pl = adsk.core.Plane.cast(g)
        if pl is not None and abs(pl.normal.dotProduct(n_vec)) < tol_dot:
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
        pt_dist = 0.0
        if near_pt_mm is not None:
            c = f.centroid
            dx = (c.x / MM) - near_pt_mm[0]
            dy = (c.y / MM) - near_pt_mm[1]
            dz = (c.z / MM) - near_pt_mm[2]
            pt_dist = (dx * dx + dy * dy + dz * dz) ** 0.5
        candidates.append((f, coord_mm, f.area, pt_dist))

    if not candidates:
        bbox_str = "unavailable"
        try:
            bb = body.boundingBox
            bbox_str = str([
                round(bb.minPoint.x / MM, 2), round(bb.minPoint.y / MM, 2), round(bb.minPoint.z / MM, 2),
                round(bb.maxPoint.x / MM, 2), round(bb.maxPoint.y / MM, 2), round(bb.maxPoint.z / MM, 2),
            ])
        except Exception:
            pass
        distinct_planes = {}
        for pf in scanned_planar:
            try:
                pt = pf.pointOnFace
                ok, fn = pf.evaluator.getNormalAtPoint(pt)
                if not ok:
                    continue
                fn.normalize()
                nt = (round(fn.x, 3), round(fn.y, 3), round(fn.z, 3))
                c_mm = round((pt.x * fn.x + pt.y * fn.y + pt.z * fn.z) / MM, 2)
                key = (nt, round(c_mm, 1))
                area = float(getattr(pf, "area", 0.0) or 0.0)
                if key not in distinct_planes or area > distinct_planes[key][0]:
                    distinct_planes[key] = (area, (nt, c_mm))
            except Exception:
                continue
        top_planes = [v[1] for v in sorted(distinct_planes.values(), key=lambda x: x[0], reverse=True)[:6]]
        raise CADRuleError(
            f"No planar face found on '{body.name}' matching normal={normal}, mode={mode}, "
            f"target_coord_mm={target_coord_mm}. body bbox_mm={bbox_str}; "
            f"top planar (normal, coord_mm) candidates={top_planes}. "
            "Check up_axis and verify the body bbox first."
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


def _edge_concavity_with_normals(edge: adsk.fusion.BRepEdge) -> Tuple[Optional[bool], List[Any]]:
    """
    Compute `(is_concave, [n0, n1])` in ONE pass so adjacent face normals are evaluated at most ONCE
    per face via `getNormalAtPoint(p)` (reused by `_check_fillet_dfm()` and `_edge_is_concave()`).
    """
    p = None
    f0 = f1 = None
    n0 = n1 = None
    normals: List[Any] = []
    co0 = None
    try:
        if edge.coEdges.count == 2:
            co0 = edge.coEdges.item(0)
            co1 = edge.coEdges.item(1)
            f0 = co0.loop.face
            f1 = co1.loop.face
            p = edge.pointOnEdge
            ok0, n0 = f0.evaluator.getNormalAtPoint(p)
            ok1, n1 = f1.evaluator.getNormalAtPoint(p)
            if ok0 and ok1:
                n0.normalize()
                n1.normalize()
                normals = [n0, n1]
                ev = edge.evaluator
                ok_p, prm = ev.getParameterAtPoint(p)
                if ok_p:
                    ok_t, tang = ev.getTangent(prm)
                    if ok_t:
                        tang.normalize()
                        if co0.isOpposedToEdge:
                            tang.scaleBy(-1.0)
                        dot = n0.crossProduct(tang).dotProduct(n1)
                        if dot > 0.02:
                            return True, normals
                        if dot < -0.02:
                            return False, normals
                        return None, normals
    except Exception:
        pass

    if not normals:
        if edge.faces.count != 2:
            return None, []
        f0, f1 = edge.faces.item(0), edge.faces.item(1)
        if p is None:
            p = edge.pointOnEdge
        ok0, n0 = f0.evaluator.getNormalAtPoint(p)
        ok1, n1 = f1.evaluator.getNormalAtPoint(p)
        if not (ok0 and ok1):
            return None, []
        n0.normalize()
        n1.normalize()
        normals = [n0, n1]

    c1 = f1.centroid
    v01 = adsk.core.Vector3D.create(c1.x - p.x, c1.y - p.y, c1.z - p.z)
    if v01.length < 1e-9:
        return None, normals
    v01.normalize()
    dot_fb = v01.dotProduct(n0)
    if dot_fb > 0.02:
        return True, normals
    if dot_fb < -0.02:
        return False, normals
    return None, normals


def _edge_is_concave(edge: adsk.fusion.BRepEdge) -> Optional[bool]:
    """
    Return True if a BRepEdge is strictly concave (internal valley < 180 deg), False if
    strictly convex (external ridge > 180 deg), or None if tangent/smooth (~180 deg) or non-manifold.
    Uses Fusion's exact oriented `BRepCoEdge` dihedral formula (`(n0 x tang) . n1`, where
    `getNormalAtPoint` returns the true outward solid normal and `co0` keeps `f0` to the left) —
    exact on C-shapes, inner hole loops, and curved surfaces, and ~75x-500x faster than
    Fusion's `body.concaveEdges`/`body.convexEdges` full-body kernel sweep.
    """
    return _edge_concavity_with_normals(edge)[0]


def _format_last_find_edges_diag() -> str:
    if not _LAST_FIND_EDGES_DIAG:
        return ""
    return f" Last find_edges funnel: {_LAST_FIND_EDGES_DIAG.get('summary', _LAST_FIND_EDGES_DIAG)}."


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
    global _LAST_FIND_EDGES_DIAG
    col = adsk.core.ObjectCollection.create()
    edge_src = body.edges
    total = int(edge_src.count)
    body_name = getattr(body, "name", "body")
    if convex_only and concave_only:
        _LAST_FIND_EDGES_DIAG = {
            "body": body_name,
            "total": total,
            "after_length": 0,
            "after_radius": 0,
            "after_axis": 0,
            "after_near_pt": 0,
            "after_convex": 0,
            "matched": 0,
            "dropped_by": {"length": 0, "radius": 0, "axis": 0, "near_pt": 0, "convex": total},
            "summary": f"body={body_name} total={total} -> convex=0 (both convex_only and concave_only were True)",
        }
        return col
    ax = None
    if axis_parallel is not None:
        ax = adsk.core.Vector3D.create(*[float(v) for v in axis_parallel])
        ax.normalize()

    if isinstance(circle_radius_mm, (int, float)):
        _cr = float(circle_radius_mm)
        circle_radius_mm = (_cr - 0.15, _cr + 0.15)

    # Apply cheap length & boundingBox predicates BEFORE accessing `e.geometry` or coEdge dihedral!
    circle_type = adsk.core.Curve3DTypes.Circle3DCurveType
    line_type = adsk.core.Curve3DTypes.Line3DCurveType
    check_near = (near_pt_mm is not None and max_dist_mm is not None)
    nx_mm = float(near_pt_mm[0]) if check_near else 0.0
    ny_mm = float(near_pt_mm[1]) if check_near else 0.0
    nz_mm = float(near_pt_mm[2]) if check_near else 0.0
    max_d_mm = float(max_dist_mm) if check_near else 0.0
    max_d2_mm = max_d_mm * max_d_mm

    after_length = 0
    after_radius = 0
    after_axis = 0
    after_near_pt = 0
    after_convex = 0
    drop_length = 0
    drop_radius = 0
    drop_axis = 0
    drop_near_pt = 0
    drop_convex = 0

    for i in range(total):
        e = edge_src.item(i)
        # 1. Cheap length check BEFORE e.geometry
        length_mm = e.length / MM
        if not (min_len_mm <= length_mm <= max_len_mm):
            drop_length += 1
            continue
        after_length += 1

        # 2. Cheap boundingBox proximity pre-reject BEFORE e.geometry
        if check_near:
            bb = getattr(e, "boundingBox", None)
            if bb is not None:
                dx = max(0.0, max(bb.minPoint.x / MM - nx_mm, nx_mm - bb.maxPoint.x / MM))
                dy = max(0.0, max(bb.minPoint.y / MM - ny_mm, ny_mm - bb.maxPoint.y / MM))
                dz = max(0.0, max(bb.minPoint.z / MM - nz_mm, nz_mm - bb.maxPoint.z / MM))
                if dx * dx + dy * dy + dz * dz > max_d2_mm + 1e-6:
                    drop_near_pt += 1
                    continue

        g = e.geometry
        if g is None:
            continue

        # 3. Radius & axis checks
        if circle_radius_mm is not None:
            if g.curveType != circle_type:
                drop_radius += 1
                continue
            c = adsk.core.Circle3D.cast(g)
            r = c.radius / MM
            if not (circle_radius_mm[0] <= r <= circle_radius_mm[1]):
                drop_radius += 1
                continue
            after_radius += 1
            if ax is not None:
                cn = c.normal.copy()
                cn.normalize()
                if abs(cn.dotProduct(ax)) < tol_dot:
                    drop_axis += 1
                    continue
            after_axis += 1
        else:
            after_radius += 1
            if ax is not None:
                if g.curveType != line_type:
                    drop_axis += 1
                    continue
                p1, p2 = e.startVertex.geometry, e.endVertex.geometry
                v = adsk.core.Vector3D.create(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z)
                if v.length < 1e-9:
                    drop_axis += 1
                    continue
                v.normalize()
                if abs(v.dotProduct(ax)) < tol_dot:
                    drop_axis += 1
                    continue
            after_axis += 1

        # 4. Exact pointOnEdge proximity check
        if check_near:
            p = e.pointOnEdge
            dx = (p.x / MM) - nx_mm
            dy = (p.y / MM) - ny_mm
            dz = (p.z / MM) - nz_mm
            if dx * dx + dy * dy + dz * dz > max_d2_mm:
                drop_near_pt += 1
                continue
        after_near_pt += 1

        # 5. Concavity / convexity check
        if convex_only or concave_only:
            is_conc = _edge_is_concave(e)
            if is_conc is None:
                drop_convex += 1
                continue
            if concave_only and not is_conc:
                drop_convex += 1
                continue
            if convex_only and is_conc:
                drop_convex += 1
                continue
        after_convex += 1

        col.add(e)

    dropped = {
        "length": drop_length,
        "radius": drop_radius,
        "axis": drop_axis,
        "near_pt": drop_near_pt,
        "convex": drop_convex,
    }
    nz_drops = ", ".join(f"{k}={v}" for k, v in dropped.items() if v > 0)
    summary = (
        f"body={body_name} total={total} -> length={after_length} -> radius={after_radius} "
        f"-> axis={after_axis} -> near_pt={after_near_pt} -> convex={after_convex}"
        + (f" (dropped: {nz_drops})" if nz_drops else "")
    )
    _LAST_FIND_EDGES_DIAG = {
        "body": body_name,
        "total": total,
        "after_length": after_length,
        "after_radius": after_radius,
        "after_axis": after_axis,
        "after_near_pt": after_near_pt,
        "after_convex": after_convex,
        "matched": int(col.count),
        "dropped_by": dropped,
        "summary": summary,
    }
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
    edges = body.edges
    for i in range(edges.count):
        e = edges.item(i)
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
    need_conv = convex_only or concave_only
    loops = face.loops
    for li in range(loops.count):
        lp = loops.item(li)
        if loop == "outer" and not lp.isOuter:
            continue
        if loop == "inner" and lp.isOuter:
            continue
        lp_edges = lp.edges
        for ei in range(lp_edges.count):
            e = lp_edges.item(ei)
            tok = getattr(e, "entityToken", id(e))
            if tok in seen:
                continue
            if need_conv:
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
    eval_cm = design.unitsManager.evaluateExpression(offset_expr, "mm") * MM
    if abs(eval_cm) < 1e-6:
        raise CADRuleError(f"offset_expr='{offset_expr}' evaluated to 0 mm; provide a non-zero expression.")

    with edit_sketch(sketch):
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
        raw_expr = offset_expr.strip()
        mag_expr = f"-({raw_expr})" if eval_cm < 0 else raw_expr
        sk_dims = sketch.sketchDimensions
        for di in range(dims_before, sk_dims.count):
            dim = sk_dims.item(di)
            if dim.parameter is not None:
                # Preserve the exact sign Fusion chose toward `dir_pt` while binding the positive magnitude expression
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
    profiles = sketch.profiles
    if profiles.count == 0:
        raise CADRuleError(f"Sketch '{sketch.name}' has no closed profiles.")
    profs = []
    for i in range(profiles.count):
        pr = profiles.item(i)
        profs.append((pr, pr.areaProperties().area))
    profs.sort(key=lambda x: x[1], reverse=(mode == "largest"))
    return profs[0][0]


# ---------------------------------------------------------------------------
# Solid modeling verbs (Extrude, Revolve, Mirror, Split, Lip, Holes)
# ---------------------------------------------------------------------------

def _resolve_operation(operation, default_op):
    """Accept Fusion FeatureOperations enums OR clean strings ('new', 'join', 'cut', 'intersect')."""
    if operation is None:
        return default_op
    if isinstance(operation, str):
        key = operation.strip().lower()
        op_map = {
            "new": adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
            "new_body": adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
            "new_component": adsk.fusion.FeatureOperations.NewComponentFeatureOperation,
            "join": adsk.fusion.FeatureOperations.JoinFeatureOperation,
            "cut": adsk.fusion.FeatureOperations.CutFeatureOperation,
            "intersect": adsk.fusion.FeatureOperations.IntersectFeatureOperation,
        }
        if key not in op_map:
            raise CADRuleError(f"Unsupported operation={operation!r}. Use 'new', 'join', 'cut', 'intersect', or FeatureOperations enum.")
        return op_map[key]
    return operation


def direction_toward_body(
    sketch: adsk.fusion.Sketch,
    target_body: adsk.fusion.BRepBody,
    into_body: bool = True,
    sketch_occ: Optional[adsk.fusion.Occurrence] = None,
):
    """
    Compute Positive vs. Negative extent direction geometrically.
    1. If `sketch` sits directly on a planar BRepFace of `target_body`, use `-host_face_normal`
       directly in O(1) (immune to hollow/U-channel/C-shape bounding-box-center traps!).
    2. Otherwise fall back to coplanar face check and then `(body_bbox_center - sketch_origin)`.
    """
    tr = sketch.transform.copy()
    if sketch_occ is not None:
        tr.transformBy(sketch_occ.transform2)
    sk_z = adsk.core.Vector3D.create(0.0, 0.0, 1.0)
    sk_z.transformBy(tr)
    sk_z.normalize()
    sk_org = adsk.core.Point3D.create(0.0, 0.0, 0.0)
    sk_org.transformBy(tr)

    def _dir_from_outward_normal(fn):
        inward_dot = -(sk_z.x * fn.x + sk_z.y * fn.y + sk_z.z * fn.z)
        positive_goes_into = inward_dot > 0.0
        use_pos = positive_goes_into if into_body else (not positive_goes_into)
        return (
            adsk.fusion.ExtentDirections.PositiveExtentDirection
            if use_pos
            else adsk.fusion.ExtentDirections.NegativeExtentDirection
        )

    # O(1) fast path: sketch hosted directly on a BRepFace of target_body
    plane_type = adsk.core.SurfaceTypes.PlaneSurfaceType
    try:
        rp = sketch.referencePlane
        if isinstance(rp, adsk.fusion.BRepFace) and rp.body == target_body and rp.geometry.surfaceType == plane_type:
            ok, fn = rp.evaluator.getNormalAtPoint(rp.pointOnFace)
            if ok:
                fn.normalize()
                if abs(fn.dotProduct(sk_z)) > 0.998:
                    return _dir_from_outward_normal(fn)
    except Exception:
        pass

    # Fallback: coplanar planar face on target_body (pre-filter by Plane.normal before evaluator)
    faces = target_body.faces
    for fi in range(faces.count):
        f = faces.item(fi)
        g = f.geometry
        if g.surfaceType != plane_type:
            continue
        pl = adsk.core.Plane.cast(g)
        if pl is not None and abs(pl.normal.dotProduct(sk_z)) <= 0.998:
            continue
        p = f.pointOnFace
        ok, fn = f.evaluator.getNormalAtPoint(p)
        if not ok:
            continue
        fn.normalize()
        if abs(fn.dotProduct(sk_z)) > 0.998:
            plane_dist = abs((sk_org.x - p.x) * fn.x + (sk_org.y - p.y) * fn.y + (sk_org.z - p.z) * fn.z)
            if plane_dist < 1e-4:
                return _dir_from_outward_normal(fn)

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
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.JoinFeatureOperation)
    ext_in = comp.features.extrudeFeatures.createInput(profile, op)
    ext_in.setOneSideExtent(
        adsk.fusion.ToEntityExtentDefinition.create(target_face, bool(is_chained)),
        direction if direction is not None else _auto_cut_direction(profile, op, participant_bodies, sketch_occ),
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
    """ThroughAll extrude scoped to `participant_bodies` (accepts 'cut'/'join'/'new' or FeatureOperations enum)."""
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ext_in = comp.features.extrudeFeatures.createInput(profile, op)
    ext_in.setOneSideExtent(
        adsk.fusion.ThroughAllExtentDefinition.create(),
        direction if direction is not None else _auto_cut_direction(profile, op, participant_bodies, sketch_occ),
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
    taper_angle_expr: Optional[str] = None,
) -> adsk.fusion.ExtrudeFeature:
    """Extrude by an fx expression (accepts 'new'/'join'/'cut'/'intersect' or enum, optional taper_angle_expr) and assert health."""
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ext_in = comp.features.extrudeFeatures.createInput(profile, op)
    if start_offset_expr:
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByString(start_offset_expr)
        )
    ext_dir = direction if direction is not None else _auto_cut_direction(profile, op, participant_bodies, sketch_occ)
    dist_def = adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString(expr))
    if taper_angle_expr:
        ext_in.setOneSideExtent(dist_def, ext_dir, adsk.core.ValueInput.createByString(str(taper_angle_expr)))
    else:
        ext_in.setOneSideExtent(dist_def, ext_dir)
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
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    rev_in = comp.features.revolveFeatures.createInput(profile, axis, op)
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
    taper_angle_expr: Optional[str] = None,
):
    """
    Leaf constant-wall silhouette pocket idiom (e.g. I-beam/C-channel dogleg weight relief):
      1. Sketch on `host_face` (`addWithoutEdges`)
      2. Project `host_face` outer silhouette & offset inward by `wall_t_expr` (fx-bound!)
      3. Cut inward by `depth_expr` (with optional `taper_angle_expr`, e.g. `"-45 deg"`) scoped strictly to `body`
      4. Optionally apply Tier-2 concave floor root fillet via `find_face_loop_edges` + `apply_fillet`
    Returns `(sketch, cut_feature, floor_face)`.
    """
    sk = sketch_on_face(comp, host_face, f"SK_{name}")
    c = host_face.centroid
    # Project face boundary and offset INWARD toward host_face centroid (verify area < host_face.area!)
    dir_pt_mm = (c.x / MM, c.y / MM, c.z / MM)
    dims_before = sk.sketchDimensions.count
    project_and_offset(sk, host_face, str(wall_t_expr), dir_pt_mm)
    s2d = _get_shape2d()
    prof = s2d.find_largest_profile(sk)
    if prof.areaProperties().area >= host_face.area * 0.99:
        # Direction flipped outward (e.g. centroid outside concave face); negate offset dim so it moves inward!
        with edit_sketch(sk):
            sk_dims = sk.sketchDimensions
            for di in range(dims_before, sk_dims.count):
                dim = sk_dims.item(di)
                if dim.parameter is not None:
                    e = dim.parameter.expression.strip()
                    dim.parameter.expression = e[1:].strip() if e.startswith("-") else f"-({e})"
        prof = s2d.find_largest_profile(sk)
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
        taper_angle_expr=taper_angle_expr,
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
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    loft_in = comp.features.loftFeatures.createInput(op)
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
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    path = comp.features.createPath(path_curves, bool(is_chained))
    sw_in = comp.features.sweepFeatures.createInput(profile, path, op)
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
        raise CADRuleError(f"apply_fillet called with empty edge set.{_format_last_find_edges_diag()}")
    design = comp.parentDesign
    body = edge_list[0].body
    brief = load_brief(design) or {}
    overrides = brief.get("strict_1to1_overrides") or {}
    if isinstance(overrides, dict) and (comp.name in overrides or body.name in overrides):
        return
    if isinstance(overrides, list) and (comp.name in overrides or body.name in overrides):
        return
    spec = _part_spec(design, body) or _part_spec(design, comp)
    if not spec:
        return
    proc = spec.get("process")
    ax_raw = spec.get("primary_axis")
    if not ax_raw:
        return
    up = adsk.core.Vector3D.create(*[float(v) for v in ax_raw])
    up.normalize()
    r_mm = design.unitsManager.evaluateExpression(radius_expr, "mm")

    if proc == "fdm":
        # Ban filleting ANY down-facing horizontal edge (build-plate OR internal bridge underside!)
        # Evaluate each adjacent face normal ONCE per edge via `_edge_concavity_with_normals`.
        for e in edge_list:
            if e.faces.count != 2:
                continue
            is_conc, normals = _edge_concavity_with_normals(e)
            if is_conc is False and any(n.dotProduct(up) < -0.95 for n in normals):
                raise DFMViolationError(
                    f"FDM Print-Z violation on '{body.name}': attempted R={r_mm:.2f} mm fillet on a "
                    "down-facing horizontal edge (build plate or internal bridge overhang, normal = -print_z). "
                    "Filleted bottom overhangs curl/droop. Use sdk.apply_chamfer(..., '1 mm') at 45° instead."
                )
    elif proc == "cnc":
        tool_r = float(spec.get("tool_radius_mm", 1.5))
        min_r = tool_r + 0.25
        line_type = adsk.core.Curve3DTypes.Line3DCurveType
        for e in edge_list:
            g = e.geometry
            is_conc, normals = _edge_concavity_with_normals(e)
            if is_conc is True and g and g.curveType == line_type:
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
            if is_conc is False and r_mm >= 0.8 and any(n.dotProduct(up) < -0.95 for n in normals):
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
    if not edge_list:
        raise CADRuleError(f"apply_fillet called with empty edge set.{_format_last_find_edges_diag()}")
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
        raise CADRuleError(f"apply_chamfer called with empty edge set.{_format_last_find_edges_diag()}")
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


def combine_bodies(
    comp: adsk.fusion.Component,
    target_body: adsk.fusion.BRepBody,
    tool_bodies: Sequence[adsk.fusion.BRepBody],
    operation: str = "join",
    keep_tools: bool = False,
    name: Optional[str] = None,
) -> adsk.fusion.CombineFeature:
    """Guarded Boolean Combine (`join` | `cut` | `intersect`) with health assertion."""
    op_map = {
        "join": adsk.fusion.FeatureOperations.JoinFeatureOperation,
        "cut": adsk.fusion.FeatureOperations.CutFeatureOperation,
        "intersect": adsk.fusion.FeatureOperations.IntersectFeatureOperation,
    }
    op_key = str(operation).strip().lower()
    if op_key not in op_map:
        raise CADRuleError(f"combine_bodies: invalid operation {operation!r}; expected one of {sorted(op_map)}.")
    tools = _as_collection(tool_bodies)
    cb_in = comp.features.combineFeatures.createInput(target_body, tools)
    cb_in.operation = op_map[op_key]
    cb_in.isKeepToolBodies = bool(keep_tools)
    feat = comp.features.combineFeatures.add(cb_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def thicken_surface(
    comp: adsk.fusion.Component,
    bodies_or_faces,
    thickness_expr: str,
    *,
    is_symmetric: bool = True,
    operation: str = "new",
    is_chain: bool = True,
    name: Optional[str] = None,
) -> adsk.fusion.ThickenFeature:
    """Guarded ThickenFeature on open surface bodies/faces (note: Fusion applies thickness per side when is_symmetric=True)."""
    op_map = {
        "new": adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
        "join": adsk.fusion.FeatureOperations.JoinFeatureOperation,
        "cut": adsk.fusion.FeatureOperations.CutFeatureOperation,
        "intersect": adsk.fusion.FeatureOperations.IntersectFeatureOperation,
    }
    op_key = str(operation).strip().lower()
    if op_key not in op_map:
        raise CADRuleError(f"thicken_surface: invalid operation {operation!r}; expected one of {sorted(op_map)}.")
    ents = _as_collection(_iter_collection(bodies_or_faces) if not isinstance(bodies_or_faces, adsk.fusion.BRepBody) else [bodies_or_faces])
    thk_in = comp.features.thickenFeatures.createInput(
        ents,
        adsk.core.ValueInput.createByString(thickness_expr),
        bool(is_symmetric),
        op_map[op_key],
        bool(is_chain),
    )
    feat = comp.features.thickenFeatures.add(thk_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name)


def remove_bodies(
    comp: adsk.fusion.Component,
    bodies,
    name: Optional[str] = None,
) -> list:
    """Parametrically remove temporary construction surface/solid bodies via RemoveFeature (preserves downstream history)."""
    blist = [bodies] if isinstance(bodies, adsk.fusion.BRepBody) else list(_iter_collection(bodies))
    feats = []
    for idx, b in enumerate(blist):
        feat = comp.features.removeFeatures.add(b)
        if name:
            feat.name = name if len(blist) == 1 else f"{name}_{idx + 1}"
        feats.append(assert_healthy(feat, feat.name))
    return feats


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
    faces_before = female_body.faces
    before_tokens = {faces_before.item(i).entityToken for i in range(faces_before.count)}
    cb = combine_cut_keep_tools(comp, female_body, [male_body], name=f"CB_{name_prefix}_Cut")
    faces_after = female_body.faces
    new_faces = []
    for i in range(faces_after.count):
        f = faces_after.item(i)
        if f.entityToken not in before_tokens:
            new_faces.append(f)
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
        cb_mm = design.unitsManager.evaluateExpression(cb_dia_expr, "mm")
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


_ISO_TAP_DRILL_MM = {
    "M2x0.4": 1.6,
    "M2.5x0.45": 2.05,
    "M3x0.5": 2.5,
    "M4x0.7": 3.3,
    "M5x0.8": 4.2,
    "M6x1.0": 5.0,
    "M6x1": 5.0,
    "M8x1.25": 6.8,
}


def _parse_iso_metric_designation(designation: str) -> Tuple[str, str, str]:
    """
    Normalize e.g. `'M3×0.5'` / `'M3x0.5'` / `'M3'` -> `(size_str, designation_str, tap_drill_expr)`.
    Keyed by full `(size, pitch)` designation so fine pitches (e.g. `M6x0.5`) use `nominal - pitch`!
    """
    s = str(designation or "").strip().replace("×", "x").replace("X", "x").replace(" ", "")
    if "x" in s:
        head, pitch = s.split("x", 1)
    else:
        head = s
        defaults = {"M2": "0.4", "M2.5": "0.45", "M3": "0.5", "M4": "0.7", "M5": "0.8", "M6": "1.0", "M8": "1.25"}
        pitch = defaults.get(head.upper(), "0.5")
    head_u = head.upper()
    size_str = head_u[1:] if head_u.startswith("M") else head_u
    desig = f"M{size_str}x{pitch}"
    tap_d = _ISO_TAP_DRILL_MM.get(desig, max(1.0, float(size_str) - float(pitch)))
    return size_str, desig, f"{tap_d:.3g} mm"


def add_thread(
    comp: adsk.fusion.Component,
    cyl_faces,
    designation: str,
    *,
    thread_class: str = "6H",
    is_internal: bool = True,
    is_modeled: bool = False,
    name: Optional[str] = None,
) -> adsk.fusion.ThreadFeature:
    """
    Apply a native parametric `ThreadFeature` (ISO Metric) to one or more cylindrical faces.
    Auto-resolves Fusion's `ThreadDataQuery` (accepts `'M3x0.5'`, `'M3×0.5'`, `'M3'`), and
    raises `CADRuleError` immediately if Fusion fails to build the thread.
    """
    faces_col = _as_collection(cyl_faces)
    if faces_col.count == 0:
        raise CADRuleError(f"add_thread('{name or designation}') received 0 cylindrical faces.")
    size_str, desig, _ = _parse_iso_metric_designation(designation)
    tf = comp.features.threadFeatures
    tq = tf.threadDataQuery
    t_type = tq.defaultMetricThreadType
    # Fusion ThreadFeatures.createThreadInfo(isInternal, threadType, threadDesignation, threadClass) takes 4 args!
    t_info = tf.createThreadInfo(bool(is_internal), t_type, desig, thread_class)
    if t_info is None:
        raise CADRuleError(
            f"add_thread() could not resolve ThreadInfo for type={t_type!r}, size={size_str!r}, "
            f"designation={desig!r}, class={thread_class!r}."
        )
    t_in = tf.createInput(faces_col, t_info)
    t_in.isFullLength = True
    t_in.isModeled = bool(is_modeled)
    feat = tf.add(t_in)
    if name:
        feat.name = name
    return assert_healthy(feat, name or f"TH_{desig}")


def add_tapped_holes(
    comp: adsk.fusion.Component,
    sketch_points: Sequence[adsk.fusion.SketchPoint],
    designation: str,
    depth_expr: Optional[str] = None,
    *,
    thread_class: str = "6H",
    is_modeled: bool = False,
    participant_bodies=None,
    drill_dir_xyz=None,
    name: Optional[str] = None,
) -> Tuple[adsk.fusion.HoleFeature, adsk.fusion.ThreadFeature]:
    """
    Drill ISO tap-drill holes at `sketch_points` AND immediately apply native `ThreadFeature`
    (`add_thread`) to the newly created cylindrical hole faces so tapped holes NEVER lose
    their thread metadata! Returns `(hole_feature, thread_feature)`.
    """
    _, desig, tap_dia_expr = _parse_iso_metric_designation(designation)
    h_name = name or f"HL_{desig.replace('.', 'p')}_Tap"
    hole_feat = add_simple_holes(
        comp,
        sketch_points,
        tap_dia_expr,
        depth_expr=depth_expr,
        name=h_name,
        participant_bodies=participant_bodies,
        drill_dir_xyz=drill_dir_xyz,
    )
    cyl_type = adsk.core.SurfaceTypes.CylinderSurfaceType
    cyl_faces = []
    for fi in range(hole_feat.faces.count):
        f = hole_feat.faces.item(fi)
        if f.geometry.surfaceType == cyl_type:
            cyl_faces.append(f)
    if not cyl_faces:
        raise CADRuleError(f"add_tapped_holes('{h_name}') produced 0 cylindrical faces to thread.")
    th_feat = add_thread(
        comp,
        cyl_faces,
        desig,
        thread_class=thread_class,
        is_internal=True,
        is_modeled=is_modeled,
        name=f"TH_{h_name}",
    )
    return hole_feat, th_feat


# ---------------------------------------------------------------------------
# Assembly, Hardware Ownership, Kinematics, Sweeps, & Stress Testing
# ---------------------------------------------------------------------------

def safe_group_timeline(
    design_or_tl,
    start_idx: int,
    end_idx: int,
    name: str,
    collapse: bool = True,
    merge_existing: bool = False,
):
    """
    Create a human-legible TimelineGroup over [start_idx, end_idx]; accepts Design or Timeline.
    Prefer clear Title Case names (e.g. 'Master Datums', 'Purchased Hardware', 'Motor Mount',
    'Assembly Joints', 'Assembly Fasteners') over cryptic GRP_01B_... prefixes.
    When `merge_existing=True`, if the immediately preceding timeline node (`start_idx - 1`) is
    a `TimelineGroup` (or member of one) with the same `name`, ungroups it (preserving all features)
    and merges `[prev_start, end_idx]` into a single clean group without creating duplicates.
    """
    design = design_or_tl if hasattr(design_or_tl, "timeline") else getattr(design_or_tl, "parentDesign", None)
    tl = design_or_tl.timeline if hasattr(design_or_tl, "timeline") else design_or_tl
    end_idx = min(end_idx, tl.markerPosition - 1)
    if end_idx < start_idx:
        return None

    if merge_existing and start_idx > 0:
        prev_it = tl.item(start_idx - 1)
        prev_grp = None
        if getattr(prev_it, "isGroup", False) and getattr(prev_it, "name", None) == name:
            tg_cls = getattr(getattr(adsk, "fusion", None), "TimelineGroup", None) if adsk is not None else None
            prev_grp = (tg_cls.cast(prev_it) if (tg_cls is not None and hasattr(tg_cls, "cast")) else None) or prev_it
        else:
            pg = getattr(prev_it, "parentGroup", None)
            if pg is not None and getattr(pg, "name", None) == name:
                prev_grp = pg
        if prev_grp is not None:
            prev_start = start_idx - 1
            while prev_start > 0:
                cand = tl.item(prev_start - 1)
                if cand is prev_grp or getattr(cand, "parentGroup", None) is prev_grp:
                    prev_start -= 1
                else:
                    break
            grp_idx = getattr(prev_grp, "index", None)
            if isinstance(grp_idx, int) and grp_idx >= 0:
                prev_start = min(prev_start, grp_idx)
            tl_before = int(tl.count)
            # Fusion requires collapsing a TimelineGroup before calling deleteMe(False) to ungroup safely!
            try:
                prev_grp.isCollapsed = True
            except Exception:
                pass
            if hasattr(prev_grp, "deleteMe"):
                prev_grp.deleteMe(False)
            else:
                for i in range(prev_start, start_idx):
                    it_m = tl.item(i)
                    if getattr(it_m, "parentGroup", None) is prev_grp:
                        it_m.parentGroup = None
                if hasattr(tl, "_groups") and prev_grp in tl._groups:
                    tl._groups.remove(prev_grp)
            delta = int(tl.count) - tl_before
            start_idx = prev_start
            end_idx = min(end_idx + delta, tl.markerPosition - 1)

    nested = []
    for i in range(start_idx, end_idx + 1):
        it = tl.item(i)
        if it.isGroup:
            nested.append(it.name)
        else:
            pg = getattr(it, "parentGroup", None)
            if pg is not None:
                nested.append(f"{it.name} (in expanded group '{pg.name}')")
    if nested:
        raise SequenceViolationError(
            f"Cannot create '{name}' over [{start_idx}, {end_idx}]: overlaps existing group(s) {nested}."
        )
    if end_idx == start_idx:
        return None
    g = tl.timelineGroups.add(start_idx, end_idx)
    g.name = name
    if design is not None:
        try:
            existing = []
            attr = design.attributes.itemByName("senior_cad", "authored_timeline_groups")
            if attr and attr.value:
                existing = json.loads(attr.value)
            if name not in existing:
                existing.append(name)
                design.attributes.add("senior_cad", "authored_timeline_groups", json.dumps(existing))
        except Exception:
            pass
    if collapse:
        try:
            g.isCollapsed = True
        except Exception:
            pass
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
            j.deleteMe()
            jg1_flip = adsk.fusion.JointGeometry.createByCurve(
                moving_circle_edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint
            )
            jg2_flip = adsk.fusion.JointGeometry.createByCurve(
                target_circle_edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint
            )
            ji2 = parent_comp.joints.createInput(jg1_flip, jg2_flip)
            ji2.setAsRigidJointMotion()
            ji2.isFlipped = True
            j = parent_comp.joints.add(ji2)
            j.name = name
            s2 = _side()
            if s2 * expect_centroid_sign < 0.0:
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
    if motion in ("revolute", "cylindrical") and (min_deg is not None or max_deg is not None):
        rm = (
            adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
            if motion == "revolute"
            else adsk.fusion.CylindricalJointMotion.cast(j.jointMotion)
        )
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
    refresh_ui: bool = False,
) -> list:
    """
    Step a Revolute joint across 5+ poses (e.g. 0%, 25%, 50%, 75%, 100% of stroke),
    running `check_fn(delta_deg)` (interference + clearance) at each pose, then restore nominal.
    Returns the list of verified pose deltas (deg).
    """
    rm = adsk.fusion.RevoluteJointMotion.cast(joint.jointMotion)
    if rm is None:
        raise CADRuleError(f"Joint '{joint.name}' is not a RevoluteJointMotion.")
    nominal = rm.rotationValue
    checked = []
    try:
        for d in deltas_deg:
            rm.rotationValue = nominal + math.radians(d)
            if refresh_ui:
                adsk.doEvents()
            check_fn(d)
            checked.append(d)
    finally:
        rm.rotationValue = nominal
        if refresh_ui:
            adsk.doEvents()
    return checked


def _component_body_counts(design: adsk.fusion.Design) -> dict:
    comps = design.allComponents
    out = {}
    for i in range(comps.count):
        c = comps.item(i)
        out[c.name] = c.bRepBodies.count
    return out


def _is_local_cots_comp(comp) -> bool:
    try:
        attrs = getattr(comp, "attributes", None)
        return attrs is not None and attrs.itemByName(ATTR_GROUP, "local_cots_fallback") is not None
    except Exception:
        return False


def _body_centroid_mm(body) -> tuple:
    try:
        pp = None
        if hasattr(body, "getPhysicalProperties"):
            calc_acc = getattr(getattr(adsk, "fusion", None), "CalculationAccuracy", None) if adsk is not None else None
            low = getattr(calc_acc, "LowCalculationAccuracy", None) if calc_acc is not None else None
            if low is not None:
                pp = body.getPhysicalProperties(low)
            else:
                pp = body.getPhysicalProperties()
        if pp is None:
            pp = body.physicalProperties
        c = pp.centerOfMass
        return (float(c.x) * 10.0, float(c.y) * 10.0, float(c.z) * 10.0)
    except Exception:
        bb = body.boundingBox
        return (
            0.5 * (bb.minPoint.x + bb.maxPoint.x) * 10.0,
            0.5 * (bb.minPoint.y + bb.maxPoint.y) * 10.0,
            0.5 * (bb.minPoint.z + bb.maxPoint.z) * 10.0,
        )


def _custom_geometry_snapshot(design: adsk.fusion.Design, *, include_com: bool = False) -> Tuple[dict, tuple, list]:
    """
    Single custom-only assembly walk returning `(custom_body_counts, sig, body_refs)`:
      - `custom_body_counts`: per-custom-component body count map (skips linked/local COTS).
      - `sig`: `(total_custom_vol_mm3, union_bbox_mm, per_body_sigs)` where each per-body entry is
        `(key, vol_mm3, bbox_mm)` when `include_com=False` (lightweight fast path) or
        `(key, vol_mm3, bbox_mm, com_mm)` when `include_com=True`.
      - `body_refs`: sorted list of `(key, body)` for lazy CoM evaluation only when vol+bbox are unchanged!
    """
    root = design.rootComponent
    total_vol = 0.0
    mn = [float("inf")] * 3
    mx = [float("-inf")] * 3
    body_sigs = []
    body_refs = []
    custom_counts: Dict[str, int] = {"Root": int(root.bRepBodies.count)}

    def _acc(body, key_prefix: str):
        nonlocal total_vol
        if not body.isSolid or not body.isVisible:
            return
        v_mm3 = float(body.volume) * 1000.0
        total_vol += v_mm3
        bb = body.boundingBox
        p0, p1 = bb.minPoint, bb.maxPoint
        b_mm = (p0.x * 10.0, p0.y * 10.0, p0.z * 10.0, p1.x * 10.0, p1.y * 10.0, p1.z * 10.0)
        for k in range(3):
            if b_mm[k] < mn[k]:
                mn[k] = b_mm[k]
            if b_mm[k + 3] > mx[k]:
                mx[k] = b_mm[k + 3]
        bkey = f"{key_prefix}/{body.name}"
        body_refs.append((bkey, body))
        if include_com:
            body_sigs.append((bkey, v_mm3, b_mm, _body_centroid_mm(body)))
        else:
            body_sigs.append((bkey, v_mm3, b_mm))

    def _walk(occ):
        if occ.isReferencedComponent or not occ.isVisible or not occ.isLightBulbOn:
            return
        if _is_local_cots_comp(occ.component):
            return
        comp = occ.component
        cname = getattr(comp, "name", occ.name)
        c_bodies = getattr(comp, "bRepBodies", None)
        custom_counts[cname] = int(c_bodies.count) if c_bodies is not None else int(occ.bRepBodies.count)
        prefix = getattr(occ, "fullPathName", None) or occ.name
        for bi in range(occ.bRepBodies.count):
            _acc(occ.bRepBodies.item(bi), prefix)
        children = getattr(occ, "childOccurrences", None)
        if children is not None:
            for ci in range(children.count):
                _walk(children.item(ci))

    for bi in range(root.bRepBodies.count):
        _acc(root.bRepBodies.item(bi), "Root")
    for oi in range(root.occurrences.count):
        _walk(root.occurrences.item(oi))

    body_sigs.sort(key=lambda x: x[0])
    body_refs.sort(key=lambda x: x[0])
    if mn[0] == float("inf"):
        return custom_counts, (0.0, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0), ()), body_refs
    return custom_counts, (total_vol, tuple(mn + mx), tuple(body_sigs)), body_refs


def _custom_geometry_signature(design: adsk.fusion.Design) -> tuple:
    """
    Recursively compute `(total_custom_vol_mm3, union_bbox_mm, per_body_sigs)` across ALL
    visible custom solid bodies (including nested sub-assemblies, skipping linked COTS and
    `local_cots_fallback`). Including per-body `(vol, bbox, com)` ensures moving an internal
    through-hole, slot, or bolt circle inside an unchanged outer envelope still registers as live!
    """
    _, sig, _ = _custom_geometry_snapshot(design, include_com=True)
    return sig


def _signature_delta_exceeds(
    sig_a: tuple,
    sig_b: tuple,
    vol_tol_mm3: float = 1e-3,
    bb_tol_mm: float = 1e-3,
    com_tol_mm: float = 1e-3,
) -> bool:
    vol_diff = abs(sig_a[0] - sig_b[0])
    bb_diff = max(abs(a - b) for a, b in zip(sig_a[1], sig_b[1]))
    if (vol_diff > vol_tol_mm3) or (bb_diff > bb_tol_mm):
        return True
    # Also inspect per-body (vol, bbox[, CoM]) so internal hole/slot shifts pass cleanly!
    bodies_a = sig_a[2] if len(sig_a) > 2 else ()
    bodies_b = sig_b[2] if len(sig_b) > 2 else ()
    if len(bodies_a) != len(bodies_b):
        return True
    for ba, bb in zip(bodies_a, bodies_b):
        if abs(ba[1] - bb[1]) > vol_tol_mm3:
            return True
        if max(abs(x - y) for x, y in zip(ba[2], bb[2])) > bb_tol_mm:
            return True
        if len(ba) > 3 and len(bb) > 3:
            if max(abs(x - y) for x, y in zip(ba[3], bb[3])) > com_tol_mm:
                return True
    return False


def _com_maps_differ(com_a: Dict[str, tuple], com_b: Dict[str, tuple], com_tol_mm: float = 1e-3) -> bool:
    if set(com_a.keys()) != set(com_b.keys()):
        return True
    for k, ca in com_a.items():
        cb = com_b[k]
        if max(abs(x - y) for x, y in zip(ca, cb)) > com_tol_mm:
            return True
    return False


def stress_test_param(
    design: adsk.fusion.Design,
    name: str,
    delta_expr: str,
    checks: Optional[Callable[[], None]] = None,
    refresh_ui: bool = False,
    require_sensitivity: bool = True,
) -> None:
    """
    5-Invariant parametric stress test:
      0. Refuses to perturb `pose_*` parameters once 3D joints exist (use sweep_joint_and_check instead).
      1. Zero new unhealthy timeline items (both bumped & restored).
      2. Identical solid body count per custom component (catches silent body splits/collapses).
      3. Geometric sensitivity (when `require_sensitivity=True` for dimensional params): proves the
         knob has downstream dependents AND actually drives solid geometry (volume, bbox, or lazy CoM
         changes > 0.001 mm³/mm — kills 'parametric theater' while allowing internal hole/slot shifts).
      4. Optional `checks()` (interferences + clearances) passes at bumped value.
      5. Clean restoration to nominal expression.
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

    check_sens = bool(require_sensitivity) and not name.startswith("pose_") and ("deg" not in str(delta_expr).lower())
    deps = getattr(param, "dependentParameters", None)
    if check_sens and deps is not None and deps.count == 0:
        raise CADRuleError(
            f"DEAD_PARAMETER_FAILURE: User parameter '{name}' has 0 dependentParameters (not wired to any sketch/feature)."
        )

    nominal = param.expression
    before_counts, sig_before, _ = _custom_geometry_snapshot(design, include_com=False)
    com_after_map: Optional[Dict[str, tuple]] = None
    sig_after_vol = sig_before[0]
    try:
        param.expression = f"({nominal}) + ({delta_expr})"
        if refresh_ui:
            adsk.doEvents()
        bad = unhealthy_timeline_items(design)
        if bad:
            raise CADRuleError(f"Stress test '{name} + {delta_expr}' broke timeline: {bad}")
        after_counts, sig_after, after_refs = _custom_geometry_snapshot(design, include_com=False)
        if after_counts != before_counts:
            raise CADRuleError(
                f"Stress test '{name} + {delta_expr}' changed body counts: before={before_counts}, after={after_counts}"
            )
        sig_after_vol = sig_after[0]
        if check_sens and sig_before[0] > 0.0 and not _signature_delta_exceeds(sig_before, sig_after):
            # Lazy CoM fallback: only evaluate getPhysicalProperties(LowCalculationAccuracy) if vol & bbox are unchanged!
            com_after_map = {k: _body_centroid_mm(b) for k, b in after_refs}
        if checks:
            checks()
    finally:
        param.expression = nominal
        if refresh_ui:
            adsk.doEvents()
    remaining = unhealthy_timeline_items(design)
    if remaining:
        raise CADRuleError(f"Timeline unhealthy after restoring '{name}': {remaining}")
    if com_after_map is not None:
        _, _, nom_refs = _custom_geometry_snapshot(design, include_com=False)
        com_nom_map = {k: _body_centroid_mm(b) for k, b in nom_refs}
        if not _com_maps_differ(com_nom_map, com_after_map):
            raise CADRuleError(
                f"DEAD_PARAMETER_FAILURE: Bumping '{name}' by '{delta_expr}' produced zero custom geometry change "
                f"(vol_before={sig_before[0]:.3f} mm³, vol_after={sig_after_vol:.3f} mm³). "
                "Wire this fx parameter to the driving sketch/feature or remove dead parameters."
            )


def stress_test_params_batch(
    design: adsk.fusion.Design,
    deltas_by_name: dict,
    checks: Optional[Callable[[], None]] = None,
    refresh_ui: bool = False,
    require_sensitivity: bool = True,
) -> None:
    """
    Atomic multi-parameter worst-case stack-up stress test using native `Design.modifyParameters`
    (evaluates all bumped knobs in ONE compute cycle, checks 5 invariants including per-parameter
    dependency wiring + geometric sensitivity with lazy CoM fallback, and restores atomically).
    """
    root = design.rootComponent
    has_joints = root.joints.count > 0 or root.asBuiltJoints.count > 0
    params, bumped_vals, orig_vals = [], [], []
    has_dimensional = False
    dead_params = []
    for name, delta_expr in deltas_by_name.items():
        if name.startswith("pose_") and has_joints:
            raise SequenceViolationError(f"Refusing to batch stress-test pose param '{name}' after joints exist.")
        p = design.userParameters.itemByName(name)
        if p is None:
            raise CADRuleError(f"User parameter '{name}' not found.")
        is_dim = (not name.startswith("pose_")) and ("deg" not in str(delta_expr).lower())
        if is_dim:
            has_dimensional = True
            deps = getattr(p, "dependentParameters", None)
            if require_sensitivity and deps is not None and deps.count == 0:
                dead_params.append(name)
        params.append(p)
        orig_vals.append(adsk.core.ValueInput.createByString(p.expression))
        bumped_vals.append(adsk.core.ValueInput.createByString(f"({p.expression}) + ({delta_expr})"))

    if dead_params:
        raise CADRuleError(
            f"DEAD_PARAMETER_FAILURE: Batch contains unwired dimensional parameter(s) with 0 dependentParameters: {dead_params}. "
            "Wire every promoted fx knob to its driving sketch/feature or remove dead parameters."
        )

    before_counts, sig_before, _ = _custom_geometry_snapshot(design, include_com=False)
    check_sens = bool(require_sensitivity) and has_dimensional
    com_after_map: Optional[Dict[str, tuple]] = None
    sig_after_vol = sig_before[0]
    try:
        ok = design.modifyParameters(params, bumped_vals)
        if refresh_ui:
            adsk.doEvents()
        if not ok:
            raise CADRuleError(f"Design.modifyParameters returned False for {deltas_by_name}.")
        bad = unhealthy_timeline_items(design)
        if bad:
            raise CADRuleError(f"Batch stress test {deltas_by_name} broke timeline: {bad}")
        after_counts, sig_after, after_refs = _custom_geometry_snapshot(design, include_com=False)
        if after_counts != before_counts:
            raise CADRuleError(f"Batch stress test changed body counts: before={before_counts}, after={after_counts}")
        sig_after_vol = sig_after[0]
        if check_sens and sig_before[0] > 0.0 and not _signature_delta_exceeds(sig_before, sig_after):
            # Lazy CoM fallback: only evaluate getPhysicalProperties(LowCalculationAccuracy) if vol & bbox are unchanged!
            com_after_map = {k: _body_centroid_mm(b) for k, b in after_refs}
        if checks:
            checks()
    finally:
        restore_ok = bool(design.modifyParameters(params, orig_vals))
        if refresh_ui:
            adsk.doEvents()
    if not restore_ok:
        raise CADRuleError(f"Failed to restore original parameter values after batch {list(deltas_by_name.keys())}.")
    remaining = unhealthy_timeline_items(design)
    if remaining:
        raise CADRuleError(f"Timeline unhealthy after restoring batch {list(deltas_by_name.keys())}: {remaining}")
    if com_after_map is not None:
        _, _, nom_refs = _custom_geometry_snapshot(design, include_com=False)
        com_nom_map = {k: _body_centroid_mm(b) for k, b in nom_refs}
        if not _com_maps_differ(com_nom_map, com_after_map):
            raise CADRuleError(
                f"DEAD_PARAMETER_FAILURE: Batch bump {deltas_by_name} produced zero custom geometry change "
                f"(vol_before={sig_before[0]:.3f} mm³, vol_after={sig_after_vol:.3f} mm³)."
            )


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
    and ALWAYS clean up via `sa.deleteMe()` + instant camera restore in `finally`.
    (Requires non-readOnly script context; use during Stage 3/5 verification.)
    """
    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False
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


def set_clean_viewport_state(design: adsk.fusion.Design) -> dict:
    """
    Persistently hide noisy UI glyph folders (Joints, Origin, Construction, Sketches) on the active
    Clean document and activate the root component so locked parity triptychs and final renders
    are glyph-free and 100% opaque (no sub-component active ghosting).
    Strictly skips linked COTS sub-assembly components!
    Never call on a read-only Dirty baseline document!
    """
    try:
        design.activateRootComponent()
    except Exception:
        pass
    hidden = _suppress_ui_glyphs(design) or []
    return {
        "hidden_count": len(hidden),
        "glyph_free": True,
        "toggled": [(getattr(c, "name", "comp"), attr) for c, attr, _ in hidden[:20]],
    }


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
    hide_ui_glyphs: bool = True,
) -> list:
    """
    Save tightly framed viewport captures (defaults: square 640x640 JPEG, ~15 ms/view —
    ~40x faster and ~4x fewer vision tokens than wide 1600x1000 PNGs), ALWAYS restoring
    original camera, hidden occurrences, UI glyph folders, and section analyses in `finally`.

    Valid `views` keys: `"iso"`, `"iso_rear_bottom"`, `"front"`, `"side"`, `"top"`.
    """
    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False
    des = adsk.fusion.Design.cast(app.activeProduct)

    saved_vis = []
    saved_secs = []
    saved_glyphs = []
    try:
        if hide_occs:
            for o in hide_occs:
                saved_vis.append((o, o.isLightBulbOn))
                o.isLightBulbOn = False

        if disable_sections and des is not None:
            for sa in des.analyses.sectionAnalyses:
                saved_secs.append((sa, sa.isLightBulbOn))
                sa.isLightBulbOn = False

        if hide_ui_glyphs and des is not None:
            saved_glyphs = _suppress_ui_glyphs(des)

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
            "back": _dir(0, -1, 0),
            "side": _dir(1, 0, 0),
            "right": _dir(1, 0, 0),
            "left": _dir(-1, 0, 0),
            "top": _dir(0, 0, 1),
            "bottom": _dir(0, 0, -1),
        }
        ext = fmt.lstrip(".").lower()
        origin_pt = adsk.core.Point3D.create(0, 0, 0)
        paths = []
        for label in views:
            if label not in all_dirs:
                raise ValueError(f"Unknown view '{label}'. Valid: {sorted(all_dirs.keys())}")
            d = all_dirs[label]
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.target = origin_pt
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
        _restore_ui_glyphs(saved_glyphs)
        for o, was_on in saved_vis:
            o.isLightBulbOn = was_on
        for sa, was_on in saved_secs:
            sa.isLightBulbOn = was_on
        vp.camera = orig_cam
    return paths


def capture_contact_sheet(
    out_path,
    *pos_args,
    up_axis=(0.0, 1.0, 0.0),
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    tile_size: int = 384,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    anti_aliased: bool = True,
    disable_sections: bool = False,
    jpeg_quality: int = 82,
    keep_tiles: bool = False,
) -> str:
    """
    Capture 2 (1x2 strip) or 4 (2x2 grid) tightly framed square views and stitch them into
    ONE single compact JPEG contact sheet (~75 ms total via in-process macOS CoreGraphics,
    1 Read call instead of 4; default 384 px tiles -> exact 768x768 vision tile grid).
    Tolerates both `(out_path, ...)` and `(design, out_path, ...)` call forms.
    """
    _extra = list(pos_args)
    if not isinstance(out_path, str):
        _des = out_path
        if not _extra or not isinstance(_extra[0], str):
            raise TypeError("capture_contact_sheet(design, out_path, ...) requires a string out_path.")
        out_path = _extra.pop(0)
        try:
            _des.activateRootComponent()
        except Exception:
            pass
    else:
        try:
            _des = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
            if _des is not None:
                _des.activateRootComponent()
        except Exception:
            pass
    if _extra:
        up_axis = _extra.pop(0)
    if _extra:
        views = _extra.pop(0)
    if _extra:
        tile_size = _extra.pop(0)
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
    return _stitch_tiles(
        tile_paths,
        out_path,
        cols=2,
        tile_size=tile_size,
        jpeg_quality=jpeg_quality,
        keep_tiles=keep_tiles,
    )


def capture_composite_sheet(
    design: adsk.fusion.Design,
    out_path: str,
    up_axis=(0.0, 1.0, 0.0),
    tile_size: int = 384,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    anti_aliased: bool = True,
    jpeg_quality: int = 82,
    keep_tiles: bool = False,
    hide_ui_glyphs: bool = True,
    layout: str = "2x2",
) -> str:
    """
    Capture the Stage 5 / Review composite JPEG in ONE pass (~85 ms, default 384 px tiles):
      - `layout="2x2"` (Greenfield, 768x768):
          TL `iso`, TR `iso_rear_bottom`, BL `internal` (or `top`), BR `hatched_section` (or `front`).
      - `layout="1x2"` (Cleanup non-duplicate strip, 768x384, paired with 3x4 `parity_triptych.jpg`):
          L `internal` (with `hide_occs` hidden, else `side`), R `hatched_section` (else opposite `side`).
    Restores all visibility, UI glyph folders, sections, and camera state instantaneously in `finally`.
    """
    try:
        design.activateRootComponent()
    except Exception:
        pass
    base, ext = os.path.splitext(out_path)
    if not ext:
        out_path = base + ".jpg"
    tile_prefix = f"{base}__comp"

    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False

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

    origin_pt = adsk.core.Point3D.create(0, 0, 0)

    def _snap(d_vec, fname):
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.target = origin_pt
        cam.eye = adsk.core.Point3D.create(d_vec.x * 100.0, d_vec.y * 100.0, d_vec.z * 100.0)
        cam.upVector = h2 if abs(d_vec.dotProduct(up)) > 0.99 else up
        cam.isFitView = True
        vp.camera = cam
        opts = adsk.core.SaveImageFileOptions.create(fname)
        opts.width = tile_size
        opts.height = tile_size
        opts.isAntiAliased = anti_aliased
        if not vp.saveAsImageFileWithOptions(opts):
            raise CADRuleError(f"Failed to save composite tile '{fname}'.")
        return fname

    is_strip = str(layout).strip().lower() == "1x2"
    saved_vis = []
    saved_glyphs = _suppress_ui_glyphs(design) if hide_ui_glyphs else []
    sa = None
    tile_paths = []
    try:
        if not is_strip:
            tile_paths.append(_snap(_dir(1, 1, 1), f"{tile_prefix}_0_iso.jpg"))
            tile_paths.append(_snap(_dir(-1, -1, -1), f"{tile_prefix}_1_rear.jpg"))

        if hide_occs:
            for o in hide_occs:
                saved_vis.append((o, o.isLightBulbOn))
                o.isLightBulbOn = False
            tile_paths.append(_snap(_dir(1, 1, 1), f"{tile_prefix}_2_internal.jpg"))
            for o, was_on in saved_vis:
                o.isLightBulbOn = was_on
            saved_vis.clear()
        elif is_strip:
            tile_paths.append(_snap(_dir(1, 0, 0), f"{tile_prefix}_2_side.jpg"))
        else:
            tile_paths.append(_snap(_dir(0, 0, 1), f"{tile_prefix}_2_top.jpg"))

        if section_plane is not None:
            sa_in = design.analyses.sectionAnalyses.createInput(section_plane, section_offset_mm * MM)
            sa_in.isHatchShown = True
            if section_flip:
                sa_in.flip()
            sa = design.analyses.sectionAnalyses.add(sa_in)
            tile_paths.append(_snap(_dir(1, 1, 1), f"{tile_prefix}_3_section.jpg"))
        elif is_strip:
            tile_paths.append(_snap(_dir(-1, 0, 0) if not hide_occs else _dir(1, 0, 0), f"{tile_prefix}_3_side_alt.jpg"))
        else:
            tile_paths.append(_snap(_dir(0, 1, 0), f"{tile_prefix}_3_front.jpg"))
    finally:
        _restore_ui_glyphs(saved_glyphs)
        if sa is not None:
            try:
                sa.deleteMe()
            except Exception:
                pass
        for o, was_on in saved_vis:
            o.isLightBulbOn = was_on
        vp.camera = orig_cam

    return _stitch_tiles(
        tile_paths,
        out_path,
        cols=2,
        tile_size=tile_size,
        jpeg_quality=jpeg_quality,
        keep_tiles=keep_tiles,
    )


def auto_section_plane(design: adsk.fusion.Design, up_axis: Optional[Sequence[float]] = None):
    """
    Pick a sensible principal construction plane for hatched section views when the caller
    did not supply an explicit `section_plane`: chooses the plane containing `up_axis`
    (YZ for Y-up or XZ for Z-up, falling back to XY).
    """
    root = design.rootComponent
    if up_axis is not None and abs(float(up_axis[2])) > 0.7:
        return root.xZConstructionPlane
    return root.yZConstructionPlane


def run_kinematic_sweep(
    design: adsk.fusion.Design,
    joint=None,
    deltas_deg: Optional[Sequence[float]] = None,
    *,
    check_fn: Optional[Callable[[float], None]] = None,
    refresh_ui: bool = False,
) -> dict:
    """
    Fast, Non-Aborting Moving-Only 5-Pose Kinematic Sweep:
      1. Auto-discovers the first Revolute joint (with limits if present) when `joint is None`.
         - If assembly has NO non-rigid joints -> returns `{"status": "SKIPPED", "reason": "no_moving_joints"}`.
         - If assembly HAS moving joints with neither limits nor `deltas_deg` -> returns `{"status": "FAIL", "reason": "MISSING_KINEMATIC_SWEEP_RANGE"}`.
      2. Partitions occurrences via `cad_compiler.partition_moving_occurrences()` so static<->static
         pairs are SKIPPED at every sweep pose (3-5x faster, zero redundant checks!).
      3. Evaluates ALL poses without aborting on pose #1, collecting per-pose timeline health,
         collisions, and declared clearance margins, then ALWAYS restores the nominal pose in `finally:`.
    """
    import audit_design as _audit_mod
    import cad_compiler as _cc

    root = design.rootComponent
    brief = load_brief(design)

    # Auto-discover non-rigid driver joint if omitted
    non_rigid_joints = []
    rigid_edges = []
    non_rigid_edges = []
    occ_names = [root.occurrences.item(i).name for i in range(root.occurrences.count)]
    grounded_names = [root.occurrences.item(i).name for i in range(root.occurrences.count) if root.occurrences.item(i).isGrounded]

    def _top_name(occ):
        if occ is None:
            return None
        cur = occ
        while getattr(cur, "assemblyContext", None) is not None:
            cur = cur.assemblyContext
        return cur.name

    for coll in (root.joints, root.asBuiltJoints):
        for ji in range(coll.count):
            j = coll.item(ji)
            if getattr(j, "isSuppressed", False):
                continue
            jm = getattr(j, "jointMotion", None)
            mtype = jm.objectType.split("::")[-1] if jm else "Unknown"
            o1 = _top_name(getattr(j, "occurrenceOne", None))
            o2 = _top_name(getattr(j, "occurrenceTwo", None))
            if "Rigid" in mtype:
                if o1 and o2:
                    rigid_edges.append((o1, o2))
                elif o1 and not o2 and o1 not in grounded_names:
                    grounded_names.append(o1)
                elif o2 and not o1 and o2 not in grounded_names:
                    grounded_names.append(o2)
            else:
                non_rigid_joints.append(j)
                if o1 and o2:
                    non_rigid_edges.append((o1, o2))
    for rgi in range(root.rigidGroups.count):
        rg = root.rigidGroups.item(rgi)
        if getattr(rg, "isSuppressed", False):
            continue
        members = [_top_name(rg.occurrences.item(k)) for k in range(rg.occurrences.count)]
        for k in range(len(members) - 1):
            if members[k] and members[k + 1]:
                rigid_edges.append((members[k], members[k + 1]))

    if joint is None:
        if not non_rigid_joints:
            return {"status": "SKIPPED", "reason": "no_moving_joints", "poses": []}
        # Prefer a Revolute joint with both limits enabled, else any Revolute joint
        for j in non_rigid_joints:
            rm_cand = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
            if rm_cand is not None and rm_cand.rotationLimits.isMinimumValueEnabled and rm_cand.rotationLimits.isMaximumValueEnabled:
                joint = j
                break
        if joint is None:
            for j in non_rigid_joints:
                if adsk.fusion.RevoluteJointMotion.cast(j.jointMotion) is not None:
                    joint = j
                    break
        if joint is None:
            joint = non_rigid_joints[0]

    rm = adsk.fusion.RevoluteJointMotion.cast(joint.jointMotion)
    if rm is None:
        return {
            "status": "FAIL",
            "joint": getattr(joint, "name", "joint"),
            "reason": "UNSUPPORTED_MOVING_JOINT_DRIVER: moving non-revolute joint requires explicit kinematic verification.",
            "poses": [],
        }

    if deltas_deg is None:
        if rm.rotationLimits.isMinimumValueEnabled and rm.rotationLimits.isMaximumValueEnabled:
            nom_deg = math.degrees(rm.rotationValue)
            lo_deg = math.degrees(rm.rotationLimits.minimumValue) - nom_deg
            hi_deg = math.degrees(rm.rotationLimits.maximumValue) - nom_deg
            deltas_deg = [round(lo_deg + (hi_deg - lo_deg) * (k / 4.0), 3) for k in range(5)]
        elif not rm.rotationLimits.isMinimumValueEnabled and not rm.rotationLimits.isMaximumValueEnabled:
            # Continuous 360-degree revolute joint (fan impeller, motor rotor, wheel, gear): 5-pose full sweep
            deltas_deg = [0.0, 72.0, 144.0, 216.0, 288.0]
        else:
            return {
                "status": "FAIL",
                "joint": getattr(joint, "name", "joint"),
                "reason": "MISSING_KINEMATIC_SWEEP_RANGE: driver joint has partial rotationLimits and no deltas_deg provided.",
                "poses": [],
            }

    _, moving_tops = _cc.partition_moving_occurrences(occ_names, grounded_names, rigid_edges, non_rigid_edges)
    focus_tops = moving_tops if moving_tops else None
    moving_base_names = {str(n).split(":")[0] for n in moving_tops}

    # Pre-collect body_records ONCE before pose loop; refresh ONLY moving bboxes per pose!
    body_records = None
    if hasattr(root, "bRepBodies"):
        try:
            sliver_dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            body_records = _audit_mod._collect_all_solids(root, sliver_dummy)
            for rec in body_records:
                top = str(rec.get("top") or "")
                comp = str(rec.get("comp") or top.split(":")[0])
                rec["_is_moving"] = (
                    (not focus_tops)
                    or (top in focus_tops)
                    or (top.split(":")[0] in moving_base_names)
                    or (comp in moving_base_names)
                )
        except Exception:
            body_records = None

    # Pre-resolve clearance specs & partition static<->static pairs so static clearances run ONCE (pose 0)!
    clr_specs = list(brief.get("clearances", [])) if (brief and brief.get("clearances")) else []
    eval_clr_sig_params = set()
    try:
        eval_clr_sig_params = set(inspect.signature(_audit_mod._evaluate_brief_clearances).parameters.keys())
    except (ValueError, TypeError):
        eval_clr_sig_params = set()
    supports_resolved_pairs = "resolved_pairs" in eval_clr_sig_params

    def _is_clr_entity_moving(ent_name: str, ent_obj=None) -> bool:
        if not moving_tops:
            return True
        s = str(ent_name or "").strip()
        head = s.split("/")[0]
        if (
            s in moving_tops
            or s.split(":")[0] in moving_base_names
            or head in moving_tops
            or head.split(":")[0] in moving_base_names
        ):
            return True
        if ent_obj is not None:
            top_n = _top_name(getattr(ent_obj, "assemblyContext", None) or (ent_obj if hasattr(ent_obj, "isGrounded") else None))
            if top_n and (top_n in moving_tops or top_n.split(":")[0] in moving_base_names):
                return True
        return False

    static_clr_specs: List[dict] = []
    moving_clr_specs: List[dict] = []
    static_resolved: List[tuple] = []
    moving_resolved: List[tuple] = []
    resolve_ent_fn = getattr(_audit_mod, "_resolve_entity_by_name", None)
    for spec in clr_specs:
        if not isinstance(spec, dict):
            continue
        ea = eb = None
        if callable(resolve_ent_fn) and adsk is not None:
            try:
                ea = resolve_ent_fn(root, spec.get("a", ""))
                eb = resolve_ent_fn(root, spec.get("b", ""))
            except Exception:
                ea = eb = None
        is_mov = _is_clr_entity_moving(spec.get("a", ""), ea) or _is_clr_entity_moving(spec.get("b", ""), eb)
        if is_mov:
            moving_clr_specs.append(spec)
            moving_resolved.append((spec, ea, eb))
        else:
            static_clr_specs.append(spec)
            static_resolved.append((spec, ea, eb))

    cached_static_checks: List[dict] = []
    cached_static_viols: List[dict] = []
    static_evaluated = False

    def _eval_clrs(specs_list, resolved_list):
        if not specs_list:
            return [], []
        sub_brief = {"clearances": specs_list}
        if supports_resolved_pairs:
            return _audit_mod._evaluate_brief_clearances(root, sub_brief, resolved_pairs=resolved_list)
        return _audit_mod._evaluate_brief_clearances(root, sub_brief)

    nominal = rm.rotationValue
    pose_rows = []
    worst_clearance_mm = None
    any_fail = False
    try:
        for d_deg in deltas_deg:
            rm.rotationValue = nominal + math.radians(float(d_deg))
            if refresh_ui:
                adsk.doEvents()
            bad_tl = unhealthy_timeline_items(design)

            if clr_specs:
                if not static_evaluated:
                    cached_static_checks, cached_static_viols = _eval_clrs(static_clr_specs, static_resolved)
                    static_evaluated = True
                mov_checks, mov_viols = _eval_clrs(moving_clr_specs, moving_resolved)
                clr_checks = list(cached_static_checks) + list(mov_checks)
                clr_viols = list(cached_static_viols) + list(mov_viols)
            else:
                clr_checks, clr_viols = [], []

            if body_records is not None:
                for rec in body_records:
                    if rec.get("_is_moving"):
                        rec["bbox"] = _audit_mod._bbox_tuple(rec["body"].boundingBox)
                inter = _audit_mod.check_interferences(design, focus_tops=focus_tops, body_records=body_records)
            else:
                inter = _audit_mod.check_interferences(design, focus_tops=focus_tops)
            cols = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
            custom_err = None
            if check_fn is not None:
                try:
                    check_fn(float(d_deg))
                except Exception as exc:
                    custom_err = str(exc)

            pose_min_clr = None
            for cc in clr_checks:
                mv = cc.get("measured_mm")
                if isinstance(mv, (int, float)):
                    if pose_min_clr is None or mv < pose_min_clr:
                        pose_min_clr = float(mv)
                    if worst_clearance_mm is None or mv < worst_clearance_mm:
                        worst_clearance_mm = float(mv)

            pose_ok = (not bad_tl) and (not clr_viols) and (not cols) and (custom_err is None)
            if not pose_ok:
                any_fail = True
            pose_rows.append({
                "delta_deg": round(float(d_deg), 3),
                "ok": pose_ok,
                "unhealthy_count": len(bad_tl),
                "collision_count": len(cols),
                "collisions_sample": cols[:3],
                "clearance_violations": clr_viols[:3],
                "min_clearance_mm": round(pose_min_clr, 3) if pose_min_clr is not None else None,
                "custom_error": custom_err,
            })
    finally:
        rm.rotationValue = nominal
        if refresh_ui:
            adsk.doEvents()

    return {
        "status": "PASS" if not any_fail else "FAIL",
        "joint": getattr(joint, "name", "joint"),
        "moving_occurrences": sorted(moving_tops),
        "poses_deg": [r["delta_deg"] for r in pose_rows],
        "worst_clearance_mm": round(worst_clearance_mm, 3) if worst_clearance_mm is not None else None,
        "poses": pose_rows,
    }


def verify_and_capture(
    design: adsk.fusion.Design,
    out_path: str,
    up_axis=None,
    stress_deltas: Optional[dict] = None,
    sweep_spec: Optional[dict] = None,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    tile_size: int = 384,
    detailed: bool = False,
) -> dict:
    """
    One-call Stage 5 verification bundle: runs optional batch parameter stress test +
    moving-only 5-pose kinematic sweep + in-process `audit_design.audit()` + stitches one
    2x2 composite JPEG (`iso`, `iso_rear_bottom`, `internal/top`, `hatched_section`).
    """
    import audit_design as _audit_mod

    brief = load_brief(design)
    if up_axis is None:
        up_axis = tuple(brief["up_axis"]) if (brief and brief.get("up_axis")) else (0.0, 1.0, 0.0)

    stress_result = {"status": "SKIPPED"}
    if stress_deltas:
        stress_test_params_batch(design, stress_deltas)
        stress_result = {"status": "PASS", "tested_deltas": dict(stress_deltas)}

    sweep_result = {"status": "SKIPPED"}
    if sweep_spec:
        sweep_result = run_kinematic_sweep(
            design,
            joint=sweep_spec.get("joint"),
            deltas_deg=sweep_spec.get("deltas_deg"),
            check_fn=sweep_spec.get("check_fn"),
        )
        if sweep_result.get("status") == "FAIL":
            raise CADRuleError(f"Kinematic sweep failed: {sweep_result}")

    audit_report = _audit_mod.audit(design, detailed=detailed)
    sheet_path = capture_composite_sheet(
        design,
        out_path,
        up_axis=up_axis,
        tile_size=tile_size,
        hide_occs=hide_occs,
        section_plane=section_plane,
        section_offset_mm=section_offset_mm,
        section_flip=section_flip,
    )
    return {
        "verdict": audit_report.get("verdict", "FAIL"),
        "sheet_path": sheet_path,
        "tiles": [
            "iso",
            "iso_rear_bottom",
            "internal_hidden" if hide_occs else "top",
            "hatched_section" if section_plane is not None else "front",
        ],
        "stress_test": stress_result,
        "kinematic_sweep": sweep_result,
        "audit": audit_report,
    }


def verify_part_gate(
    design: adsk.fusion.Design,
    part_names,
    packet_or_path=None,
    *,
    baseline_keys=None,
    smt_indices=None,
    waived_regions: Optional[Sequence[dict]] = None,
    t_global: Optional[Sequence[float]] = None,
    hausdorff_tol_mm: float = 0.05,
    allow_same_document: bool = False,
    require_fully_constrained_sketches: bool = True,
    check_material: bool = True,
    check_threads: bool = True,
    check_neighbors: bool = True,
    check_dfm: bool = True,
    check_coaxial: bool = True,
    approved_material_changes: Optional[Sequence[str]] = None,
) -> dict:
    """
    Universal Shift-Left `< 500 ms` Per-Part Quality Gate:
      - Cleanup mode (`packet_or_path` provided): delegates to upgraded `cad_parity.verify_part_parity()`
        (exact XOR + blueprint-attributed defects + lazy Hausdorff + material + threads + scoped
        `< 30 ms` neighbor interference + FDM air-bridged cavity/overhang DFM + local coaxial check).
      - Greenfield mode (`packet_or_path is None`): runs local sketch/feature health, material vs brief,
        `< 30 ms` scoped neighbor interference, FDM/CNC DFM scan, and local coaxial hole alignment!
    """
    if packet_or_path is not None:
        import cad_parity as _cp
        return _cp.verify_part_parity(
            design,
            part_names,
            packet_or_path,
            baseline_keys=baseline_keys,
            smt_indices=smt_indices,
            waived_regions=waived_regions,
            t_global=t_global,
            hausdorff_tol_mm=hausdorff_tol_mm,
            allow_same_document=allow_same_document,
            require_fully_constrained_sketches=require_fully_constrained_sketches,
            check_material=check_material,
            check_threads=check_threads,
            check_neighbors=check_neighbors,
            check_dfm=check_dfm,
            check_coaxial=check_coaxial,
            approved_material_changes=approved_material_changes,
        )

    import time as _time
    import audit_design as _ad

    t0 = _time.perf_counter()
    names = [part_names] if isinstance(part_names, str) else list(part_names)
    target_set = set(names)
    root = design.rootComponent
    brief = load_brief(design) or {}
    reasons = []
    unconstrained = []
    unhealthy = []
    material_mismatches = []
    focus_bboxes_cm: List[Tuple[float, float, float, float, float, float]] = []

    for pname in names:
        occ = find_occ(root, pname)
        if occ is None:
            reasons.append(f"Part occurrence '{pname}' not found.")
            continue
        comp = occ.component
        target_set.add(comp.name)
        target_set.add(occ.name)
        try:
            bb = getattr(occ, "boundingBox", None)
            if bb is not None and hasattr(bb, "minPoint") and hasattr(bb, "maxPoint"):
                focus_bboxes_cm.append((
                    float(bb.minPoint.x), float(bb.minPoint.y), float(bb.minPoint.z),
                    float(bb.maxPoint.x), float(bb.maxPoint.y), float(bb.maxPoint.z),
                ))
        except Exception:
            pass
        if require_fully_constrained_sketches:
            for si in range(comp.sketches.count):
                sk = comp.sketches.item(si)
                if not sk.isFullyConstrained:
                    exempt = (sk.sketchCurves.sketchFittedSplines.count > 0 or sk.sketchTexts.count > 0)
                    if not exempt:
                        unconstrained.append(f"{comp.name}::{sk.name}")
        healthy_states = {
            adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState,
            getattr(adsk.fusion.FeatureHealthStates, "SuppressedFeatureHealthState", 3),
        }
        for fi in range(comp.features.count):
            ft = comp.features.item(fi)
            if ft.healthState not in healthy_states:
                unhealthy.append({"name": f"{comp.name}::{ft.name}", "msg": ft.errorOrWarningMessage})
        if check_material and brief.get("parts"):
            pspec = brief["parts"].get(comp.name) or brief["parts"].get(pname)
            if pspec and pspec.get("material"):
                exp_m = str(pspec["material"]).strip()
                act_m = (comp.material.name if comp.material else "None").strip()
                if act_m.lower() != exp_m.lower() and exp_m.lower() not in act_m.lower():
                    material_mismatches.append({"component": comp.name, "expected": exp_m, "actual": act_m})

    if unconstrained:
        reasons.append(f"{len(unconstrained)} unconstrained sketch(es): {unconstrained[:5]}")
    if unhealthy:
        reasons.append(f"{len(unhealthy)} unhealthy feature(s)")
    if material_mismatches:
        reasons.append(f"Material mismatch: {material_mismatches}")

    neighbor_interferences = []
    if check_neighbors:
        inter = _ad.check_interferences(design, focus_tops=target_set)
        neighbor_interferences = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
        if neighbor_interferences:
            reasons.append(f"{len(neighbor_interferences)} local neighbor interference(s)")

    dfm_findings = []
    if check_dfm and brief:
        dfm_findings = _ad._static_dfm_scan(root, brief, focus_part_names=target_set)
        hard_dfm = [f for f in dfm_findings if f.get("severity") == "FAIL"]
        if hard_dfm:
            reasons.append(f"{len(hard_dfm)} hard FDM/DFM failure(s): {[f.get('kind') for f in hard_dfm[:3]]}")

    coaxial_misalignments = []
    if check_coaxial:
        try:
            c_cyls, hw_cyls = _call_with_supported_kwargs(
                _ad._collect_live_cylinders_for_coaxial,
                root,
                focus_bboxes_cm=focus_bboxes_cm or None,
                focus_parts=target_set,
            )
            coax = _call_with_supported_kwargs(
                _ad.build_coaxial_alignment_matrix,
                c_cyls,
                cots_cylinders=hw_cyls,
                focus_parts=target_set,
            )
            coaxial_misalignments = [
                p for p in coax.get("misaligned_pairs", [])
                if p.get("part_a") in target_set or p.get("part_b") in target_set
            ]
            if coaxial_misalignments:
                reasons.append(f"{len(coaxial_misalignments)} local coaxial hole misalignment(s)")
        except Exception:
            pass

    return {
        "verdict": "PASS" if not reasons else "FAIL",
        "mode": "greenfield",
        "elapsed_s": round(_time.perf_counter() - t0, 3),
        "part_names": names,
        "unconstrained_sketches": unconstrained,
        "unhealthy_features": unhealthy,
        "material_mismatches": material_mismatches,
        "neighbor_interferences": neighbor_interferences[:10],
        "dfm_findings": dfm_findings[:10],
        "coaxial_misalignments": coaxial_misalignments[:10],
        "reasons": reasons,
    }


def _precollect_signoff_solids(design: adsk.fusion.Design, *, include_parity: bool = False) -> Optional[dict]:
    """
    Single-pass assembly traversal shared by `audit_design.audit()` and
    `cad_parity.verify_cad_parity()` inside `full_signoff_bundle()`.

    Returns `{body_records, hidden_custom_bodies, sliver_or_surface_bodies, live_parity_tuple}`,
    or `None` if `design.rootComponent` lacks live occurrence/body collections (e.g., minimal mocks).
    """
    root = getattr(design, "rootComponent", None)
    if root is None or not hasattr(root, "occurrences") or not hasattr(root, "bRepBodies"):
        return None

    import audit_design as _ad

    _cp = None
    if include_parity:
        import cad_parity as _cp_mod
        _cp = _cp_mod

    body_records: List[dict] = []
    hidden_custom_bodies: List[str] = []
    sliver_or_surface_bodies: List[dict] = []

    custom_visible = []
    custom_hidden_ref = []
    custom_hidden_orphan = []
    cots_manifest = []

    doc_refs: Dict[str, dict] = {}
    if include_parity:
        try:
            refs = design.parentDocument.documentReferences
            for i in range(refs.count):
                dr = refs.item(i)
                df = getattr(dr, "referencedDocument", None)
                dfile = getattr(dr, "dataFile", None)
                if dfile is not None:
                    doc_refs[dfile.name] = {
                        "data_file_id": dfile.id,
                        "version": getattr(dfile, "versionNumber", None),
                        "name": dfile.name,
                    }
                if df is not None and getattr(df, "dataFile", None) is not None:
                    doc_refs[df.name] = {
                        "data_file_id": df.dataFile.id,
                        "version": getattr(df.dataFile, "versionNumber", None),
                        "name": df.dataFile.name,
                    }
        except Exception:
            pass

    def _add_audit_body(b, top_name: str, comp_path: str, is_custom_comp: bool) -> None:
        if not b.isSolid:
            if is_custom_comp and not _ad.REF_PREFIX_RE.match(b.name):
                sliver_or_surface_bodies.append({
                    "body": f"{comp_path}/{b.name}",
                    "kind": "open_surface",
                })
            return
        if not b.isVisible:
            if is_custom_comp and not _ad.REF_PREFIX_RE.match(b.name):
                hidden_custom_bodies.append(f"{comp_path}/{b.name}")
            return
        vol_mm3 = None
        if is_custom_comp:
            vol_mm3 = round(b.volume * 1000.0, 3)
            if 0.0 < vol_mm3 < 10.0 and not _ad.REF_PREFIX_RE.match(b.name):
                sliver_or_surface_bodies.append({
                    "body": f"{comp_path}/{b.name}",
                    "kind": "micro_sliver",
                    "volume_mm3": vol_mm3,
                })
        is_hw = _ad._is_hardware_leaf(comp_path, b.name, top_name)
        comp_leaf = str(comp_path).rsplit("/", 1)[-1].split(":")[0]
        body_records.append({
            "body": b,
            "top": top_name,
            "comp": comp_leaf,
            "path": f"{comp_path}/{b.name}",
            "bbox": _ad._bbox_tuple(b.boundingBox),
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
            "is_custom": is_custom_comp,
        })

    # Root bodies (single pass for both audit and parity)
    root_bodies = root.bRepBodies
    for bi in range(root_bodies.count):
        b = root_bodies.item(bi)
        _add_audit_body(b, "Root", root.name, True)
        if include_parity and _cp is not None and b.isSolid:
            is_ref = bool(_cp.REF_PREFIX_RE.match(b.name or ""))
            rec = _cp._extract_live_body_record(b, root.name, "Root", b.isVisible, is_ref)
            if b.isVisible:
                custom_visible.append((b, rec))
            elif is_ref:
                custom_hidden_ref.append((b, rec))
            else:
                custom_hidden_orphan.append({
                    "key": rec["key"],
                    "volume_mm3": rec["volume_mm3"],
                    "bbox_mm": rec["bbox_mm"],
                    "reason": "hidden_non_ref_root_body",
                })

    def _walk_hidden_cots_children(parent_occ, hidden_out: List[str], rel_prefix: str = "") -> None:
        try:
            ch = parent_occ.childOccurrences
            for ci in range(ch.count):
                c_occ = ch.item(ci)
                rel = f"{rel_prefix}/{c_occ.name}" if rel_prefix else c_occ.name
                if not c_occ.isLightBulbOn:
                    hidden_out.append(rel)
                else:
                    _walk_hidden_cots_children(c_occ, hidden_out, rel)
        except Exception:
            pass

    def _walk(occ, top_name: str, parent_is_cots: bool = False, parent_visible: bool = True) -> None:
        occ_vis = parent_visible and bool(occ.isLightBulbOn and occ.isVisible)
        comp = occ.component
        is_local_cots = _ad._has_comp_tag(comp, "local_cots_fallback")
        is_cots_here = bool(occ.isReferencedComponent) or is_local_cots
        is_cots = parent_is_cots or is_cots_here

        # Parity COTS manifest entry (topmost COTS occurrence only, matching _collect_live_custom_and_cots)
        if include_parity and is_cots_here and not parent_is_cots:
            mat = occ.transform2.asArray()
            df_info = doc_refs.get(comp.name) or doc_refs.get(occ.name.split(":")[0])
            try:
                if df_info is None and occ.isReferencedComponent:
                    dfile = getattr(comp.parentDesign.parentDocument, "dataFile", None)
                    if dfile is not None:
                        df_info = {
                            "data_file_id": dfile.id,
                            "version": getattr(dfile, "versionNumber", None),
                            "name": dfile.name,
                        }
            except Exception:
                pass
            bb_mm = None
            try:
                bb = occ.boundingBox
                bb_mm = [
                    round(bb.minPoint.x * 10.0, 3), round(bb.minPoint.y * 10.0, 3), round(bb.minPoint.z * 10.0, 3),
                    round(bb.maxPoint.x * 10.0, 3), round(bb.maxPoint.y * 10.0, 3), round(bb.maxPoint.z * 10.0, 3),
                ]
            except Exception:
                pass
            hidden_child_paths: List[str] = []
            _walk_hidden_cots_children(occ, hidden_child_paths)
            cots_manifest.append({
                "occurrence": occ.name,
                "full_path": getattr(occ, "fullPathName", occ.name),
                "component": comp.name,
                "is_linked": bool(occ.isReferencedComponent),
                "is_local_fallback": bool(is_local_cots),
                "is_visible": bool(occ.isVisible and occ.isLightBulbOn),
                "hidden_child_paths": sorted(hidden_child_paths),
                "data_file": df_info,
                "transform2_cm": [float(v) for v in mat],
                "bbox_mm": bb_mm,
            })

        cname = getattr(occ, "fullPathName", None) or comp.name
        bodies = occ.bRepBodies
        is_custom = not is_cots
        for bi in range(bodies.count):
            b = bodies.item(bi)
            if occ_vis:
                _add_audit_body(b, top_name, cname, is_custom)
            if include_parity and _cp is not None and is_custom and b.isSolid:
                is_ref = bool(_cp.REF_PREFIX_RE.match(b.name or "")) or bool(_cp.REF_PREFIX_RE.match(comp.name or ""))
                vis = occ_vis and bool(b.isVisible)
                rec = _cp._extract_live_body_record(b, comp.name, getattr(occ, "fullPathName", cname), vis, is_ref)
                if vis:
                    custom_visible.append((b, rec))
                elif is_ref:
                    custom_hidden_ref.append((b, rec))
                else:
                    custom_hidden_orphan.append({
                        "key": rec["key"],
                        "volume_mm3": rec["volume_mm3"],
                        "bbox_mm": rec["bbox_mm"],
                        "reason": "hidden_occurrence" if not occ_vis else "hidden_non_ref_body",
                    })

        # Recurse: COTS only needs visible children for audit interference; custom walks hidden too for parity
        if (is_cots and occ_vis) or (not is_cots and (occ_vis or include_parity)):
            children = occ.childOccurrences
            for ci in range(children.count):
                _walk(children.item(ci), top_name, is_cots, occ_vis)

    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        _walk(occ, occ.name, False, True)

    return {
        "body_records": body_records,
        "hidden_custom_bodies": hidden_custom_bodies,
        "sliver_or_surface_bodies": sliver_or_surface_bodies,
        "live_parity_tuple": (custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest) if include_parity else None,
    }


def full_signoff_bundle(
    design: adsk.fusion.Design,
    *,
    sheet_path: str = "/tmp/clean_sheet.jpg",
    json_path: str = "/tmp/signoff_bundle.json",
    parity_packet_path: Optional[str] = None,
    triptych_path: Optional[str] = None,
    up_axis=None,
    stress_deltas: Optional[dict] = None,
    sweep_spec: Optional[dict] = None,
    auto_sweep: bool = True,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    waived_regions: Optional[Sequence[dict]] = None,
    approved_dropped_orphans: Optional[Sequence[str]] = None,
    approved_material_changes: Optional[Sequence[str]] = None,
    allow_same_document: bool = False,
    tile_size: int = 384,
) -> dict:
    """
    1-Call Unified Stage-5 Sign-Off Bundle (replaces 3-5 sequential audit/parity/sweep/capture RPCs!):
      1. `set_clean_viewport_state(design)` (glyph-free renders — passed down so glyphs are hidden ONCE)
      2. `stress_test_params_batch(design, stress_deltas, require_sensitivity=True)` (mutates & restores)
      3. Moving-only 5-pose `run_kinematic_sweep()` (auto-discovers driver joint when `auto_sweep=True`)
      4. Single-pass `audit_design.audit()` + optional 7-layer `cad_parity.verify_cad_parity()`
         sharing ONE identical `clean_fingerprint`!
      5. Captures 2x2 composite sheet (Greenfield, 768x768) or non-duplicate 1x2 strip
         (`internal` + `hatched_section`, 768x384, when Cleanup `parity_packet_path` is provided)
         + optional 3x4 locked parity triptych (and unlinks temp `clean_locked_*.png` tiles).
      6. Writes full drill-down evidence JSON to `json_path` (compact separators) and returns a
         slim inline summary (trimming PASS-only verbose sub-payloads).
    """
    import time as _time
    import audit_design as _audit_mod

    t0 = _time.perf_counter()
    brief = load_brief(design)
    if up_axis is None:
        up_axis = tuple(brief["up_axis"]) if (brief and brief.get("up_axis")) else (0.0, 1.0, 0.0)

    # 1. Clean viewport glyphs ONCE (subsequent renders pass hide_ui_glyphs=False)
    viewport_state = set_clean_viewport_state(design)

    # 2. Parametric stress test (mutates & restores)
    stress_result = {"status": "SKIPPED"}
    if stress_deltas:
        try:
            stress_test_params_batch(design, stress_deltas, require_sensitivity=True)
            stress_result = {"status": "PASS", "tested_deltas": dict(stress_deltas)}
        except Exception as exc:
            stress_result = {"status": "FAIL", "tested_deltas": dict(stress_deltas), "error": str(exc)}

    # 3. Moving-only 5-pose kinematic sweep (mutates & restores)
    if sweep_spec:
        sweep_result = run_kinematic_sweep(
            design,
            joint=sweep_spec.get("joint"),
            deltas_deg=sweep_spec.get("deltas_deg"),
            check_fn=sweep_spec.get("check_fn"),
        )
    elif auto_sweep:
        sweep_result = run_kinematic_sweep(design)
    else:
        sweep_result = {"status": "SKIPPED", "poses": []}

    # 4. Single-pass solid precollection -> audit (exhaustive on disk, concise inline) + optional 7-layer parity
    precollected = _precollect_signoff_solids(design, include_parity=bool(parity_packet_path))
    audit_full = _audit_mod.audit(design, detailed=True, precollected=precollected)
    if (
        isinstance(audit_full, dict)
        and audit_full.get("response_format") != "concise"
        and "top_level_occurrences" in audit_full
    ):
        audit_report = _audit_mod.build_concise_report(audit_full)
        if "cleanup_triage" in audit_full:
            audit_report["cleanup_triage"] = audit_full["cleanup_triage"]
    else:
        audit_report = audit_full

    parity_report = None
    if parity_packet_path:
        import cad_parity as _cp
        if triptych_path is None:
            triptych_path = os.path.join(os.path.dirname(os.path.abspath(parity_packet_path)), "parity_triptych.jpg")
        parity_report = _call_with_supported_kwargs(
            _cp.verify_cad_parity,
            design,
            parity_packet_path,
            waived_regions=waived_regions,
            approved_dropped_orphans=approved_dropped_orphans,
            approved_material_changes=approved_material_changes,
            allow_same_document=allow_same_document,
            build_triptych_path=triptych_path,
            tile_size=tile_size,
            precollected=precollected,
            hide_ui_glyphs=False,
        )

    # 5. Composite sheet: 1x2 non-duplicate strip for Cleanup (triptych Row 2 has iso/front/top/rear),
    #    full 2x2 grid for Greenfield; glyphs already hidden at Step 1 -> hide_ui_glyphs=False!
    if section_plane is False:
        eff_section = None
    elif section_plane is not None:
        eff_section = section_plane
    else:
        eff_section = auto_section_plane(design, up_axis=up_axis)
    sheet_layout = "1x2" if parity_packet_path else "2x2"
    sheet_out = _call_with_supported_kwargs(
        capture_composite_sheet,
        design,
        sheet_path,
        up_axis=up_axis,
        tile_size=tile_size,
        hide_occs=hide_occs,
        section_plane=eff_section,
        section_offset_mm=section_offset_mm,
        section_flip=section_flip,
        hide_ui_glyphs=False,
        layout=sheet_layout,
    )

    # Aggregate final verdict
    fail_reasons = list(audit_report.get("fail_reasons", []))
    if stress_result.get("status") == "FAIL":
        fail_reasons.append(f"stress_test FAIL: {stress_result.get('error')}")
    if sweep_result.get("status") == "FAIL":
        fail_reasons.append(f"kinematic_sweep FAIL: {sweep_result.get('reason') or 'pose collision/violation'}")
    parity_failed_layers: List[str] = []
    if parity_report is not None:
        parity_failed_layers = list(
            parity_report.get("failed_layers")
            or [
                lname for lname, linfo in (parity_report.get("layers") or {}).items()
                if isinstance(linfo, dict) and linfo.get("status") != "PASS"
            ]
        )
        if parity_report.get("verdict") != "PASS":
            fail_reasons.append(f"cad_parity FAIL: {parity_failed_layers}")

    verdict = "PASS" if not fail_reasons else "FAIL"
    resolved_triptych = (
        (parity_report or {}).get("triptych_path")
        or ((parity_report or {}).get("triptych") or {}).get("triptych_path")
    )
    if resolved_triptych and not os.path.exists(str(resolved_triptych)):
        resolved_triptych = None

    # Clean up temporary `clean_locked_*.png` tiles once the stitched triptych is written on disk
    if resolved_triptych:
        trip_dir = os.path.dirname(os.path.abspath(str(resolved_triptych)))
        for tmp_png in glob.glob(os.path.join(trip_dir, "clean_locked_*.png")):
            try:
                os.unlink(tmp_png)
            except OSError:
                pass

    full_json_written: Optional[str] = json_path
    full_payload = {
        "verdict": verdict,
        "elapsed_s": round(_time.perf_counter() - t0, 3),
        "clean_fingerprint": audit_report.get("clean_fingerprint"),
        "viewport_state": viewport_state,
        "stress_test": stress_result,
        "kinematic_sweep": sweep_result,
        "audit": audit_full,
        "parity": parity_report,
        "artifacts": {
            "composite_sheet_path": sheet_out,
            "triptych_path": resolved_triptych,
            "full_json_path": full_json_written,
        },
        "fail_reasons": fail_reasons,
    }
    try:
        os.makedirs(os.path.dirname(os.path.abspath(json_path)), exist_ok=True)
        with open(json_path, "w", encoding="utf-8") as fh:
            json.dump(full_payload, fh, separators=(",", ":"))
    except Exception as exc:
        full_json_written = None
        full_payload["artifacts"]["full_json_path"] = None
        full_payload["warnings"] = [f"Failed writing signoff JSON '{json_path}': {exc}"]

    # Compact inline summary for the LLM & independent reviewer (slim PASS-state handoff)
    parity_layers_compact = None
    if parity_report is not None:
        raw_vdiff = parity_report.get("visual_diff") or parity_report.get("triptych")
        if isinstance(raw_vdiff, dict) and "triptych_path" in raw_vdiff:
            raw_vdiff = {k: v for k, v in raw_vdiff.items() if k != "triptych_path"}
        parity_layers_compact = {
            "verdict": parity_report.get("verdict"),
            "clean_fingerprint": parity_report.get("clean_fingerprint"),
            "failed_layers": parity_failed_layers,
            "layer_statuses": {
                k: (v.get("status") if isinstance(v, dict) else v)
                for k, v in (parity_report.get("layers") or {}).items()
            },
            "waived_regions_count": len(waived_regions or []),
            "visual_diff": raw_vdiff,
        }

    coax_inline = audit_report.get("coaxial_alignment")
    if (
        isinstance(coax_inline, dict)
        and coax_inline.get("misaligned_count", 0) == 0
        and ("aligned_count" in coax_inline or "misaligned_count" in coax_inline)
    ):
        coax_inline = {
            "aligned_count": coax_inline.get("aligned_count", 0),
            "misaligned_count": 0,
        }

    sweep_inline = sweep_result
    if isinstance(sweep_result, dict) and sweep_result.get("status") == "PASS":
        sweep_inline = {
            "status": "PASS",
            "joint": sweep_result.get("joint"),
            "poses_deg": sweep_result.get("poses_deg", []),
            "worst_clearance_mm": sweep_result.get("worst_clearance_mm"),
        }

    inline = {
        "verdict": verdict,
        "elapsed_s": full_payload["elapsed_s"],
        "clean_fingerprint": full_payload["clean_fingerprint"],
        "truncated": bool(audit_report.get("truncated", False)),
        "fail_reasons": fail_reasons,
        "stress_test": stress_result,
        "kinematic_sweep": sweep_inline,
        "audit_counts": audit_report.get("counts"),
        "verified_hardware_fits_count": audit_report.get("verified_hardware_fits_count", 0),
        "coaxial_alignment": coax_inline,
        "custom_materials_mass": audit_report.get("custom_materials_mass", [])[:15],
        "parity_summary": parity_layers_compact,
        "artifacts": full_payload["artifacts"],
    }

    failures_list = audit_report.get("failures", [])
    if failures_list or verdict != "PASS":
        inline["failures"] = failures_list[:15]
        inline["failures_total_count"] = audit_report.get("failures_total_count", len(failures_list))

    clr_list = audit_report.get("clearance_checks", [])
    if clr_list or verdict != "PASS":
        inline["clearance_checks"] = clr_list[:20]
        inline["clearance_checks_total_count"] = audit_report.get("clearance_checks_total_count", len(clr_list))

    dfm_list = audit_report.get("dfm_findings", [])
    if dfm_list or verdict != "PASS":
        inline["dfm_findings"] = dfm_list[:10]
        inline["dfm_findings_total_count"] = audit_report.get("dfm_findings_total_count", len(dfm_list))

    susp_list = audit_report.get("suspicious_fit_candidates", [])
    if susp_list or verdict != "PASS":
        inline["suspicious_fit_candidates"] = susp_list[:8]

    mat_mis_list = audit_report.get("brief_material_mismatches", [])
    if mat_mis_list or verdict != "PASS":
        inline["brief_material_mismatches"] = mat_mis_list

    return inline


# ---------------------------------------------------------------------------
# Lazy re-exports of Phase-2 parity & blueprint helpers from `cad_parity`
# ---------------------------------------------------------------------------

def inspect_part_blueprint(
    packet_or_path,
    part_selector,
    *,
    max_slices: int = 8,
    emit_svg_path: Optional[str] = None,
    force_recompute: bool = False,
    compact: bool = True,
) -> dict:
    """Lazy re-export of `cad_parity.inspect_part_blueprint()`."""
    import cad_parity as _cp
    return _cp.inspect_part_blueprint(
        packet_or_path,
        part_selector,
        max_slices=max_slices,
        emit_svg_path=emit_svg_path,
        force_recompute=force_recompute,
        compact=compact,
    )


def summarize_part_blueprint(bp_or_path, max_json_bytes: int = 7800) -> dict:
    """Lazy re-export of `cad_parity.summarize_part_blueprint()`."""
    import cad_parity as _cp
    return _cp.summarize_part_blueprint(bp_or_path, max_json_bytes=max_json_bytes)


def verify_part_parity(
    clean_design,
    part_names,
    packet_or_path,
    *,
    baseline_keys=None,
    smt_indices=None,
    waived_regions: Optional[Sequence[dict]] = None,
    t_global: Optional[Sequence[float]] = None,
    hausdorff_tol_mm: float = 0.05,
    allow_same_document: bool = False,
    require_fully_constrained_sketches: bool = True,
    check_material: bool = True,
    check_threads: bool = True,
    check_neighbors: bool = True,
    check_dfm: bool = True,
    check_coaxial: bool = True,
    approved_material_changes: Optional[Sequence[str]] = None,
) -> dict:
    """Lazy re-export of `cad_parity.verify_part_parity()`."""
    import cad_parity as _cp
    return _cp.verify_part_parity(
        clean_design,
        part_names,
        packet_or_path,
        baseline_keys=baseline_keys,
        smt_indices=smt_indices,
        waived_regions=waived_regions,
        t_global=t_global,
        hausdorff_tol_mm=hausdorff_tol_mm,
        allow_same_document=allow_same_document,
        require_fully_constrained_sketches=require_fully_constrained_sketches,
        check_material=check_material,
        check_threads=check_threads,
        check_neighbors=check_neighbors,
        check_dfm=check_dfm,
        check_coaxial=check_coaxial,
        approved_material_changes=approved_material_changes,
    )



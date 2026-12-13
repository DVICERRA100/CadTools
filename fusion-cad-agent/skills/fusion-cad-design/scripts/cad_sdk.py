"""Poka-Yoke guarded Python SDK for parametric mechanical CAD in Autodesk Fusion (mm user units -> cm kernel)."""

from __future__ import annotations

from contextlib import contextmanager
import difflib
import glob
import inspect
import json
import math
import os
import re
import time
import types
from typing import Any, Callable, Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple
import warnings

from _cg_render import (
    _load_macos_cg,
    _stitch_bmp_grid,
    _stitch_images_cg,
    _stitch_tiles,
)
from _geom_math import (
    is_cots_occ as _is_cots_occ,
    is_keepout_entity as _is_keepout_entity,
    is_ref_or_placeholder as _is_ref_or_placeholder,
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
    "sanitize_coord_mm",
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
    "inspect_part_blueprints",
    "summarize_part_blueprint",
    "verify_part_parity",
    "render_part_reference",
})

_CLEANUP_EXPORTS = frozenset({
    "inspect_for_cleanup",
    "scan_out_of_date_references",
    "update_out_of_date_references",
    "clone_document_for_cleanup",
    "apply_in_place_cleanup",
    "verify_cleanup_delta",
    "format_delta_markdown",
})

_COMPILER_EXPORTS = frozenset({
    "checkpoint",
    "compile_part",
    "anchor_rehydrated_cots",
    "rig_joints_from_packet",
})

_EDIT_EXPORTS = frozenset({
    "inspect_edit_target",
    "edit_at_timeline_node",
    "edit_timeline_nodes",
    "apply_timeline_edit",
    "plan_parameter_edit",
    "detect_fixed_depth_hole_risks",
})


_AUDIT_EXPORTS = frozenset({
    "forensic_triage",
    "classify_cleanup_triage",
})

_BLUEPRINT_EXPORTS = frozenset({
    "spec_from_digest",
})

_LAZY_EXPORTS = (
    _SHAPE2D_EXPORTS
    | _PARITY_EXPORTS
    | _CLEANUP_EXPORTS
    | _COMPILER_EXPORTS
    | _EDIT_EXPORTS
    | _AUDIT_EXPORTS
    | _BLUEPRINT_EXPORTS
)


def _public_sdk_names() -> List[str]:
    names = set(_LAZY_EXPORTS)
    for k, v in globals().items():
        if k.startswith("_") or k == "adsk" or inspect.ismodule(v):
            continue
        mod = getattr(v, "__module__", None)
        if mod is not None:
            if mod in (__name__, "_sdk_signoff", "_sdk_blends"):
                names.add(k)
        elif type(v).__module__ == "builtins":
            names.add(k)
    return sorted(names)


def __getattr__(name: str):
    if name in _SHAPE2D_EXPORTS:
        return getattr(_get_shape2d(), name)
    if name in _PARITY_EXPORTS:
        import cad_parity as _cp
        return getattr(_cp, name)
    if name in _CLEANUP_EXPORTS:
        import cad_cleanup as _ccu
        return getattr(_ccu, name)
    if name in _COMPILER_EXPORTS:
        import cad_compiler as _cc
        return getattr(_cc, name)
    if name in _EDIT_EXPORTS:
        import cad_edit as _ce
        return getattr(_ce, name)
    if name in _AUDIT_EXPORTS:
        import audit_design as _ad
        return getattr(_ad, name)
    if name in _BLUEPRINT_EXPORTS:
        import cad_blueprint as _cb
        return getattr(_cb, name)
    if not (name.startswith("__") and name.endswith("__")):
        matches = difflib.get_close_matches(name, _public_sdk_names(), n=3, cutoff=0.6)
        if matches:
            hint = ", ".join(matches)
            raise AttributeError(f"module {__name__!r} has no attribute {name!r}. Did you mean: {hint}?")
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


_BRIEF_CACHE: dict = {}
_DATAFILE_CACHE: Dict[Tuple[str, str], Any] = {}
_STD_COMP_CACHE: Dict[str, List[Tuple[dict, Any]]] = {}
_MAT_LIB_CACHE: Dict[Tuple[int, str], Any] = {}
_CACHE_ADSK_ID: Optional[int] = None
_LAST_FIND_EDGES_DIAG: Optional[dict] = None


def _sync_adsk_caches() -> None:
    """Reset runtime-bound caches whenever the `adsk` module binding changes (e.g. unit-test mocks)."""
    global _CACHE_ADSK_ID
    cur_id = id(adsk)
    if _CACHE_ADSK_ID != cur_id:
        _DATAFILE_CACHE.clear()
        _STD_COMP_CACHE.clear()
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


def _set_light_bulb_batch(design, entities: Sequence[Any], is_on: bool) -> List[Any]:
    """Toggle `isLightBulbOn` on `entities` in one undo step via `design.setLightBulbOn(list, bool)` with per-entity fallback."""
    targets: List[Any] = []
    for e in entities:
        if e is None:
            continue
        try:
            if not getattr(e, "isValid", True):
                continue
            if hasattr(e, "isLightBulbOn"):
                targets.append(e)
        except RuntimeError:
            continue
    if not targets:
        return []
    batch_fn = getattr(design, "setLightBulbOn", None) if design is not None else None
    if callable(batch_fn):
        try:
            ok = batch_fn(list(targets), bool(is_on))
            if ok:
                return list(targets)
        except Exception:
            pass
    changed: List[Any] = []
    for ent in targets:
        try:
            ent.isLightBulbOn = bool(is_on)
            changed.append(ent)
        except Exception:
            pass
    return changed


def _safe_entity_token(obj: Any) -> Optional[str]:
    """Safely read `obj.entityToken`, returning None when absent or when Fusion raises on nested proxies."""
    if obj is None:
        return None
    try:
        tok = getattr(obj, "entityToken", None)
        return str(tok) if tok else None
    except Exception:
        return None


def _entity_identity_key(obj: Any) -> tuple:
    """Stable hashable identity key for Fusion objects (safe on nested proxies whose `entityToken` raises)."""
    tok = _safe_entity_token(obj)
    if tok:
        return ("tok", tok)
    try:
        fp = getattr(obj, "fullPathName", None)
        if fp:
            return ("path", str(fp))
    except Exception:
        pass
    try:
        oid = getattr(obj, "id", None)
        if oid:
            return ("id_attr", str(oid))
    except Exception:
        pass
    return ("pyid", id(obj))


def _safe_assembly_context(ent: Any) -> Any:
    if ent is None:
        return None
    try:
        return getattr(ent, "assemblyContext", None)
    except Exception:
        return None


def _safe_entity_label(obj: Any) -> str:
    if obj is None:
        return "None"
    for attr in ("fullPathName", "name"):
        try:
            v = getattr(obj, attr, None)
            if v:
                return str(v)
        except Exception:
            pass
    return type(obj).__name__


def _same_entity(a: Any, b: Any) -> bool:
    """Safely compare two Fusion entities/occurrences without crashing on proxy `entityToken`."""
    if a is b:
        return True
    if a is None or b is None:
        return False
    ta = _safe_entity_token(a)
    tb = _safe_entity_token(b)
    if ta and tb:
        return ta == tb
    try:
        fpa = getattr(a, "fullPathName", None)
        fpb = getattr(b, "fullPathName", None)
        if fpa and fpb:
            return str(fpa) == str(fpb)
    except Exception:
        pass
    try:
        ida = getattr(a, "id", None)
        idb = getattr(b, "id", None)
        if ida and idb:
            return str(ida) == str(idb)
    except Exception:
        pass
    if not isinstance(a, types.SimpleNamespace) and not isinstance(b, types.SimpleNamespace):
        try:
            return bool(a == b)
        except Exception:
            pass
    return False


def _same_geometry_entity(a: Any, b: Any) -> bool:
    """Compare two geometry entities (edges/faces/proxies), matching native+context pairs safely."""
    if _same_entity(a, b):
        return True
    if a is None or b is None:
        return False
    try:
        na = getattr(a, "nativeObject", None)
    except Exception:
        na = None
    try:
        nb = getattr(b, "nativeObject", None)
    except Exception:
        nb = None
    if na is not None or nb is not None:
        base_a = na if na is not None else a
        base_b = nb if nb is not None else b
        if _same_entity(base_a, base_b):
            ctx_a = _safe_assembly_context(a)
            ctx_b = _safe_assembly_context(b)
            if ctx_a is None and ctx_b is None:
                return True
            if ctx_a is not None and ctx_b is not None:
                return _same_entity(ctx_a, ctx_b)
    return False


MM = 0.1  # 1 mm = 0.1 cm in Fusion's internal kernel
ATTR_GROUP = "senior_cad"
ATTR_BRIEF = "design_brief"

VALID_PROCESSES = ("fdm", "cnc", "sls", "sla", "sheet_metal", "injection_mold", "cots")
VALID_ARCHS = ("pattern_a_master_split", "pattern_b_skeleton", "pattern_c_sheet_metal", "hybrid")
VALID_ENCLOSURE_ROLES = ("spine", "cover", "integrated")
_BRIEF_AXIS_LABELS = frozenset({"x", "+x", "-x", "y", "+y", "-y", "z", "+z", "-z"})


class CADRuleError(RuntimeError):
    """Base error for deterministic CAD invariant violations."""


class DFMViolationError(CADRuleError):
    """Raised when a feature violates the declared manufacturing process DFM rules."""


class SequenceViolationError(CADRuleError):
    """Raised when a modeling step violates Gold-Standard timeline causality."""


class MissingStandardFastenerError(CADRuleError):
    """Raised when a requested standard fastener is not cached in Fusion's `Standard Components` project."""


# Session safety, DesignBrief persistence & staging

class CadContext(NamedTuple):
    """Named tuple `(app, doc, design, root)` returned by `ctx()`."""

    app: Any
    doc: Any
    design: Any
    root: Any


def ctx() -> CadContext:
    """Return `CadContext(app, doc, design, root)` for boilerplate-free Fusion scripts."""
    heal_mcp_stdio()
    app = adsk.core.Application.get()
    doc = getattr(app, "activeDocument", None)
    prod = getattr(app, "activeProduct", None)
    design_cls = getattr(getattr(adsk, "fusion", None), "Design", None)
    if design_cls is not None and hasattr(design_cls, "cast"):
        design = design_cls.cast(prod)
    else:
        design = prod
    root = getattr(design, "rootComponent", None) if design is not None else None
    return CadContext(app=app, doc=doc, design=design, root=root)


def heal_mcp_stdio() -> Dict[str, int]:
    """Collapse the Fusion MCP `_NsSanitizedWriter` stack on stdout/stderr.

    Fusion's MCP execute tool wraps `sys.stdout`/`sys.stderr` on every call and never unwraps
    them. In the persistent interpreter the stale layers keep cumulative byte counters, and once
    any layer passes its 1 MiB cap every later `print` is silently dropped (`message: ""`).
    Re-pointing the current call's wrapper straight at Fusion's base catcher restores output.
    """
    import sys

    def _is_ns_writer(obj) -> bool:
        try:
            d = getattr(obj, "__dict__", None)
            return isinstance(d, dict) and all(k in d for k in ("_original", "_written", "_truncated"))
        except Exception:
            return False

    depths = {}
    for name in ("stdout", "stderr"):
        try:
            outer = getattr(sys, name, None)
            node, depth, seen = outer, 0, set()
            while _is_ns_writer(node) and id(node) not in seen:
                seen.add(id(node))
                node = vars(node)["_original"]
                depth += 1
            if _is_ns_writer(node):
                depth = -1
            elif depth > 1 and node is not None:
                vars(outer)["_original"] = node
        except Exception:
            depth = -1
        depths[name] = depth
    return depths


def emit(obj) -> str:
    """Print compact single-line JSON to stdout and return the serialized string."""
    heal_mcp_stdio()
    s = json.dumps(obj, separators=(",", ":"))
    print(s, flush=True)
    return s


def assert_active_document(expected_creation_id: str) -> adsk.core.Document:
    """Refuse to edit if the user switched Fusion tabs since Stage 0."""
    heal_mcp_stdio()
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


def _validate_baseline_tl_end(val: Any) -> int:
    if val is None:
        return 0
    if isinstance(val, bool) or not isinstance(val, int) or val < 0:
        raise CADRuleError(
            f"brief['baseline_tl_end'] must be a non-negative int; got {val!r}."
        )
    return val


def _validate_baseline_occurrences(val: Any) -> Tuple[str, ...]:
    if val is None:
        return ()
    if not isinstance(val, (list, tuple)):
        raise CADRuleError(
            f"brief['baseline_occurrences'] must be a list of non-empty strings; got {type(val).__name__}."
        )
    out: List[str] = []
    for idx, item in enumerate(val):
        if not isinstance(item, str) or not item.strip():
            raise CADRuleError(
                f"brief['baseline_occurrences'][{idx}] must be a non-empty string; got {item!r}."
            )
        out.append(item.strip())
    return tuple(out)


def _validate_access_vector(val: Any, label: str) -> None:
    if isinstance(val, str):
        if val.strip().lower() not in _BRIEF_AXIS_LABELS:
            raise CADRuleError(
                f"{label} axis label must be one of +/-X, +/-Y, +/-Z; got {val!r}."
            )
        return
    if isinstance(val, (list, tuple)) and len(val) == 3:
        coords: List[float] = []
        for elem in val:
            if isinstance(elem, bool) or not isinstance(elem, (int, float)) or not math.isfinite(float(elem)):
                raise CADRuleError(f"{label} must contain 3 finite numbers; got {val!r}.")
            coords.append(float(elem))
        if math.sqrt(coords[0] ** 2 + coords[1] ** 2 + coords[2] ** 2) <= 1e-9:
            raise CADRuleError(f"{label} cannot be the zero vector.")
        return
    raise CADRuleError(
        f"{label} must be a 3-float sequence or axis label like '-Z'/' +Y'; got {val!r}."
    )


def extract_brief_baseline(brief: Optional[dict]) -> dict:
    """Extract normalized baseline timeline/occurrence contract `{baseline_tl_end, baseline_occurrences}`."""
    if brief is None:
        return {"baseline_tl_end": 0, "baseline_occurrences": ()}
    if not isinstance(brief, dict):
        raise CADRuleError(f"brief must be a dict or None; got {type(brief).__name__}.")
    return {
        "baseline_tl_end": _validate_baseline_tl_end(brief.get("baseline_tl_end")),
        "baseline_occurrences": _validate_baseline_occurrences(brief.get("baseline_occurrences")),
    }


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

    if "enclosure_role" in brief and brief["enclosure_role"] is not None:
        role = brief["enclosure_role"]
        if not isinstance(role, str) or role not in VALID_ENCLOSURE_ROLES:
            raise CADRuleError(
                f"Invalid brief['enclosure_role']={role!r}. Must be one of {VALID_ENCLOSURE_ROLES}."
            )

    if "baseline_tl_end" in brief and brief["baseline_tl_end"] is not None:
        _validate_baseline_tl_end(brief["baseline_tl_end"])

    if "baseline_occurrences" in brief and brief["baseline_occurrences"] is not None:
        _validate_baseline_occurrences(brief["baseline_occurrences"])

    if "mechatronics_topology" in brief and brief["mechatronics_topology"] is not None:
        topo = brief["mechatronics_topology"]
        if not isinstance(topo, dict):
            raise CADRuleError(
                f"brief['mechatronics_topology'] must be a dict; got {type(topo).__name__}."
            )
        if "pcb_connectors" in topo and topo["pcb_connectors"] is not None:
            conns = topo["pcb_connectors"]
            if not isinstance(conns, (list, tuple)):
                raise CADRuleError(
                    "brief['mechatronics_topology']['pcb_connectors'] must be a list of dicts."
                )
            for idx, conn in enumerate(conns):
                if not isinstance(conn, dict):
                    raise CADRuleError(f"pcb_connectors[{idx}] must be a dict.")
                for req_k in ("occ", "connector", "face"):
                    rv = conn.get(req_k)
                    if not isinstance(rv, str) or not rv.strip():
                        raise CADRuleError(
                            f"pcb_connectors[{idx}]['{req_k}'] must be a non-empty string; got {rv!r}."
                        )
                _validate_access_vector(
                    conn.get("access_vector"),
                    f"pcb_connectors[{idx}]['access_vector']",
                )
                if "keepout_mm" in conn and conn["keepout_mm"] is not None:
                    ko = conn["keepout_mm"]
                    if isinstance(ko, bool) or not isinstance(ko, (int, float)) or not math.isfinite(float(ko)) or float(ko) < 0.0:
                        raise CADRuleError(
                            f"pcb_connectors[{idx}]['keepout_mm'] must be a float >= 0; got {ko!r}."
                        )
        if "harness_runs" in topo and topo["harness_runs"] is not None:
            runs = topo["harness_runs"]
            if not isinstance(runs, (list, tuple)):
                raise CADRuleError(
                    "brief['mechatronics_topology']['harness_runs'] must be a list of dicts."
                )
            for idx, run in enumerate(runs):
                if not isinstance(run, dict):
                    raise CADRuleError(f"harness_runs[{idx}] must be a dict.")
                for req_k in ("from", "to", "corridor"):
                    rv = run.get(req_k)
                    if not isinstance(rv, str) or not rv.strip():
                        raise CADRuleError(
                            f"harness_runs[{idx}]['{req_k}'] must be a non-empty string; got {rv!r}."
                        )

    if "bom_hardware" in brief and brief["bom_hardware"] is not None:
        bom = brief["bom_hardware"]
        if not isinstance(bom, (list, tuple)):
            raise CADRuleError("brief['bom_hardware'] must be a list of dicts.")
        for idx, item in enumerate(bom):
            if not isinstance(item, dict):
                raise CADRuleError(f"bom_hardware[{idx}] must be a dict.")
            nm = item.get("name")
            if not isinstance(nm, str) or not nm.strip():
                raise CADRuleError(f"bom_hardware[{idx}]['name'] must be a non-empty string; got {nm!r}.")
            qty = item.get("qty")
            if isinstance(qty, bool) or not isinstance(qty, int) or qty < 1:
                raise CADRuleError(f"bom_hardware[{idx}]['qty'] must be an int >= 1; got {qty!r}.")
            for opt_k in ("spec", "reason"):
                if opt_k in item and item[opt_k] is not None and not isinstance(item[opt_k], str):
                    raise CADRuleError(
                        f"bom_hardware[{idx}]['{opt_k}'] must be a string; got {item[opt_k]!r}."
                    )

    return brief


def declare_brief(design: adsk.fusion.Design, brief: dict) -> dict:
    """Validate and persist the DesignBrief contract into `design.attributes`."""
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
    """Atomically persist compact session state JSON to `/tmp/cad_session_<cid>.json`."""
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

    tmp_path = f"{path}.{os.getpid()}.tmp"
    with open(tmp_path, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, separators=(",", ":"))
    os.replace(tmp_path, path)
    return path


def load_session_state(
    creation_id: str,
    *,
    validate_id: bool = True,
) -> Optional[dict]:
    """Load session state from `/tmp/cad_session_<cid>.json`, returning `None` if missing, corrupt, or mismatched."""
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
    """Transactional stage context manager: checks active document, yields `(doc, design, root)`, rolls back on error."""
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
    """Tag a component with a persistent `senior_cad` attribute (e.g., `local_cots_fallback`, `custom_fastener`, `organic_seed_fallback`)."""
    if not tag_name or not tag_name.strip():
        raise CADRuleError("tag_component requires a non-empty tag_name.")
    comp.attributes.add(ATTR_GROUP, tag_name.strip(), str(value))


def _has_comp_tag(comp: Any, tag_name: str) -> bool:
    """Return True if `comp` carries a persistent `senior_cad` attribute named `tag_name`."""
    try:
        attrs = getattr(comp, "attributes", None)
        return attrs is not None and attrs.itemByName(ATTR_GROUP, tag_name) is not None
    except Exception:
        return False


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
    """Transactional cleanup stage: guards read-only Dirty doc immutability and rolls back Clean doc on error."""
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
) -> dict:
    """Save a brand-new Clean document to `folder`, refusing Dirty doc, already-saved docs, or name collisions.

    Live Fusion mutates `clean_doc.creationId` on first `saveAs()`. Always use the returned post-save
    `creation_id` for subsequent `cleanup_stage()` / `stage()` calls.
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
    pre_cid = getattr(clean_doc, "creationId", None)
    saved = bool(
        clean_doc.saveAs(clean_name, folder, "Clean parametric re-master (initial save for linked COTS)", "")
    )
    post_cid = None
    try:
        post_cid = getattr(clean_doc, "creationId", None)
    except RuntimeError:
        post_cid = None
    if not post_cid:
        try:
            active_doc = adsk.core.Application.get().activeDocument
            if active_doc is not None and getattr(active_doc, "creationId", None) != dirty_creation_id:
                post_cid = getattr(active_doc, "creationId", None)
        except Exception:
            pass
    try:
        doc_name = getattr(clean_doc, "name", clean_name)
    except RuntimeError:
        doc_name = clean_name
    return {
        "saved": saved,
        "name": doc_name,
        "previous_creation_id": pre_cid,
        "creation_id": post_cid,
        "creation_id_changed": bool(pre_cid and post_cid and post_cid != pre_cid),
        "note": (
            "Use the returned post-save `creation_id` for all subsequent `cleanup_stage()` / `stage()` calls "
            "(Fusion mutates `doc.creationId` on first `saveAs()`)."
        ),
    }


@contextmanager
def edit_sketch(
    sketch: adsk.fusion.Sketch,
    require_constrained: bool = False,
    allow_spline_or_text: bool = True,
):
    """Defer sketch compute during batch authoring and optionally run `finish_sketch()` on clean exit."""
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


# Parameters, components, hardware & materials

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


def param_mm(param: Any, default: Optional[float] = None) -> Optional[float]:
    """Read a Fusion Parameter's numeric value in mm (or deg for angle params), returning `default` for text/non-numeric params."""
    if param is None:
        return default
    try:
        unit = str(getattr(param, "unit", "") or "").strip().lower()
        expr = str(getattr(param, "expression", "") or "").strip()
        val = getattr(param, "value", None)
    except Exception:
        return default
    if not isinstance(val, (int, float)) or isinstance(val, bool):
        return default
    if unit in ("mm", "cm", "m", "in", "ft") or (
        not unit and (not expr or "mm" in expr.lower() or "cm" in expr.lower())
    ):
        return float(val) * 10.0
    if unit == "deg":
        return math.degrees(float(val))
    return float(val)


def ensure_user_params(design: adsk.fusion.Design, specs) -> dict:
    """Create missing User Parameters and batch-update changed ones via `design.modifyParameters()`."""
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
        set_grounded(occ, True)
    return occ


def instance_component(
    parent_comp: adsk.fusion.Component,
    existing_comp: adsk.fusion.Component,
    transform: Optional[adsk.core.Matrix3D] = None,
) -> adsk.fusion.Occurrence:
    """Instantiate a repeated local custom component via `addExistingComponent`, refusing external/linked COTS."""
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
    out: List[str] = []
    seen = set()

    def _visit(val):
        if val is None:
            return
        if isinstance(val, str):
            s = val.strip()
            if s and s.lower() not in seen:
                seen.add(s.lower())
                out.append(s)
            return
        if isinstance(val, (list, tuple, set)):
            for sub in val:
                _visit(sub)
            return
        s = str(val).strip()
        if s and s.lower() not in seen:
            seen.add(s.lower())
            out.append(s)

    _visit(material_names)
    return out


def _normalize_fallback_bases(fallback_base) -> List[str]:
    """Flatten `fallback_base` (str, list, tuple, nested, or comma-separated) while preserving exact comma names first."""
    out: List[str] = []
    seen = set()

    def _add(tok: str) -> None:
        s = tok.strip()
        if s and s.lower() not in seen:
            seen.add(s.lower())
            out.append(s)

    def _visit(val) -> None:
        if val is None:
            return
        if isinstance(val, str):
            s = val.strip()
            if not s:
                return
            # Try exact string first (preserves real Fusion names like 'Acetal Resin, White')
            _add(s)
            if "," in s:
                for part in s.split(","):
                    _add(part)
            return
        if isinstance(val, (list, tuple, set)):
            for sub in val:
                _visit(sub)
            return
        _add(str(val))

    _visit(fallback_base)
    return out


_DENSITY_UNIT_TO_G_CM3 = {
    "kg/m^3": 1e-3,
    "kg/cm^3": 1e3,
    "kg/mm^3": 1e6,
    "g/cm^3": 1.0,
    "g/mm^3": 1e3,
    "g/m^3": 1e-6,
    "lb/in^3": 27.67990471,
    "lbm/in^3": 27.67990471,
    "lbmass/in^3": 27.67990471,
    "kilogrampercubicmeter": 1e-3,
    "kilogrampercubiccentimeter": 1e3,
    "kilogrampercubicmillimeter": 1e6,
    "grampercubiccentimeter": 1.0,
    "grampercubicmillimeter": 1e3,
    "grampercubicmeter": 1e-6,
    "poundpercubicinch": 27.67990471,
}


def _density_unit_scale_g_cm3(units: Optional[str]) -> float:
    """Return multiplier converting a Fusion density FloatProperty in `units` to `g/cm^3` (default `kg/m^3` = 1e-3)."""
    norm = re.sub(r"\s+", "", str(units or "")).lower().replace("\u00b3", "^3")
    if norm and "^3" not in norm and norm.endswith("3"):
        norm = norm[:-1] + "^3"
    return _DENSITY_UNIT_TO_G_CM3.get(norm, 1e-3)


def _prop_value_to_g_cm3(val: float, units: Optional[str]) -> float:
    """Convert a Fusion `structural_Density` FloatProperty value in `units` to `g/cm^3`."""
    return float(val) * _density_unit_scale_g_cm3(units)


def _density_to_prop_value(density_g_cm3: float, units: Optional[str]) -> float:
    """Convert a target density in `g/cm^3` into the Fusion `FloatProperty` unit string `units` (default `kg/m^3`)."""
    return float(density_g_cm3) / _density_unit_scale_g_cm3(units)


def _read_material_density_g_cm3(mat) -> Optional[float]:
    """Read Fusion Material 'structural_Density' FloatProperty converted via `.units` to `g/cm^3`, or None."""
    if mat is None:
        return None
    props = getattr(mat, "materialProperties", None)
    if props is None:
        return None
    prop = props.itemById("structural_Density")
    if prop is None:
        return None
    fprop = (
        adsk.core.FloatProperty.cast(prop)
        if (adsk is not None and hasattr(adsk, "core") and hasattr(adsk.core, "FloatProperty"))
        else None
    ) or prop
    val = getattr(fprop, "value", None)
    if val is None:
        return None
    try:
        return _prop_value_to_g_cm3(float(val), getattr(fprop, "units", ""))
    except (TypeError, ValueError):
        return None


def _density_matches_target(mat, target_density_g_cm3: float, rel_tol: float = 0.01) -> bool:
    """Return True iff `mat`'s structural_Density (converted via `.units`) is within `rel_tol` (1%) of `target_density_g_cm3`."""
    cur_g_cm3 = _read_material_density_g_cm3(mat)
    if cur_g_cm3 is None:
        return False
    target = float(target_density_g_cm3)
    if target <= 0.0:
        return False
    return abs(cur_g_cm3 - target) / target <= rel_tol


def _set_material_density(mat, density_g_cm3: float, *, label: str, strict: bool = False) -> bool:
    """Set Fusion Material 'structural_Density' FloatProperty in its declared `.units` (default SI `kg/m^3`)."""
    props = getattr(mat, "materialProperties", None)
    prop = props.itemById("structural_Density") if props is not None else None
    if prop is None:
        if strict:
            raise CADRuleError(
                f"assign_material(): cloned material '{label}' has no 'structural_Density' property."
            )
        return False
    fprop = (
        adsk.core.FloatProperty.cast(prop)
        if (adsk is not None and hasattr(adsk, "core") and hasattr(adsk.core, "FloatProperty"))
        else None
    ) or prop
    units = getattr(fprop, "units", "")
    fprop.value = _density_to_prop_value(float(density_g_cm3), units)
    return True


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

_MATERIAL_FAMILY_FALLBACKS = (
    (("pa12", "nylon12"), ("Nylon 12", "Nylon 6/6", "Nylon 6", "Polyamide", "ABS Plastic", "Plastic")),
    (("pa6", "nylon", "polyamide"), ("Nylon 6/6", "Nylon 6", "Polyamide", "ABS Plastic", "Plastic")),
    (("petg", "pet"), ("PETG", "PET Plastic", "ABS Plastic", "Plastic")),
    (("pla",), ("PLA", "ABS Plastic", "Plastic")),
    (("tpu", "elastomer", "silicone", "rubber"), ("TPU 95A", "Thermoplastic Polyurethane", "Rubber, Soft", "Silicone", "ABS Plastic")),
    (("acetal", "pom", "delrin"), ("Acetal Resin, White", "POM", "Delrin", "ABS Plastic")),
    (("pbt",), ("PBT", "ABS Plastic")),
    (("pvc",), ("PVC", "ABS Plastic")),
    (("abs", "asa", "polycarbonate", "resin", "plastic", "infill", "filament", "polymer"), ("ABS Plastic", "Polycarbonate", "Nylon 6/6", "Plastic")),
    (("7075",), ("Aluminum 7075", "Aluminum 6061", "Aluminum")),
    (("6061", "aluminum", "aluminium"), ("Aluminum 6061", "Aluminum")),
    (("titanium",), ("Titanium", "Steel")),
    (("stainless",), ("Stainless Steel", "Steel")),
    (("steel",), ("Steel",)),
    (("brass",), ("Brass",)),
    (("copper",), ("Copper",)),
    (("carbon", "cf"), ("Nylon 6/6", "ABS Plastic", "Plastic")),
)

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


def _lookup_appearance(app, appearance_names, *, design=None):
    """Find the first matching Appearance object across document appearances and loaded libraries."""
    names = _normalize_material_names(appearance_names)
    if not names:
        return None
    doc_aps = getattr(design, "appearances", None) if design is not None else None
    if doc_aps is not None:
        for name in names:
            ap = doc_aps.itemByName(name)
            if ap is not None:
                return ap
    libs = getattr(app, "materialLibraries", None) if app is not None else None
    if libs is None:
        return None
    ordered_libs = []
    seen_ids = set()
    for pref_name in ("Fusion Appearance Library", "Fusion 360 Appearance Library"):
        lib = libs.itemByName(pref_name)
        if lib is not None and id(lib) not in seen_ids:
            seen_ids.add(id(lib))
            ordered_libs.append(lib)
    for li in range(libs.count):
        lib = libs.item(li)
        if lib is not None and id(lib) not in seen_ids:
            seen_ids.add(id(lib))
            ordered_libs.append(lib)
    for lib in ordered_libs:
        aps = getattr(lib, "appearances", None)
        if aps is None:
            continue
        for name in names:
            ap = aps.itemByName(name)
            if ap is not None:
                return ap
    return None


def _appearance_matches(mat, appearance_names) -> bool:
    if appearance_names is None:
        return True
    names = _normalize_material_names(appearance_names)
    if not names:
        return True
    cur_ap = getattr(mat, "appearance", None)
    cur_name = getattr(cur_ap, "name", None) if cur_ap is not None else None
    if not cur_name:
        return False
    cur_low = cur_name.strip().lower()
    return any(cur_low == n.strip().lower() for n in names)


def _set_material_appearance(mat, ap, *, design=None) -> bool:
    if mat is None or ap is None:
        return False
    try:
        mat.appearance = ap
        return True
    except Exception:
        doc_aps = getattr(design, "appearances", None) if design is not None else None
        if doc_aps is not None and hasattr(doc_aps, "addByCopy"):
            try:
                ap_name = getattr(ap, "name", None) or f"{getattr(mat, 'name', 'Custom')} Appearance"
                existing = doc_aps.itemByName(ap_name) if hasattr(doc_aps, "itemByName") else None
                doc_ap = existing or doc_aps.addByCopy(ap, ap_name)
                mat.appearance = doc_ap
                return True
            except Exception:
                return False
        return False


def assign_material(
    comp: adsk.fusion.Component,
    material_names,
    *,
    fallback_base: Optional[Any] = None,
    density_g_cm3: Optional[float] = None,
    strict: bool = False,
    appearance_name: Optional[Any] = None,
) -> Optional[str]:
    """Assign physical material from document or libraries (supporting aliases, `addByCopy` density & appearance calibration, and `strict`)."""
    if isinstance(material_names, dict):
        if density_g_cm3 is None and material_names.get("density_g_cm3") is not None:
            density_g_cm3 = float(material_names["density_g_cm3"])
        if fallback_base is None and material_names.get("fallback_base") is not None:
            fallback_base = material_names.get("fallback_base")
        if appearance_name is None and (
            material_names.get("appearance_name") is not None
            or material_names.get("appearance") is not None
        ):
            appearance_name = material_names.get("appearance_name") or material_names.get("appearance")
        if not strict and material_names.get("strict"):
            strict = True
        material_names = material_names.get("name") or material_names.get("names") or []

    names = _normalize_material_names(material_names)
    primary_target = names[0] if names else None
    req_density = float(density_g_cm3) if density_g_cm3 is not None else None

    # 0. Fast-return immediately if component already has a matching material assigned (and density + appearance match)
    cur_mat = getattr(comp, "material", None)
    cur_name = getattr(cur_mat, "name", None) if cur_mat is not None else None
    if cur_name and names:
        cur_low = cur_name.strip().lower()
        if any(cur_low == n.strip().lower() for n in names):
            if (req_density is None or _density_matches_target(cur_mat, req_density)) and _appearance_matches(cur_mat, appearance_name):
                return cur_name

    design = getattr(comp, "parentDesign", None)
    doc_mats = getattr(design, "materials", None)

    def _resolve_req_appearance(app_obj):
        if appearance_name is None:
            return None
        ap = _lookup_appearance(app_obj, appearance_name, design=design)
        if ap is None and strict:
            raise CADRuleError(
                f"assign_material(): requested appearance {appearance_name!r} not found in document or loaded libraries."
            )
        return ap

    def _apply_cloned_appearance(cloned, src_mat, app_obj):
        if appearance_name is not None:
            req_ap = _resolve_req_appearance(app_obj)
            if req_ap is not None:
                _set_material_appearance(cloned, req_ap, design=design)
                return
        # Preserve source material's appearance on the custom material asset itself when addByCopy omits it
        src_ap = getattr(src_mat, "appearance", None)
        if src_ap is not None and getattr(cloned, "appearance", None) is None:
            _set_material_appearance(cloned, src_ap, design=design)

    def _clone_and_calibrate(src_mat, target_name: str, target_density: Optional[float], app_obj=None):
        cloned = doc_mats.addByCopy(src_mat, target_name)
        if target_density is not None:
            _set_material_density(cloned, target_density, label=target_name, strict=strict)
        _apply_cloned_appearance(cloned, src_mat, app_obj)
        return cloned

    # 1. Check document-local custom materials first (never cached across documents)
    if doc_mats is not None:
        for mname in names:
            mat = doc_mats.itemByName(mname)
            if mat is not None:
                density_ok = (req_density is None or _density_matches_target(mat, req_density))
                ap_ok = _appearance_matches(mat, appearance_name)
                if density_ok and ap_ok:
                    comp.material = mat
                    return mat.name
                app_for_ap = adsk.core.Application.get() if appearance_name is not None else None
                # Doc-local material density/appearance differs: calibrate in-place (preserves exact name for L4 parity),
                # falling back to addByCopy clone if the existing doc material property is read-only.
                try:
                    if not density_ok and req_density is not None:
                        _set_material_density(mat, req_density, label=mat.name, strict=strict)
                    if not ap_ok and appearance_name is not None:
                        req_ap = _resolve_req_appearance(app_for_ap)
                        if req_ap is not None and not _set_material_appearance(mat, req_ap, design=design):
                            raise RuntimeError("Failed setting appearance on document material")
                    comp.material = mat
                    return mat.name
                except CADRuleError:
                    raise
                except Exception as mutate_exc:
                    cal_name = f"{mat.name} ({req_density:.4g} g/cm3)" if req_density is not None else f"{mat.name} (Custom)"
                    existing_cal = doc_mats.itemByName(cal_name)
                    if (
                        existing_cal is not None
                        and (req_density is None or _density_matches_target(existing_cal, req_density))
                        and _appearance_matches(existing_cal, appearance_name)
                    ):
                        comp.material = existing_cal
                        return existing_cal.name
                    try:
                        cloned = _clone_and_calibrate(mat, cal_name, req_density, app_obj=app_for_ap)
                        comp.material = cloned
                        return cloned.name
                    except CADRuleError:
                        raise
                    except Exception as exc:
                        if strict:
                            raise CADRuleError(
                                f"assign_material(): failed calibrating doc material '{mat.name}' to {req_density} g/cm3: "
                                f"{mutate_exc} / {exc}"
                            ) from exc
                        comp.material = mat
                        return mat.name

    app = adsk.core.Application.get()
    libs = app.materialLibraries

    # 2. Exact match in loaded material libraries (caller priority order, cached by `(libs.count, name.lower())`)
    for mname in names:
        mat = _lookup_library_material(libs, mname)
        if mat is not None:
            density_ok = (req_density is None or _density_matches_target(mat, req_density))
            ap_ok = _appearance_matches(mat, appearance_name)
            if density_ok and ap_ok:
                comp.material = mat
                return mat.name
            # Library material density or appearance differs: NEVER mutate read-only library copy; clone into doc.materials & calibrate!
            clone_name = primary_target or mat.name
            if doc_mats is not None:
                try:
                    cloned = _clone_and_calibrate(mat, clone_name, req_density, app_obj=app)
                    comp.material = cloned
                    return cloned.name
                except CADRuleError:
                    raise
                except Exception as exc:
                    if strict:
                        raise CADRuleError(
                            f"assign_material(): failed cloning/calibrating library material '{clone_name}' "
                            f"from '{mat.name}' to {req_density} g/cm3: {exc}"
                        ) from exc
            elif strict:
                raise CADRuleError(
                    f"assign_material(): cannot calibrate library material '{mat.name}' to {req_density} g/cm3 without design.materials."
                )
            comp.material = mat
            return mat.name

    # 3. Clone custom material with exact name, optional density & appearance from `fallback_base`, alias table, or polymer/metal family tokens
    base_candidates = _normalize_fallback_bases(fallback_base)
    seen_low = {b.lower() for b in base_candidates}

    def _add_candidate(cand: str) -> None:
        cl = cand.lower()
        if cl not in seen_low:
            seen_low.add(cl)
            base_candidates.append(cand)

    for mname in names:
        low = mname.strip().lower()
        for alias in _MATERIAL_ALIASES.get(low, []):
            _add_candidate(alias)
        tokens = set(re.findall(r"[a-z0-9]+", low))
        for kw_tuple, fam_cands in _MATERIAL_FAMILY_FALLBACKS:
            if any(kw in tokens for kw in kw_tuple):
                for fc in fam_cands:
                    _add_candidate(fc)
    if (req_density is not None or appearance_name is not None) and doc_mats is not None:
        for gen_base in ("ABS Plastic", "Nylon 6/6", "Aluminum 6061", "Steel"):
            _add_candidate(gen_base)

    base_mat = None
    for bname in base_candidates:
        m = _lookup_library_material(libs, bname)
        if m is not None:
            base_mat = m
            break

    if base_mat is not None:
        eff_density = req_density
        if eff_density is None and primary_target:
            eff_density = _CUSTOM_MATERIAL_DENSITY_G_CM3.get(primary_target.strip().lower())
        if primary_target and doc_mats is not None and (
            fallback_base is not None
            or eff_density is not None
            or appearance_name is not None
        ):
            try:
                cloned = _clone_and_calibrate(base_mat, primary_target, eff_density, app_obj=app)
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


def _iter_fusion_coll(coll):
    if coll is None:
        return
    if hasattr(coll, "count") and hasattr(coll, "item"):
        for i in range(int(coll.count)):
            yield coll.item(i)
    else:
        for item in coll:
            yield item


def _find_standard_components_project(data):
    """Locate Fusion's `Standard Components` project (case-insensitive) without mutating document state."""
    if data is None:
        return None
    projects = getattr(data, "dataProjects", None)
    if projects is None:
        return None
    for proj in _iter_fusion_coll(projects):
        if str(getattr(proj, "name", "") or "").strip().lower() == "standard components":
            return proj
    return None


def _scan_standard_components_cache(*, refresh: bool = False) -> List[Tuple[dict, Any]]:
    """BFS-scan Fusion's `Standard Components` project with module cache and stale-proxy eviction."""
    _sync_adsk_caches()
    app = adsk.core.Application.get()
    data = getattr(app, "data", None)
    proj = _find_standard_components_project(data)
    if proj is None:
        return []
    proj_id = str(getattr(proj, "id", None) or getattr(proj, "name", None) or "standard_components")
    if not refresh and proj_id in _STD_COMP_CACHE:
        cached = _STD_COMP_CACHE[proj_id]
        if cached:
            stale = False
            for _meta, df in cached:
                try:
                    if not getattr(df, "id", None):
                        stale = True
                        break
                except Exception:
                    stale = True
                    break
            if not stale:
                return cached
        _STD_COMP_CACHE.pop(proj_id, None)

    entries: List[Tuple[dict, Any]] = []
    root_fld = getattr(proj, "rootFolder", None)
    if root_fld is not None:
        q: List[Tuple[Any, str]] = [(root_fld, "")]
        qi = 0
        while qi < len(q):
            fld, rel_path = q[qi]
            qi += 1
            try:
                for df in _iter_fusion_coll(getattr(fld, "dataFiles", None)):
                    name = str(getattr(df, "name", "") or "")
                    fid = str(getattr(df, "id", None) or "")
                    ver = getattr(df, "versionNumber", None)
                    if ver is None:
                        ver = getattr(df, "version", None)
                    meta = {
                        "name": name,
                        "data_file_id": fid,
                        "folder": rel_path,
                        "version": ver,
                    }
                    entries.append((meta, df))
                    if fid:
                        _DATAFILE_CACHE[(proj_id, fid)] = df
                    if name:
                        _DATAFILE_CACHE[(proj_id, name)] = df
                for sub in _iter_fusion_coll(getattr(fld, "dataFolders", None)):
                    sname = str(getattr(sub, "name", "") or "")
                    spath = f"{rel_path}/{sname}" if rel_path else sname
                    q.append((sub, spath))
            except Exception:
                continue
    entries.sort(key=lambda pair: (pair[0]["name"].lower(), pair[0]["data_file_id"]))
    _STD_COMP_CACHE[proj_id] = entries
    return entries


_FASTENER_KIND_ALIASES: Dict[str, Tuple[str, ...]] = {
    "shcs": ("shcs", "socket head", "din 912", "din912", "iso 4762", "iso4762"),
    "bhcs": ("bhcs", "button head", "iso 7380", "iso7380", "din 7380", "din7380"),
    "fhcs": ("fhcs", "flat head", "countersunk", "din 7991", "din7991", "iso 10642", "iso10642"),
    "nyloc": ("nyloc", "lock nut", "prevailing torque", "din 985", "din985"),
}


def _std_token_matches(hay: str, std_str: str) -> bool:
    s = str(std_str or "").strip()
    if not s:
        return True
    pat = re.sub(r"([A-Za-z])(\d)", r"\1 \2", s)
    parts = [re.escape(p) for p in re.split(r"[\s_-]+", pat) if p]
    if not parts:
        return True
    rx = r"(?<![A-Za-z0-9])" + r"[\s_-]*".join(parts) + r"(?![0-9])"
    return bool(re.search(rx, hay, re.IGNORECASE))


def _size_token_matches(hay: str, size_str: str) -> bool:
    s = str(size_str or "").strip().replace("×", "x").replace("X", "x")
    if not s:
        return True
    m_mp = re.match(r"^m(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)$", s, re.IGNORECASE)
    if m_mp:
        d, p = re.escape(m_mp.group(1)), re.escape(m_mp.group(2))
        return bool(re.search(rf"(?<![A-Za-z0-9])m{d}\s*[x×]\s*{p}(?![0-9.])", hay, re.IGNORECASE))
    m_m = re.match(r"^m(\d+(?:\.\d+)?)$", s, re.IGNORECASE)
    if m_m:
        d = re.escape(m_m.group(1))
        if re.search(rf"(?<![A-Za-z0-9])m{d}(?![0-9.])", hay, re.IGNORECASE):
            return True
        if re.search(r"(?:washer|din[\s_-]*12[57]|iso[\s_-]*7089)", hay, re.IGNORECASE):
            return bool(re.search(rf"[-–]\s*[A-Za-z]?\s*{d}(?:\.0+)?(?![0-9.])", hay, re.IGNORECASE))
        return False
    rx = r"(?<![A-Za-z0-9])" + r"\s*".join(re.escape(p) for p in s.split()) + r"(?![0-9.])"
    return bool(re.search(rx, hay, re.IGNORECASE))


def _length_mm_matches(name: str, length_mm: float) -> bool:
    target = float(length_mm)
    xs = re.findall(r"(?:^|[\s\d])(?:x|×)\s*(\d+(?:\.\d+)?)(?:\s*mm)?(?![0-9.])", name, re.IGNORECASE)
    if not xs:
        return False
    # Fusion formats metric fasteners as "M3 x 0.5 x 6" (pitch then length) or "M3x12" (length).
    val = float(xs[-1])
    if len(xs) == 1 and val < 2.0 and target >= 2.0:
        return False
    return abs(val - target) <= 1e-3


def _kind_token_matches(hay: str, kind_str: str) -> bool:
    k = str(kind_str or "").strip().lower()
    if not k:
        return True
    aliases = _FASTENER_KIND_ALIASES.get(k)
    if aliases:
        return any(a in hay.lower() for a in aliases)
    return all(w in hay.lower() for w in re.split(r"[\s_-]+", k) if w)


def _match_standard_fastener_entry(
    meta: dict,
    *,
    query: Optional[str] = None,
    standard: Optional[str] = None,
    size: Optional[str] = None,
    length_mm: Optional[float] = None,
    kind: Optional[str] = None,
) -> bool:
    name = str(meta.get("name") or "")
    hay = f"{name} {meta.get('folder') or ''}"
    if standard and not _std_token_matches(hay, standard):
        return False
    if size and not _size_token_matches(hay, size):
        return False
    if length_mm is not None and not _length_mm_matches(name, float(length_mm)):
        return False
    if kind and not _kind_token_matches(hay, kind):
        return False
    if query:
        q = str(query).strip()
        # Extract metric "M3 x 0.5 x 6" or "M3x12" shorthand before general token matching
        def _extract_metric(m):
            q_size = m.group(1)
            v1 = m.group(2)
            v2 = m.group(3)
            extracted_specs.append((q_size, v1, v2))
            return " "

        extracted_specs: List[Tuple[str, str, Optional[str]]] = []
        rem = re.sub(
            r"(?<![A-Za-z0-9])(M\d+(?:\.\d+)?)\s*[x×]\s*(\d+(?:\.\d+)?)(?:\s*[x×]\s*(\d+(?:\.\d+)?))?(?:\s*mm)?(?![0-9.])",
            _extract_metric,
            q,
            flags=re.IGNORECASE,
        )
        for q_size, v1, v2 in extracted_specs:
            if not _size_token_matches(hay, q_size):
                return False
            if v2 is not None:
                if not _size_token_matches(hay, f"{q_size}x{v1}") or not _length_mm_matches(name, float(v2)):
                    return False
            else:
                fv1 = float(v1)
                if fv1 >= 2.0:
                    if not _length_mm_matches(name, fv1):
                        return False
                elif not _size_token_matches(hay, f"{q_size}x{v1}"):
                    return False
        for tok in re.split(r"[\s,;]+", rem):
            tok = tok.strip("-–")
            if not tok or tok.lower() in ("x", "×"):
                continue
            tlow = tok.lower()
            if tlow in _FASTENER_KIND_ALIASES:
                if not _kind_token_matches(hay, tlow):
                    return False
            elif re.match(r"^(?:din|iso|asme)\d", tlow):
                if not _std_token_matches(hay, tok):
                    return False
            elif re.match(r"^m\d+(?:\.\d+)?$", tlow):
                if not _size_token_matches(hay, tok):
                    return False
            elif re.match(r"^\d+(?:\.\d+)?$", tok):
                if not re.search(rf"(?<![A-Za-z0-9.]){re.escape(tok)}(?![0-9.])", hay):
                    return False
            elif tlow not in hay.lower():
                return False
    return True


def find_standard_fasteners(
    query: Optional[str] = None,
    *,
    standard: Optional[str] = None,
    size: Optional[str] = None,
    length_mm: Optional[float] = None,
    kind: Optional[str] = None,
    refresh: bool = False,
) -> List[dict]:
    """Read-only search over Fusion's `Standard Components` project cache (safe in `readOnly: true` and unsaved docs)."""
    entries = _scan_standard_components_cache(refresh=refresh)
    out: List[dict] = []
    for meta, _df in entries:
        if _match_standard_fastener_entry(
            meta,
            query=query,
            standard=standard,
            size=size,
            length_mm=length_mm,
            kind=kind,
        ):
            out.append(dict(meta))
    return out


def _classify_fastener_size(name: str, folder: str = "") -> str:
    hay = f"{name} {folder}"
    m_metric = re.search(r"(?<![A-Za-z0-9])M(\d+(?:\.\d+)?)(?![0-9.])", hay, re.IGNORECASE)
    if m_metric:
        num = m_metric.group(1)
        if "." in num:
            num = num.rstrip("0").rstrip(".")
        return f"M{num}"
    if re.search(r"(?:washer|din[\s_-]*12[57]|iso[\s_-]*7089|iso[\s_-]*7090)", hay, re.IGNORECASE):
        m_w = re.search(r"[-–]\s*[A-Za-z]?\s*(\d+(?:\.\d+)?)(?![0-9.])", name)
        if m_w:
            num = m_w.group(1)
            if "." in num:
                num = num.rstrip("0").rstrip(".")
            return f"M{num}"
    m_imp = re.search(r"(?<![A-Za-z0-9])(#?\d+(?:/\d+)?-\d+)(?![0-9])", name)
    if m_imp:
        return m_imp.group(1)
    return "other"


def _classify_fastener_kind(name: str, folder: str = "") -> str:
    hay = f"{name} {folder}".lower()
    if re.search(r"(?:washer|din[\s_-]*12[57]|iso[\s_-]*7089|iso[\s_-]*7090)", hay):
        return "washer"
    if _kind_token_matches(hay, "nyloc"):
        return "nyloc"
    if re.search(r"(?:\bnut\b|iso[\s_-]*4032|din[\s_-]*934|din[\s_-]*562|din[\s_-]*985)", hay):
        return "nut"
    if _kind_token_matches(hay, "shcs"):
        return "shcs"
    if _kind_token_matches(hay, "bhcs"):
        return "bhcs"
    if _kind_token_matches(hay, "fhcs"):
        return "fhcs"
    if re.search(r"(?:set[\s_-]*screw|grub|din[\s_-]*91[3-6]|iso[\s_-]*402[6-9])", hay):
        return "set_screw"
    if re.search(r"(?:\bscrew\b|\bbolt\b|hex[\s_-]*cap)", hay):
        return "screw"
    if re.search(r"(?:dowel|\bpin\b|din[\s_-]*7\b|iso[\s_-]*2338|iso[\s_-]*8734)", hay):
        return "pin"
    if re.search(r"(?:heat[\s_-]*set|threaded[\s_-]*insert|\bpem\b)", hay):
        return "insert"
    return "other"


def _fastener_size_sort_key(size_key: str) -> Tuple[int, float, str]:
    if size_key == "other":
        return (2, 0.0, size_key)
    m = re.match(r"^M(\d+(?:\.\d+)?)$", size_key)
    if m:
        return (0, float(m.group(1)), size_key)
    return (1, 0.0, size_key)


def list_cached_fasteners(
    *,
    size: Optional[str] = None,
    kind: Optional[str] = None,
    standard: Optional[str] = None,
    refresh: bool = False,
) -> dict:
    """Read-only inventory summary over cached Fusion `Standard Components` fasteners grouped by size and kind."""
    entries = find_standard_fasteners(
        standard=standard,
        size=size,
        kind=kind,
        refresh=refresh,
    )
    by_size_raw: Dict[str, List[str]] = {}
    by_kind_raw: Dict[str, List[str]] = {}
    for entry in entries:
        nm = str(entry.get("name") or "")
        fld = str(entry.get("folder") or "")
        sz = _classify_fastener_size(nm, fld)
        kd = _classify_fastener_kind(nm, fld)
        by_size_raw.setdefault(sz, []).append(nm)
        by_kind_raw.setdefault(kd, []).append(nm)
    by_size = {k: by_size_raw[k] for k in sorted(by_size_raw.keys(), key=_fastener_size_sort_key)}
    by_kind = {k: by_kind_raw[k] for k in sorted(by_kind_raw.keys())}
    return {
        "total": len(entries),
        "by_size": by_size,
        "by_kind": by_kind,
        "entries": entries,
    }


def _closest_standard_fasteners(
    entries: Sequence[Tuple[dict, Any]],
    *,
    query: Optional[str] = None,
    standard: Optional[str] = None,
    size: Optional[str] = None,
    kind: Optional[str] = None,
    limit: int = 6,
) -> List[str]:
    if not entries:
        return []
    q_str = " ".join(str(x) for x in (query, standard, size, kind) if x).strip().lower()
    q_toks = [t for t in re.split(r"[\s,;_-]+", q_str) if len(t) >= 2]
    scored = []
    for meta, _df in entries:
        nm = meta["name"]
        hay = f"{nm} {meta.get('folder') or ''}"
        score = 0.0
        if size and _size_token_matches(hay, size):
            score += 3.0
        if standard and _std_token_matches(hay, standard):
            score += 2.5
        if kind and _kind_token_matches(hay, kind):
            score += 2.0
        nlow = nm.lower()
        score += sum(0.8 for t in q_toks if t in nlow)
        if q_str:
            score += difflib.SequenceMatcher(None, q_str, nlow).ratio()
        scored.append((-score, nm))
    scored.sort()
    return [nm for _, nm in scored[:limit]]


def insert_standard_fastener(
    parent_comp: adsk.fusion.Component,
    spec_or_query: Optional[Any] = None,
    transform: Optional[Any] = None,
    *,
    standard: Optional[str] = None,
    size: Optional[str] = None,
    length_mm: Optional[float] = None,
    kind: Optional[str] = None,
    data_file_id: Optional[str] = None,
) -> adsk.fusion.Occurrence:
    """Insert a linked fastener from Fusion's `Standard Components` project via `addByInsert(..., True)` (never `addExistingComponent`)."""
    doc = parent_comp.parentDesign.parentDocument
    if not document_is_saved(doc):
        raise SequenceViolationError(
            "insert_standard_fastener() requires the active document to be saved to a Fusion project first "
            "(linked Standard Components inserts cannot fall back to linked=False or hand-modeling). "
            "Ask the user for 1-time save permission first."
        )

    query: Optional[str] = None
    if isinstance(spec_or_query, dict):
        query = spec_or_query.get("query")
        standard = standard if standard is not None else spec_or_query.get("standard")
        size = size if size is not None else spec_or_query.get("size")
        length_mm = length_mm if length_mm is not None else spec_or_query.get("length_mm")
        kind = kind if kind is not None else spec_or_query.get("kind")
        data_file_id = data_file_id if data_file_id is not None else spec_or_query.get("data_file_id")
    elif spec_or_query is not None:
        query = str(spec_or_query)

    app = adsk.core.Application.get()
    data = getattr(app, "data", None)

    def _resolve_df(cur_entries):
        if data_file_id:
            if data is not None:
                try:
                    found = data.findFileById(data_file_id)
                    if found is not None:
                        return found
                except Exception:
                    pass
            for meta, cand_df in cur_entries:
                if meta.get("data_file_id") == data_file_id:
                    return cand_df
            return None
        matched = [
            (meta, cand_df)
            for meta, cand_df in cur_entries
            if _match_standard_fastener_entry(
                meta,
                query=query,
                standard=standard,
                size=size,
                length_mm=length_mm,
                kind=kind,
            )
        ]
        if matched:
            matched.sort(key=lambda pair: (len(pair[0]["name"]), pair[0]["name"].lower()))
            return matched[0][1]
        return None

    entries = _scan_standard_components_cache(refresh=False)
    df = _resolve_df(entries)
    if df is None:
        entries = _scan_standard_components_cache(refresh=True)
        df = _resolve_df(entries)

    if df is None:
        spec_desc = {
            k: v
            for k, v in (
                ("query", query),
                ("standard", standard),
                ("size", size),
                ("length_mm", length_mm),
                ("kind", kind),
                ("data_file_id", data_file_id),
            )
            if v is not None
        }
        closest = _closest_standard_fasteners(entries, query=query, standard=standard, size=size, kind=kind, limit=6)
        closest_txt = f" Closest cached matches in 'Standard Components': {closest}." if closest else " ('Standard Components' cache is currently empty.)"
        raise MissingStandardFastenerError(
            f"Standard fastener not found in Fusion's 'Standard Components' cache for {spec_desc}.{closest_txt} "
            "Ask the user to choose: (1) insert this fastener once via Fusion's Insert Fastener button to cache it, "
            "(2) pick a cached length/fastener above, or (3) approve a `custom_fastener` waiver for custom/unavailable hardware."
        )

    if transform is None:
        mat = adsk.core.Matrix3D.create()
    elif isinstance(transform, (list, tuple)):
        mat = adsk.core.Matrix3D.create()
        mat.setWithArray(_orthonormalize_rigid_4x4(transform))
    else:
        mat = transform

    # CRITICAL FUSION API RULE: Always insert linked external components via addByInsert(..., True);
    # NEVER call addExistingComponent on a linked external component (causes pose drift!).
    occ = parent_comp.occurrences.addByInsert(df, mat, True)
    if occ is None:
        raise CADRuleError(
            f"insert_standard_fastener() addByInsert(..., linked=True) returned None for '{getattr(df, 'name', data_file_id)}'."
        )
    return occ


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


def _mat4_mul(a: Sequence[float], b: Sequence[float]) -> List[float]:
    """Multiply two row-major 4x4 matrices."""
    out = [0.0] * 16
    for r in range(4):
        r4 = r * 4
        for c in range(4):
            out[r4 + c] = (
                float(a[r4 + 0]) * float(b[0 + c])
                + float(a[r4 + 1]) * float(b[4 + c])
                + float(a[r4 + 2]) * float(b[8 + c])
                + float(a[r4 + 3]) * float(b[12 + c])
            )
    return out


def _mat4_inv_rigid(a: Sequence[float]) -> List[float]:
    """Exact inverse of a row-major 4x4 rigid transform `[R t; 0 1]` -> `[R^T, -R^T t; 0 1]`."""
    r00, r01, r02, tx = float(a[0]), float(a[1]), float(a[2]), float(a[3])
    r10, r11, r12, ty = float(a[4]), float(a[5]), float(a[6]), float(a[7])
    r20, r21, r22, tz = float(a[8]), float(a[9]), float(a[10]), float(a[11])
    return [
        r00, r10, r20, -(r00 * tx + r10 * ty + r20 * tz),
        r01, r11, r21, -(r01 * tx + r11 * ty + r21 * tz),
        r02, r12, r22, -(r02 * tx + r12 * ty + r22 * tz),
        0.0, 0.0, 0.0, 1.0,
    ]


def _normalize_cots_df_info(entry: dict) -> dict:
    """Normalize both nested `entry['data_file']` and flat `data_file_id`/`data_file_name` spec_packet schemas."""
    raw_df = entry.get("data_file")
    if isinstance(raw_df, dict) and (raw_df.get("data_file_id") or raw_df.get("id") or raw_df.get("name")):
        df_info = dict(raw_df)
        if not df_info.get("data_file_id"):
            df_info["data_file_id"] = raw_df.get("id") or entry.get("data_file_id")
        if not df_info.get("name"):
            df_info["name"] = entry.get("data_file_name") or entry.get("component")
        if "version" not in df_info and entry.get("version") is not None:
            df_info["version"] = entry.get("version")
        return df_info
    df_info = {
        "data_file_id": entry.get("data_file_id"),
        "name": entry.get("data_file_name") or entry.get("component"),
    }
    if entry.get("version") is not None:
        df_info["version"] = entry.get("version")
    return df_info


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
    suppress_viewport: bool = True,
    deduplicate: bool = True,
    subassembly_filter: Optional[Sequence[str]] = None,
    max_insertions: Optional[int] = None,
    resume: bool = False,
) -> dict:
    """Replay linked COTS occurrences from `cots_manifest` with `data_file_id` cloud dedup, viewport suppression, optional sub-assembly/batch throttling, and idempotent pose-based resume."""
    doc = parent_comp.parentDesign.parentDocument
    if not document_is_saved(doc):
        raise SequenceViolationError(
            "rehydrate_cots_manifest() requires the destination Clean document to be saved to a Fusion project first."
        )

    overrides = dict(pose_overrides or {})
    skip_set = set(skip_occurrences or ())
    subasm_tokens = tuple(str(t).strip().lower() for t in (subassembly_filter or ()) if str(t).strip())
    max_ins = int(max_insertions) if max_insertions is not None else None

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
        if df is None and (fid or fname):
            # Fallback to Fusion's `Standard Components` project cache for standard fasteners/hardware
            for meta, cand in _scan_standard_components_cache(refresh=False):
                if (fid and meta.get("data_file_id") == fid) or (fname and meta.get("name") == fname):
                    df = cand
                    if fid:
                        _DATAFILE_CACHE[(proj_id, str(fid))] = cand
                    if fname:
                        _DATAFILE_CACHE[(proj_id, str(fname))] = cand
                    break
        return df

    resolver = resolve_data_file or _default_resolve_df

    inserted = []
    unlinked_local_cots = []
    skipped = []
    unresolved_linked = []
    already_present = []
    remaining_indices = []

    occs_coll = parent_comp.occurrences
    can_instance = bool(deduplicate) and hasattr(occs_coll, "addExistingComponent")
    first_by_df: Dict[str, Tuple[Any, List[float]]] = {}
    comp_mode_by_df: Dict[str, str] = {}
    add_by_insert_count = 0
    instanced_count = 0

    # When resuming incremental batches, index existing referenced occurrences by dataFile/component + pose
    existing_pose_pool: List[Tuple[str, str, List[float], Any]] = []
    if resume and hasattr(occs_coll, "count") and hasattr(occs_coll, "item"):
        for oi in range(int(occs_coll.count)):
            ex_o = occs_coll.item(oi)
            try:
                if not bool(getattr(ex_o, "isReferencedComponent", False)):
                    continue
                ex_t = [float(v) for v in ex_o.transform2.asArray()]
                ex_comp = getattr(ex_o, "component", None)
                ex_cname = str(getattr(ex_comp, "name", "") or "").strip().lower()
                ex_df = getattr(getattr(ex_comp, "parentDocument", None), "dataFile", None)
                ex_fid = str(getattr(ex_df, "id", None) or "")
                existing_pose_pool.append((ex_fid, ex_cname, ex_t, ex_o))
                if can_instance and ex_fid and ex_fid not in first_by_df:
                    first_by_df[ex_fid] = (ex_o, ex_t)
            except Exception:
                continue
    used_existing_ids: set = set()

    def _safe_delete_occ(occ_obj) -> None:
        if occ_obj is None:
            return
        try:
            if hasattr(occ_obj, "deleteMe"):
                occ_obj.deleteMe()
        except Exception:
            pass

    def _make_mat(arr: Sequence[float]):
        m = adsk.core.Matrix3D.create()
        m.setWithArray(arr)
        return m

    def _try_instance_from_first(df_key: str, target_arr: List[float]):
        first_occ, first_arr = first_by_df[df_key]
        first_comp = getattr(first_occ, "component", None)
        if first_comp is None:
            return None, None, None
        mode = comp_mode_by_df.get(df_key)
        if mode == "fallback":
            return None, None, None

        def _compensated(m_kind: str) -> List[float]:
            if m_kind == "left":
                return _orthonormalize_rigid_4x4(_mat4_mul(_mat4_inv_rigid(first_arr), target_arr))
            if m_kind == "right":
                return _orthonormalize_rigid_4x4(_mat4_mul(target_arr, _mat4_inv_rigid(first_arr)))
            return target_arr

        cand = None
        try:
            init_mode = mode or "direct"
            cand = occs_coll.addExistingComponent(first_comp, _make_mat(_compensated(init_mode)))
            if not bool(getattr(cand, "isReferencedComponent", False)):
                _safe_delete_occ(cand)
                comp_mode_by_df[df_key] = "fallback"
                return None, None, None
            actual_arr = [float(v) for v in cand.transform2.asArray()]
            t_mm, r_deg = _matrix_pose_delta(target_arr, actual_arr)
            if t_mm <= pose_tol_mm and r_deg <= pose_tol_deg:
                comp_mode_by_df[df_key] = init_mode
                return cand, t_mm, r_deg

            # Detect Fusion external-component transform composition (T1 * M or M * T1) and retry once with compensated_mat
            if mode is None:
                l_mm, l_deg = _matrix_pose_delta(_mat4_mul(first_arr, target_arr), actual_arr)
                r_mm, r_deg2 = _matrix_pose_delta(_mat4_mul(target_arr, first_arr), actual_arr)
                _safe_delete_occ(cand)
                cand = None
                det_tol_mm = max(pose_tol_mm * 5.0, 0.05)
                det_tol_deg = max(pose_tol_deg * 5.0, 0.05)
                detected = None
                if l_mm <= det_tol_mm and l_deg <= det_tol_deg:
                    detected = "left"
                elif r_mm <= det_tol_mm and r_deg2 <= det_tol_deg:
                    detected = "right"
                if detected is not None:
                    cand = occs_coll.addExistingComponent(first_comp, _make_mat(_compensated(detected)))
                    if bool(getattr(cand, "isReferencedComponent", False)):
                        actual2 = [float(v) for v in cand.transform2.asArray()]
                        t2_mm, r2_deg = _matrix_pose_delta(target_arr, actual2)
                        if t2_mm <= pose_tol_mm and r2_deg <= pose_tol_deg:
                            comp_mode_by_df[df_key] = detected
                            return cand, t2_mm, r2_deg
            _safe_delete_occ(cand)
            comp_mode_by_df[df_key] = "fallback"
            return None, None, None
        except Exception:
            _safe_delete_occ(cand)
            comp_mode_by_df[df_key] = "fallback"
            return None, None, None

    # Batch-level viewport suppression via official design.setLightBulbOn(list, bool) with per-entity fallback
    design = getattr(parent_comp, "parentDesign", None)
    suppressed_occs = []
    if suppress_viewport and hasattr(occs_coll, "count") and hasattr(occs_coll, "item"):
        to_hide = [
            occs_coll.item(oi)
            for oi in range(int(occs_coll.count))
            if hasattr(occs_coll.item(oi), "isLightBulbOn") and bool(occs_coll.item(oi).isLightBulbOn)
        ]
        if to_hide:
            suppressed_occs.extend(_set_light_bulb_batch(design, to_hide, False))

    try:
        for idx, entry in enumerate(cots_manifest):
            occ_name = entry.get("occurrence") or entry.get("component") or f"cots_{idx}"
            full_path = entry.get("full_path") or occ_name

            if occ_name in skip_set or full_path in skip_set:
                skipped.append({"index": idx, "occurrence": occ_name, "reason": "skip_occurrences"})
                continue
            if subasm_tokens:
                hay = f"{full_path} {occ_name} {entry.get('component') or ''}".lower()
                if not any(tok in hay for tok in subasm_tokens):
                    skipped.append({"index": idx, "occurrence": occ_name, "reason": "subassembly_filter"})
                    continue
            if filter_fn is not None and not filter_fn(entry):
                skipped.append({"index": idx, "occurrence": occ_name, "reason": "filter_fn"})
                continue
            if not entry.get("is_visible", True):
                skipped.append({"index": idx, "occurrence": occ_name, "reason": "invisible_in_baseline"})
                continue

            is_linked = bool(entry["is_linked"]) if "is_linked" in entry else bool(entry.get("linked", False))
            if not is_linked or entry.get("is_local_fallback", False):
                unlinked_local_cots.append({
                    "index": idx,
                    "occurrence": occ_name,
                    "component": entry.get("component"),
                    "transform2_cm": entry.get("transform2_cm"),
                    "reason": "unlinked_local_cots_rebuild_or_reinsert_manually",
                })
                continue

            df_info = _normalize_cots_df_info(entry)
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
            df_id_raw = getattr(df, "id", None) if not isinstance(df, dict) else df.get("id")
            df_key = str(df_id_raw or df_info.get("data_file_id") or "")

            if resume and existing_pose_pool:
                want_cname = str(entry.get("component") or df_info.get("name") or "").strip().lower()
                matched_ex = None
                for ex_i, (ex_fid, ex_cname, ex_t, ex_o) in enumerate(existing_pose_pool):
                    if ex_i in used_existing_ids:
                        continue
                    id_ok = bool(df_key and ex_fid and df_key == ex_fid)
                    name_ok = bool(want_cname and ex_cname and want_cname == ex_cname)
                    if not (id_ok or name_ok):
                        continue
                    et_mm, er_deg = _matrix_pose_delta(target_arr, ex_t)
                    if et_mm <= pose_tol_mm and er_deg <= pose_tol_deg:
                        used_existing_ids.add(ex_i)
                        matched_ex = ex_o
                        break
                if matched_ex is not None:
                    already_present.append({
                        "index": idx,
                        "baseline_occurrence": occ_name,
                        "occurrence_name": getattr(matched_ex, "name", occ_name),
                    })
                    continue

            if max_ins is not None and len(inserted) >= max_ins:
                remaining_indices.append(idx)
                continue

            occ = None
            t_mm = 0.0
            r_deg = 0.0
            via_instance = False
            if can_instance and df_key and df_key in first_by_df:
                occ, t_mm, r_deg = _try_instance_from_first(df_key, target_arr)
                if occ is not None:
                    via_instance = True
                    instanced_count += 1

            if occ is None:
                mat = _make_mat(target_arr)
                try:
                    occ = occs_coll.addByInsert(df, mat, True)
                except Exception as exc:
                    raise CADRuleError(
                        f"rehydrate_cots_manifest addByInsert(isReferencedComponent=True) failed for '{occ_name}' "
                        f"(data_file={df_info.get('name') or df_key!r}): {exc}. "
                        "Verify the DataFile is accessible from the destination project or Fusion's 'Standard Components' "
                        "library (ordinary cross-project inserts outside 'Standard Components' may be rejected by Fusion API); "
                        "if the source is a configured design, insert via `occurrences.addFromConfiguration(configRow, transform)`."
                    ) from exc
                if occ is None:
                    raise CADRuleError(
                        f"rehydrate_cots_manifest addByInsert(isReferencedComponent=True) returned None for '{occ_name}' "
                        f"(data_file={df_info.get('name') or df_key!r}). "
                        "Verify the DataFile is accessible from the destination project or 'Standard Components', "
                        "or use `occurrences.addFromConfiguration(configRow, transform)` for configured designs."
                    )
                add_by_insert_count += 1
                # Self-assert <= pose_tol_mm & <= pose_tol_deg pose parity!
                actual_arr = [float(v) for v in occ.transform2.asArray()]
                t_mm, r_deg = _matrix_pose_delta(target_arr, actual_arr)
                if t_mm > pose_tol_mm or r_deg > pose_tol_deg:
                    raise CADRuleError(
                        f"rehydrate_cots_manifest pose assertion FAILED for '{occ_name}' (-> '{occ.name}'): "
                        f"delta={t_mm:.4f} mm / {r_deg:.4f} deg exceeds limit ({pose_tol_mm} mm / {pose_tol_deg} deg)."
                    )
                if can_instance and df_key and df_key not in first_by_df:
                    first_by_df[df_key] = (occ, actual_arr)

            hidden_applied = _apply_hidden_child_paths(occ, entry.get("hidden_child_paths") or [])
            if suppress_viewport and hasattr(occ, "isLightBulbOn") and bool(occ.isLightBulbOn):
                suppressed_occs.extend(_set_light_bulb_batch(design, [occ], False))
            inserted.append({
                "index": idx,
                "baseline_occurrence": occ_name,
                "occurrence": occ,
                "occurrence_name": occ.name,
                "pose_err_mm": round(t_mm, 5),
                "pose_err_deg": round(r_deg, 5),
                "override_applied": ov is not None,
                "instanced": via_instance,
                "hidden_children_applied": hidden_applied,
            })
    finally:
        if suppressed_occs:
            _set_light_bulb_batch(design, suppressed_occs, True)

    if unresolved_linked:
        raise CADRuleError(
            f"rehydrate_cots_manifest could not resolve {len(unresolved_linked)} linked DataFile(s): "
            f"{[u['occurrence'] for u in unresolved_linked[:6]]}."
        )

    return {
        "inserted_count": len(inserted),
        "add_by_insert_count": add_by_insert_count,
        "instanced_count": instanced_count,
        "already_present_count": len(already_present),
        "remaining_count": len(remaining_indices),
        "completed": len(remaining_indices) == 0,
        "unlinked_local_count": len(unlinked_local_cots),
        "skipped_count": len(skipped),
        "inserted": inserted,
        "occurrences": [item["occurrence"] for item in inserted],
        "already_present": already_present,
        "remaining_indices": remaining_indices,
        "unlinked_local_cots": unlinked_local_cots,
        "skipped": skipped,
    }


def promote_body_to_component(
    body: adsk.fusion.BRepBody,
    name: Optional[str] = None,
) -> adsk.fusion.Occurrence:
    """Promote a body to a Component (`body.createComponent()`), refusing if any root joint already references it."""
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
    comp = getattr(occ, "component", None)
    if comp is not None:
        for attr in ("joints", "asBuiltJoints", "rigidGroups"):
            coll = getattr(comp, attr, None)
            if coll is not None and int(getattr(coll, "count", 0) or 0) > 0:
                return True
    ch = getattr(occ, "childOccurrences", None)
    if ch is not None:
        for i in range(int(getattr(ch, "count", 0) or 0)):
            if has_internal_joints(ch.item(i)):
                return True
    return False


# Health, clearance & geometry assertions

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
    """Validate sketch solver health, ban `isFixed` cheats on custom entities, and require full constraint."""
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
    """Add fully constrained SketchPoints at `(x_val, y_val)` coordinates in one deferred-solver pass."""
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


def add_hole_points_3d(
    sketch: adsk.fusion.Sketch,
    points_3d_mm: Sequence[tuple],
    design: Optional[adsk.fusion.Design] = None,
) -> list:
    """Project 3D model-space `(x_mm, y_mm, z_mm)` points into `sketch` via `modelToSketchSpace` and constrain them."""
    s2d = _get_shape2d()
    des = design or sketch.parentComponent.parentDesign
    projected_xy = []
    for x_val, y_val, z_val in points_3d_mm:
        xm = s2d.eval_mm(x_val, design=des)
        ym = s2d.eval_mm(y_val, design=des)
        zm = s2d.eval_mm(z_val, design=des)
        p_sk = sketch.modelToSketchSpace(adsk.core.Point3D.create(xm * MM, ym * MM, zm * MM))
        projected_xy.append((round(p_sk.x / MM, 6), round(p_sk.y / MM, 6)))
    return add_hole_points(sketch, projected_xy, design=des)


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

    with edit_sketch(sk):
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
    with edit_sketch(sk):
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
    """Draw a 4-corner rectangular hole pattern on a construction rectangle; returns `(corner_points, circles)`."""
    des = design or sk.parentComponent.parentDesign
    with edit_sketch(sk):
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
    """Draw a fully constrained sweeping circular SketchArc between concentric diameters `d_in_expr` and `d_out_expr`."""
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

    with edit_sketch(sk):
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
    """Assert `min_mm <= measure_min_distance(ent1, ent2) <= max_mm` to prevent zero-clearance welds."""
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


# Semantic face & edge selection

def find_planar_face(
    body: adsk.fusion.BRepBody,
    normal=(0.0, 0.0, 1.0),
    mode: str = "max",
    target_coord_mm: Optional[float] = None,
    near_pt_mm=None,
    tol_dot: float = 0.995,
    coord_tol_mm: float = 0.25,
) -> adsk.fusion.BRepFace:
    """Select a planar BRepFace on `body` matching `normal` (`mode='max'` picks furthest along `normal`)."""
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
    """Compute `(is_concave, [n0, n1])` in one pass with at most one `getNormalAtPoint` per adjacent face."""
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
    """Return True if edge is strictly concave, False if strictly convex, or None if smooth/non-manifold."""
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
    """Return `tangentiallyConnectedEdges` chain from a seed `BRepEdge` or `(body, near_pt_mm)`."""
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
    """Collect edges from `face.loops` (`'outer'|'inner'|'all'`), optionally filtered by convexity."""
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
            tok = _entity_identity_key(e)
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


# Sketches & fx-bound offsets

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
    """Project `source_entity` into `sketch`, offset it, and bind the offset dimension to `offset_expr`."""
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


# Solid modeling verbs (Extrude, Revolve, Mirror, Split, Lip, Holes)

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
    """Compute Positive vs. Negative extrude extent direction toward `target_body`."""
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


def _resolve_extent_direction(
    direction,
    profile,
    op,
    participant_bodies=None,
    sketch_occ: Optional[adsk.fusion.Occurrence] = None,
):
    """Convert `'pos'|'positive'|'+'` or `'neg'|'negative'|'-'` (or None -> auto) to an `ExtentDirections` enum."""
    if direction is None:
        return _auto_cut_direction(profile, op, participant_bodies, sketch_occ)
    if isinstance(direction, str):
        d = direction.strip().lower()
        if d in ("pos", "positive", "+"):
            return adsk.fusion.ExtentDirections.PositiveExtentDirection
        if d in ("neg", "negative", "-"):
            return adsk.fusion.ExtentDirections.NegativeExtentDirection
        raise CADRuleError(
            f"Invalid extrude direction={direction!r}; expected 'pos'/'positive', 'neg'/'negative', or ExtentDirections enum."
        )
    return direction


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
    ext_dir = _resolve_extent_direction(direction, profile, op, participant_bodies, sketch_occ)
    ext_in.setOneSideExtent(
        adsk.fusion.ToEntityExtentDefinition.create(target_face, bool(is_chained)),
        ext_dir,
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
    ext_dir = _resolve_extent_direction(direction, profile, op, participant_bodies, sketch_occ)
    ext_in.setOneSideExtent(
        adsk.fusion.ThroughAllExtentDefinition.create(),
        ext_dir,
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
    symmetric: bool = False,
    full_length: bool = False,
) -> adsk.fusion.ExtrudeFeature:
    """Extrude by an fx expression (accepts 'new'/'join'/'cut'/'intersect' or enum; direction='pos'|'positive'|'neg'|'negative'|'symmetric'|enum; optional taper_angle_expr) and assert health."""
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ext_in = comp.features.extrudeFeatures.createInput(profile, op)
    if start_offset_expr:
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByString(start_offset_expr)
        )
    dir_str = direction.strip().lower() if isinstance(direction, str) else None
    is_sym = bool(symmetric) or (dir_str == "symmetric")
    if is_sym:
        if taper_angle_expr:
            ext_in.setSymmetricExtent(
                adsk.core.ValueInput.createByString(expr),
                bool(full_length),
                adsk.core.ValueInput.createByString(str(taper_angle_expr)),
            )
        else:
            ext_in.setSymmetricExtent(adsk.core.ValueInput.createByString(expr), bool(full_length))
    else:
        ext_dir = _resolve_extent_direction(direction, profile, op, participant_bodies, sketch_occ)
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
    rev_in.setAngleExtent(False, adsk.core.ValueInput.createByString(str(angle_expr)))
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
    """Cut a constant-wall silhouette pocket from `host_face` with optional taper and floor fillet."""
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


def _unwrap_loft_profiles(profiles) -> list:
    """Flatten ObjectCollection / duck-typed collections / sequences into individual Profile/section entities."""
    out: list = []
    oc_cls = getattr(getattr(adsk, "core", None), "ObjectCollection", None)

    def _visit(item) -> None:
        if item is None:
            return
        if isinstance(item, (list, tuple)):
            for sub in item:
                _visit(sub)
            return
        if oc_cls is not None and isinstance(item, oc_cls):
            for i in range(int(item.count)):
                _visit(item.item(i))
            return
        otype = str(getattr(item, "objectType", "") or "")
        is_fusion_section = any(
            tok in otype for tok in ("Profile", "BRepFace", "Path", "SketchPoint", "ConstructionPoint")
        )
        if not is_fusion_section and hasattr(item, "count") and callable(getattr(item, "item", None)):
            if not (hasattr(item, "profileLoops") or hasattr(item, "areaProperties") or hasattr(item, "geometry")):
                for i in range(int(item.count)):
                    _visit(item.item(i))
                return
        out.append(item)

    if isinstance(profiles, (list, tuple)):
        for p in profiles:
            _visit(p)
    else:
        _visit(profiles)
    return out


def loft_profiles(
    comp: adsk.fusion.Component,
    profiles: Sequence,
    operation=None,
    is_solid: bool = True,
    guide_rails: Optional[Sequence] = None,
    centerline=None,
    name: Optional[str] = None,
) -> adsk.fusion.LoftFeature:
    """Create a guarded LoftFeature across 2+ profiles (unwrapping ObjectCollections/sequences cleanly)."""
    flat_profiles = _unwrap_loft_profiles(profiles)
    if len(flat_profiles) < 2:
        raise CADRuleError(f"loft_profiles requires at least 2 profiles; got {len(flat_profiles)}.")
    op = _resolve_operation(operation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    loft_in = comp.features.loftFeatures.createInput(op)
    loft_in.isSolid = bool(is_solid)
    for p in flat_profiles:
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


def _occ_identity_key(occ) -> tuple:
    return _entity_identity_key(occ)


def _iter_occ_collection(coll):
    if coll is None:
        return
    if hasattr(coll, "count") and hasattr(coll, "item"):
        for i in range(int(coll.count)):
            yield coll.item(i)
    elif isinstance(coll, (list, tuple, set)):
        for item in coll:
            yield item


def _is_cots_occurrence_entity(ent) -> bool:
    """Return True when `ent` is an Occurrence whose component is referenced or tagged `local_cots_fallback`."""
    if ent is None:
        return False
    if getattr(ent, "component", None) is None and not hasattr(ent, "isReferencedComponent"):
        return False
    return bool(_is_cots_occ(ent))


def _find_new_mirrored_occurrences(parent_comp, feat, before_keys: set) -> list:
    new_occs = []
    seen = set(before_keys)
    for src in (
        getattr(parent_comp, "occurrences", None),
        getattr(feat, "resultOccurrences", None),
        getattr(feat, "occurrences", None),
    ):
        for o in _iter_occ_collection(src):
            k = _occ_identity_key(o)
            if k not in seen:
                seen.add(k)
                new_occs.append(o)
    return new_occs


def _tag_occ_tree_local_cots(occ, reason: str, _seen_comps: Optional[set] = None) -> List[str]:
    """Recursively tag every component in `occ`'s occurrence subtree with `local_cots_fallback`."""
    if _seen_comps is None:
        _seen_comps = set()
    tagged: List[str] = []
    comp = getattr(occ, "component", None)
    if comp is not None:
        ckey = _entity_identity_key(comp)
        if ckey not in _seen_comps:
            _seen_comps.add(ckey)
            if getattr(comp, "attributes", None) is not None:
                tag_component(comp, "local_cots_fallback", reason)
                tagged.append(str(getattr(comp, "name", "")))
    for child in _iter_occ_collection(getattr(occ, "childOccurrences", None)):
        tagged.extend(_tag_occ_tree_local_cots(child, reason, _seen_comps))
    return tagged


def mirror_features(
    comp: adsk.fusion.Component,
    entities: Sequence,
    mirror_plane,
    name: Optional[str] = None,
    combine_bodies: bool = True,
) -> adsk.fusion.MirrorFeature:
    """Atomically mirror bodies, occurrences, or a feature group (auto-tagging mirrored COTS copies with `local_cots_fallback`)."""
    ent_list = list(entities)
    has_cots_occ = any(_is_cots_occurrence_entity(ent) for ent in ent_list)
    before_keys = (
        {_occ_identity_key(o) for o in _iter_occ_collection(getattr(comp, "occurrences", None))}
        if has_cots_occ
        else set()
    )
    col = adsk.core.ObjectCollection.create()
    for ent in ent_list:
        col.add(ent)
    m_in = comp.features.mirrorFeatures.createInput(col, mirror_plane)
    try:
        m_in.isCombine = combine_bodies
    except Exception:
        pass
    feat = comp.features.mirrorFeatures.add(m_in)
    if name:
        feat.name = name
    feat = assert_healthy(feat, name)
    if has_cots_occ:
        reason = f"Mirrored COTS via {name or getattr(feat, 'name', 'MirrorFeature')}"
        seen_comps: set = set()
        for new_occ in _find_new_mirrored_occurrences(comp, feat, before_keys):
            _tag_occ_tree_local_cots(new_occ, reason, seen_comps)
    return feat


def mirror_cots_occurrence(
    parent_comp: adsk.fusion.Component,
    occ: adsk.fusion.Occurrence,
    mirror_plane,
    name: Optional[str] = None,
    reason: str = "Mirrored COTS sub-assembly",
) -> adsk.fusion.MirrorFeature:
    """Mirror a COTS occurrence and recursively tag every newly created mirrored component with `local_cots_fallback`."""
    before_keys = {_occ_identity_key(o) for o in _iter_occ_collection(getattr(parent_comp, "occurrences", None))}
    col = adsk.core.ObjectCollection.create()
    col.add(occ)
    m_in = parent_comp.features.mirrorFeatures.createInput(col, mirror_plane)
    feat = parent_comp.features.mirrorFeatures.add(m_in)
    if name:
        feat.name = name
    feat = assert_healthy(feat, name)
    seen_comps: set = set()
    for new_occ in _find_new_mirrored_occurrences(parent_comp, feat, before_keys):
        _tag_occ_tree_local_cots(new_occ, reason, seen_comps)
    return feat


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


# Process-aware DFM-guarded Fillets, Chamfers, & Interlocking Lips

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

    def _norm_tokens(*vals):
        out = set()
        for v in vals:
            if not v:
                continue
            s = str(v).strip().lower()
            if s:
                out.add(s)
                head = s.split(":", 1)[0].strip()
                if head:
                    out.add(head)
        return out

    targets = _norm_tokens(getattr(comp, "name", None), getattr(body, "name", None))
    overrides = brief.get("strict_1to1_overrides")
    if isinstance(overrides, dict):
        for k in overrides.keys():
            if _norm_tokens(k) & targets:
                return
    elif isinstance(overrides, (list, tuple, set)):
        for ov in overrides:
            if isinstance(ov, str):
                s = ov.strip().lower()
                head = s.split(":", 1)[0].strip()
                if s in targets or head in targets:
                    return
            elif isinstance(ov, dict):
                if _norm_tokens(ov.get("part"), ov.get("name"), ov.get("component")) & targets:
                    return
    spec = _part_spec(design, body) or _part_spec(design, comp)
    if not spec:
        return
    proc = spec.get("process")
    if proc == "fdm" and bool(spec.get("waive_fdm_overhangs", False)):
        return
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



from _sdk_blends import (
    _BLEND_DIAG_MAX_TRIALS,
    _BLEND_DIAG_MAX_WALL_S,
    _BLEND_DIAG_SIZE_ITERS,
    _BLEND_DIAG_FLOOR_MM,
    _SIZE_LITERAL_RE,
    _UNIT_TO_MM,
    _SURFACE_TYPE_NAMES_DEFAULT,
    _BlendRollbackError,
    _BlendDiagBudget,
    _comp_timeline,
    _timeline_count_safe,
    _is_direct_modeling_design,
    _delete_trial_feature,
    _run_blend_trial,
    _doc_default_length_unit,
    _eval_size_expr_mm,
    _surface_type_name,
    _describe_edge_for_diag,
    _bisect_failing_edges,
    _binary_search_max_size_mm,
    _build_enriched_exception,
    _diagnose_blend_failure,
    _validate_fillet_radius_expr,
    apply_fillet,
    apply_rule_fillet,
    _resolve_chamfer_corner_type,
    _edge_needs_chamfer_flip,
    _normalize_ref_normal,
    _validate_chamfer_expr,
    apply_chamfer,
)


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
    """Apply fx-parameterized `OffsetFaces` (<= 1.0 mm) for mating-lip clearances."""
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
    """Carve an interlocking alignment lip via Combine Cut + fx-bound `OffsetFaces` clearance."""
    faces_before = female_body.faces
    before_tokens = {_entity_identity_key(faces_before.item(i)) for i in range(faces_before.count)}
    cb = combine_cut_keep_tools(comp, female_body, [male_body], name=f"CB_{name_prefix}_Cut")
    faces_after = female_body.faces
    new_faces = []
    for i in range(faces_after.count):
        f = faces_after.item(i)
        if _entity_identity_key(f) not in before_tokens:
            new_faces.append(f)
    if not new_faces:
        raise CADRuleError(
            f"add_interlocking_lip('{name_prefix}'): Combine Cut created 0 new pocket faces on '{female_body.name}'. "
            "Verify male lip overlaps female_body before calling add_interlocking_lip."
        )
    of = offset_faces_param(comp, new_faces, clr_param_name, sign=-1, name=f"OF_{name_prefix}_Clr")
    return cb, of


# Native HoleFeature wrappers (direction & volume-drop verified)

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


def _is_flat_tip_angle_expr(expr: str) -> bool:
    s = str(expr).strip().lower().replace("°", " deg")
    return bool(re.fullmatch(r"180(?:\.0+)?\s*(?:deg)?", s))


def _apply_hole_tip_angle(h_in, tip_angle_expr: Optional[str] = None, flat_bottom: bool = False) -> None:
    is_flat_req = bool(flat_bottom and not tip_angle_expr) or (
        tip_angle_expr is not None and _is_flat_tip_angle_expr(str(tip_angle_expr))
    )
    eff_tip = "180 deg" if (flat_bottom and not tip_angle_expr) else tip_angle_expr
    if eff_tip is None:
        return
    try:
        h_in.tipAngle = adsk.core.ValueInput.createByString(str(eff_tip))
    except Exception as exc:
        if not is_flat_req:
            raise
        try:
            h_in.tipAngle = adsk.core.ValueInput.createByString("179.9 deg")
        except Exception as fb_exc:
            warnings.warn(
                f"HoleFeatureInput.tipAngle rejected flat-bottom '{eff_tip}' ({exc}) and fallback '179.9 deg' ({fb_exc}); "
                "leaving default drill tip angle.",
                UserWarning,
                stacklevel=2,
            )


def _apply_hole_extent(
    h_in,
    *,
    depth_expr: Optional[str] = None,
    to_face=None,
    match_shape: bool = True,
    drill_dir_xyz=None,
) -> None:
    if to_face is not None:
        if drill_dir_xyz is not None:
            dh = adsk.core.Vector3D.create(*[float(v) for v in drill_dir_xyz])
            dh.normalize()
            h_in.setOneSideToExtent(to_face, bool(match_shape), dh)
        else:
            h_in.setOneSideToExtent(to_face, bool(match_shape))
    elif depth_expr:
        h_in.setDistanceExtent(adsk.core.ValueInput.createByString(depth_expr))
    else:
        h_in.setAllExtent(adsk.fusion.ExtentDirections.PositiveExtentDirection)


def add_simple_holes(
    comp: adsk.fusion.Component,
    sketch_points: Sequence[adsk.fusion.SketchPoint],
    hole_dia_expr: str,
    depth_expr: Optional[str] = None,
    name: Optional[str] = None,
    participant_bodies=None,
    drill_dir_xyz=None,
    tip_angle_expr: Optional[str] = None,
    flat_bottom: bool = False,
    to_face=None,
    match_shape: bool = True,
) -> adsk.fusion.HoleFeature:
    """Create a native simple HoleFeature and verify it actually removes material."""
    pts = _as_collection(sketch_points)
    bodies = list(participant_bodies) if participant_bodies else []
    before_vol = sum(b.volume for b in bodies)
    h_in = comp.features.holeFeatures.createSimpleInput(adsk.core.ValueInput.createByString(hole_dia_expr))
    h_in.setPositionBySketchPoints(pts)
    _apply_hole_extent(
        h_in,
        depth_expr=depth_expr,
        to_face=to_face,
        match_shape=match_shape,
        drill_dir_xyz=drill_dir_xyz,
    )
    _apply_hole_tip_angle(h_in, tip_angle_expr=tip_angle_expr, flat_bottom=flat_bottom)
    if drill_dir_xyz is not None and sketch_points and to_face is None:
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
    tip_angle_expr: Optional[str] = None,
    flat_bottom: bool = False,
    to_face=None,
    match_shape: bool = True,
) -> adsk.fusion.HoleFeature:
    """Create a native counterbored `HoleFeature`, verifying material removal and FDM head clearance."""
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
    _apply_hole_extent(
        h_in,
        depth_expr=depth_expr,
        to_face=to_face,
        match_shape=match_shape,
        drill_dir_xyz=drill_dir_xyz,
    )
    _apply_hole_tip_angle(h_in, tip_angle_expr=tip_angle_expr, flat_bottom=flat_bottom)
    if drill_dir_xyz is not None and sketch_points and to_face is None:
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
    """Normalize ISO metric designation (e.g. `'M3x0.5'`/`'M3'`) to `(size_str, designation_str, tap_drill_expr)`."""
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
    """Apply a native parametric ISO Metric `ThreadFeature` to one or more cylindrical faces."""
    faces_col = _as_collection(cyl_faces)
    if faces_col.count == 0:
        raise CADRuleError(f"add_thread('{name or designation}') received 0 cylindrical faces.")
    size_str, desig, _ = _parse_iso_metric_designation(designation)
    if not bool(is_internal):
        try:
            nom_d_mm = float(size_str)
        except (TypeError, ValueError):
            nom_d_mm = None
        if nom_d_mm is not None and nom_d_mm <= 12.0 and not _has_comp_tag(comp, "custom_fastener"):
            raise CADRuleError(
                f"add_thread('{name or desig}') blocked external metric thread {desig} (<= M12) on component "
                f"'{getattr(comp, 'name', '')}': standard fasteners must come from Fusion's 'Standard Components' "
                "library via `sdk.insert_standard_fastener(...)` instead of hand-modeling. "
                "For genuinely custom threaded parts/studs, tag the component first via "
                "`sdk.tag_component(comp, 'custom_fastener', reason)`."
            )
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
    tip_angle_expr: Optional[str] = None,
    flat_bottom: bool = False,
    to_face=None,
    match_shape: bool = True,
) -> Tuple[adsk.fusion.HoleFeature, adsk.fusion.ThreadFeature]:
    """Drill ISO tap-drill holes at `sketch_points` and apply native `ThreadFeature`; returns `(hole_feat, thread_feat)`."""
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
        tip_angle_expr=tip_angle_expr,
        flat_bottom=flat_bottom,
        to_face=to_face,
        match_shape=match_shape,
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


# Assembly, Hardware Ownership, Kinematics, Sweeps, & Stress Testing

def offset_plane(
    comp: adsk.fusion.Component,
    base_plane,
    offset_expr: str,
    name: Optional[str] = None,
) -> adsk.fusion.ConstructionPlane:
    """Create a named offset ConstructionPlane driven by a string expression (prefer Origin/Master Datums/start_offset_expr first)."""
    inp = comp.constructionPlanes.createInput()
    inp.setByOffset(base_plane, adsk.core.ValueInput.createByString(str(offset_expr)))
    pl = comp.constructionPlanes.add(inp)
    if name:
        pl.name = name
    assert_healthy(pl, name or "OffsetPlane")
    return pl


def purge_part(
    design: adsk.fusion.Design,
    part_name: str,
    *,
    group_name: Optional[str] = None,
    parent_comp: Optional[Any] = None,
) -> dict:
    """Idempotently remove a custom part's TimelineGroup, component timeline orphans, dangling joints, and Occurrence(s)."""
    import re
    root = design.rootComponent
    tl = design.timeline
    target_parent = parent_comp if parent_comp is not None else root
    grp_names = {str(part_name)}
    if group_name:
        grp_names.add(str(group_name))

    # Separator-aware regex (space is PART of Fusion component names like "Handle Bar"!) so purging "Handle" never deletes "Handle Bar".
    name_pat = re.compile(r"(?:^|[_:/])" + re.escape(str(part_name)) + r"(?:$|[_:/])")

    # Count total occurrences across the ENTIRE assembly (including sub-assemblies via allOccurrences)
    # so shared components instanced inside sub-assemblies aren't stripped when purging a single occurrence!
    comp_total_refs: Dict[str, int] = {}
    all_occs_coll = getattr(root, "allOccurrences", None)
    if all_occs_coll is not None and hasattr(all_occs_coll, "count"):
        for oi in range(all_occs_coll.count):
            oc_all = all_occs_coll.item(oi)
            ctok = _safe_entity_token(getattr(oc_all, "component", None))
            if ctok:
                comp_total_refs[ctok] = comp_total_refs.get(ctok, 0) + 1
    else:
        for oi in range(target_parent.occurrences.count):
            oc_all = target_parent.occurrences.item(oi)
            ctok = _safe_entity_token(getattr(oc_all, "component", None))
            if ctok:
                comp_total_refs[ctok] = comp_total_refs.get(ctok, 0) + 1

    comp_target_refs: Dict[str, int] = {}
    target_occ_tokens = set()
    for oi in range(target_parent.occurrences.count):
        oc = target_parent.occurrences.item(oi)
        ctok = _safe_entity_token(getattr(oc, "component", None))
        if getattr(oc.component, "name", None) == part_name or getattr(oc, "name", "").split(":")[0] == part_name:
            otok = _safe_entity_token(oc)
            if otok:
                target_occ_tokens.add(otok)
            if ctok:
                comp_target_refs[ctok] = comp_target_refs.get(ctok, 0) + 1

    # Only delete component-level features when ALL occurrences of that component are being purged.
    target_comp_tokens = {
        tok for tok, cnt in comp_target_refs.items()
        if comp_total_refs.get(tok, 0) <= cnt
    }
    errors: List[str] = []

    deleted_groups = []
    tgs = getattr(tl, "timelineGroups", None)
    if tgs is not None:
        for gi in range(tgs.count - 1, -1, -1):
            g = tgs.item(gi)
            if getattr(g, "name", None) in grp_names:
                gname = str(getattr(g, "name", ""))
                try:
                    if not g.isCollapsed:
                        g.isCollapsed = True
                except Exception:
                    pass
                try:
                    g.deleteMe(True)
                    deleted_groups.append(gname)
                except Exception as exc:
                    errors.append(f"group:{gname}: {exc}")

    # Clean up dangling Joints / AsBuiltJoints across root, parent_comp, and sub-assemblies referencing any purged occurrence.
    deleted_joints = []
    if target_occ_tokens:
        joint_owner_comps = []
        seen_owner_keys = set()

        def _add_owner_comp(c):
            if c is None:
                return
            ck = _safe_entity_token(c) or id(c)
            if ck not in seen_owner_keys:
                seen_owner_keys.add(ck)
                joint_owner_comps.append(c)

        _add_owner_comp(root)
        _add_owner_comp(target_parent)
        all_comps = getattr(design, "allComponents", None)
        if all_comps is not None and hasattr(all_comps, "count"):
            for ci in range(all_comps.count):
                _add_owner_comp(all_comps.item(ci))
        seen_deleted_joint_keys = set()
        for owner_comp in joint_owner_comps:
            for jattr in ("joints", "asBuiltJoints"):
                jcoll = getattr(owner_comp, jattr, None)
                if jcoll is None or not hasattr(jcoll, "count"):
                    continue
                for ji in range(jcoll.count - 1, -1, -1):
                    jt = jcoll.item(ji)
                    try:
                        o1 = getattr(jt, "occurrenceOne", None)
                        o2 = getattr(jt, "occurrenceTwo", None)
                        t1 = _safe_entity_token(o1)
                        t2 = _safe_entity_token(o2)
                        n1 = _safe_entity_token(getattr(o1, "nativeObject", None)) if o1 is not None else None
                        n2 = _safe_entity_token(getattr(o2, "nativeObject", None)) if o2 is not None else None
                        if (
                            (t1 in target_occ_tokens)
                            or (t2 in target_occ_tokens)
                            or (n1 in target_occ_tokens)
                            or (n2 in target_occ_tokens)
                        ):
                            jk = _safe_entity_token(jt) or id(jt)
                            if jk in seen_deleted_joint_keys:
                                continue
                            seen_deleted_joint_keys.add(jk)
                            jname = str(getattr(jt, "name", ""))
                            jt.deleteMe()
                            deleted_joints.append(jname)
                    except Exception as exc:
                        errors.append(f"joint:{getattr(jt, 'name', '')}: {exc}")

    deleted_orphans = []
    for ti in range(tl.count - 1, -1, -1):
        it = tl.item(ti)
        if getattr(it, "isGroup", False):
            continue
        ent = None
        try:
            ent = it.entity
        except Exception:
            ent = None
        belongs = False
        belongs_other_comp = False
        if ent is not None:
            pcomp = getattr(ent, "parentComponent", None) or getattr(ent, "component", None)
            ptok = _safe_entity_token(pcomp)
            if ptok and ptok in target_comp_tokens:
                belongs = True
            elif ptok and ptok not in target_comp_tokens:
                belongs_other_comp = True
        hs = int(getattr(it, "healthState", 0) or 0)
        iname = str(getattr(it, "name", "") or "")
        is_named_orphan = (
            (not belongs_other_comp)
            and (hs not in (0, 3))
            and bool(name_pat.search(iname))
            and (getattr(it, "parentGroup", None) is None)
        )
        if belongs or is_named_orphan:
            try:
                if ent is not None and hasattr(ent, "deleteMe"):
                    ent.deleteMe()
                    deleted_orphans.append(iname)
                elif hasattr(it, "deleteMe"):
                    it.deleteMe()
                    deleted_orphans.append(iname)
            except Exception as exc:
                errors.append(f"orphan:{iname}: {exc}")

    deleted_occs = []
    for oi in range(target_parent.occurrences.count - 1, -1, -1):
        oc = target_parent.occurrences.item(oi)
        if getattr(oc.component, "name", None) == part_name or getattr(oc, "name", "").split(":")[0] == part_name:
            oname = str(getattr(oc, "name", ""))
            try:
                oc.deleteMe()
                deleted_occs.append(oname)
            except Exception as exc:
                errors.append(f"occ:{oname}: {exc}")

    remaining_unhealthy = [
        u for u in unhealthy_timeline_items(design)
        if name_pat.search(str(u.get("name", "")))
    ]
    return {
        "purged": len(errors) == 0,
        "part": part_name,
        "deleted_groups": deleted_groups,
        "deleted_joints": deleted_joints,
        "deleted_orphans": deleted_orphans,
        "deleted_occs": deleted_occs,
        "remaining_unhealthy": remaining_unhealthy,
        "errors": errors,
    }


def safe_group_timeline(
    design_or_tl,
    start_idx: int,
    end_idx: int,
    name: str,
    collapse: bool = True,
    merge_existing: bool = False,
):
    """Create a named `TimelineGroup` over `[start_idx, end_idx]`, optionally merging with a preceding same-named group."""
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
            try:
                grp_idx = getattr(prev_grp, "index", None)
            except Exception:
                grp_idx = None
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


def ensure_proxy(ent: Any, occ: Optional[adsk.fusion.Occurrence]) -> Any:
    """Return `ent` in the assembly context of `occ` (unchanged if `occ` is None or already matching).

    Raises `CADRuleError` if `ent` already belongs to a different assembly context or cannot be proxied.
    """
    if occ is None:
        return ent
    if ent is None:
        raise CADRuleError("ensure_proxy requires a non-None entity when occurrence is provided.")
    cur_ctx = _safe_assembly_context(ent)
    if cur_ctx is not None:
        if _same_entity(cur_ctx, occ):
            return ent
        raise CADRuleError(
            f"ensure_proxy: entity '{_safe_entity_label(ent)}' already belongs to assemblyContext "
            f"'{_safe_entity_label(cur_ctx)}', which differs from target occurrence '{_safe_entity_label(occ)}'. "
            "Pass the native entity or the matching occurrence."
        )
    create_fn = getattr(ent, "createForAssemblyContext", None)
    if not callable(create_fn):
        raise CADRuleError(
            f"ensure_proxy: entity '{_safe_entity_label(ent)}' does not support createForAssemblyContext(occ)."
        )
    try:
        proxy = create_fn(occ)
    except Exception as exc:
        raise CADRuleError(
            f"ensure_proxy: createForAssemblyContext('{_safe_entity_label(occ)}') failed for "
            f"'{_safe_entity_label(ent)}': {exc}"
        ) from exc
    if proxy is None:
        raise CADRuleError(
            f"ensure_proxy: createForAssemblyContext('{_safe_entity_label(occ)}') returned None for "
            f"'{_safe_entity_label(ent)}' (entity may belong to a different component)."
        )
    return proxy


def _is_nested_occurrence(occ: Any) -> bool:
    """Return True if `occ` is a nested occurrence rather than a direct child of rootComponent."""
    if _safe_assembly_context(occ) is not None:
        return True
    try:
        fp = getattr(occ, "fullPathName", None)
        if isinstance(fp, str) and "+" in fp:
            return True
    except Exception:
        pass
    try:
        src = getattr(occ, "sourceComponent", None)
        if src is not None:
            des = getattr(src, "parentDesign", None)
            root = getattr(des, "rootComponent", None) if des is not None else None
            if root is not None and not _same_entity(src, root):
                return True
    except Exception:
        pass
    return False


def set_grounded(occ: adsk.fusion.Occurrence, grounded: bool = True) -> str:
    """Ground or unground `occ` (`isGrounded` for top-level occurrences, `isGroundToParent` for nested ones).

    Returns the property name that was set (`'isGrounded'` or `'isGroundToParent'`).
    """
    if occ is None:
        raise CADRuleError("set_grounded requires a non-None occurrence.")
    val = bool(grounded)
    if _is_nested_occurrence(occ):
        occ.isGroundToParent = val
        return "isGroundToParent"
    occ.isGrounded = val
    return "isGrounded"


def _entity_parent_component(ent: Any) -> Any:
    for attr in ("body", "parentSketch"):
        try:
            owner = getattr(ent, attr, None)
            if owner is not None:
                pc = getattr(owner, "parentComponent", None)
                if pc is not None:
                    return pc
        except Exception:
            pass
    for attr in ("parentComponent", "component"):
        try:
            pc = getattr(ent, attr, None)
            if pc is not None:
                return pc
        except Exception:
            pass
    return None


def _normalize_entity_proxy_if_applicable(ent: Any, occ: Optional[adsk.fusion.Occurrence]) -> Any:
    if ent is None or occ is None:
        return ent
    if _safe_assembly_context(ent) is not None or callable(getattr(ent, "createForAssemblyContext", None)):
        return ensure_proxy(ent, occ)
    return ent


def _normalize_pivot_for_occs(
    ent: Any,
    occ1: Optional[adsk.fusion.Occurrence],
    occ2: Optional[adsk.fusion.Occurrence],
    root: Any = None,
) -> Any:
    if ent is None:
        return None
    cur_ctx = _safe_assembly_context(ent)
    if cur_ctx is not None:
        if occ1 is not None and _same_entity(cur_ctx, occ1):
            return ensure_proxy(ent, occ1)
        if occ2 is not None and _same_entity(cur_ctx, occ2):
            return ensure_proxy(ent, occ2)
        raise CADRuleError(
            f"Pivot geometry '{_safe_entity_label(ent)}' belongs to assemblyContext "
            f"'{_safe_entity_label(cur_ctx)}', which matches neither '{_safe_entity_label(occ1)}' "
            f"nor '{_safe_entity_label(occ2)}'."
        )
    if not callable(getattr(ent, "createForAssemblyContext", None)):
        return ent
    ent_comp = _entity_parent_component(ent)
    if ent_comp is not None:
        if root is not None and _same_entity(ent_comp, root):
            return ent
        c1 = getattr(occ1, "component", None) if occ1 is not None else None
        if c1 is not None and _same_entity(ent_comp, c1):
            return ensure_proxy(ent, occ1)
        c2 = getattr(occ2, "component", None) if occ2 is not None else None
        if c2 is not None and _same_entity(ent_comp, c2):
            return ensure_proxy(ent, occ2)
    for cand in (occ1, occ2):
        if cand is None:
            continue
        try:
            return ensure_proxy(ent, cand)
        except CADRuleError:
            continue
    return ent


def _joint_geom_entity(jg: Any) -> Any:
    """Resolve the underlying BRep/Sketch entity from a `JointGeometry` or `JointOrigin`."""
    if jg is None:
        return None
    cur = jg
    for _ in range(2):
        for attr in ("entityOne", "curve"):
            try:
                val = getattr(cur, attr, None)
                if val is not None:
                    return val
            except Exception:
                pass
        try:
            inner = getattr(cur, "geometry", None)
        except Exception:
            inner = None
        if inner is None or inner is cur:
            return None
        cur = inner
    return None


_MOTION_TYPE_SUFFIX = {
    "rigid": "RigidJointMotion",
    "revolute": "RevoluteJointMotion",
    "cylindrical": "CylindricalJointMotion",
    "slider": "SliderJointMotion",
}


def _joint_motion_matches(joint: Any, motion: str) -> bool:
    """Fail-closed check that `joint.jointMotion.objectType` matches `motion`."""
    want = _MOTION_TYPE_SUFFIX.get(motion)
    if not want:
        return False
    try:
        jm = getattr(joint, "jointMotion", None)
    except Exception:
        return False
    if jm is None:
        return False
    try:
        ot = str(getattr(jm, "objectType", "") or "")
    except Exception:
        return False
    if not ot:
        return False
    return ot.endswith(want)


def _is_joint_reusable(obj: Any) -> bool:
    if obj is None:
        return False
    try:
        if bool(getattr(obj, "isSuppressed", False)):
            return False
        if not bool(getattr(obj, "isValid", True)):
            return False
        holder = obj if hasattr(obj, "healthState") else getattr(obj, "timelineObject", None)
        if holder is not None:
            healthy = getattr(
                getattr(getattr(adsk, "fusion", None), "FeatureHealthStates", None),
                "HealthyFeatureHealthState",
                0,
            )
            if getattr(holder, "healthState", healthy) != healthy:
                return False
    except Exception:
        return False
    return True


def _find_existing_joint(
    parent_comp: Any,
    occ_a: Any,
    occ_b: Any,
    geom_a: Any,
    geom_b: Any,
    *,
    motion: str = "rigid",
) -> Any:
    jcoll = getattr(parent_comp, "joints", None)
    if jcoll is None:
        return None
    target_pair = (
        frozenset((_entity_identity_key(occ_a), _entity_identity_key(occ_b)))
        if (occ_a is not None and occ_b is not None)
        else None
    )
    for j in _iter_occ_collection(jcoll):
        if not _is_joint_reusable(j):
            continue
        if not _joint_motion_matches(j, motion):
            continue
        e1 = _joint_geom_entity(getattr(j, "geometryOrOriginOne", None))
        e2 = _joint_geom_entity(getattr(j, "geometryOrOriginTwo", None))
        jo1 = getattr(j, "occurrenceOne", None) or _safe_assembly_context(e1)
        jo2 = getattr(j, "occurrenceTwo", None) or _safe_assembly_context(e2)
        if target_pair is not None:
            if jo1 is None or jo2 is None:
                continue
            if frozenset((_entity_identity_key(jo1), _entity_identity_key(jo2))) != target_pair:
                continue
        if geom_a is not None or geom_b is not None:
            if geom_a is None or geom_b is None or e1 is None or e2 is None:
                continue
            if (
                (_same_geometry_entity(e1, geom_a) and _same_geometry_entity(e2, geom_b))
                or (_same_geometry_entity(e1, geom_b) and _same_geometry_entity(e2, geom_a))
            ):
                return j
            continue
        if target_pair is not None and jo1 is not None and jo2 is not None:
            return j
    return None


def _find_existing_as_built_joint(
    root: Any,
    occ1: Any,
    occ2: Any,
    motion: str,
    pivot_edge: Any = None,
) -> Any:
    ab_coll = getattr(root, "asBuiltJoints", None)
    if ab_coll is None or occ1 is None or occ2 is None:
        return None
    target_pair = frozenset((_entity_identity_key(occ1), _entity_identity_key(occ2)))
    for j in _iter_occ_collection(ab_coll):
        if not _is_joint_reusable(j):
            continue
        if not _joint_motion_matches(j, motion):
            continue
        jo1 = getattr(j, "occurrenceOne", None)
        jo2 = getattr(j, "occurrenceTwo", None)
        if jo1 is None or jo2 is None:
            continue
        if frozenset((_entity_identity_key(jo1), _entity_identity_key(jo2))) != target_pair:
            continue
        if pivot_edge is not None:
            existing_ent = _joint_geom_entity(getattr(j, "geometry", None))
            if existing_ent is None or not _same_geometry_entity(existing_ent, pivot_edge):
                continue
        return j
    return None


def _apply_joint_rotation_limits(
    joint: Any,
    motion: str,
    min_deg: Optional[float],
    max_deg: Optional[float],
) -> bool:
    if motion not in ("revolute", "cylindrical") or (min_deg is None and max_deg is None):
        return True
    fusion_mod = getattr(adsk, "fusion", None) if adsk is not None else None
    jm_cls = (
        getattr(fusion_mod, "RevoluteJointMotion", None)
        if motion == "revolute"
        else getattr(fusion_mod, "CylindricalJointMotion", None)
    )
    jm = getattr(joint, "jointMotion", None)
    rm = jm_cls.cast(jm) if (jm_cls is not None and hasattr(jm_cls, "cast")) else jm
    if rm is None:
        return False
    rl = getattr(rm, "rotationLimits", None)
    if rl is None:
        return False
    if min_deg is not None:
        want_min = math.radians(min_deg)
        rl.isMinimumValueEnabled = True
        rl.minimumValue = want_min
        if not bool(rl.isMinimumValueEnabled) or abs(float(rl.minimumValue) - want_min) > 1e-6:
            return False
    if max_deg is not None:
        want_max = math.radians(max_deg)
        rl.isMaximumValueEnabled = True
        rl.maximumValue = want_max
        if not bool(rl.isMaximumValueEnabled) or abs(float(rl.maximumValue) - want_max) > 1e-6:
            return False
    return True


def _find_existing_rigid_group(root: Any, unique_occs: Sequence[Any]) -> Any:
    rg_coll = getattr(root, "rigidGroups", None)
    if rg_coll is None:
        return None
    target_keys = frozenset(_entity_identity_key(o) for o in unique_occs)
    for rg in _iter_occ_collection(rg_coll):
        if not _is_joint_reusable(rg):
            continue
        rg_occs = [o for o in _iter_occ_collection(getattr(rg, "occurrences", None)) if o is not None]
        if not rg_occs:
            continue
        if frozenset(_entity_identity_key(o) for o in rg_occs) == target_keys:
            return rg
    return None


def mate_coaxial_rigid(
    parent_comp: adsk.fusion.Component,
    moving_occ: adsk.fusion.Occurrence,
    moving_circle_edge: adsk.fusion.BRepEdge,
    target_circle_edge: adsk.fusion.BRepEdge,
    name: str,
    axis_vec,
    expect_centroid_sign: Optional[int] = None,
    anchor_pt_mm=None,
    *,
    target_occ: Optional[adsk.fusion.Occurrence] = None,
) -> adsk.fusion.Joint:
    """Create a coaxial Rigid Joint between circular edges, auto-flipping once if `expect_centroid_sign` is inverted."""
    moving_circle_edge = _normalize_entity_proxy_if_applicable(moving_circle_edge, moving_occ)
    target_circle_edge = _normalize_entity_proxy_if_applicable(target_circle_edge, target_occ)
    eff_target_occ = target_occ if target_occ is not None else _safe_assembly_context(target_circle_edge)
    existing = _find_existing_joint(
        parent_comp, moving_occ, eff_target_occ, moving_circle_edge, target_circle_edge, motion="rigid"
    )
    if existing is not None:
        return existing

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
    """Create a zero-Snapshot `AsBuiltJoint` (`'rigid'|'revolute'|'cylindrical'|'slider'`) using `pivot_edge`."""
    if motion not in ("rigid", "revolute", "cylindrical", "slider"):
        raise ValueError(f"Unsupported motion={motion!r}. Use 'rigid', 'revolute', 'cylindrical', or 'slider'.")
    if pivot_edge is not None:
        pivot_edge = _normalize_pivot_for_occs(pivot_edge, occ1, occ2, root=root)
    existing = _find_existing_as_built_joint(root, occ1, occ2, motion, pivot_edge)
    if existing is not None:
        try:
            if _apply_joint_rotation_limits(existing, motion, min_deg, max_deg):
                return existing
        except Exception:
            pass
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
    j = root.asBuiltJoints.add(ab_in)
    j.name = name
    if motion in ("revolute", "cylindrical") and (min_deg is not None or max_deg is not None):
        _apply_joint_rotation_limits(j, motion, min_deg, max_deg)
    return assert_healthy(j, name)


_PIN_TIMELINE_RE = re.compile(r"^(?:Pin|Unpin)\d+$")
_NON_PIN_ENTITY_TOKENS = ("Feature", "Sketch", "Joint", "Component")


def _is_pin_timeline_item(it: Any) -> bool:
    """Return True iff `it` is an ungrouped Fusion auto-generated `Pin<N>`/`Unpin<N>` ground-state marker."""
    if getattr(it, "isGroup", False):
        return False
    if getattr(it, "parentGroup", None) is not None:
        return False
    iname = str(getattr(it, "name", "") or "")
    if not _PIN_TIMELINE_RE.match(iname):
        return False
    ent = None
    try:
        ent = getattr(it, "entity", None)
    except Exception:
        ent = None
    if ent is not None:
        ent_type = str(getattr(ent, "objectType", "") or "")
        if ent_type:
            if any(tok in ent_type for tok in _NON_PIN_ENTITY_TOKENS):
                return False
            if not (
                ent_type == "adsk::fusion::Occurrence"
                or ent_type.endswith("::Occurrence")
                or ent_type == "Pin"
                or ent_type.endswith("::Pin")
            ):
                return False
        ent_name = str(getattr(ent, "name", "") or "")
        if ent_name and (
            ent_name == iname
            or ent_name.startswith(iname + ":")
            or ent_name.startswith(iname + " ")
        ):
            return False
        comp = getattr(ent, "component", None)
        comp_name = str(getattr(comp, "name", "") or "") if comp is not None else ""
        if comp_name and (
            comp_name == iname
            or comp_name.startswith(iname + ":")
            or comp_name.startswith(iname + " ")
        ):
            return False
    return True


def cleanup_transient_pin_items(
    design: adsk.fusion.Design,
    *,
    keep_active_pins: bool = True,
) -> List[str]:
    """Delete stale ungrouped Fusion `Pin<N>`/`Unpin<N>` timeline items created by prior ground/unground teardown."""
    tl = getattr(design, "timeline", None)
    if tl is None:
        return []
    removed: List[str] = []
    seen_active_occ_keys = set()
    for ti in range(int(tl.count) - 1, -1, -1):
        it = tl.item(ti)
        if not _is_pin_timeline_item(it):
            continue
        iname = str(getattr(it, "name", "") or "")
        ent = None
        try:
            ent = getattr(it, "entity", None)
        except Exception:
            ent = None
        is_unpin = iname.startswith("Unpin")
        if not is_unpin and keep_active_pins and ent is not None and bool(getattr(ent, "isGrounded", False)):
            ekey = _entity_identity_key(ent)
            if ekey not in seen_active_occ_keys:
                seen_active_occ_keys.add(ekey)
                continue
        if not bool(getattr(it, "isDeletable", True)):
            continue
        deleted_ok = False
        tried_delete_obj = False
        if hasattr(it, "deleteObject"):
            try:
                res = it.deleteObject()
                tried_delete_obj = True
                deleted_ok = True if res is None else bool(res)
            except (AttributeError, NotImplementedError):
                tried_delete_obj = False
            except Exception:
                tried_delete_obj = True
                deleted_ok = False
        if not deleted_ok and not tried_delete_obj and hasattr(it, "deleteMe"):
            try:
                res = it.deleteMe()
                deleted_ok = True if res is None else bool(res)
            except Exception:
                deleted_ok = False
        if deleted_ok:
            removed.append(iname)
    return removed


def add_rigid_group(
    root: adsk.fusion.Component,
    occurrences: Sequence[adsk.fusion.Occurrence],
    *,
    name: Optional[str] = None,
    include_children: bool = False,
) -> adsk.fusion.RigidGroup:
    """Lock 2+ rigidly-attached occurrences into one `RigidGroup` (`include_children=False` preserves internal subassembly joints)."""
    unique_occs = []
    seen_keys = set()
    for o in occurrences:
        if o is None:
            continue
        okey = _entity_identity_key(o)
        if okey in seen_keys:
            continue
        seen_keys.add(okey)
        unique_occs.append(o)
    if len(unique_occs) < 2:
        raise CADRuleError(f"add_rigid_group requires at least 2 unique occurrences; got {len(unique_occs)}.")
    existing = _find_existing_rigid_group(root, unique_occs)
    if existing is not None:
        return existing
    if include_children:
        for o in unique_occs:
            if has_internal_joints(o):
                raise CADRuleError(
                    f"add_rigid_group(include_children=True) refused on '{getattr(o, 'name', o)}' "
                    "because it owns internal joints; use include_children=False or add_as_built_joint()."
                )
    col = _as_collection(unique_occs)
    rg = root.rigidGroups.add(col, bool(include_children))
    if name:
        try:
            rg.name = name
        except Exception:
            pass
    return assert_healthy(rg, name or "RigidGroup")


def _read_occ_bbox_mm(occ_obj: Any) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    """Read an occurrence's world bounding box in mm, falling back to union of its body bboxes."""
    bb = None
    try:
        bb = getattr(occ_obj, "boundingBox", None)
    except Exception:
        bb = None
    if bb is not None and hasattr(bb, "minPoint") and hasattr(bb, "maxPoint"):
        try:
            mn = (float(bb.minPoint.x) * 10.0, float(bb.minPoint.y) * 10.0, float(bb.minPoint.z) * 10.0)
            mx = (float(bb.maxPoint.x) * 10.0, float(bb.maxPoint.y) * 10.0, float(bb.maxPoint.z) * 10.0)
            if all(math.isfinite(v) for v in (*mn, *mx)) and all(mn[i] <= mx[i] + 1e-9 for i in range(3)):
                return mn, mx
        except Exception:
            pass

    bodies = getattr(occ_obj, "bRepBodies", None)
    if bodies is None:
        comp = getattr(occ_obj, "component", None)
        bodies = getattr(comp, "bRepBodies", None) if comp is not None else None
    if bodies is not None and hasattr(bodies, "count"):
        mins = [math.inf, math.inf, math.inf]
        maxs = [-math.inf, -math.inf, -math.inf]
        found = False
        for bi in range(int(getattr(bodies, "count", 0) or 0)):
            try:
                bbb = getattr(bodies.item(bi), "boundingBox", None)
                if bbb is None or not (hasattr(bbb, "minPoint") and hasattr(bbb, "maxPoint")):
                    continue
                bmn = (float(bbb.minPoint.x) * 10.0, float(bbb.minPoint.y) * 10.0, float(bbb.minPoint.z) * 10.0)
                bmx = (float(bbb.maxPoint.x) * 10.0, float(bbb.maxPoint.y) * 10.0, float(bbb.maxPoint.z) * 10.0)
                if all(math.isfinite(v) for v in (*bmn, *bmx)) and all(bmn[i] <= bmx[i] + 1e-9 for i in range(3)):
                    for i in range(3):
                        mins[i] = min(mins[i], bmn[i])
                        maxs[i] = max(maxs[i], bmx[i])
                    found = True
            except Exception:
                continue
        if found:
            return (mins[0], mins[1], mins[2]), (maxs[0], maxs[1], maxs[2])
    return None


def _collect_recursive_occurrences(root_occ: Any) -> List[Any]:
    """Collect `root_occ` and all recursive descendant occurrences in pre-order without duplicates."""
    out: List[Any] = []
    seen: set = set()

    def _walk(o: Any) -> None:
        if o is None:
            return
        k = _entity_identity_key(o)
        if k in seen:
            return
        seen.add(k)
        out.append(o)
        ch = getattr(o, "childOccurrences", None)
        if ch is not None and hasattr(ch, "count"):
            for ci in range(int(getattr(ch, "count", 0) or 0)):
                _walk(ch.item(ci))

    _walk(root_occ)
    return out


def shift_cots_assembly(
    root_comp: adsk.fusion.Component,
    occ: adsk.fusion.Occurrence,
    offset_xyz_mm: Sequence[float],
    *,
    rigid_lock: bool = True,
    mirror_pair: Optional[adsk.fusion.Occurrence] = None,
    mirror_axis: str = "x",
    tol_mm: float = 0.05,
) -> dict:
    """Translate a COTS sub-assembly while rigid-locking descendants and fail-closing on child drift or mirror asymmetry."""
    if occ is None:
        raise CADRuleError("shift_cots_assembly requires a non-None occurrence.")
    if not isinstance(offset_xyz_mm, (list, tuple)) or len(offset_xyz_mm) != 3:
        raise CADRuleError(f"offset_xyz_mm must be a 3-element sequence (dx, dy, dz) in mm; got {offset_xyz_mm!r}.")
    offset_vals: List[float] = []
    for elem in offset_xyz_mm:
        if isinstance(elem, bool) or not isinstance(elem, (int, float)) or not math.isfinite(float(elem)):
            raise CADRuleError(f"offset_xyz_mm elements must be finite numbers; got {offset_xyz_mm!r}.")
        offset_vals.append(float(elem))
    dx_mm, dy_mm, dz_mm = offset_vals
    offset_tuple = (dx_mm, dy_mm, dz_mm)

    axis_key = str(mirror_axis or "").strip().lower()
    if axis_key not in ("x", "y", "z"):
        raise CADRuleError(f"mirror_axis must be 'x', 'y', or 'z'; got {mirror_axis!r}.")
    if isinstance(tol_mm, bool) or not isinstance(tol_mm, (int, float)) or not math.isfinite(float(tol_mm)) or float(tol_mm) < 0.0:
        raise CADRuleError(f"tol_mm must be a finite number >= 0; got {tol_mm!r}.")
    tol = float(tol_mm)

    all_occs = _collect_recursive_occurrences(occ)
    descendants = all_occs[1:]
    before_records: List[Tuple[Any, str, Tuple[float, float, float], Tuple[float, float, float]]] = []
    for node in all_occs:
        bb_mm = _read_occ_bbox_mm(node)
        if bb_mm is not None:
            lbl = getattr(node, "fullPathName", None) or getattr(node, "name", None) or str(id(node))
            before_records.append((node, str(lbl), bb_mm[0], bb_mm[1]))

    if not before_records:
        raise CADRuleError(
            f"shift_cots_assembly could not read a valid boundingBox on '{getattr(occ, 'name', occ)}' or any descendant."
        )

    lock_mode = "none"
    if rigid_lock:
        if not descendants:
            lock_mode = "single_occurrence"
        elif has_internal_joints(occ):
            lock_mode = "skipped_internal_joints"
        else:
            try:
                add_rigid_group(root_comp, [occ] + descendants, include_children=False)
                lock_mode = "rigid_group"
            except Exception as exc:
                lock_mode = f"fallback_unrigid:{type(exc).__name__}"

    cur_mat = getattr(occ, "transform", None)
    if cur_mat is None:
        cur_mat = getattr(occ, "transform2", None)
    if cur_mat is not None and hasattr(cur_mat, "asArray"):
        arr = [float(v) for v in cur_mat.asArray()]
    else:
        arr = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    if len(arr) != 16:
        raise CADRuleError(f"Occurrence '{getattr(occ, 'name', occ)}' has invalid 4x4 transform array length {len(arr)}.")
    arr[3] += dx_mm * MM
    arr[7] += dy_mm * MM
    arr[11] += dz_mm * MM

    if adsk is not None and hasattr(getattr(adsk, "core", None), "Matrix3D"):
        new_mat = adsk.core.Matrix3D.create()
        new_mat.setWithArray(arr)
    elif cur_mat is not None and hasattr(cur_mat.__class__, "create"):
        new_mat = cur_mat.__class__.create()
        new_mat.setWithArray(arr)
    else:
        raise CADRuleError("Cannot construct Matrix3D for shift_cots_assembly (adsk.core.Matrix3D unavailable).")

    occ.transform = new_mat

    design = getattr(root_comp, "parentDesign", None)
    compute_fn = getattr(design, "computeAll", None) if design is not None else None
    if callable(compute_fn):
        compute_fn()

    max_drift_mm = 0.0
    drifted: List[Tuple[str, float]] = []
    for node, lbl, b_min, b_max in before_records:
        after_bb = _read_occ_bbox_mm(node)
        if after_bb is None:
            raise CADRuleError(
                f"COTS_SHIFT_DRIFT: descendant '{lbl}' under '{getattr(occ, 'name', occ)}' lost valid boundingBox after shift."
            )
        a_min, a_max = after_bb
        errs = [
            abs(a_min[i] - (b_min[i] + offset_tuple[i])) for i in range(3)
        ] + [
            abs(a_max[i] - (b_max[i] + offset_tuple[i])) for i in range(3)
        ]
        node_err = max(errs)
        if node_err > max_drift_mm:
            max_drift_mm = node_err
        if node_err > tol:
            drifted.append((lbl, node_err))

    if drifted:
        detail = "; ".join(f"{lbl} (delta_err={err:.3f} mm)" for lbl, err in drifted)
        raise CADRuleError(
            f"COTS_SHIFT_DRIFT: {len(drifted)} descendant(s) under '{getattr(occ, 'name', occ)}' "
            f"drifted beyond {tol:.3f} mm after shift {offset_tuple}: {detail}"
        )

    mirror_checked = False
    max_mirror_err_mm: Optional[float] = None
    if mirror_pair is not None:
        mirror_checked = True
        occ_bb = _read_occ_bbox_mm(occ)
        pair_bb = _read_occ_bbox_mm(mirror_pair)
        if occ_bb is None or pair_bb is None:
            raise CADRuleError(
                f"COTS_MIRROR_ASYMMETRY: cannot read post-move boundingBox for '{getattr(occ, 'name', occ)}' "
                f"or mirror_pair '{getattr(mirror_pair, 'name', mirror_pair)}'."
            )
        o_min, o_max = occ_bb
        p_min, p_max = pair_bb
        ax_i = {"x": 0, "y": 1, "z": 2}[axis_key]
        m_errs = [
            abs(o_min[ax_i] + p_max[ax_i]),
            abs(o_max[ax_i] + p_min[ax_i]),
        ]
        for j in range(3):
            if j == ax_i:
                continue
            m_errs.append(abs(o_min[j] - p_min[j]))
            m_errs.append(abs(o_max[j] - p_max[j]))
        max_mirror_err_mm = max(m_errs)
        if max_mirror_err_mm > tol:
            raise CADRuleError(
                f"COTS_MIRROR_ASYMMETRY: '{getattr(occ, 'name', occ)}' vs '{getattr(mirror_pair, 'name', mirror_pair)}' "
                f"exceeded mirror_axis='{axis_key}' symmetry tolerance ({max_mirror_err_mm:.3f} mm > {tol:.3f} mm)."
            )

    return {
        "occurrence": getattr(occ, "name", str(occ)),
        "offset_xyz_mm": offset_tuple,
        "descendants_checked": len(before_records),
        "max_drift_mm": round(max_drift_mm, 6),
        "mirror_checked": mirror_checked,
        "max_mirror_err_mm": round(max_mirror_err_mm, 6) if max_mirror_err_mm is not None else None,
        "lock_mode": lock_mode,
    }


def rig_planar_loop(
    root: adsk.fusion.Component,
    frame_occ: adsk.fusion.Occurrence,
    pivot_specs: Sequence[tuple],
) -> list:
    """Rig a closed planar linkage: grounds `frame_occ`, wires N-1 Revolute pivots + 1 closing Cylindrical pivot."""
    if len(pivot_specs) < 3:
        raise CADRuleError("rig_planar_loop requires at least 3 pivots.")
    set_grounded(frame_occ, True)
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
    """Step a Revolute joint across poses, running `check_fn(delta_deg)` at each pose, then restore nominal."""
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
    """Single custom-only assembly walk returning `(custom_body_counts, sig, body_refs)` with optional lazy CoM."""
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
    """5-invariant parametric stress test: timeline health, body count, geometric sensitivity, checks, and restore."""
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


def _total_body_area_mm2(body_refs: Sequence[Tuple[str, Any]]) -> float:
    total = 0.0
    for _k, b in body_refs:
        a = getattr(b, "area", None)
        if a is not None:
            try:
                total += float(a) * 100.0  # cm^2 -> mm^2
            except Exception:
                pass
    return total


def _bbox_for_intent(sig: tuple, body_refs: Sequence[Tuple[str, Any]], body_filter: Optional[str] = None) -> tuple:
    if not body_filter:
        return sig[1]
    flt = str(body_filter).strip().lower()
    mn = [float("inf")] * 3
    mx = [float("-inf")] * 3
    matched = False
    for bkey, body in body_refs:
        if flt in bkey.lower() or flt in str(getattr(body, "name", "")).lower():
            bb = body.boundingBox
            p0, p1 = bb.minPoint, bb.maxPoint
            coords = (p0.x * 10.0, p0.y * 10.0, p0.z * 10.0, p1.x * 10.0, p1.y * 10.0, p1.z * 10.0)
            for k in range(3):
                mn[k] = min(mn[k], coords[k])
                mx[k] = max(mx[k], coords[k + 3])
            matched = True
    return tuple(mn + mx) if matched else sig[1]


def _evaluate_intent_check(
    param_name: str,
    check_spec: dict,
    before_bb: tuple,
    after_bb: tuple,
) -> Optional[str]:
    axis_raw = str(check_spec.get("bbox_axis") or "").strip().lower()
    axis_map = {"x": 0, "y": 1, "z": 2}
    if axis_raw not in axis_map:
        return f"param '{param_name}' intent_check has invalid bbox_axis={axis_raw!r} (expected 'x', 'y', or 'z')"
    ax = axis_map[axis_raw]
    expected_sign = float(check_spec.get("expected_sign", 1))
    if expected_sign == 0:
        return f"param '{param_name}' intent_check expected_sign must be non-zero (+1 or -1)"
    sign_dir = 1.0 if expected_sign > 0 else -1.0
    min_delta_mm = float(check_spec.get("min_delta_mm", 1e-4))
    bound = str(check_spec.get("bound") or check_spec.get("edge") or "").strip().lower()

    if bound == "max":
        delta_mm = after_bb[ax + 3] - before_bb[ax + 3]
    elif bound == "min":
        delta_mm = after_bb[ax] - before_bb[ax]
    elif bound == "center":
        delta_mm = 0.5 * ((after_bb[ax] + after_bb[ax + 3]) - (before_bb[ax] + before_bb[ax + 3]))
    elif bound in ("span", "extent"):
        delta_mm = (after_bb[ax + 3] - after_bb[ax]) - (before_bb[ax + 3] - before_bb[ax])
    else:
        span_delta = (after_bb[ax + 3] - after_bb[ax]) - (before_bb[ax + 3] - before_bb[ax])
        if abs(span_delta) > 1e-6:
            delta_mm = span_delta
        else:
            delta_mm = 0.5 * ((after_bb[ax] + after_bb[ax + 3]) - (before_bb[ax] + before_bb[ax + 3]))

    if delta_mm * sign_dir < min_delta_mm - 1e-9:
        return (
            f"param '{param_name}' bbox_{axis_raw} delta={delta_mm:+.4f} mm failed intent "
            f"(expected_sign={int(sign_dir):+d}, min_delta_mm={min_delta_mm:.4f} mm)"
        )
    return None


def stress_test_params_batch(
    design: adsk.fusion.Design,
    deltas_by_name: dict,
    checks: Optional[Callable[[], None]] = None,
    refresh_ui: bool = False,
    require_sensitivity: bool = True,
    per_param_sensitivity: bool = True,
    intent_checks: Optional[Dict[str, dict]] = None,
) -> None:
    """Atomic multi-parameter stress test via `Design.modifyParameters`, plus per-param sensitivity and directional intent checks."""
    root = design.rootComponent
    has_joints = root.joints.count > 0 or root.asBuiltJoints.count > 0
    intent_map = dict(intent_checks or {})
    unknown_intent = [k for k in intent_map if k not in deltas_by_name]
    if unknown_intent:
        raise CADRuleError(
            f"INTENT_CHECK_FAILURE: intent_checks references parameter(s) not in deltas_by_name: {unknown_intent}."
        )

    params, bumped_vals, orig_vals = [], [], []
    entries = []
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
        orig_vi = adsk.core.ValueInput.createByString(p.expression)
        bumped_vi = adsk.core.ValueInput.createByString(f"({p.expression}) + ({delta_expr})")
        params.append(p)
        orig_vals.append(orig_vi)
        bumped_vals.append(bumped_vi)
        entries.append((name, delta_expr, p, orig_vi, bumped_vi, is_dim))

    if dead_params:
        raise CADRuleError(
            f"DEAD_PARAMETER_FAILURE: Batch contains unwired dimensional parameter(s) with 0 dependentParameters: {dead_params}. "
            "Wire every promoted fx knob to its driving sketch/feature or remove dead parameters."
        )

    before_counts, sig_before, before_refs = _custom_geometry_snapshot(design, include_com=False)
    area_before = _total_body_area_mm2(before_refs)
    check_sens = bool(require_sensitivity) and has_dimensional
    com_after_map: Optional[Dict[str, tuple]] = None
    sig_after_vol = sig_before[0]
    batch_after_area = area_before
    single_intent_err: Optional[str] = None

    def _geometry_moved(after_sig: tuple, after_area: float) -> bool:
        if abs(after_sig[0] - sig_before[0]) > 1e-4:
            return True
        if abs(after_area - area_before) > 1e-4:
            return True
        if max(abs(a - b) for a, b in zip(sig_before[1], after_sig[1])) > 1e-4:
            return True
        return _signature_delta_exceeds(sig_before, after_sig, vol_tol_mm3=1e-4, bb_tol_mm=1e-4)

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
        batch_after_area = _total_body_area_mm2(after_refs)
        sig_after_vol = sig_after[0]
        if len(entries) == 1 and entries[0][0] in intent_map:
            iname = entries[0][0]
            ic = intent_map[iname]
            bf = ic.get("body") or ic.get("component")
            single_intent_err = _evaluate_intent_check(
                iname,
                ic,
                _bbox_for_intent(sig_before, before_refs, bf),
                _bbox_for_intent(sig_after, after_refs, bf),
            )
        if check_sens and sig_before[0] > 0.0 and not _geometry_moved(sig_after, batch_after_area):
            # Lazy CoM fallback: only evaluate getPhysicalProperties(LowCalculationAccuracy) if vol, area, & bbox are unchanged!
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

    nom_com_map: Optional[Dict[str, tuple]] = None
    if com_after_map is not None:
        _, _, nom_refs = _custom_geometry_snapshot(design, include_com=False)
        nom_com_map = {k: _body_centroid_mm(b) for k, b in nom_refs}
        if not _com_maps_differ(nom_com_map, com_after_map, com_tol_mm=1e-4):
            if len(entries) == 1:
                raise CADRuleError(
                    f"DEAD_PARAMETER_FAILURE: Insensitive parameter(s) produced zero custom geometry change: {[entries[0][0]]} "
                    f"(vol_before={sig_before[0]:.3f} mm³, vol_after={sig_after_vol:.3f} mm³)."
                )
            raise CADRuleError(
                f"DEAD_PARAMETER_FAILURE: Batch bump {deltas_by_name} produced zero custom geometry change "
                f"(vol_before={sig_before[0]:.3f} mm³, vol_after={sig_after_vol:.3f} mm³)."
            )

    if len(entries) == 1:
        if single_intent_err is not None:
            raise CADRuleError(f"INTENT_CHECK_FAILURE: {single_intent_err}")
        return

    # Per-parameter isolation pass: prove each dimensional knob individually moves geometry and meets directional intent
    need_per_param = (check_sens and bool(per_param_sensitivity)) or bool(intent_map)
    if not need_per_param:
        return

    insensitive_params: List[str] = []
    intent_failures: List[str] = []
    for name, delta_expr, p, orig_vi, bumped_vi, is_dim in entries:
        check_this_sens = check_sens and bool(per_param_sensitivity) and is_dim and sig_before[0] > 0.0
        check_this_intent = name in intent_map
        if not check_this_sens and not check_this_intent:
            continue
        p_com_after: Optional[Dict[str, tuple]] = None
        try:
            p_ok = bool(design.modifyParameters([p], [bumped_vi]))
            if refresh_ui:
                adsk.doEvents()
            if not p_ok:
                raise CADRuleError(f"Design.modifyParameters returned False during isolated stress test for '{name}'.")
            p_bad = unhealthy_timeline_items(design)
            if p_bad:
                raise CADRuleError(f"Isolated stress test '{name} + {delta_expr}' broke timeline: {p_bad}")
            p_counts, p_sig, p_refs = _custom_geometry_snapshot(design, include_com=False)
            if p_counts != before_counts:
                raise CADRuleError(
                    f"Isolated stress test '{name} + {delta_expr}' changed body counts: before={before_counts}, after={p_counts}"
                )
            p_area = _total_body_area_mm2(p_refs)
            if check_this_sens and not _geometry_moved(p_sig, p_area):
                p_com_after = {k: _body_centroid_mm(b) for k, b in p_refs}
            if check_this_intent:
                ic = intent_map[name]
                bf = ic.get("body") or ic.get("component")
                err = _evaluate_intent_check(
                    name,
                    ic,
                    _bbox_for_intent(sig_before, before_refs, bf),
                    _bbox_for_intent(p_sig, p_refs, bf),
                )
                if err is not None:
                    intent_failures.append(err)
        finally:
            p_restore_ok = bool(design.modifyParameters([p], [orig_vi]))
            if refresh_ui:
                adsk.doEvents()
        if not p_restore_ok:
            raise CADRuleError(f"Failed to restore original value of '{name}' after isolated stress test.")
        p_rem = unhealthy_timeline_items(design)
        if p_rem:
            raise CADRuleError(f"Timeline unhealthy after restoring '{name}': {p_rem}")
        if p_com_after is not None:
            if nom_com_map is None:
                _, _, nom_refs = _custom_geometry_snapshot(design, include_com=False)
                nom_com_map = {k: _body_centroid_mm(b) for k, b in nom_refs}
            if not _com_maps_differ(nom_com_map, p_com_after, com_tol_mm=1e-4):
                insensitive_params.append(name)

    if insensitive_params:
        raise CADRuleError(
            f"DEAD_PARAMETER_FAILURE: Insensitive parameter(s) produced zero custom geometry change: {insensitive_params}. "
            "Every promoted dimensional knob must visibly move custom geometry (|Δvol|, |Δarea|, |Δbbox|, or |ΔCoM| > 1e-4)."
        )
    if intent_failures:
        raise CADRuleError(f"INTENT_CHECK_FAILURE: {'; '.join(intent_failures)}")



from _sdk_signoff import (
    capture_section_view,
    _ensure_root_active,
    _build_view_basis,
    _snap_viewport,
    set_clean_viewport_state,
    capture_views,
    capture_contact_sheet,
    capture_composite_sheet,
    auto_section_plane,
    run_kinematic_sweep,
    verify_and_capture,
    verify_part_gate,
    _precollect_signoff_solids,
    _unlink_locked_tiles,
    _write_signoff_json,
    _build_parity_cache_key,
    verify_assembly_signoff,
    render_signoff_sheets,
    full_signoff_bundle,
    snapshot_readonly_state,
    assert_readonly_unchanged,
)




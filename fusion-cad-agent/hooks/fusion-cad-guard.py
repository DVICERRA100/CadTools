#!/usr/bin/env python3
"""Cursor PreToolUse fail-closed AST guard for Autodesk Fusion MCP mutations."""

from __future__ import annotations

import json
import os
import re
import sys

CAD_JOBS_DIR = "/tmp/cad_jobs"

_DIRECTIVE_TAGS = (
    "USER_APPROVED_SAVE",
    "ALLOW_COTS_DEFEATURE",
    "ALLOW_RAW_REAL",
    "ALLOW_BASE_FEATURE_FALLBACK",
    "ALLOW_LOCAL_COTS_IMPORT",
    "ALLOW_SDK_RELOAD",
    "ALLOW_COMBINE_BOOLEAN",
    "ALLOW_RAW_SKETCH",
    "ALLOW_LARGE_JOB",
    "ALLOW_BLEND_CHAMFER",
    "CHECKPOINT_SAVE_MID_BUILD",
    "ALLOW_SAVE_WITH_FAILING_SIGNOFF",
    "STAGE_0_SETUP",
    "ALLOW_RETRY",
)
_TIMEOUT_MARKER_PATH = "/tmp/cad_jobs/.fusion_timeout.json"
_SIGNOFF_BUNDLE_PATH = "/tmp/cad_parity_baseline/signoff_bundle.json"
_ALT_SIGNOFF_BUNDLE_PATH = "/tmp/signoff_bundle.json"
_CLEANUP_REPORT_PATH = "/tmp/cad_cleanup/cleanup_report.json"
_RUNNER_MODULE_NAMES = frozenset(("cad_compiler", "cad_parity", "cad_cleanup", "audit_design", "cad_blueprint", "cad_edit"))
_MAX_INLINE_LINES = 200
_SAVE_CLOSE_ATTRS = frozenset(("save", "saveAs", "close"))
_MUTATING_COLL_ATTRS = frozenset(("add", "createInput", "deleteMe", "addRaw"))
_NON_DOC_RECEIVERS = frozenset((
    "f", "fp", "fh", "file", "img", "im", "image", "sheet", "fig", "plt",
    "buf", "bio", "sio", "stream", "zf", "zip", "tf", "tar", "conn", "sock",
    "proc", "writer", "reader", "out", "out_f", "out_img", "canvas", "tmp", "tmpf",
))
_NON_DOC_SUFFIXES = (
    "_file", "_f", "_fh", "_img", "_image", "_sheet", "_json", "_csv", "_png", "_jpg",
)
_DOC_SOURCE_ATTRS = frozenset(("activeDocument", "documents", "parentDocument", "referencedDocument"))
_NON_DOC_ATTRS = frozenset(("name", "creationId", "dataFile", "design", "products", "isSaved", "isModified", "version"))
_NON_DOC_CONSTRUCTORS = frozenset(("open", "Path", "str", "repr", "format", "BytesIO", "StringIO", "new", "frombytes", "fromarray"))
_NON_SKETCH_OFFSET_RECEIVERS = frozenset((
    "sdk", "ci", "shape", "loop", "poly", "rect", "circle", "slot", "hull",
    "path", "cam", "plane", "pl", "face", "edge", "bbox", "mat", "vec", "pt", "cp",
))
_RELOAD_MODULES = frozenset((
    "cad_sdk", "_sdk_signoff", "_sdk_blends", "cad_parity", "_parity_math", "_parity_triptych",
    "cad_cleanup", "audit_design", "_audit_hygiene", "_audit_report",
    "cad_compiler", "cad_blueprint", "cad_edit", "shape2d", "_shape2d_geom",
    "_geom_math", "_cg_render", "_part_visuals",
))
_TRUSTED_MODULES = frozenset((
    "adsk", "cad_sdk", "_sdk_signoff", "_sdk_blends", "cad_compiler", "cad_parity",
    "_parity_math", "_parity_triptych", "cad_blueprint", "cad_cleanup",
    "cad_edit", "audit_design", "_audit_hygiene", "_audit_report",
    "shape2d", "_shape2d_geom", "_geom_math", "_cg_render", "_part_visuals",
))
_TRUSTED_SCRIPTS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
_CAD_JOB_LOADER_TEMPLATE = 'import runpy\ndef run(_c): runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](_c)'
_HELPER_BANNED_ATTRS = frozenset(("Application",) + tuple(_DOC_SOURCE_ATTRS))
_BASE_CHECKED_CALLS = frozenset((
    "exec", "eval", "offset", "reload", "save", "saveAs", "close",
    "__import__", "import_module", "spec_from_file_location",
))

# attr -> (bypass_directive_or_None, allow_readonly_probe, msg)
_BANNED_ATTRS = {
    "baseFeatures": ("ALLOW_BASE_FEATURE_FALLBACK", True, "Ban `baseFeatures`; rebuild parametrically or tag `# ALLOW_BASE_FEATURE_FALLBACK`."),
    "TemporaryBRepManager": ("ALLOW_BASE_FEATURE_FALLBACK", False, "Ban `TemporaryBRepManager` in mutations; use readOnly or `# ALLOW_BASE_FEATURE_FALLBACK`."),
    "offsetFacesFeatures": (None, True, "Ban `offsetFacesFeatures`; use `sdk.add_interlocking_lip` or `sdk.offset_faces_param`."),
    "deleteFaceFeatures": ("ALLOW_COTS_DEFEATURE", True, "Ban `deleteFaceFeatures`; fix upstream or tag `# ALLOW_COTS_DEFEATURE`."),
    "filletFeatures": (None, True, "Ban raw `filletFeatures`; use `sdk.apply_fillet` or `sdk.apply_rule_fillet`."),
    "chamferFeatures": (None, True, "Ban raw `chamferFeatures`; use `sdk.apply_chamfer(...)`."),
    "extrudeFeatures": (None, True, "Ban raw `extrudeFeatures`; use `sdk.extrude_distance` / `sdk.extrude_to_face` / `sdk.extrude_through_all` / `sdk.compile_part`."),
    "holeFeatures": (None, True, "Ban raw `holeFeatures`; use `sdk.add_simple_holes` / `add_counterbored_holes` / `add_tapped_holes` / `sdk.compile_part`."),
    "revolveFeatures": (None, True, "Ban raw `revolveFeatures`; use `sdk.revolve_profile(...)` or `compile_part` `op='revolve'`."),
    "loftFeatures": (None, True, "Ban raw `loftFeatures`; use `sdk.loft_profiles(...)` or `compile_part` `op='loft'`."),
    "sweepFeatures": (None, True, "Ban raw `sweepFeatures`; use `sdk.sweep_profile(...)`."),
    "shellFeatures": (None, True, "Ban raw `shellFeatures`; use `sdk.shell_body(...)` or `compile_part` `op='shell'`."),
    "splitBodyFeatures": (None, True, "Ban raw `splitBodyFeatures`; use `sdk.split_body(...)` or `compile_part` `op='split_body'`."),
    "mirrorFeatures": (None, True, "Ban raw `mirrorFeatures`; use `sdk.mirror_features(...)` or `compile_part` `op='mirror'`."),
    "circularPatternFeatures": (None, True, "Ban raw `circularPatternFeatures`; use `sdk.circular_pattern_features(...)` or `compile_part` `op='circular_pattern'`."),
    "draftFeatures": (None, True, "Ban raw `draftFeatures`; use `sdk.apply_draft(...)` or `compile_part` `op='draft'`."),
    "thickenFeatures": (None, True, "Ban raw `thickenFeatures`; use `sdk.thicken_surface(...)`."),
    "threadFeatures": (None, True, "Ban raw `threadFeatures`; use `sdk.add_thread(...)` or `sdk.add_tapped_holes(...)`."),
    "moveFeatures": (None, True, "Ban raw `moveFeatures`; model at Identity or use `sdk.add_as_built_joint(...)`."),
    "constructionPlanes": (None, True, "Ban raw `constructionPlanes`; prefer Origin/Master Datums/BRepFaces/`start_offset_expr` or `sdk.offset_plane(...)`."),
    "combineFeatures": ("ALLOW_COMBINE_BOOLEAN", True, "Ban raw `combineFeatures`; use `sdk.combine_bodies` (multi-body) or `# ALLOW_COMBINE_BOOLEAN`."),
    "timelineGroups": (None, True, "Ban raw `timelineGroups` mutation; use `sdk.safe_group_timeline`, `sdk.purge_part`, or `sdk.compile_part(..., replace=True)`."),
    "sketchLines": ("ALLOW_RAW_SKETCH", True, "Ban raw `sketchLines`; emit a `shape2d` + `sdk.compile_part` spec (or `sdk.add_center_rect`), or tag `# ALLOW_RAW_SKETCH`."),
    "sketchCircles": ("ALLOW_RAW_SKETCH", True, "Ban raw `sketchCircles`; use `shape2d.Circle` / `sdk.add_hole_points` / `sdk.add_concentric_circles`, or tag `# ALLOW_RAW_SKETCH`."),
    "sketchArcs": ("ALLOW_RAW_SKETCH", True, "Ban raw `sketchArcs`; use `shape2d.Loop2D` / `RoundedRect` / `RoundedPoly` / `sdk.add_camber_arc`, or tag `# ALLOW_RAW_SKETCH`."),
    "sketchDimensions": ("ALLOW_RAW_SKETCH", True, "Ban raw `sketchDimensions`; use `shape2d` + `sdk.compile_part`, or tag `# ALLOW_RAW_SKETCH`."),
    "geometricConstraints": ("ALLOW_RAW_SKETCH", True, "Ban raw `geometricConstraints`; use `shape2d` + `sdk.compile_part`, or tag `# ALLOW_RAW_SKETCH`."),
    "snapshots": (None, True, "Ban `snapshots`; model at Identity and use `sdk.add_as_built_joint(...)`."),
    "copyPasteBodies": (None, False, "Ban `copyPasteBodies`; use `sdk.instance_component(...)` or Derive."),
    "addExistingComponent": (None, False, "Ban `addExistingComponent`; use `sdk.instance_component` / `sdk.rehydrate_cots_manifest`."),
    "createByReal": ("ALLOW_RAW_REAL", False, "Ban `createByReal`; use `ValueInput.createByString('...')` or `# ALLOW_RAW_REAL`."),
    "importToTarget": ("ALLOW_LOCAL_COTS_IMPORT", False, "Ban `importToTarget`; use `sdk.insert_cots(linked=True)` or `# ALLOW_LOCAL_COTS_IMPORT`."),
    "importToTarget2": ("ALLOW_LOCAL_COTS_IMPORT", False, "Ban `importToTarget2`; use `sdk.insert_cots(linked=True)` or `# ALLOW_LOCAL_COTS_IMPORT`."),
    "save_new_clean_document": ("USER_APPROVED_SAVE", False, "`save_new_clean_document` needs `# USER_APPROVED_SAVE`."),
    "clone_document_for_cleanup": ("USER_APPROVED_SAVE", False, "`clone_document_for_cleanup` performs a cloud `saveAs()`; ask user and tag `# USER_APPROVED_SAVE`."),
}


def _emit(payload: dict) -> None:
    print(json.dumps(payload, separators=(",", ":")))
    sys.exit(0)


def _allow() -> None:
    _emit({"permission": "allow"})


def _log_guard_block(payload: dict | None, violations: list) -> None:
    if not isinstance(payload, dict) or not violations:
        return
    try:
        if _TRUSTED_SCRIPTS_DIR not in sys.path:
            sys.path.insert(0, _TRUSTED_SCRIPTS_DIR)
        import mcp_failure_report as _mfr
        _mfr.record_guard_block(payload, violations)
    except Exception:
        pass


def _is_part_spec_path(path: str | None) -> bool:
    """True when `path` resolves under `/tmp/cad_jobs/parts/` (pure-data part spec modules)."""
    if not path:
        return False
    parts_root = os.path.realpath(os.path.join(CAD_JOBS_DIR, "parts"))
    try:
        real_p = os.path.realpath(path)
        return os.path.commonpath([parts_root, real_p]) == parts_root and real_p != parts_root
    except Exception:
        return False


def _read_conv_events_tail(conv_id: str) -> list[dict]:
    """Return parsed `mcp_events.jsonl` tail records matching `conv_id` (best-effort, fail-open)."""
    if not conv_id:
        return []
    reports_dir = os.path.expanduser(os.environ.get("CAD_REPORTS_DIR") or "~/.cursor/cad-reports")
    events_path = os.path.join(reports_dir, "mcp_events.jsonl")
    if not os.path.isfile(events_path):
        return []
    try:
        size = os.path.getsize(events_path)
        tail_bytes = 262144
        with open(events_path, "rb") as fh:
            if size > tail_bytes:
                fh.seek(size - tail_bytes)
                fh.readline()
            raw = fh.read().decode("utf-8", errors="replace")
    except Exception:
        return []
    out: list[dict] = []
    for line in raw.splitlines():
        if not line.strip() or conv_id not in line:
            continue
        try:
            rec = json.loads(line)
        except Exception:
            continue
        if isinstance(rec, dict) and str(rec.get("conversation_id") or "") == conv_id:
            out.append(rec)
    return out


def _latest_doc_cid_for_conversation(payload: dict | None) -> str:
    """Return latest non-empty `doc_cid` for this conversation from `mcp_events.jsonl` tail (or `<creationId>`)."""
    if not isinstance(payload, dict):
        return "<creationId>"
    conv_id = ""
    for k in ("conversation_id", "conversationId", "session_id", "sessionId"):
        v = payload.get(k)
        if v:
            conv_id = str(v)
            break
    if not conv_id:
        return "<creationId>"
    best_cid = ""
    best_ts = -1.0
    for rec in _read_conv_events_tail(conv_id):
        cid = rec.get("doc_cid")
        if not isinstance(cid, str) or not cid.strip():
            continue
        try:
            ts = float(rec.get("ts") or 0.0)
        except Exception:
            ts = 0.0
        if ts >= best_ts:
            best_ts = ts
            best_cid = cid.strip()
    return best_cid or "<creationId>"


def _deny(
    violations: list,
    payload: dict | None = None,
    *,
    mode: str = "mutation",
    doc_cid: str = "<creationId>",
) -> None:
    _log_guard_block(payload, violations)
    bullets = "\n".join(f"- L{v['line']}: {v['msg']}" for v in violations)
    summary = "; ".join(f"L{v['line']}: {v['msg']}" for v in violations[:3])
    if len(violations) > 3:
        summary += f" (+{len(violations) - 3} more)"
    cid = doc_cid or "<creationId>"
    if mode == "readonly":
        tail = (
            "`readOnly: true` blocks escape hatches, document save/close, and writes outside "
            "`/tmp/cad_cleanup`, `/tmp/cad_parity_baseline`, and `/tmp/cad_readonly`. "
            f'For mutations, set `readOnly: false` with `with sdk.stage("{cid}") as (doc, design, root):`.'
        )
    elif mode == "retry":
        tail = "Read the saved failing script and its error, or inspect live state with a `readOnly: true` script, before retrying."
    elif mode == "busy":
        tail = "Wait with `AwaitShell` until Autodesk Fusion CPU drops idle before queuing another Fusion call."
    elif mode == "fail_closed":
        tail = "Fix the malformed hook payload or tool_input and retry."
    else:
        tail = (
            f'Use `cad_sdk as sdk` verbs inside `with sdk.stage("{cid}") as (doc, design, root):` '
            f"(for >{_MAX_INLINE_LINES}-line jobs, write `{CAD_JOBS_DIR}/<name>.py` and invoke via the `runpy` loader)."
        )
    _emit({
        "permission": "deny",
        "user_message": f"CAD guard blocked {len(violations)} Fusion API violation(s): {summary}",
        "agent_message": f"CAD guard blocked:\n{bullets}\n{tail}",
    })


def _attr_chain(node, ast_mod) -> list:
    parts = []
    cur = node
    while isinstance(cur, ast_mod.Attribute):
        parts.append(cur.attr)
        cur = cur.value
    if isinstance(cur, ast_mod.Name):
        parts.append(cur.id)
    parts.reverse()
    return parts


def _extract_comment_directives(script: str) -> set:
    """Extract guard directives strictly from `# ...` comments (fast-paths when absent)."""
    if not any(tag in script for tag in _DIRECTIVE_TAGS):
        return set()
    import io
    import tokenize

    found = set()
    try:
        for tok in tokenize.generate_tokens(io.StringIO(script).readline):
            if tok.type == tokenize.COMMENT:
                text = tok.string
                for tag in _DIRECTIVE_TAGS:
                    if tag in text:
                        found.add(tag)
    except tokenize.TokenError:
        pass
    return found


def _is_const_falsy(expr, ast_mod) -> bool:
    return isinstance(expr, ast_mod.Constant) and not bool(expr.value)


def _walk_reachable(node, ast_mod):
    """Yield AST nodes skipping statically dead `if False:`/`while False:` branches."""
    yield node
    if isinstance(node, (ast_mod.If, ast_mod.While)) and _is_const_falsy(node.test, ast_mod):
        for stmt in node.orelse:
            yield from _walk_reachable(stmt, ast_mod)
        return
    for child in ast_mod.iter_child_nodes(node):
        yield from _walk_reachable(child, ast_mod)


def _match_cad_job_loader(tree, ast_mod):
    """Return job path if AST is a clean single-job `runpy.run_path` loader for `/tmp/cad_jobs`, else None."""
    if not isinstance(tree, ast_mod.Module):
        return None
    stmts = list(tree.body)
    if stmts and isinstance(stmts[0], ast_mod.Expr) and isinstance(stmts[0].value, ast_mod.Constant) and isinstance(stmts[0].value.value, str):
        stmts = stmts[1:]
    if len(stmts) != 2:
        return None
    st0, st1 = stmts
    runpy_alias, run_path_alias = None, None
    if isinstance(st0, ast_mod.Import) and len(st0.names) == 1 and st0.names[0].name == "runpy":
        runpy_alias = st0.names[0].asname or "runpy"
    elif (
        isinstance(st0, ast_mod.ImportFrom)
        and st0.module == "runpy"
        and len(st0.names) == 1
        and st0.names[0].name == "run_path"
    ):
        run_path_alias = st0.names[0].asname or "run_path"
    else:
        return None

    if not (isinstance(st1, ast_mod.FunctionDef) and st1.name == "run" and not st1.decorator_list):
        return None
    args = st1.args
    if len(args.args) != 1 or args.posonlyargs or args.kwonlyargs or args.vararg is not None or args.kwarg is not None:
        return None
    param_name = args.args[0].arg

    def _extract_run_path_arg(call_node):
        if not (isinstance(call_node, ast_mod.Call) and not call_node.keywords and len(call_node.args) == 1):
            return None
        if not (isinstance(call_node.args[0], ast_mod.Constant) and isinstance(call_node.args[0].value, str)):
            return None
        fn = call_node.func
        if runpy_alias and isinstance(fn, ast_mod.Attribute) and isinstance(fn.value, ast_mod.Name) and fn.value.id == runpy_alias and fn.attr == "run_path":
            return call_node.args[0].value
        if run_path_alias and isinstance(fn, ast_mod.Name) and fn.id == run_path_alias:
            return call_node.args[0].value
        return None

    def _is_run_call(call_node, target_expr_check):
        if not (
            isinstance(call_node, ast_mod.Call)
            and not call_node.keywords
            and len(call_node.args) == 1
            and isinstance(call_node.args[0], ast_mod.Name)
            and call_node.args[0].id == param_name
        ):
            return None
        sub = call_node.func
        if not (isinstance(sub, ast_mod.Subscript) and isinstance(sub.slice, ast_mod.Constant) and sub.slice.value == "run"):
            return None
        return target_expr_check(sub.value)

    fbody = list(st1.body)
    if fbody and isinstance(fbody[0], ast_mod.Expr) and isinstance(fbody[0].value, ast_mod.Constant) and isinstance(fbody[0].value.value, str):
        fbody = fbody[1:]
    if len(fbody) == 1 and isinstance(fbody[0], (ast_mod.Expr, ast_mod.Return)) and fbody[0].value is not None:
        return _is_run_call(fbody[0].value, _extract_run_path_arg)
    if (
        len(fbody) == 2
        and isinstance(fbody[0], ast_mod.Assign)
        and len(fbody[0].targets) == 1
        and isinstance(fbody[0].targets[0], ast_mod.Name)
        and isinstance(fbody[1], (ast_mod.Expr, ast_mod.Return))
        and fbody[1].value is not None
    ):
        ns_name = fbody[0].targets[0].id
        job_p = _extract_run_path_arg(fbody[0].value)
        if job_p is not None and _is_run_call(fbody[1].value, lambda n: isinstance(n, ast_mod.Name) and n.id == ns_name):
            return job_p
    return None


def _validate_and_read_cad_job(raw_path: str):
    """Fail-closed path validation and file read for `/tmp/cad_jobs/<name>.py`."""
    if not isinstance(raw_path, str) or not raw_path.strip() or "\x00" in raw_path:
        return None, f"Invalid job path {raw_path!r}; must be .py in `{CAD_JOBS_DIR}`."
    if not raw_path.endswith(".py"):
        return None, f"Blocked `{raw_path}`: must end with `.py` in `{CAD_JOBS_DIR}`."

    allowed_root = os.path.realpath(CAD_JOBS_DIR)
    try:
        resolved = os.path.realpath(raw_path)
        common = os.path.commonpath([allowed_root, resolved])
    except Exception as exc:
        return None, f"Blocked `{raw_path}`: path resolution failed ({exc})."

    if common != allowed_root or resolved == allowed_root:
        return None, f"Blocked `{raw_path}`: escapes `{CAD_JOBS_DIR}`."
    if not resolved.endswith(".py"):
        return None, f"Blocked `{raw_path}`: resolved target must end with `.py`."
    if not os.path.isfile(resolved):
        return None, f"Blocked `{raw_path}`: missing or non-regular file."
    try:
        with open(resolved, "r", encoding="utf-8") as fh:
            src = fh.read()
    except Exception as exc:
        return None, f"Blocked `{raw_path}`: read failed ({exc})."
    if not src.strip():
        return None, f"Blocked `{raw_path}`: job file is empty."
    return src, None


def _eval_path_expr(node, ast_mod, source_dir):
    """Best-effort static evaluation of literal path expressions used in `sys.path` mutations."""
    if isinstance(node, ast_mod.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast_mod.Call):
        ch = _attr_chain(node.func, ast_mod)
        if ch in (["os", "path", "expanduser"], ["expanduser"]) and len(node.args) == 1:
            arg = _eval_path_expr(node.args[0], ast_mod, source_dir)
            return os.path.expanduser(arg) if arg else None
        if ch in (["os", "path", "join"], ["join"]) and node.args:
            parts = [_eval_path_expr(a, ast_mod, source_dir) for a in node.args]
            return os.path.join(*parts) if all(parts) else None
        if ch in (["os", "path", "dirname"], ["dirname"]) and len(node.args) == 1:
            a0 = node.args[0]
            if isinstance(a0, ast_mod.Name) and a0.id == "__file__" and source_dir:
                return source_dir
            if isinstance(a0, ast_mod.Call):
                ch_in = _attr_chain(a0.func, ast_mod)
                if ch_in in (["os", "path", "abspath"], ["abspath"], ["os", "path", "realpath"], ["realpath"]) and len(a0.args) == 1:
                    if isinstance(a0.args[0], ast_mod.Name) and a0.args[0].id == "__file__" and source_dir:
                        return source_dir
            sub = _eval_path_expr(a0, ast_mod, source_dir)
            return os.path.dirname(sub) if sub else None
    return None


def _extract_sys_path_dirs(all_nodes, ast_mod, source_dir) -> list:
    dirs = []
    for node in all_nodes:
        if not isinstance(node, ast_mod.Call):
            continue
        ch = _attr_chain(node.func, ast_mod)
        if len(ch) == 3 and ch[0] == "sys" and ch[1] == "path":
            if ch[2] == "insert" and len(node.args) >= 2:
                val = _eval_path_expr(node.args[1], ast_mod, source_dir)
                if val:
                    dirs.append(val)
            elif ch[2] == "append" and len(node.args) >= 1:
                val = _eval_path_expr(node.args[0], ast_mod, source_dir)
                if val:
                    dirs.append(val)
            elif ch[2] == "extend" and len(node.args) >= 1 and isinstance(node.args[0], (ast_mod.List, ast_mod.Tuple)):
                for elt in node.args[0].elts:
                    val = _eval_path_expr(elt, ast_mod, source_dir)
                    if val:
                        dirs.append(val)
    return dirs


def _resolve_local_import_targets(all_nodes, ast_mod, *, source_path, extra_module_names):
    """Resolve local `.py` modules imported by a runner/spec script for recursive AST linting."""
    allowed_root = os.path.realpath(CAD_JOBS_DIR)
    source_dir = os.path.dirname(source_path) if source_path else None
    raw_roots = []
    if source_dir:
        raw_roots.append(source_dir)
    raw_roots.append(CAD_JOBS_DIR)
    raw_roots.extend(_extract_sys_path_dirs(all_nodes, ast_mod, source_dir))

    search_roots = []
    seen_real_roots = set()
    for r in raw_roots:
        real_r = os.path.realpath(r)
        if real_r == _TRUSTED_SCRIPTS_DIR or real_r in seen_real_roots:
            continue
        if os.path.isdir(real_r):
            seen_real_roots.add(real_r)
            search_roots.append((r, real_r))

    targets = []  # list of (lineno, dotted_name, level)
    for node in all_nodes:
        if isinstance(node, ast_mod.Import):
            for alias in node.names:
                targets.append((node.lineno, alias.name, 0))
        elif isinstance(node, ast_mod.ImportFrom):
            lvl = int(getattr(node, "level", 0) or 0)
            mod = node.module or ""
            if mod:
                targets.append((node.lineno, mod, lvl))
                for alias in node.names:
                    if alias.name != "*":
                        targets.append((node.lineno, f"{mod}.{alias.name}", lvl))
            elif lvl > 0:
                for alias in node.names:
                    if alias.name != "*":
                        targets.append((node.lineno, alias.name, lvl))
    for lineno, mod_name in extra_module_names:
        targets.append((lineno, mod_name, 0))

    found_files = []  # list of (display_path, real_path)
    seen_real_files = set()
    path_violations = []

    def _check_candidate(lineno: int, display_cand: str, root_in_jobs: bool) -> bool:
        if not (os.path.isfile(display_cand) or os.path.islink(display_cand)):
            return False
        real_cand = os.path.realpath(display_cand)
        if root_in_jobs:
            try:
                common = os.path.commonpath([allowed_root, real_cand])
            except Exception:
                common = ""
            if common != allowed_root or real_cand == allowed_root:
                path_violations.append({
                    "line": lineno,
                    "msg": f"Blocked imported module `{display_cand}`: escapes `{CAD_JOBS_DIR}`.",
                })
                return True
        if not os.path.isfile(real_cand) or not real_cand.endswith(".py"):
            return False
        if real_cand not in seen_real_files:
            seen_real_files.add(real_cand)
            found_files.append((display_cand, real_cand))
        return True

    for lineno, dotted, level in targets:
        parts = [p for p in dotted.split(".") if p]
        if not parts:
            continue
        if level == 0 and parts[0] in _TRUSTED_MODULES:
            continue

        if level > 0:
            if not source_dir:
                continue
            rel_base = source_dir
            for _ in range(level - 1):
                rel_base = os.path.dirname(rel_base)
            roots_for_target = [(rel_base, os.path.realpath(rel_base))]
        else:
            roots_for_target = search_roots

        for disp_root, real_root in roots_for_target:
            try:
                root_in_jobs = os.path.commonpath([allowed_root, real_root]) == allowed_root
            except Exception:
                root_in_jobs = False
            # Check intermediate package __init__.py files as Python executes them on import
            matched_here = False
            for idx in range(1, len(parts)):
                init_cand = os.path.join(disp_root, *parts[:idx], "__init__.py")
                if _check_candidate(lineno, init_cand, root_in_jobs):
                    matched_here = True
            leaf_py = os.path.join(disp_root, *parts) + ".py"
            leaf_init = os.path.join(disp_root, *parts, "__init__.py")
            if _check_candidate(lineno, leaf_py, root_in_jobs):
                matched_here = True
            if _check_candidate(lineno, leaf_init, root_in_jobs):
                matched_here = True
            if matched_here:
                break

    return found_files, path_violations


def _is_blend_corner_value(val_node, ast_mod) -> bool:
    if isinstance(val_node, ast_mod.Constant) and isinstance(val_node.value, str):
        norm = val_node.value.strip().lower().replace("-", "_").replace(" ", "_")
        return norm in ("blend", "blend_corner_type", "blendcornertype")
    if isinstance(val_node, ast_mod.Attribute):
        return val_node.attr == "BlendCornerType"
    return False


def _extract_referenced_signoff_paths(all_nodes, ast_mod) -> list:
    paths = []
    seen = set()
    for node in all_nodes:
        if isinstance(node, ast_mod.Constant) and isinstance(node.value, str):
            val = node.value.strip()
            if val.endswith("signoff_bundle.json") and val not in seen:
                seen.add(val)
                paths.append(val)
    return paths


_CAD_EDIT_MUTATION_CALLS = frozenset((
    "apply_timeline_edit",
    "edit_at_timeline_node",
    "edit_timeline_nodes",
))

_RAW_GEOM_MUTATION_CALLS = frozenset({
    "apply_timeline_edit",
    "edit_at_timeline_node",
    "edit_timeline_nodes",
    "extrude_distance",
    "extrude_to_face",
    "extrude_through_all",
    "revolve_profile",
    "loft_profiles",
    "sweep_profile",
    "shell_body",
    "apply_draft",
    "mirror_features",
    "split_body",
    "apply_fillet",
    "apply_rule_fillet",
    "apply_chamfer",
    "add_web",
    "add_rib",
    "combine_cut_keep_tools",
    "combine_bodies",
    "thicken_surface",
    "offset_faces_param",
    "add_interlocking_lip",
    "add_simple_holes",
    "add_counterbored_holes",
    "add_thread",
    "add_tapped_holes",
    "purge_part",
    "instance_component",
    "create_component",
    "remove_bodies",
    "circular_pattern_features",
    "edit_sketch",
    "ensure_user_params",
    "offset_plane",
    "insert_cots",
    "rehydrate_cots_manifest",
    "mirror_cots_occurrence",
    "add_rigid_group",
    "add_as_built_joint",
})


def _extract_script_literal_cids(
    tree,
    all_nodes,
    ast_mod,
    sdk_aliases: set,
    direct_stage_names: set,
    direct_cleanup_stage_names: set,
    direct_assert_names: set,
) -> set:
    """Return literal `creationId`s extracted ONLY from reachable stage/assert calls."""
    str_bindings = {}
    for node in all_nodes:
        if isinstance(node, ast_mod.Assign) and isinstance(node.value, ast_mod.Constant) and isinstance(node.value.value, str):
            for tgt in node.targets:
                if isinstance(tgt, ast_mod.Name):
                    str_bindings[tgt.id] = node.value.value
        elif (
            isinstance(node, ast_mod.AnnAssign)
            and isinstance(node.target, ast_mod.Name)
            and isinstance(node.value, ast_mod.Constant)
            and isinstance(node.value.value, str)
        ):
            str_bindings[node.target.id] = node.value.value

    def _resolve_str(expr):
        if isinstance(expr, ast_mod.Constant) and isinstance(expr.value, str):
            return expr.value
        if isinstance(expr, ast_mod.Name) and expr.id in str_bindings:
            return str_bindings[expr.id]
        return None

    direct_doc_guards = direct_stage_names | direct_cleanup_stage_names | direct_assert_names
    cids = set()
    for node in _walk_reachable(tree, ast_mod):
        if not isinstance(node, ast_mod.Call):
            continue
        ch = _attr_chain(node.func, ast_mod)
        is_doc_guard = (
            (len(ch) == 2 and ch[0] in sdk_aliases and ch[1] in ("stage", "cleanup_stage", "assert_active_document"))
            or (len(ch) == 1 and ch[0] in direct_doc_guards)
        )
        if not is_doc_guard:
            continue
        if node.args:
            v0 = _resolve_str(node.args[0])
            if v0 is not None:
                cids.add(v0)
            if len(node.args) >= 2:
                v1 = _resolve_str(node.args[1])
                if v1 is not None:
                    cids.add(v1)
        for kw in node.keywords:
            if kw.arg in ("clean_creation_id", "expected_creation_id", "creation_id", "dirty_creation_id"):
                vk = _resolve_str(kw.value)
                if vk is not None:
                    cids.add(vk)
    return cids


def _check_signoff_bundle_for_save(all_nodes, ast_mod, script_literal_cids: set, line: int):
    """Block cloud `.save()` when an applicable `signoff_bundle.json` exists with verdict != 'PASS'."""
    env_override = os.environ.get("FUSION_GUARD_SIGNOFF_JSON")
    if env_override is None:
        env_override = os.environ.get("CAD_SIGNOFF_BUNDLE_PATH")
    candidates = []  # list of (path, strict_no_cid_filter)
    if env_override is not None:
        if env_override.strip() and os.path.isfile(env_override.strip()):
            candidates.append((env_override.strip(), True))
    else:
        for ref_p in _extract_referenced_signoff_paths(all_nodes, ast_mod):
            if os.path.isfile(ref_p):
                candidates.append((ref_p, True))
        if not candidates:
            existing_defaults = [
                p for p in (_SIGNOFF_BUNDLE_PATH, _ALT_SIGNOFF_BUNDLE_PATH, _CLEANUP_REPORT_PATH)
                if os.path.isfile(p)
            ]
            if existing_defaults:
                newest = max(existing_defaults, key=lambda p: os.path.getmtime(p))
                candidates.append((newest, False))

    for path, strict in candidates:
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except Exception as exc:
            return {
                "line": line,
                "msg": f"Blocked `.save()`: unreadable signoff bundle `{path}` ({exc}); require `verdict == 'PASS'` or tag `# CHECKPOINT_SAVE_MID_BUILD`.",
            }
        if not isinstance(data, dict):
            return {
                "line": line,
                "msg": f"Blocked `.save()`: malformed signoff bundle `{path}`; require `verdict == 'PASS'` or tag `# CHECKPOINT_SAVE_MID_BUILD`.",
            }
        if not strict:
            fp_raw = data.get("clean_fingerprint")
            if isinstance(fp_raw, dict):
                fp_cid = fp_raw.get("creation_id")
            elif isinstance(fp_raw, str) and fp_raw.strip():
                fp_cid = fp_raw.strip().split("|", 1)[0].strip() or None
            else:
                fp_cid = None
            bundle_cid = (
                fp_cid
                or (data.get("audit") or {}).get("creation_id")
                or data.get("creation_id")
            )
            if bundle_cid and script_literal_cids and str(bundle_cid) not in script_literal_cids:
                continue
        verdict = str(data.get("verdict") or "").strip().upper()
        if verdict != "PASS":
            return {
                "line": line,
                "msg": (
                    f"Blocked `.save()`: `{path}` has `verdict={verdict or 'UNKNOWN'}` (requires `PASS`); "
                    "fix sign-off failures first or tag `# CHECKPOINT_SAVE_MID_BUILD` for mid-build checkpoints."
                ),
            }
    return None


_SDK_SYMS_VERSION = 3
_SDK_SYMS_MEMO = {}


def _format_default_expr(node, ast_mod) -> str:
    if isinstance(node, ast_mod.Constant):
        return repr(node.value)
    if isinstance(node, ast_mod.Name):
        return node.id
    if isinstance(node, ast_mod.Tuple) and not node.elts:
        return "()"
    if isinstance(node, ast_mod.List) and not node.elts:
        return "[]"
    return "..."


def _extract_fn_sig(fn_node, ast_mod) -> dict:
    a = fn_node.args
    posonly = [x.arg for x in a.posonlyargs]
    pos_or_kw = [x.arg for x in a.args]
    pos_names = posonly + pos_or_kw
    n_pos = len(pos_names)
    n_def = len(a.defaults)
    min_pos = max(0, n_pos - n_def)

    parts = []
    def_offset = n_pos - n_def
    for idx, pname in enumerate(pos_names):
        if idx >= def_offset:
            d_str = _format_default_expr(a.defaults[idx - def_offset], ast_mod)
            parts.append(f"{pname}={d_str}")
        else:
            parts.append(pname)
        if posonly and idx == len(posonly) - 1:
            parts.append("/")
    if a.vararg is not None:
        parts.append(f"*{a.vararg.arg}")
    elif a.kwonlyargs:
        parts.append("*")
    kwonly_names = []
    kwonly_req = []
    for karg, kdef in zip(a.kwonlyargs, a.kw_defaults):
        kwonly_names.append(karg.arg)
        if kdef is None:
            kwonly_req.append(karg.arg)
            parts.append(karg.arg)
        else:
            parts.append(f"{karg.arg}={_format_default_expr(kdef, ast_mod)}")
    if a.kwarg is not None:
        parts.append(f"**{a.kwarg.arg}")
    return {
        "kind": "fn",
        "pos_names": pos_names,
        "n_posonly": len(posonly),
        "min_pos": min_pos,
        "max_pos": n_pos,
        "has_vararg": a.vararg is not None,
        "kwonly_req": kwonly_req,
        "has_varkw": a.kwarg is not None,
        "sig": f"{fn_node.name}({', '.join(parts)})",
    }


def _parse_module_public_symbols(
    path: str,
    ast_mod,
    *,
    _mod_cache: dict | None = None,
    _visiting: set | None = None,
) -> tuple:
    """Return `(syms, export_sets, getattr_reexports)` parsed from a Python module AST, resolving local sibling `ImportFrom`s."""
    real_p = os.path.realpath(path)
    if _mod_cache is None:
        _mod_cache = {}
    if _visiting is None:
        _visiting = set()
    if real_p in _visiting:
        return {}, {}, []
    _visiting.add(real_p)
    try:
        with open(path, "r", encoding="utf-8") as fh:
            tree = ast_mod.parse(fh.read())
    except Exception:
        _visiting.discard(real_p)
        return {}, {}, []

    mod_dir = os.path.dirname(path)
    syms = {}
    export_sets = {}
    helper_imports = {}
    getattr_node = None

    def _is_local_sibling(mod_top: str) -> bool:
        return bool(mod_top) and os.path.isfile(os.path.join(mod_dir, f"{mod_top}.py"))

    def _resolve_helper_mod(fn_node) -> str | None:
        alias_map = {}
        local_candidates = []
        for sub in ast_mod.walk(fn_node):
            if isinstance(sub, ast_mod.Import):
                for al in sub.names:
                    top = al.name.split(".", 1)[0]
                    if _is_local_sibling(top):
                        bound = al.asname or top
                        alias_map[bound] = top
                        if top not in local_candidates:
                            local_candidates.append(top)
        if not local_candidates:
            return None
        # Track globals assigned from an imported sibling alias (e.g. `_SHAPE2D_MOD = _s2d`)
        for sub in ast_mod.walk(fn_node):
            if isinstance(sub, ast_mod.Assign) and isinstance(sub.value, ast_mod.Name) and sub.value.id in alias_map:
                for tgt in sub.targets:
                    if isinstance(tgt, ast_mod.Name):
                        alias_map[tgt.id] = alias_map[sub.value.id]
        for sub in ast_mod.walk(fn_node):
            if isinstance(sub, ast_mod.Return) and isinstance(sub.value, ast_mod.Name) and sub.value.id in alias_map:
                return alias_map[sub.value.id]
        return local_candidates[0]

    for n in tree.body:
        if isinstance(n, (ast_mod.FunctionDef, ast_mod.AsyncFunctionDef)):
            if n.name == "__getattr__":
                getattr_node = n
            elif n.name.startswith("_"):
                resolved = _resolve_helper_mod(n)
                if resolved:
                    helper_imports[n.name] = resolved
            else:
                syms[n.name] = _extract_fn_sig(n, ast_mod)
        elif isinstance(n, ast_mod.ClassDef):
            if not n.name.startswith("_"):
                syms[n.name] = {"kind": "class"}
        elif isinstance(n, ast_mod.Assign):
            for t in n.targets:
                if isinstance(t, ast_mod.Name):
                    if not t.id.startswith("_"):
                        if isinstance(n.value, ast_mod.Name) and n.value.id in syms:
                            syms[t.id] = dict(syms[n.value.id])
                        else:
                            syms[t.id] = {"kind": "val"}
                    elif t.id.endswith("_EXPORTS"):
                        val = n.value
                        seq = None
                        if isinstance(val, (ast_mod.Set, ast_mod.List, ast_mod.Tuple)):
                            seq = val.elts
                        elif isinstance(val, ast_mod.Call) and val.args and isinstance(val.args[0], (ast_mod.Set, ast_mod.List, ast_mod.Tuple)):
                            seq = val.args[0].elts
                        if seq is not None:
                            export_sets[t.id] = [
                                e.value for e in seq if isinstance(e, ast_mod.Constant) and isinstance(e.value, str)
                            ]
        elif isinstance(n, ast_mod.AnnAssign) and isinstance(n.target, ast_mod.Name):
            if not n.target.id.startswith("_"):
                syms[n.target.id] = {"kind": "val"}
        elif isinstance(n, ast_mod.ImportFrom):
            sib_syms = None
            lvl = int(getattr(n, "level", 0) or 0)
            if n.module and lvl <= 1:
                top_mod = n.module.split(".", 1)[0]
                if _is_local_sibling(top_mod):
                    sib_path = os.path.join(mod_dir, f"{top_mod}.py")
                    sib_real = os.path.realpath(sib_path)
                    if sib_real not in _mod_cache:
                        _mod_cache[sib_real] = _parse_module_public_symbols(
                            sib_path, ast_mod, _mod_cache=_mod_cache, _visiting=_visiting
                        )[0]
                    sib_syms = _mod_cache[sib_real]
            for al in n.names:
                if al.name == "*":
                    if sib_syms:
                        for snm, sinfo in sib_syms.items():
                            if not snm.startswith("_"):
                                syms[snm] = dict(sinfo)
                    continue
                bound = al.asname or al.name
                if not bound.startswith("_"):
                    if sib_syms and al.name in sib_syms:
                        syms[bound] = dict(sib_syms[al.name])
                    else:
                        syms[bound] = {"kind": "val"}

    getattr_reexports = []  # list of (names_list, target_mod_name_or_None)
    if getattr_node is not None:
        for sub in ast_mod.walk(getattr_node):
            if not isinstance(sub, ast_mod.If):
                continue
            names = []
            test = sub.test
            if isinstance(test, ast_mod.Compare) and len(test.ops) == 1 and len(test.comparators) == 1:
                op = test.ops[0]
                comp = test.comparators[0]
                if isinstance(op, ast_mod.In):
                    if isinstance(comp, ast_mod.Name) and comp.id in export_sets:
                        names = list(export_sets[comp.id])
                    elif isinstance(comp, (ast_mod.Tuple, ast_mod.List, ast_mod.Set)):
                        names = [e.value for e in comp.elts if isinstance(e, ast_mod.Constant) and isinstance(e.value, str)]
                elif isinstance(op, ast_mod.Eq) and isinstance(comp, ast_mod.Constant) and isinstance(comp.value, str):
                    names = [comp.value]
            if not names:
                continue
            target_mod = None
            body_aliases = {}
            for bnode in sub.body:
                for inner in ast_mod.walk(bnode):
                    if isinstance(inner, ast_mod.Import):
                        for al in inner.names:
                            top = al.name.split(".", 1)[0]
                            if _is_local_sibling(top):
                                body_aliases[al.asname or top] = top
                    elif isinstance(inner, ast_mod.Call) and isinstance(inner.func, ast_mod.Name) and inner.func.id in helper_imports:
                        target_mod = helper_imports[inner.func.id]
            if target_mod is None and body_aliases:
                # Prefer the alias passed to `getattr(<alias>, name)` if present
                for bnode in sub.body:
                    for inner in ast_mod.walk(bnode):
                        if (
                            isinstance(inner, ast_mod.Call)
                            and isinstance(inner.func, ast_mod.Name)
                            and inner.func.id == "getattr"
                            and inner.args
                            and isinstance(inner.args[0], ast_mod.Name)
                            and inner.args[0].id in body_aliases
                        ):
                            target_mod = body_aliases[inner.args[0].id]
                            break
                    if target_mod:
                        break
                if target_mod is None:
                    target_mod = next(iter(body_aliases.values()))
            getattr_reexports.append((names, target_mod))

    _visiting.discard(real_p)
    _mod_cache[real_p] = syms
    return syms, export_sets, getattr_reexports


def _load_cad_sdk_symbols(scripts_dir: str | None = None, cache_path: str | None = None) -> dict:
    """Load public symbol table & signatures for trusted `cad_sdk.py` (mtime-cached JSON; fails open to `{}`)."""
    import ast

    sdir = os.path.realpath(scripts_dir) if scripts_dir else _TRUSTED_SCRIPTS_DIR
    sdk_path = os.path.join(sdir, "cad_sdk.py")
    if not os.path.isfile(sdk_path):
        return {}
    cpath = cache_path or os.environ.get("CAD_SDK_SYMBOLS_CACHE") or os.path.expanduser("~/.cache/fusion-cad/cad_sdk_symbols.json")

    try:
        watched_files = sorted(
            os.path.join(sdir, fn)
            for fn in os.listdir(sdir)
            if fn.endswith(".py") and os.path.isfile(os.path.join(sdir, fn))
        )
        current_key = [[p, os.path.getmtime(p)] for p in watched_files]
    except OSError:
        return {}

    memo_key = (sdir, cpath)
    memo_entry = _SDK_SYMS_MEMO.get(memo_key)
    if memo_entry is not None and memo_entry.get("key") == current_key:
        return memo_entry["symbols"]

    try:
        with open(cpath, "r", encoding="utf-8") as fh:
            cached = json.load(fh)
        if (
            isinstance(cached, dict)
            and cached.get("version") == _SDK_SYMS_VERSION
            and cached.get("scripts_dir") == sdir
            and cached.get("key") == current_key
            and isinstance(cached.get("symbols"), dict)
        ):
            _SDK_SYMS_MEMO[memo_key] = cached
            return cached["symbols"]
    except Exception:
        pass

    try:
        mod_cache = {}
        syms, _exports, reexports = _parse_module_public_symbols(sdk_path, ast, _mod_cache=mod_cache)
        for names, target_mod in reexports:
            target_syms = None
            if target_mod:
                tpath = os.path.join(sdir, f"{target_mod}.py")
                if os.path.isfile(tpath):
                    treal = os.path.realpath(tpath)
                    if treal not in mod_cache:
                        mod_cache[treal] = _parse_module_public_symbols(tpath, ast, _mod_cache=mod_cache)[0]
                    target_syms = mod_cache[treal]
            for nm in names:
                if nm in syms:
                    continue
                if target_syms and nm in target_syms:
                    syms[nm] = target_syms[nm]
                else:
                    syms[nm] = {"kind": "val"}
    except Exception:
        return {}

    payload = {
        "version": _SDK_SYMS_VERSION,
        "scripts_dir": sdir,
        "key": current_key,
        "symbols": syms,
    }
    try:
        cdir = os.path.dirname(cpath)
        if cdir:
            os.makedirs(cdir, exist_ok=True)
        tmp = f"{cpath}.{os.getpid()}.tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(payload, fh)
        os.replace(tmp, cpath)
    except Exception:
        pass
    _SDK_SYMS_MEMO[memo_key] = payload
    return syms


def _check_sdk_calls(all_nodes, ast_mod, explicit_cad_sdk_aliases: set, sdk_syms: dict) -> list:
    """Validate `<alias>.<name>(...)` calls against `cad_sdk.py`'s public symbols, positional arity, and required kw-only args."""
    if not explicit_cad_sdk_aliases or not sdk_syms:
        return []
    import difflib

    viols = []
    all_names = None
    for node in all_nodes:
        if not isinstance(node, ast_mod.Call):
            continue
        fn = node.func
        if not (isinstance(fn, ast_mod.Attribute) and isinstance(fn.value, ast_mod.Name)):
            continue
        alias = fn.value.id
        if alias not in explicit_cad_sdk_aliases:
            continue
        name = fn.attr
        if name.startswith("__") and name.endswith("__"):
            continue
        info = sdk_syms.get(name)
        if info is None:
            if all_names is None:
                all_names = sorted(sdk_syms.keys())
            exact_ci = [m for m in all_names if m.lower() == name.lower() and m != name]
            matches = (exact_ci + [m for m in difflib.get_close_matches(name, all_names, n=3, cutoff=0.6) if m not in exact_ci])[:3]
            if matches:
                sugg = ", ".join(f"`{alias}.{m}`" for m in matches)
                msg = f"Unknown `cad_sdk` symbol `{alias}.{name}()` (did you mean: {sugg}?)."
            else:
                msg = f"Unknown `cad_sdk` symbol `{alias}.{name}()` (not exported by `cad_sdk.py`)."
            viols.append({"line": node.lineno, "msg": msg})
            continue
        if info.get("kind") != "fn":
            continue
        if any(isinstance(a, ast_mod.Starred) for a in node.args) or any(kw.arg is None for kw in node.keywords):
            continue
        n_pos = len(node.args)
        max_pos = info["max_pos"]
        min_pos = info["min_pos"]
        n_posonly = info["n_posonly"]
        pos_names = info["pos_names"]
        sig = info["sig"]
        if not info["has_vararg"] and n_pos > max_pos:
            viols.append({
                "line": node.lineno,
                "msg": f"`{alias}.{name}()` takes at most {max_pos} positional argument(s), got {n_pos}; signature: `{sig}`.",
            })
            continue
        kw_names = {kw.arg for kw in node.keywords if kw.arg is not None}
        missing = [
            pos_names[i]
            for i in range(n_pos, min_pos)
            if i < n_posonly or pos_names[i] not in kw_names
        ]
        missing_kw = [k for k in info.get("kwonly_req", ()) if k not in kw_names]
        if missing or missing_kw:
            miss_parts = [f"`{m}`" for m in missing] + [f"`{m}=`" for m in missing_kw]
            viols.append({
                "line": node.lineno,
                "msg": f"`{alias}.{name}()` missing required argument(s) {', '.join(miss_parts)} (got {n_pos} positional); signature: `{sig}`.",
            })
    return viols


def lint_fusion_script(
    script: str,
    *,
    _allow_job_loader: bool = True,
    _is_imported_spec: bool = False,
    _source_path: str = None,
    _visited_specs: set = None,
    _inherited_allow_blend_chamfer: bool = False,
    _doc_cid: str = "<creationId>",
) -> list:
    """AST-lint a mutating Fusion Python script and return `[{line, msg}, ...]` violations."""
    import ast

    try:
        tree = ast.parse(script)
    except SyntaxError as e:
        return [{"line": e.lineno or 1, "msg": f"Python SyntaxError: {e.msg}"}]

    if _allow_job_loader:
        job_path = _match_cad_job_loader(tree, ast)
        if job_path is not None:
            job_src, err = _validate_and_read_cad_job(job_path)
            if err is not None:
                return [{"line": 1, "msg": err}]
            sub_violations = lint_fusion_script(
                job_src,
                _allow_job_loader=False,
                _source_path=job_path,
                _visited_specs={os.path.realpath(job_path)},
                _doc_cid=_doc_cid,
            )
            return [{"line": v["line"], "msg": f"[{job_path}] {v['msg']}"} for v in sub_violations]
        non_blank = sum(1 for ln in script.splitlines() if ln.strip())
        if non_blank > _MAX_INLINE_LINES:
            return [{
                "line": 1,
                "msg": (
                    f"Inline script is {non_blank} non-blank lines (>{_MAX_INLINE_LINES} cap); write to `{CAD_JOBS_DIR}/<name>.py` "
                    f"and invoke via the loader:\n{_CAD_JOB_LOADER_TEMPLATE}"
                ),
            }]

    violations = []
    # Imported pure-data spec modules cannot invoke escape-hatch comment directives
    directives = set() if _is_imported_spec else _extract_comment_directives(script)
    allow_save = "USER_APPROVED_SAVE" in directives
    allow_base_feature = "ALLOW_BASE_FEATURE_FALLBACK" in directives
    allow_sdk_reload = "ALLOW_SDK_RELOAD" in directives
    allow_blend_chamfer = _inherited_allow_blend_chamfer or ("ALLOW_BLEND_CHAMFER" in directives)
    allow_checkpoint_save = (
        "CHECKPOINT_SAVE_MID_BUILD" in directives or "ALLOW_SAVE_WITH_FAILING_SIGNOFF" in directives
    )
    is_stage0 = "STAGE_0_SETUP" in directives
    has_assert_active_doc = False
    is_parts_spec = _is_part_spec_path(_source_path) if _is_imported_spec else False

    sdk_aliases = {"sdk", "cad_sdk"}
    explicit_cad_sdk_aliases = set()
    cad_edit_aliases = {"cad_edit"}
    runner_module_aliases = set(_RUNNER_MODULE_NAMES)
    builtins_aliases = {"builtins", "__builtins__"}
    direct_stage_names = set()
    direct_cleanup_stage_names = set()
    direct_assert_names = set()
    direct_compile_names = set()
    direct_signoff_names = set()
    direct_save_new_doc_names = set()
    direct_doc_save_names = set()
    direct_reload_names = set()
    direct_import_module_names = set()
    extra_import_targets = []

    # Single-pass AST walk: build all_nodes + parent_map, scan imports, and detect .save/.saveAs/.close
    all_nodes = [tree]
    parent_map = {}
    has_save_or_close = False
    for node in all_nodes:
        for child in ast.iter_child_nodes(node):
            parent_map[child] = node
            all_nodes.append(child)
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "cad_sdk":
                    bound_sdk = alias.asname or alias.name
                    sdk_aliases.add(bound_sdk)
                    explicit_cad_sdk_aliases.add(bound_sdk)
                elif alias.name == "cad_edit":
                    cad_edit_aliases.add(alias.asname or alias.name)
                elif alias.name in _RUNNER_MODULE_NAMES:
                    runner_module_aliases.add(alias.asname or alias.name)
                elif alias.name == "builtins":
                    builtins_aliases.add(alias.asname or alias.name)
                elif alias.name == "runpy":
                    violations.append({
                        "line": node.lineno,
                        "msg": (
                            f"Use `runpy` only as the exact 2-statement loader for `{CAD_JOBS_DIR}/<name>.py` "
                            f"(no extra imports, variables, or `sdk.stage` in the wrapper; put all logic inside `def run(_c):` in the job file). "
                            f"Copy-paste:\n{_CAD_JOB_LOADER_TEMPLATE}"
                        ),
                    })
        elif isinstance(node, ast.ImportFrom):
            if node.module == "runpy":
                violations.append({
                    "line": node.lineno,
                    "msg": (
                        f"Use `runpy` only as the exact 2-statement loader for `{CAD_JOBS_DIR}/<name>.py` "
                        f"(no extra imports, variables, or `sdk.stage` in the wrapper; put all logic inside `def run(_c):` in the job file). "
                        f"Copy-paste:\n{_CAD_JOB_LOADER_TEMPLATE}"
                    ),
                })
            if node.module in ("cad_sdk", "cad_compiler"):
                for alias in node.names:
                    bound = alias.asname or alias.name
                    if alias.name == "stage":
                        direct_stage_names.add(bound)
                    elif alias.name == "cleanup_stage":
                        direct_cleanup_stage_names.add(bound)
                    elif alias.name == "assert_active_document":
                        direct_assert_names.add(bound)
                    elif alias.name == "compile_part":
                        direct_compile_names.add(bound)
                    elif alias.name == "full_signoff_bundle":
                        direct_signoff_names.add(bound)
                    elif alias.name == "save_new_clean_document":
                        direct_save_new_doc_names.add(bound)
                        has_save_or_close = True
                        if not allow_save:
                            violations.append({
                                "line": node.lineno,
                                "msg": "`save_new_clean_document` needs `# USER_APPROVED_SAVE`.",
                            })
            elif node.module == "importlib":
                for alias in node.names:
                    if alias.name == "reload":
                        direct_reload_names.add(alias.asname or alias.name)
                    elif alias.name == "import_module":
                        direct_import_module_names.add(alias.asname or alias.name)
            if node.module and "adsk" in node.module:
                for alias in node.names:
                    if alias.name == "TemporaryBRepManager" and not allow_base_feature:
                        violations.append({
                            "line": node.lineno,
                            "msg": "Ban `TemporaryBRepManager` in mutations; use readOnly or `# ALLOW_BASE_FEATURE_FALLBACK`.",
                        })
                    elif _is_imported_spec and alias.name == "Application":
                        violations.append({
                            "line": node.lineno,
                            "msg": (
                                "Ban `Application` handle access in imported helper/spec module; "
                                'pass `design`/`root` from the runner\'s `with sdk.stage("<cid>") as (doc, design, root):` '
                                "into helper functions instead of `adsk.core.Application.get()`."
                            ),
                        })
        elif isinstance(node, ast.Attribute):
            if node.attr in _SAVE_CLOSE_ATTRS:
                has_save_or_close = True
        elif isinstance(node, ast.Call):
            fn = node.func
            if isinstance(fn, ast.Name) and fn.id in _SAVE_CLOSE_ATTRS:
                has_save_or_close = True

    def _target_var_names(target) -> set:
        return {n.id for n in ast.walk(target) if isinstance(n, ast.Name)}

    def _body_mutates_collection(nodes, target_names: set, coll_attr: str) -> bool:
        for root_n in nodes:
            for sub in ast.walk(root_n):
                if isinstance(sub, ast.Attribute) and sub.attr in _MUTATING_COLL_ATTRS:
                    if isinstance(sub.value, ast.Name) and sub.value.id in target_names:
                        return True
                    if isinstance(sub.value, ast.Attribute) and sub.value.attr == coll_attr:
                        return True
        return False

    def _is_readonly_collection_probe(attr_node) -> bool:
        """Return True only for read-only `.count`/`.item*`, `for x in coll`, or `list(coll)` probes."""
        par = parent_map.get(attr_node)
        if isinstance(par, ast.Attribute) and par.value is attr_node:
            if par.attr == "count":
                return True
            if par.attr in ("item", "itemByName"):
                grand = parent_map.get(par)
                if isinstance(grand, ast.Call) and grand.func is par:
                    gg = parent_map.get(grand)
                    if isinstance(gg, ast.Attribute) and gg.attr in _MUTATING_COLL_ATTRS:
                        return False
                    return True
            return False
        if isinstance(par, ast.For) and par.iter is attr_node:
            return not _body_mutates_collection(par.body + par.orelse, _target_var_names(par.target), attr_node.attr)
        if isinstance(par, ast.comprehension) and par.iter is attr_node:
            comp_node = parent_map.get(par)
            if comp_node is not None and _body_mutates_collection([comp_node], _target_var_names(par.target), attr_node.attr):
                return False
            return True
        if (
            isinstance(par, ast.Call)
            and isinstance(par.func, ast.Name)
            and par.func.id in ("list", "tuple", "len")
            and len(par.args) == 1
            and par.args[0] is attr_node
            and not par.keywords
        ):
            grand = parent_map.get(par)
            if isinstance(grand, ast.Attribute) and grand.attr in _MUTATING_COLL_ATTRS:
                return False
            if isinstance(grand, ast.For) and grand.iter is par:
                return not _body_mutates_collection(grand.body + grand.orelse, _target_var_names(grand.target), attr_node.attr)
            return True
        # Allow local read-only alias `efs = comp.features.extrudeFeatures` when EVERY use of `efs` is a read-only probe
        if (
            isinstance(par, ast.Assign)
            and par.value is attr_node
            and len(par.targets) == 1
            and isinstance(par.targets[0], ast.Name)
        ):
            var_name = par.targets[0].id
            uses = [
                n for n in all_nodes
                if isinstance(n, ast.Name)
                and n.id == var_name
                and isinstance(n.ctx, ast.Load)
            ]
            if not uses:
                return False
            for u in uses:
                up = parent_map.get(u)
                if isinstance(up, ast.Attribute) and up.value is u:
                    if up.attr == "count":
                        continue
                    if up.attr in ("item", "itemByName"):
                        ug = parent_map.get(up)
                        if isinstance(ug, ast.Call) and ug.func is up:
                            ugg = parent_map.get(ug)
                            if isinstance(ugg, ast.Attribute) and ugg.attr in _MUTATING_COLL_ATTRS:
                                return False
                            continue
                    return False
                if isinstance(up, ast.For) and up.iter is u:
                    if _body_mutates_collection(up.body + up.orelse, _target_var_names(up.target), attr_node.attr):
                        return False
                    continue
                if (
                    isinstance(up, ast.Call)
                    and isinstance(up.func, ast.Name)
                    and up.func.id in ("list", "tuple", "len")
                    and len(up.args) == 1
                    and up.args[0] is u
                    and not up.keywords
                ):
                    continue
                return False
            return True
        return False

    def _is_valid_sdk_stage_call(call_node) -> bool:
        if not isinstance(call_node, ast.Call):
            return False
        n_args = len(call_node.args) + len(call_node.keywords)
        ch = _attr_chain(call_node.func, ast)
        if n_args >= 1 and (
            (len(ch) == 2 and ch[0] in sdk_aliases and ch[1] == "stage")
            or (len(ch) == 1 and ch[0] in direct_stage_names)
        ):
            return True
        if n_args >= 2 and (
            (len(ch) == 2 and ch[0] in sdk_aliases and ch[1] == "cleanup_stage")
            or (len(ch) == 1 and ch[0] in direct_cleanup_stage_names)
        ):
            return True
        return False

    # Conditional document-taint fixed-point (skipped when script has no .save/.saveAs/.close)
    tainted_doc_vars = set()
    if has_save_or_close and (not allow_save or not allow_checkpoint_save):
        def _is_doc_returning_expr(expr) -> bool:
            if isinstance(expr, ast.Name):
                return expr.id in tainted_doc_vars
            if isinstance(expr, ast.Attribute):
                if expr.attr in _DOC_SOURCE_ATTRS:
                    return True
                if expr.attr in _NON_DOC_ATTRS:
                    return False
                return _is_doc_returning_expr(expr.value)
            if isinstance(expr, ast.Call):
                ch = _attr_chain(expr.func, ast)
                last_fn = ch[-1] if ch else ""
                if last_fn in _NON_DOC_CONSTRUCTORS:
                    return False
                if last_fn == "assert_active_document" or last_fn in direct_assert_names:
                    return True
                if last_fn in ("item", "itemByName") and isinstance(expr.func, ast.Attribute) and _is_doc_returning_expr(expr.func.value):
                    return True
                return any(a in _DOC_SOURCE_ATTRS for a in ch)
            if isinstance(expr, ast.Subscript):
                return _is_doc_returning_expr(expr.value)
            return False

        def _taint_target(tgt, val_expr) -> bool:
            before = len(tainted_doc_vars)
            if isinstance(tgt, ast.Name):
                if _is_doc_returning_expr(val_expr):
                    tainted_doc_vars.add(tgt.id)
            elif isinstance(tgt, (ast.Tuple, ast.List)):
                if isinstance(val_expr, ast.Call):
                    ch_v = _attr_chain(val_expr.func, ast)
                    if (len(ch_v) == 2 and ch_v[0] in sdk_aliases and ch_v[1] == "ctx") or (
                        len(ch_v) == 1 and ch_v[0] == "ctx"
                    ):
                        # sdk.ctx() returns (app, doc, design, root) — taint index 1 (doc)
                        if len(tgt.elts) >= 2 and isinstance(tgt.elts[1], ast.Name):
                            tainted_doc_vars.add(tgt.elts[1].id)
                if isinstance(val_expr, (ast.Tuple, ast.List)) and len(val_expr.elts) == len(tgt.elts):
                    for sub_t, sub_v in zip(tgt.elts, val_expr.elts):
                        _taint_target(sub_t, sub_v)
                elif _is_doc_returning_expr(val_expr):
                    for sub_t in tgt.elts:
                        if isinstance(sub_t, ast.Name):
                            tainted_doc_vars.add(sub_t.id)
            return len(tainted_doc_vars) != before

        taint_stmts = [n for n in all_nodes if isinstance(n, (ast.With, ast.Assign, ast.AnnAssign, ast.NamedExpr, ast.For))]
        for _ in range(6):
            changed = False
            for node in taint_stmts:
                if isinstance(node, ast.With):
                    for item in node.items:
                        if _is_valid_sdk_stage_call(item.context_expr):
                            opt = item.optional_vars
                            if isinstance(opt, (ast.Tuple, ast.List)) and opt.elts and isinstance(opt.elts[0], ast.Name):
                                if opt.elts[0].id not in tainted_doc_vars:
                                    tainted_doc_vars.add(opt.elts[0].id)
                                    changed = True
                            elif isinstance(opt, ast.Name) and opt.id not in tainted_doc_vars:
                                tainted_doc_vars.add(opt.id)
                                changed = True
                elif isinstance(node, ast.Assign):
                    for tgt in node.targets:
                        if _taint_target(tgt, node.value):
                            changed = True
                elif isinstance(node, ast.AnnAssign) and node.value is not None:
                    if _taint_target(node.target, node.value):
                        changed = True
                elif isinstance(node, ast.NamedExpr):
                    if _taint_target(node.target, node.value):
                        changed = True
                elif isinstance(node, ast.For):
                    if _taint_target(node.target, node.iter):
                        changed = True
            if not changed:
                break

    if not is_stage0 and not _is_imported_spec:
        for rnode in _walk_reachable(tree, ast):
            if isinstance(rnode, ast.With):
                for item in rnode.items:
                    if _is_valid_sdk_stage_call(item.context_expr):
                        has_assert_active_doc = True
                        break
            elif isinstance(rnode, ast.Call):
                ch = _attr_chain(rnode.func, ast)
                if (
                    (len(ch) == 2 and ch[0] in sdk_aliases and ch[1] == "assert_active_document")
                    or (len(ch) == 1 and ch[0] in direct_assert_names)
                ) and (len(rnode.args) + len(rnode.keywords) >= 1):
                    has_assert_active_doc = True
            if has_assert_active_doc:
                break

    # Propagate local function/method aliases
    for _ in range(3):
        for node in all_nodes:
            if isinstance(node, (ast.Assign, ast.AnnAssign)):
                val = node.value
                if val is None:
                    continue
                tgts = node.targets if isinstance(node, ast.Assign) else [node.target]
                names = [t.id for t in tgts if isinstance(t, ast.Name)]
                if not names:
                    continue
                val_ch = _attr_chain(val, ast)
                val_last = val_ch[-1] if val_ch else ""
                if val_last == "compile_part" or (len(val_ch) == 1 and val_last in direct_compile_names):
                    direct_compile_names.update(names)
                elif val_last == "save_new_clean_document" or (len(val_ch) == 1 and val_last in direct_save_new_doc_names):
                    direct_save_new_doc_names.update(names)
                elif val_last == "cleanup_stage" or (len(val_ch) == 1 and val_last in direct_cleanup_stage_names):
                    direct_cleanup_stage_names.update(names)
                elif val_last == "stage" and len(val_ch) == 2 and val_ch[0] in sdk_aliases:
                    direct_stage_names.update(names)
                elif val_last == "assert_active_document" or (len(val_ch) == 1 and val_last in direct_assert_names):
                    direct_assert_names.update(names)
                elif len(val_ch) >= 2 and val_last in ("save", "saveAs"):
                    recv_l = val_ch[-2].lower()
                    is_non_doc = recv_l in _NON_DOC_RECEIVERS or ("doc" not in recv_l and recv_l.endswith(_NON_DOC_SUFFIXES))
                    if val_last == "saveAs" or val_ch[-2] in tainted_doc_vars or not is_non_doc:
                        direct_doc_save_names.update(names)
                elif len(val_ch) == 1 and val_last in direct_doc_save_names:
                    direct_doc_save_names.update(names)

    protected_reflection_roots = sdk_aliases | runner_module_aliases | tainted_doc_vars | {"doc", "document", "activeDocument"}

    checked_calls = _BASE_CHECKED_CALLS | direct_reload_names | direct_import_module_names
    _seen_attr_lines = set()
    doc_save_line = None
    for node in all_nodes:
        if isinstance(node, ast.Assign):
            for tgt in node.targets:
                if isinstance(tgt, ast.Attribute):
                    if tgt.attr == "isFixed" and isinstance(node.value, ast.Constant) and node.value.value is True:
                        violations.append({
                            "line": node.lineno,
                            "msg": "Ban `isFixed = True`; constrain to datums and call `sdk.finish_sketch(sk)`.",
                        })
        elif isinstance(node, ast.Attribute):
            if node.attr in ("__dict__", "__call__"):
                ch_a = _attr_chain(node, ast)
                if ch_a and (ch_a[0] in protected_reflection_roots or any(tok in ("compile_part", "save", "saveAs") for tok in ch_a)):
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban reflective `{node.attr}` access on `{'.'.join(ch_a[:2])}` (call SDK/compiler APIs directly).",
                    })
            if _is_imported_spec:
                if node.attr in ("deleteMe", "deleteObject"):
                    if is_parts_spec:
                        key = (node.lineno, node.attr)
                        if key not in _seen_attr_lines:
                            _seen_attr_lines.add(key)
                            violations.append({
                                "line": node.lineno,
                                "msg": (
                                    f"Ban `{node.attr}` inside part spec module under `{CAD_JOBS_DIR}/parts/` "
                                    "(part specs must be pure data; move cleanup/deletion logic to a helper outside `parts/` or the staged runner)."
                                ),
                            })
                elif node.attr in _HELPER_BANNED_ATTRS:
                    key = (node.lineno, node.attr)
                    if key not in _seen_attr_lines:
                        _seen_attr_lines.add(key)
                        if node.attr == "Application":
                            msg_spec = (
                                "Ban `Application` handle access in imported helper/spec module; "
                                'pass `design`/`root` from the runner\'s `with sdk.stage("<cid>") as (doc, design, root):` '
                                "into helper functions instead of `adsk.core.Application.get()`."
                            )
                        else:
                            msg_spec = (
                                f"Ban document-source attribute `{node.attr}` in imported helper/spec module; "
                                'pass `design`/`root` from the runner\'s `with sdk.stage("<cid>") as (doc, design, root):` instead.'
                            )
                        violations.append({"line": node.lineno, "msg": msg_spec})
            rule = _BANNED_ATTRS.get(node.attr)
            if rule is not None:
                allow_tag, allow_probe, msg = rule
                key = (node.lineno, node.attr)
                if (
                    key not in _seen_attr_lines
                    and (allow_tag is None or allow_tag not in directives)
                    and (not allow_probe or not _is_readonly_collection_probe(node))
                ):
                    _seen_attr_lines.add(key)
                    violations.append({"line": node.lineno, "msg": msg})
        elif isinstance(node, ast.Dict):
            if not allow_blend_chamfer:
                blend_line = None
                tc_false = False
                tc_true = False
                edge_sets_node = None
                for dk, dv in zip(node.keys, node.values):
                    if isinstance(dk, ast.Constant) and dk.value == "corner_type" and _is_blend_corner_value(dv, ast):
                        blend_line = getattr(dv, "lineno", node.lineno)
                    elif isinstance(dk, ast.Constant) and dk.value == "tangent_chain" and isinstance(dv, ast.Constant):
                        if dv.value is False:
                            tc_false = True
                        elif dv.value is True:
                            tc_true = True
                    elif isinstance(dk, ast.Constant) and dk.value == "edge_sets":
                        edge_sets_node = dv
                if blend_line is not None:
                    sets_all_tc_false = False
                    sets_any_tc_true = False
                    if isinstance(edge_sets_node, (ast.List, ast.Tuple)) and edge_sets_node.elts:
                        if all(isinstance(el, ast.Dict) for el in edge_sets_node.elts):
                            per_set_tc = []
                            for el in edge_sets_node.elts:
                                s_tc = None
                                for ek, ev in zip(el.keys, el.values):
                                    if isinstance(ek, ast.Constant) and ek.value == "tangent_chain" and isinstance(ev, ast.Constant):
                                        s_tc = ev.value
                                per_set_tc.append(s_tc)
                            sets_any_tc_true = any(v is True for v in per_set_tc)
                            sets_all_tc_false = all(v is False for v in per_set_tc)
                    safe_blend = (not tc_true and not sets_any_tc_true) and (tc_false or sets_all_tc_false)
                    if not safe_blend:
                        violations.append({
                            "line": blend_line,
                            "msg": "Ban `corner_type='blend'` chamfer (Fusion hang risk with tangent chaining); use `'chamfer'`/`'miter'`, pass `tangent_chain=False`, or tag `# ALLOW_BLEND_CHAMFER`.",
                        })
        elif isinstance(node, ast.Call):
            fn = node.func
            last = fn.attr if isinstance(fn, ast.Attribute) else (fn.id if isinstance(fn, ast.Name) else "")
            chain = _attr_chain(fn, ast)
            # Ban `getattr(sdk/cc/doc, ...)` reflection bypasses
            if (last == "getattr" and (len(chain) == 1 or (len(chain) == 2 and chain[0] in builtins_aliases))) and node.args:
                arg0_ch = _attr_chain(node.args[0], ast)
                if arg0_ch and (arg0_ch[0] in protected_reflection_roots or "doc" in arg0_ch[-1].lower()):
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban `getattr({'.'.join(arg0_ch)}, ...)` reflective dispatch; call SDK/compiler/document APIs directly.",
                    })
            is_compile_call = (last == "compile_part") or (len(chain) == 1 and last in direct_compile_names)
            is_signoff_call = (last == "full_signoff_bundle") or (len(chain) == 1 and last in direct_signoff_names)
            if (
                last == "save_new_clean_document"
                or (len(chain) == 1 and last in direct_save_new_doc_names)
                or (len(chain) == 1 and last in direct_doc_save_names)
            ):
                if doc_save_line is None:
                    doc_save_line = node.lineno
                if not allow_save and len(chain) == 1 and last in direct_doc_save_names:
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban aliased document save `{last}()`; ask user and tag `# USER_APPROVED_SAVE`.",
                    })
            if last == "update_out_of_date_references" and not allow_save:
                nested_save_bad = any(kw.arg is None for kw in node.keywords) or any(
                    isinstance(a, ast.Starred) for a in node.args
                )
                for kw in node.keywords:
                    if kw.arg == "save_nested_docs" and not (
                        isinstance(kw.value, ast.Constant) and kw.value.value is False
                    ):
                        nested_save_bad = True
                if len(node.args) >= 4 and not (
                    isinstance(node.args[3], ast.Constant) and node.args[3].value is False
                ):
                    nested_save_bad = True
                if nested_save_bad:
                    violations.append({
                        "line": node.lineno,
                        "msg": "`update_out_of_date_references(..., save_nested_docs=True)` saves cloud xref documents; ask user and tag `# USER_APPROVED_SAVE`.",
                    })
            if last == "apply_in_place_cleanup" and not allow_save:
                for kw in node.keywords:
                    if kw.arg == "save_nested_xref_docs" and not (
                        isinstance(kw.value, ast.Constant) and kw.value.value is False
                    ):
                        violations.append({
                            "line": node.lineno,
                            "msg": "`apply_in_place_cleanup(design, plan={'save_nested_xref_docs': True})` saves cloud xref documents (pass inside `plan` dict); ask user and tag `# USER_APPROVED_SAVE`.",
                        })
            has_blend_kw = False
            has_tc_false_kw = False
            for kw in node.keywords:
                if kw.arg == "check_hygiene" and isinstance(kw.value, ast.Constant) and kw.value.value is False:
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `check_hygiene=False`; fix the timeline hygiene violation instead of disabling the gate.",
                    })
                elif kw.arg == "strict_hygiene" and isinstance(kw.value, ast.Constant) and kw.value.value is False:
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `strict_hygiene=False`; fix the hygiene violation instead of disabling strict mode.",
                    })
                elif (
                    kw.arg in ("verify", "verify_each")
                    and is_compile_call
                    and isinstance(kw.value, ast.Constant)
                    and kw.value.value is False
                ):
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban `{kw.arg}=False` on `{last}()`; parity verification cannot be bypassed.",
                    })
                elif (
                    kw.arg == "auto_sweep"
                    and is_signoff_call
                    and isinstance(kw.value, ast.Constant)
                    and kw.value.value is False
                ):
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `auto_sweep=False` in `full_signoff_bundle()`; keep kinematic sweep enabled (`auto_sweep=True`).",
                    })
                elif kw.arg == "corner_type" and _is_blend_corner_value(kw.value, ast):
                    has_blend_kw = True
                elif kw.arg == "tangent_chain" and isinstance(kw.value, ast.Constant) and kw.value.value is False:
                    has_tc_false_kw = True
            if has_blend_kw and not has_tc_false_kw and not allow_blend_chamfer:
                violations.append({
                    "line": node.lineno,
                    "msg": "Ban `corner_type='blend'` chamfer (Fusion hang risk with tangent chaining); use `'chamfer'`/`'miter'`, pass `tangent_chain=False`, or tag `# ALLOW_BLEND_CHAMFER`.",
                })
            if last not in checked_calls:
                continue

            if last in ("exec", "eval") and (
                len(chain) == 1 or (len(chain) == 2 and chain[0] in builtins_aliases)
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": f"Ban `{last}()`; put scripts in `{CAD_JOBS_DIR}/<name>.py` via `runpy` loader.",
                })
            elif last == "__import__" and (
                len(chain) == 1 or (len(chain) == 2 and chain[0] in builtins_aliases)
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": f"Ban `__import__()`; use static `import` of pure-data spec modules in `{CAD_JOBS_DIR}/`.",
                })
            elif last == "spec_from_file_location":
                violations.append({
                    "line": node.lineno,
                    "msg": (
                        f"Ban `spec_from_file_location()`; Fusion caches imported modules in `sys.modules` — "
                        f"use static `import` of pure-data spec modules in `{CAD_JOBS_DIR}/` + `importlib.reload(mod)` "
                        f"(allowed for non-SDK job/part modules), or run the job directly via the 2-statement `runpy.run_path(...)` loader:\n"
                        f"{_CAD_JOB_LOADER_TEMPLATE}"
                    ),
                })
            elif (
                (len(chain) >= 2 and chain[-2] == "importlib" and last == "import_module")
                or (len(chain) == 1 and last in direct_import_module_names)
            ):
                if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
                    extra_import_targets.append((node.lineno, node.args[0].value))
                else:
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban dynamic `importlib.import_module()`; use static `import` of pure-data spec modules in `{CAD_JOBS_DIR}/`.",
                    })
            elif last == "offset":
                offset_recv = chain[-2].lower() if len(chain) >= 2 else ""
                if (
                    (len(node.args) + len(node.keywords)) in (3, 4)
                    and (not chain or chain[0] not in sdk_aliases)
                    and offset_recv not in _NON_SKETCH_OFFSET_RECEIVERS
                ):
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban raw `sketch.offset()`; use `sdk.project_and_offset(sk, ent, expr, pt_mm)`.",
                    })
            if (
                not allow_sdk_reload
                and (
                    (len(chain) >= 2 and chain[-2] == "importlib" and last == "reload")
                    or (len(chain) == 1 and last in direct_reload_names)
                )
                and node.args
                and isinstance(node.args[0], ast.Name)
                and (node.args[0].id in sdk_aliases or node.args[0].id in _RELOAD_MODULES)
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": "Ban `importlib.reload(sdk)` (wipes caches); omit or tag `# ALLOW_SDK_RELOAD`.",
                })
            if last in _SAVE_CLOSE_ATTRS:
                recv_raw = chain[-2] if len(chain) >= 2 else ""
                recv = recv_raw.lower()
                joined = ".".join(chain) if len(chain) >= 2 else ""
                is_tainted = (recv_raw in tainted_doc_vars) or (bool(joined) and any(k in joined for k in _DOC_SOURCE_ATTRS))
                is_non_doc_name = recv in _NON_DOC_RECEIVERS or ("doc" not in recv and recv.endswith(_NON_DOC_SUFFIXES))
                is_doc_handle = last == "saveAs" or is_tainted or not is_non_doc_name
                if is_doc_handle:
                    if last in ("save", "saveAs") and doc_save_line is None:
                        doc_save_line = node.lineno
                    if not allow_save:
                        violations.append({
                            "line": node.lineno,
                            "msg": f"Ban `{last}()` on `{recv_raw or '?'}`; ask user and tag `# USER_APPROVED_SAVE`.",
                        })

    # Also guard dict literals, dict(...) calls, and subscript assignments enabling nested xref saves without # USER_APPROVED_SAVE
    _nested_save_keys = ("save_nested_xref_docs", "save_nested_docs")
    if not allow_save:
        for n_sub in all_nodes:
            if isinstance(n_sub, ast.Dict):
                for dk, dv in zip(n_sub.keys, n_sub.values):
                    if (
                        isinstance(dk, ast.Constant)
                        and dk.value in _nested_save_keys
                        and not (isinstance(dv, ast.Constant) and dv.value is False)
                    ):
                        violations.append({
                            "line": getattr(dk, "lineno", getattr(n_sub, "lineno", 1)),
                            "msg": f"`{dk.value}` saves cloud xref documents; ask user and tag `# USER_APPROVED_SAVE`.",
                        })
            elif isinstance(n_sub, ast.Call):
                fn_c = n_sub.func
                is_dict_call = (
                    (isinstance(fn_c, ast.Name) and fn_c.id == "dict")
                    or (isinstance(fn_c, ast.Attribute) and fn_c.attr == "dict" and isinstance(fn_c.value, ast.Name) and fn_c.value.id in builtins_aliases)
                )
                if is_dict_call:
                    for kw in n_sub.keywords:
                        if kw.arg in _nested_save_keys and not (
                            isinstance(kw.value, ast.Constant) and kw.value.value is False
                        ):
                            violations.append({
                                "line": getattr(n_sub, "lineno", 1),
                                "msg": f"`dict({kw.arg}=...)` saves cloud xref documents; ask user and tag `# USER_APPROVED_SAVE`.",
                            })
            elif isinstance(n_sub, ast.Assign):
                if not (isinstance(n_sub.value, ast.Constant) and n_sub.value.value is False):
                    for tgt in n_sub.targets:
                        if (
                            isinstance(tgt, ast.Subscript)
                            and isinstance(tgt.slice, ast.Constant)
                            and tgt.slice.value in _nested_save_keys
                        ):
                            violations.append({
                                "line": getattr(n_sub, "lineno", 1),
                                "msg": f"`{tgt.slice.value}` saves cloud xref documents; ask user and tag `# USER_APPROVED_SAVE`.",
                            })

    literal_cids = set()
    if not _is_imported_spec:
        literal_cids = _extract_script_literal_cids(
            tree,
            all_nodes,
            ast,
            sdk_aliases,
            direct_stage_names,
            direct_cleanup_stage_names,
            direct_assert_names,
        )
    if not _is_imported_spec and doc_save_line is not None and not allow_checkpoint_save and not is_stage0:
        sf_viol = _check_signoff_bundle_for_save(all_nodes, ast, literal_cids, doc_save_line)
        if sf_viol is not None:
            violations.append(sf_viol)

    if not _is_imported_spec and "ALLOW_LARGE_JOB" not in directives:
        code_lines = sum(
            1 for ln in script.splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")
        )
        if code_lines > 300:
            violations.append({
                "line": 1,
                "msg": f"Script has {code_lines} code lines (>300); emit a concise `sdk.compile_part(...)` spec (1 part per job) or tag `# ALLOW_LARGE_JOB`.",
            })

    if explicit_cad_sdk_aliases:
        violations.extend(_check_sdk_calls(all_nodes, ast, explicit_cad_sdk_aliases, _load_cad_sdk_symbols()))

    if not _is_imported_spec and not has_assert_active_doc and not is_stage0:
        cid = _doc_cid or "<creationId>"
        violations.append({
            "line": 1,
            "msg": (
                f'Missing document guard; wrap mutations in:\n'
                f'  import cad_sdk as sdk\n'
                f'  with sdk.stage("{cid}") as (doc, design, root):\n'
                f'(or call `doc = sdk.assert_active_document("{cid}")`, set `readOnly: true` for read-only inspection, or tag `# STAGE_0_SETUP`).'
            ),
        })

    # Recursively inspect imported local modules
    visited = set(_visited_specs) if _visited_specs is not None else set()
    if _source_path:
        visited.add(os.path.realpath(_source_path))
    local_files, path_viols = _resolve_local_import_targets(
        all_nodes, ast, source_path=_source_path, extra_module_names=extra_import_targets
    )
    violations.extend(path_viols)
    for disp_path, real_path in local_files:
        if real_path in visited:
            continue
        visited.add(real_path)
        try:
            with open(real_path, "r", encoding="utf-8") as fh:
                spec_src = fh.read()
        except Exception as exc:
            violations.append({"line": 1, "msg": f"Blocked imported module `{disp_path}`: read failed ({exc})."})
            continue
        sub_viols = lint_fusion_script(
            spec_src,
            _allow_job_loader=False,
            _is_imported_spec=True,
            _source_path=disp_path,
            _visited_specs=visited,
            _inherited_allow_blend_chamfer=allow_blend_chamfer,
            _doc_cid=_doc_cid,
        )
        for sv in sub_viols:
            violations.append({"line": sv["line"], "msg": f"[{disp_path}] {sv['msg']}"})

    return violations


def _get_fusion_cpu_pct() -> float | None:
    """Return Autodesk Fusion's current CPU % (macOS `ps`), or None if not running."""
    import subprocess
    try:
        proc = subprocess.run(
            ["ps", "-eo", "%cpu,comm"],
            capture_output=True, text=True, timeout=2,
        )
        if proc.returncode != 0:
            return None
        max_cpu: float | None = None
        for line in proc.stdout.splitlines():
            if "Autodesk Fusion" in line:
                parts = line.strip().split(None, 1)
                if parts:
                    try:
                        val = float(parts[0])
                        max_cpu = val if max_cpu is None else max(max_cpu, val)
                    except ValueError:
                        pass
        return max_cpu
    except Exception:
        return None


def _check_fusion_busy_after_timeout(
    marker_path: str | None = None,
    cpu_fn=None,
    now: float | None = None,
    cpu_threshold: float = 50.0,
    max_age_s: float = 600.0,
    *,
    read_only: bool = False,
) -> dict | None:
    """Block double-queuing any Fusion call (mutating or readOnly) while ASM is still pegged after a timeout."""
    import time
    mpath = marker_path or os.environ.get("CAD_FUSION_TIMEOUT_MARKER", _TIMEOUT_MARKER_PATH)
    if not mpath or not os.path.isfile(mpath):
        return None
    try:
        with open(mpath, "r", encoding="utf-8") as fh:
            meta = json.load(fh)
        ts = float(meta.get("ts") or 0.0)
    except Exception:
        return None
    cur_t = now if now is not None else time.time()
    if cur_t - ts > max_age_s:
        try:
            os.unlink(mpath)
        except OSError:
            pass
        return None
    get_cpu = cpu_fn or _get_fusion_cpu_pct
    cpu = get_cpu()
    if cpu is not None and cpu > cpu_threshold:
        prev_ro = meta.get("read_only")
        if prev_ro is True:
            prev_kind = "readOnly `fusion_mcp_execute`"
        elif prev_ro is False:
            prev_kind = "mutating `fusion_mcp_execute`"
        else:
            prev_kind = "`fusion_mcp_execute`"
        call_kind = "readOnly" if read_only else "mutating"
        return {
            "line": 1,
            "msg": (
                f"Fusion ASM busy guard: previous {prev_kind} timed out {cur_t - ts:.0f}s ago "
                f"and Autodesk Fusion is still at {cpu:.1f}% CPU (>{cpu_threshold:.0f}%). "
                f"Wait with `AwaitShell` until Fusion CPU drops idle before queuing another {call_kind} call."
            ),
        }
    # Fusion is idle/restarted; clear the marker cleanly.
    try:
        os.unlink(mpath)
    except OSError:
        pass
    return None


_RO_ALLOWED_WRITE_ROOTS = tuple(
    os.path.realpath(p)
    for p in ("/tmp/cad_cleanup", "/tmp/cad_parity_baseline", "/tmp/cad_readonly")
)
_RO_BANNED_IMPORTS = frozenset((
    "subprocess", "shutil", "ctypes", "runpy", "importlib", "pickle", "marshal", "shelve",
    "socket", "urllib", "http", "ftplib", "smtplib", "ssl", "requests", "pathlib",
    "tempfile", "io", "codecs", "builtins", "gc", "inspect", "posix", "nt", "pty",
    "fcntl", "signal", "multiprocessing", "threading", "concurrent", "webbrowser",
    "code", "codeop", "compileall", "zipimport", "pkgutil", "pip", "ensurepip", "venv",
    "sysconfig", "distutils", "setuptools", "operator", "bdb", "pdb", "cffi", "mmap",
    "sqlite3", "tarfile", "zipfile", "gzip", "bz2", "lzma", "cad_compiler",
    "mcp_failure_report", "retry_state",
))
_RO_BANNED_NAMES = frozenset((
    "exec", "eval", "compile", "__import__", "breakpoint", "input",
    "globals", "locals", "vars", "setattr", "delattr",
    "__builtins__", "__loader__", "__spec__",
))
_RO_FUSION_BYPASS_ATTRS = frozenset((
    "executeTextCommand", "commandDefinitions", "exportManager",
    "save_new_clean_document", "clone_document_for_cleanup",
    "sweep_joint_and_check", "run_kinematic_sweep", "capture_section_view",
    "capture_contact_sheet", "capture_composite_sheet", "full_signoff_bundle",
    "stress_test_params_batch", "set_clean_viewport_state", "customGraphicsGroups",
    "verify_and_capture", "capture_views", "save_session_state",
))
_RO_BANNED_ATTRS = _RO_FUSION_BYPASS_ATTRS | frozenset((
    "__globals__", "__builtins__", "__subclasses__", "__code__", "__closure__",
    "__dict__", "__getattribute__", "__setattr__", "__delattr__", "__import__",
    "gi_frame", "cr_frame", "ag_frame", "f_builtins", "f_globals", "f_locals", "f_back",
    "modules", "meta_path", "path_hooks", "path_importer_cache", "_getframe",
    "os", "sys", "subprocess", "shutil", "importlib", "runpy", "builtins", "pickle",
    "pathlib", "io", "ctypes", "posix", "nt", "socket", "urllib", "http", "tempfile",
    "format_map",
))
_RO_BANNED_SYS_FROM = frozenset((
    "modules", "path", "_getframe", "meta_path", "path_hooks", "path_importer_cache", "*",
))
_RO_OS_BANNED_ATTRS = frozenset((
    "system", "popen", "remove", "unlink", "rename", "replace", "rmdir", "removedirs",
    "chmod", "chown", "lchmod", "lchown", "truncate", "symlink", "link", "open",
    "fdopen", "kill", "killpg", "fork", "forkpty", "putenv", "unsetenv", "chroot",
    "mknod", "mkfifo", "utime", "write", "pwrite", "writev",
))
_RO_IMAGE_RECEIVERS = frozenset(("img", "im", "image", "sheet", "fig", "plt"))
_RO_IMAGE_SUFFIXES = ("_img", "_image", "_sheet", "_png", "_jpg")
_RO_IMAGE_SAVE_METHODS = frozenset(("saveAsImageFile", "saveAsImageFileWithOptions", "saveImage"))
_RO_OUT_PATH_KWARGS = frozenset((
    "out_dir", "out_path", "json_path", "sheet_path", "triptych_path",
    "build_triptych_path", "save_path", "output_path", "output_dir",
    "report_path", "screenshot_path",
))
_RO_POS_OUT_FUNCS = frozenset((
    "dump_live_history", "extract_forensic_packet", "extract_spec_packet",
))
_RO_CAD_MODULES = frozenset((
    "cad_sdk", "_sdk_signoff", "_sdk_blends",
    "cad_parity", "_parity_math", "_parity_triptych",
    "cad_cleanup", "audit_design", "_audit_hygiene", "_audit_report",
    "cad_edit", "cad_blueprint", "shape2d", "_shape2d_geom",
    "_geom_math", "_cg_render", "_part_visuals",
))
_RO_DOC_SOURCE_ATTRS = _DOC_SOURCE_ATTRS | frozenset(("document",))
_RO_BANNED_SYMBOLS = _RO_BANNED_NAMES | _RO_FUSION_BYPASS_ATTRS
_RO_CALL_ONLY_BUILTINS = frozenset(("open", "getattr", "type"))


def _is_safe_ro_write_path(raw_p: str) -> bool:
    if not isinstance(raw_p, str) or not raw_p or ".." in raw_p or "run_state" in raw_p.lower():
        return False
    rp = os.path.realpath(os.path.expanduser(raw_p))
    return any(rp == r or rp.startswith(r + os.sep) for r in _RO_ALLOWED_WRITE_ROOTS)


def _check_readonly_script_mutations(script: str) -> list:
    """Minimal AST denylist for `readOnly: true` payloads covering what Fusion's runtime misses."""
    import ast
    import string as _string_mod

    try:
        tree = ast.parse(script)
    except SyntaxError as exc:
        return [{"line": exc.lineno or 1, "msg": f"SyntaxError in readOnly script: {exc.msg}"}]

    viols, parent_map = [], {}
    os_aliases, sys_aliases, os_path_aliases = {"os"}, {"sys"}, set()
    join_aliases, expanduser_aliases = set(), set()
    cad_mod_aliases, cad_fn_aliases = set(_RO_CAD_MODULES), set()
    ro_sdk_aliases = {"sdk", "cad_sdk"}
    ro_direct_ctx_names, ro_direct_stage_names, ro_direct_assert_names = set(), set(), set()
    open_handles, non_open_names = set(), set()

    def _add(n, msg: str) -> None:
        viols.append({"line": getattr(n, "lineno", 1), "msg": msg})

    def _is_open(expr) -> bool:
        return isinstance(expr, ast.Call) and isinstance(expr.func, ast.Name) and expr.func.id == "open"

    def _kw_val(call_n, *names):
        return next((k.value for k in call_n.keywords if k.arg in names), None)

    const_str_vars = {}
    multi_assigned_names = set()

    def _record_const_var(var_name: str, value_node) -> None:
        if var_name in multi_assigned_names or var_name in const_str_vars:
            multi_assigned_names.add(var_name)
            const_str_vars.pop(var_name, None)
        else:
            const_str_vars[var_name] = value_node

    def _invalidate_const_vars(target_node) -> None:
        for x in ast.walk(target_node):
            if isinstance(x, ast.Name):
                multi_assigned_names.add(x.id)
                const_str_vars.pop(x.id, None)

    ro_nodes = list(ast.walk(tree))
    for n in ro_nodes:
        for ch_n in ast.iter_child_nodes(n):
            parent_map[ch_n] = n
        if isinstance(n, ast.Import):
            for a in n.names:
                nm, top = str(a.name or ""), str(a.name or "").split(".", 1)[0]
                bound = a.asname or top
                if nm == "os":
                    os_aliases.add(bound)
                elif nm == "os.path":
                    (os_path_aliases if a.asname else os_aliases).add(bound)
                elif top == "sys":
                    sys_aliases.add(bound)
                elif top in _RO_CAD_MODULES:
                    cad_mod_aliases.add(bound)
                    if top == "cad_sdk":
                        ro_sdk_aliases.add(bound)
        elif isinstance(n, ast.ImportFrom):
            mod, top = str(n.module or ""), str(n.module or "").split(".", 1)[0]
            for a in n.names:
                bound = a.asname or a.name
                if mod == "os" and a.name == "path":
                    os_path_aliases.add(bound)
                elif mod == "os.path" and a.name == "join":
                    join_aliases.add(bound)
                elif mod == "os.path" and a.name == "expanduser":
                    expanduser_aliases.add(bound)
                elif top in _RO_CAD_MODULES:
                    cad_fn_aliases.add(bound)
                    if top == "cad_sdk":
                        if a.name == "ctx":
                            ro_direct_ctx_names.add(bound)
                        elif a.name in ("stage", "cleanup_stage"):
                            ro_direct_stage_names.add(bound)
                        elif a.name == "assert_active_document":
                            ro_direct_assert_names.add(bound)
        elif isinstance(n, ast.Assign):
            is_oc = _is_open(n.value)
            for tgt in n.targets:
                if isinstance(tgt, ast.Name):
                    (open_handles if is_oc else non_open_names).add(tgt.id)
                    _record_const_var(tgt.id, n.value)
                else:
                    _invalidate_const_vars(tgt)
                    non_open_names.update(x.id for x in ast.walk(tgt) if isinstance(x, ast.Name))
        elif isinstance(n, ast.AnnAssign) and isinstance(n.target, ast.Name):
            (open_handles if (n.value is not None and _is_open(n.value)) else non_open_names).add(n.target.id)
            if n.value is not None:
                _record_const_var(n.target.id, n.value)
        elif isinstance(n, ast.withitem) and n.optional_vars is not None:
            _invalidate_const_vars(n.optional_vars)
            if isinstance(n.optional_vars, ast.Name) and _is_open(n.context_expr):
                open_handles.add(n.optional_vars.id)
            else:
                non_open_names.update(x.id for x in ast.walk(n.optional_vars) if isinstance(x, ast.Name))
        elif isinstance(n, (ast.For, ast.comprehension)):
            _invalidate_const_vars(n.target)
            non_open_names.update(x.id for x in ast.walk(n.target) if isinstance(x, ast.Name))
        elif isinstance(n, ast.arg):
            multi_assigned_names.add(n.arg)
            const_str_vars.pop(n.arg, None)
            non_open_names.add(n.arg)
        elif isinstance(n, ast.ExceptHandler) and n.name:
            multi_assigned_names.add(n.name)
            const_str_vars.pop(n.name, None)
            non_open_names.add(n.name)
    open_handles -= non_open_names
    for _nm in multi_assigned_names:
        const_str_vars.pop(_nm, None)

    # Propagate module/function aliases across multi-hop assignments
    assign_nodes = [n for n in ro_nodes if isinstance(n, (ast.Assign, ast.AnnAssign))]
    for _ in range(3):
        for n in assign_nodes:
            val = n.value
            if val is None:
                continue
            tgts = n.targets if isinstance(n, ast.Assign) else [n.target]
            val_id = val.id if isinstance(val, ast.Name) else None
            val_ch = _attr_chain(val, ast) if isinstance(val, ast.Attribute) else []
            for tgt in tgts:
                if not isinstance(tgt, ast.Name):
                    continue
                if val_id in os_aliases:
                    os_aliases.add(tgt.id)
                elif val_id in sys_aliases:
                    sys_aliases.add(tgt.id)
                elif val_id in cad_mod_aliases:
                    cad_mod_aliases.add(tgt.id)
                    if val_id in ro_sdk_aliases:
                        ro_sdk_aliases.add(tgt.id)
                elif val_id in cad_fn_aliases:
                    cad_fn_aliases.add(tgt.id)
                elif len(val_ch) == 2 and val_ch[0] in cad_mod_aliases:
                    cad_fn_aliases.add(tgt.id)
                    if val_ch[0] in ro_sdk_aliases:
                        if val_ch[1] == "ctx":
                            ro_direct_ctx_names.add(tgt.id)
                        elif val_ch[1] in ("stage", "cleanup_stage"):
                            ro_direct_stage_names.add(tgt.id)
                        elif val_ch[1] == "assert_active_document":
                            ro_direct_assert_names.add(tgt.id)

    # Fixed-point document-taint tracking so `f = app.activeDocument; f.close(False)` and
    # `img = app.activeDocument; img.save('/tmp/cad_readonly/x.png')` are ALWAYS blocked.
    ro_tainted_doc_vars = set()
    ro_ctx_vars = set()

    def _is_ro_ctx_call(expr) -> bool:
        if not isinstance(expr, ast.Call):
            return False
        ch_v = _attr_chain(expr.func, ast)
        return (len(ch_v) == 2 and ch_v[0] in ro_sdk_aliases and ch_v[1] == "ctx") or (
            len(ch_v) == 1 and ch_v[0] in (ro_direct_ctx_names | {"ctx"})
        )

    def _is_ro_stage_call(expr) -> bool:
        if not isinstance(expr, ast.Call):
            return False
        ch_v = _attr_chain(expr.func, ast)
        return (len(ch_v) == 2 and ch_v[0] in ro_sdk_aliases and ch_v[1] in ("stage", "cleanup_stage")) or (
            len(ch_v) == 1 and ch_v[0] in ro_direct_stage_names
        )

    def _is_ro_doc_expr(expr) -> bool:
        if isinstance(expr, ast.Name):
            return expr.id in ro_tainted_doc_vars
        if isinstance(expr, ast.Attribute):
            if expr.attr in _RO_DOC_SOURCE_ATTRS:
                return True
            if expr.attr == "doc" and (
                _is_ro_ctx_call(expr.value)
                or (isinstance(expr.value, ast.Name) and expr.value.id in ro_ctx_vars)
            ):
                return True
            if expr.attr in _NON_DOC_ATTRS:
                return False
            return _is_ro_doc_expr(expr.value)
        if isinstance(expr, ast.Subscript):
            if _is_ro_ctx_call(expr.value) or (
                isinstance(expr.value, ast.Name) and expr.value.id in ro_ctx_vars
            ):
                if isinstance(expr.slice, ast.Constant) and expr.slice.value in (0, 1):
                    return True
            return _is_ro_doc_expr(expr.value)
        if isinstance(expr, ast.Call):
            ch_v = _attr_chain(expr.func, ast)
            last_fn = ch_v[-1] if ch_v else ""
            if last_fn in _NON_DOC_CONSTRUCTORS:
                return False
            if last_fn == "assert_active_document" or last_fn in ro_direct_assert_names:
                return True
            if last_fn in ("item", "itemByName") and isinstance(expr.func, ast.Attribute) and _is_ro_doc_expr(expr.func.value):
                return True
            return any(a in _RO_DOC_SOURCE_ATTRS for a in ch_v)
        return False

    def _ro_taint_target(tgt, val_expr) -> bool:
        before = (len(ro_tainted_doc_vars), len(ro_ctx_vars))
        if isinstance(tgt, ast.Name):
            if _is_ro_ctx_call(val_expr) or (isinstance(val_expr, ast.Name) and val_expr.id in ro_ctx_vars):
                ro_ctx_vars.add(tgt.id)
            if _is_ro_doc_expr(val_expr):
                ro_tainted_doc_vars.add(tgt.id)
        elif isinstance(tgt, (ast.Tuple, ast.List)):
            if _is_ro_ctx_call(val_expr) or (isinstance(val_expr, ast.Name) and val_expr.id in ro_ctx_vars):
                # sdk.ctx() -> (app, doc, design, root) or unpacked (doc, design, root)
                if len(tgt.elts) >= 4 and isinstance(tgt.elts[1], ast.Name):
                    ro_tainted_doc_vars.add(tgt.elts[1].id)
                elif len(tgt.elts) >= 1 and isinstance(tgt.elts[0], ast.Name):
                    ro_tainted_doc_vars.add(tgt.elts[0].id)
                    if len(tgt.elts) >= 2 and isinstance(tgt.elts[1], ast.Name):
                        ro_tainted_doc_vars.add(tgt.elts[1].id)
            elif isinstance(val_expr, (ast.Tuple, ast.List)) and len(val_expr.elts) == len(tgt.elts):
                for sub_t, sub_v in zip(tgt.elts, val_expr.elts):
                    _ro_taint_target(sub_t, sub_v)
            elif _is_ro_doc_expr(val_expr):
                for sub_t in tgt.elts:
                    if isinstance(sub_t, ast.Name):
                        ro_tainted_doc_vars.add(sub_t.id)
        return (len(ro_tainted_doc_vars), len(ro_ctx_vars)) != before

    ro_taint_stmts = [n for n in ro_nodes if isinstance(n, (ast.With, ast.Assign, ast.AnnAssign, ast.NamedExpr, ast.For))]
    for _ in range(6):
        changed = False
        for tn in ro_taint_stmts:
            if isinstance(tn, ast.With):
                for item in tn.items:
                    if _is_ro_stage_call(item.context_expr) or _is_ro_doc_expr(item.context_expr):
                        opt = item.optional_vars
                        if isinstance(opt, (ast.Tuple, ast.List)) and opt.elts and isinstance(opt.elts[0], ast.Name):
                            if opt.elts[0].id not in ro_tainted_doc_vars:
                                ro_tainted_doc_vars.add(opt.elts[0].id)
                                changed = True
                        elif isinstance(opt, ast.Name) and opt.id not in ro_tainted_doc_vars:
                            ro_tainted_doc_vars.add(opt.id)
                            changed = True
            elif isinstance(tn, ast.Assign):
                for tgt in tn.targets:
                    if _ro_taint_target(tgt, tn.value):
                        changed = True
            elif isinstance(tn, ast.AnnAssign) and tn.value is not None:
                if _ro_taint_target(tn.target, tn.value):
                    changed = True
            elif isinstance(tn, ast.NamedExpr):
                if _ro_taint_target(tn.target, tn.value):
                    changed = True
            elif isinstance(tn, ast.For):
                if _ro_taint_target(tn.target, tn.iter):
                    changed = True
        if not changed:
            break

    def _const_path(expr, _seen=None, allow_vars: bool = True) -> str | None:
        if isinstance(expr, ast.Constant) and isinstance(expr.value, str):
            return expr.value
        if allow_vars and isinstance(expr, ast.Name) and expr.id in const_str_vars:
            if _seen is None:
                _seen = set()
            if expr.id in _seen:
                return None
            _seen.add(expr.id)
            return _const_path(const_str_vars[expr.id], _seen, allow_vars=allow_vars)
        if not (isinstance(expr, ast.Call) and not expr.keywords and not any(isinstance(a, ast.Starred) for a in expr.args)):
            return None
        is_join = is_expand = False
        if isinstance(expr.func, ast.Attribute):
            ch = _attr_chain(expr.func, ast)
            if (len(ch) == 3 and ch[0] in os_aliases and ch[1] == "path") or (len(ch) == 2 and ch[0] in os_path_aliases):
                is_join, is_expand = ch[-1] == "join", ch[-1] == "expanduser"
        elif isinstance(expr.func, ast.Name):
            is_join, is_expand = expr.func.id in join_aliases, expr.func.id in expanduser_aliases
        if is_expand and len(expr.args) == 1:
            sub = _const_path(expr.args[0], _seen, allow_vars=allow_vars)
            return sub
        if is_join and expr.args:
            parts = [_const_path(a, _seen, allow_vars=allow_vars) for a in expr.args]
            if all(p is not None and ".." not in p for p in parts):
                return os.path.join(*parts)
        return None

    def _safe_path_expr(expr) -> bool:
        p = _const_path(expr)
        return p is not None and _is_safe_ro_write_path(p)

    for node in ro_nodes:
        if isinstance(node, ast.Import):
            for a in node.names:
                top_imp = str(a.name or "").split(".", 1)[0]
                if top_imp in _RO_BANNED_IMPORTS:
                    if top_imp == "runpy":
                        _add(
                            node,
                            f"Blocked import `{a.name}` inside `readOnly: true` script "
                            f"(inline read-only inspection directly, or use `readOnly: false` with the 2-statement loader:\n{_CAD_JOB_LOADER_TEMPLATE}).",
                        )
                    else:
                        _add(node, f"Blocked import `{a.name}` inside `readOnly: true` script.")
                if a.asname and a.asname in _RO_BANNED_SYMBOLS:
                    _add(node, f"Blocked import alias `{a.asname}` inside `readOnly: true` script.")
        elif isinstance(node, ast.ImportFrom):
            mod, top = str(node.module or ""), str(node.module or "").split(".", 1)[0]
            if top in _RO_BANNED_IMPORTS:
                if top == "runpy":
                    _add(
                        node,
                        f"Blocked `from {mod} import ...` inside `readOnly: true` script "
                        f"(inline read-only inspection directly, or use `readOnly: false` with the 2-statement loader:\n{_CAD_JOB_LOADER_TEMPLATE}).",
                    )
                else:
                    _add(node, f"Blocked `from {mod} import ...` inside `readOnly: true` script.")
                continue
            for a in node.names:
                nm = str(a.name or "")
                if (
                    (mod == "os" and nm != "path")
                    or (mod == "os.path" and (nm == "*" or nm in _RO_BANNED_ATTRS))
                    or (top == "sys" and nm in _RO_BANNED_SYS_FROM)
                    or nm in _RO_BANNED_SYMBOLS or nm in _SAVE_CLOSE_ATTRS
                    or (top in _RO_CAD_MODULES and nm == "*")
                ):
                    _add(node, f"Blocked `from {mod} import {nm}` inside `readOnly: true` script.")
                if a.asname and a.asname in _RO_BANNED_SYMBOLS:
                    _add(node, f"Blocked import alias `{a.asname}` inside `readOnly: true` script.")
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if node.name in _RO_BANNED_SYMBOLS:
                _add(node, f"Blocked definition of `{node.name}` inside `readOnly: true` script.")
        elif isinstance(node, ast.arg) and node.arg in _RO_BANNED_SYMBOLS:
            _add(node, f"Blocked parameter `{node.arg}` inside `readOnly: true` script.")
        elif isinstance(node, ast.ExceptHandler) and node.name in _RO_BANNED_SYMBOLS:
            _add(node, f"Blocked handler name `{node.name}` inside `readOnly: true` script.")
        elif isinstance(node, ast.Name):
            par = parent_map.get(node)
            if node.id in _RO_BANNED_SYMBOLS:
                _add(node, f"Blocked `{node.id}` inside `readOnly: true` script.")
            elif isinstance(node.ctx, ast.Load):
                if node.id in _RO_CALL_ONLY_BUILTINS and not (isinstance(par, ast.Call) and par.func is node):
                    _add(node, f"Blocked non-call reference to `{node.id}` inside `readOnly: true` script.")
                elif (node.id in os_aliases or node.id in sys_aliases) and not (isinstance(par, ast.Attribute) and par.value is node):
                    _add(node, f"Blocked standalone `{node.id}` reference inside `readOnly: true` script.")
        elif isinstance(node, ast.Attribute):
            attr, par = node.attr, parent_map.get(node)
            is_call = isinstance(par, ast.Call) and par.func is node
            ch = _attr_chain(node, ast)
            no_stars = is_call and not any(isinstance(a, ast.Starred) for a in par.args) and not any(k.arg is None for k in par.keywords)
            if attr in _RO_BANNED_ATTRS or attr == "saveAs":
                _add(node, f"Blocked `.{attr}` inside `readOnly: true` script.")
            elif attr == "close":
                recv_l = node.value.id.lower() if isinstance(node.value, ast.Name) else ""
                is_tainted_doc = _is_ro_doc_expr(node.value)
                if is_tainted_doc or not (is_call and recv_l and (recv_l in _NON_DOC_RECEIVERS or ("doc" not in recv_l and recv_l.endswith(_NON_DOC_SUFFIXES)) or node.value.id in open_handles)):
                    _add(node, "Blocked `.close` on document/unknown receiver inside `readOnly: true` script.")
            elif attr == "save":
                recv_l = node.value.id.lower() if isinstance(node.value, ast.Name) else ""
                is_tainted_doc = _is_ro_doc_expr(node.value)
                is_img = (not is_tainted_doc) and bool(recv_l) and (recv_l in _RO_IMAGE_RECEIVERS or ("doc" not in recv_l and recv_l.endswith(_RO_IMAGE_SUFFIXES)))
                p_arg = (par.args[0] if par.args else _kw_val(par, "fp", "fname", "path")) if no_stars else None
                if not (is_img and no_stars and _safe_path_expr(p_arg)):
                    _add(node, "Blocked `.save` inside `readOnly: true` script (image `.save(path)` requires a constant path under `/tmp/cad_cleanup`, `/tmp/cad_parity_baseline`, or `/tmp/cad_readonly`).")
            elif attr in _RO_IMAGE_SAVE_METHODS:
                p_arg = (par.args[0] if par.args else _kw_val(par, "filename", "path")) if no_stars else None
                if not (no_stars and _safe_path_expr(p_arg)):
                    _add(node, f"Blocked `.{attr}` without a constant safe path under `/tmp/cad_cleanup`, `/tmp/cad_parity_baseline`, or `/tmp/cad_readonly`.")
            elif len(ch) == 2 and ch[0] in sys_aliases and attr == "path":
                gpar = parent_map.get(par) if isinstance(par, ast.Attribute) else None
                ok_sp = not isinstance(node.ctx, (ast.Store, ast.Del)) and (
                    (isinstance(par, ast.Compare) and all(isinstance(op, (ast.In, ast.NotIn)) for op in par.ops))
                    or (isinstance(par, ast.Subscript) and par.value is node and isinstance(par.ctx, ast.Load))
                    or (isinstance(par, ast.Attribute) and par.value is node and isinstance(gpar, ast.Call) and gpar.func is par and par.attr in ("insert", "append"))
                )
                if not ok_sp:
                    _add(node, "Blocked `sys.path` aliasing/mutation inside `readOnly: true` script.")
            elif len(ch) == 2 and ch[0] in os_aliases:
                if attr in _RO_OS_BANNED_ATTRS or attr.startswith(("exec", "spawn")):
                    _add(node, f"Blocked `os.{attr}` inside `readOnly: true` script.")
                elif attr in ("mkdir", "makedirs"):
                    p_arg = (par.args[0] if par.args else _kw_val(par, "path", "name")) if no_stars else None
                    if not (no_stars and _safe_path_expr(p_arg)):
                        _add(node, f"Blocked `os.{attr}` outside allowed `/tmp/cad_*` roots inside `readOnly: true` script.")
                elif attr == "environ":
                    if (
                        isinstance(node.ctx, (ast.Store, ast.Del))
                        or (isinstance(par, ast.Subscript) and par.value is node and isinstance(par.ctx, (ast.Store, ast.Del)))
                        or (isinstance(par, ast.Attribute) and par.value is node and (par.attr in ("update", "pop", "popitem", "clear", "setdefault") or isinstance(par.ctx, (ast.Store, ast.Del))))
                        or isinstance(par, (ast.Assign, ast.AnnAssign))
                    ):
                        _add(node, "Blocked `os.environ` mutation/aliasing inside `readOnly: true` script.")
            elif attr == "format" and not is_call and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str) and "__" in node.value.value:
                _add(node, "Blocked dunder `.format` template inside `readOnly: true` script.")
        elif isinstance(node, ast.Call):
            has_star = any(isinstance(a, ast.Starred) for a in node.args)
            has_kwstar = any(k.arg is None for k in node.keywords)
            for kw in node.keywords:
                if kw.arg == "output_filename":
                    v = kw.value.value if isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str) else ""
                    if not (v.strip() and not any(b in v for b in ("/", "\\", "..")) and "run_state" not in v.lower()):
                        _add(node, "Blocked unsafe `output_filename=` inside `readOnly: true` script.")
                elif kw.arg in _RO_OUT_PATH_KWARGS:
                    if not ((isinstance(kw.value, ast.Constant) and kw.value.value is None) or _safe_path_expr(kw.value)):
                        _add(node, f"Blocked unsafe output path `{kw.arg}=` inside `readOnly: true` script.")
            ch = _attr_chain(node.func, ast) if isinstance(node.func, ast.Attribute) else []
            call_name = node.func.id if isinstance(node.func, ast.Name) else (ch[-1] if ch else "")
            if has_kwstar and (
                (ch and ch[0] in cad_mod_aliases)
                or (isinstance(node.func, ast.Name) and node.func.id in cad_fn_aliases)
                or call_name in _RO_POS_OUT_FUNCS or call_name == "verify_cad_parity"
            ):
                _add(node, f"Blocked `**kwargs` unpacking on CAD call `{call_name}()` inside `readOnly: true` script.")
            if call_name in _RO_POS_OUT_FUNCS:
                if has_star:
                    _add(node, f"Blocked `*args` in `{call_name}()` inside `readOnly: true` script.")
                for pos_a in node.args[1:]:
                    if isinstance(pos_a, ast.Constant) and isinstance(pos_a.value, str):
                        if not _is_safe_ro_write_path(pos_a.value):
                            _add(node, f"Blocked unsafe positional path in `{call_name}()` inside `readOnly: true` script.")
                    elif not isinstance(pos_a, ast.Constant) and not _safe_path_expr(pos_a):
                        _add(node, f"Blocked dynamic positional path in `{call_name}()` inside `readOnly: true` script.")
            elif call_name == "verify_cad_parity":
                if has_star:
                    _add(node, "Blocked `*args` in `verify_cad_parity()` inside `readOnly: true` script.")
                elif len(node.args) > 10 and not ((isinstance(node.args[10], ast.Constant) and node.args[10].value is None) or _safe_path_expr(node.args[10])):
                    _add(node, "Blocked unsafe positional `build_triptych_path` in `verify_cad_parity()` inside `readOnly: true` script.")
            if isinstance(node.func, ast.Name):
                if call_name == "open":
                    path_a = node.args[0] if node.args else _kw_val(node, "file")
                    mode_a = node.args[1] if len(node.args) >= 2 else _kw_val(node, "mode")
                    is_read = not has_star and not has_kwstar and (
                        mode_a is None or (isinstance(mode_a, ast.Constant) and isinstance(mode_a.value, str) and mode_a.value in ("r", "rt", "rb", "rU"))
                    )
                    if not is_read and (has_star or has_kwstar or not _safe_path_expr(path_a)):
                        _add(
                            node,
                            "Blocked `open()` write outside `/tmp/cad_cleanup`, `/tmp/cad_parity_baseline`, or `/tmp/cad_readonly` "
                            "(or targeting `run_state`); write to a constant path under `/tmp/cad_readonly/<filename>` instead "
                            "(e.g. `open('/tmp/cad_readonly/report.json', 'w')`).",
                        )
                elif call_name == "getattr":
                    a1 = node.args[1] if len(node.args) >= 2 else None
                    val = a1.value if isinstance(a1, ast.Constant) and isinstance(a1.value, str) else ""
                    if not (
                        not has_star and not node.keywords and 2 <= len(node.args) <= 3 and val
                        and val not in _RO_BANNED_ATTRS and val not in _SAVE_CLOSE_ATTRS
                        and val not in _RO_IMAGE_SAVE_METHODS and val not in _RO_OS_BANNED_ATTRS
                        and not val.startswith(("exec", "spawn")) and val not in ("mkdir", "makedirs")
                        and not (val.startswith("__") and val.endswith("__") and val != "__name__")
                    ):
                        _add(node, "Blocked unsafe `getattr()` inside `readOnly: true` script.")
                elif call_name == "type" and not (len(node.args) == 1 and not node.keywords and not has_star):
                    _add(node, "Blocked multi-arg `type()` inside `readOnly: true` script (only 1-arg `type(x)` allowed).")
            elif isinstance(node.func, ast.Attribute):
                if len(ch) == 3 and ch[0] in sys_aliases and ch[1] == "path" and ch[2] in ("insert", "append"):
                    p_arg = node.args[1] if (ch[2] == "insert" and len(node.args) >= 2) else (node.args[0] if node.args else None)
                    raw_p = None if (node.keywords or has_star) else _const_path(p_arg, allow_vars=False)
                    if not (raw_p is not None and ".." not in raw_p and os.path.realpath(os.path.expanduser(raw_p)) == _TRUSTED_SCRIPTS_DIR):
                        _add(node, f"Blocked `sys.path.{ch[2]}` outside `{_TRUSTED_SCRIPTS_DIR}` inside `readOnly: true` script.")
                elif node.func.attr == "format":
                    tmpl = node.func.value
                    ok_fmt = isinstance(tmpl, ast.Constant) and isinstance(tmpl.value, str)
                    if ok_fmt:
                        try:
                            ok_fmt = not any((fld and "__" in fld) or (spec and "__" in spec) for _l, fld, spec, _c in _string_mod.Formatter().parse(tmpl.value))
                        except ValueError:
                            ok_fmt = False
                    if not ok_fmt:
                        _add(node, "Blocked unsafe `.format()` call inside `readOnly: true` script (requires constant string template with no `__` dunder traversal).")
    return viols


_PART_FILE_NAME_RE = re.compile(r"/tmp/cad_jobs/parts/([a-zA-Z0-9_-]+)\.py")


def _extract_compile_part_candidates(script: str) -> tuple[list[str], bool]:
    """Return `(part_names, has_allow_retry)` for scripts that invoke `compile_part()`."""
    import ast

    sources = [script]
    allow_retry = "ALLOW_RETRY" in _extract_comment_directives(script)
    try:
        tree0 = ast.parse(script)
    except Exception:
        return [], allow_retry

    job_path = _match_cad_job_loader(tree0, ast)
    if job_path is not None:
        job_src, err = _validate_and_read_cad_job(job_path)
        if err is None and job_src:
            sources.append(job_src)
            if "ALLOW_RETRY" in _extract_comment_directives(job_src):
                allow_retry = True

    if not any("compile_part" in s for s in sources):
        return [], allow_retry

    names: list[str] = []
    seen: set[str] = set()

    def _note(nm: str) -> None:
        val = str(nm or "").strip()
        low = val.lower()
        if val and low not in seen:
            seen.add(low)
            names.append(val)

    for src in sources:
        for m in _PART_FILE_NAME_RE.finditer(src):
            _note(m.group(1))
        try:
            t = ast.parse(src)
        except Exception:
            continue
        for node in ast.walk(t):
            if isinstance(node, ast.Dict):
                dict_name = None
                has_ops = False
                for dk, dv in zip(node.keys, node.values):
                    if isinstance(dk, ast.Constant) and dk.value == "name" and isinstance(dv, ast.Constant) and isinstance(dv.value, str):
                        dict_name = dv.value
                    elif isinstance(dk, ast.Constant) and dk.value in ("ops", "material", "assert_bbox"):
                        has_ops = True
                if dict_name and has_ops:
                    _note(dict_name)
            elif isinstance(node, ast.Call):
                ch = _attr_chain(node.func, ast)
                last = ch[-1] if ch else ""
                if last == "spec_from_digest":
                    for kw in node.keywords:
                        if kw.arg == "name" and isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str):
                            _note(kw.value.value)
            elif isinstance(node, ast.ImportFrom) and node.module in ("parts", "cad_jobs.parts"):
                for al in node.names:
                    if al.name != "*":
                        _note(al.name)
                        part_file = os.path.join(CAD_JOBS_DIR, "parts", f"{al.name}.py")
                        if os.path.isfile(part_file):
                            try:
                                with open(part_file, "r", encoding="utf-8") as pfh:
                                    ptree = ast.parse(pfh.read())
                                for pn in ast.walk(ptree):
                                    if isinstance(pn, ast.Dict):
                                        d_nm, has_o = None, False
                                        for dk, dv in zip(pn.keys, pn.values):
                                            if isinstance(dk, ast.Constant) and dk.value == "name" and isinstance(dv, ast.Constant) and isinstance(dv.value, str):
                                                d_nm = dv.value
                                            elif isinstance(dk, ast.Constant) and dk.value in ("ops", "material"):
                                                has_o = True
                                        if d_nm and has_o:
                                            _note(d_nm)
                            except Exception:
                                pass
    return names, allow_retry


_BASELINE_HYGIENE_RE = re.compile(
    r"ungrouped[_\s]+custom[_\s]+timeline|untrimmed[_\s]+timeline",
    re.IGNORECASE,
)


def _is_baseline_hygiene_failure(
    signature: str,
    error_snippet: str = "",
    fail_reasons: list | None = None,
) -> bool:
    """True when a compile failure is strictly untouched-baseline timeline hygiene noise."""
    reasons = [str(r) for r in (fail_reasons or []) if str(r).strip()]
    if reasons:
        return all(bool(_BASELINE_HYGIENE_RE.search(r)) for r in reasons)
    sig = str(signature or "")
    if _BASELINE_HYGIENE_RE.search(sig):
        return True
    sig_low = sig.strip().lower()
    if (
        (not sig_low or sig_low in ("compilefail:hygiene", "compilefail:verdict_fail", "unknown"))
        and _BASELINE_HYGIENE_RE.search(str(error_snippet or ""))
    ):
        return True
    return False


def _recent_part_failures(
    conv_id: str,
    part_key: str,
    max_count: int,
    retry_state_entry: dict | None = None,
) -> tuple[int, list[str]]:
    """Return `(baseline_hygiene_count, recent_signatures)` for recent consecutive compile failures of `part_key`."""
    events = _read_conv_events_tail(conv_id)
    pkey = str(part_key or "").strip().lower()

    def _collect(part_scoped: bool) -> list[dict]:
        streak: list[dict] = []
        for rec in events:
            hook = str(rec.get("hook") or "")
            if hook not in ("postToolUse", "postToolUseFailure"):
                continue
            status = str(rec.get("status") or "").lower()
            ph = str(rec.get("part_hint") or "").strip().lower()
            sp = str(rec.get("script_path") or "").strip().lower()
            sig = str(rec.get("signature") or "")
            cat = str(rec.get("category") or "").lower()
            if part_scoped:
                matched = bool(pkey) and (
                    ph == pkey
                    or (ph and (pkey in ph or ph in pkey))
                    or f"/{pkey}.py" in sp
                    or f"_{pkey}.py" in sp
                )
            else:
                matched = (cat == "compile_fail") or sig.startswith("CompileFail:") or (status == "ok" and rec.get("read_only") is False)
            if not matched:
                continue
            if status == "ok":
                streak.clear()
            elif status in ("fail", "timeout"):
                streak.append(rec)
        return streak[-max_count:] if max_count > 0 else streak

    matched_fails = _collect(part_scoped=True)
    if not matched_fails:
        matched_fails = _collect(part_scoped=False)

    if matched_fails:
        hygiene_cnt = sum(
            1
            for ev in matched_fails
            if _is_baseline_hygiene_failure(
                str(ev.get("signature") or ""),
                str(ev.get("error_snippet") or ""),
                ev.get("fail_reasons") if isinstance(ev.get("fail_reasons"), list) else None,
            )
        )
        sigs = [str(ev.get("signature") or "unknown") for ev in matched_fails]
        return hygiene_cnt, sigs

    if isinstance(retry_state_entry, dict):
        rs_sig = str(retry_state_entry.get("signature") or "")
        if rs_sig:
            rs_cnt = min(max(1, int(retry_state_entry.get("count", 1))), max_count)
            hyg_cnt = rs_cnt if _is_baseline_hygiene_failure(rs_sig) else 0
            return hyg_cnt, [rs_sig]
    return 0, []


def _check_retry_circuit_breaker(payload: dict, script: str) -> dict | None:
    """Fail-open check against per-conversation retry_state; denies 3rd+ identical failing attempt or 3-failure per-part compile budget."""
    try:
        if _TRUSTED_SCRIPTS_DIR not in sys.path:
            sys.path.insert(0, _TRUSTED_SCRIPTS_DIR)
        import retry_state as _rs
        cid = _rs.conversation_id(payload)
        if not cid:
            return None
        st = _rs.read_state(cid)
        if st and int(st.get("count", 0)) >= _rs.BLOCK_AT:
            h = _rs.script_fingerprint(script)
            if st.get("script_hash") == h:
                cnt = st.get("count", 0)
                sig = st.get("signature", "unknown")
                extra_hint = ""
                if _is_baseline_hygiene_failure(sig):
                    extra_hint = (
                        " This signature is untouched-baseline timeline hygiene noise (not a part geometry failure); "
                        "pass `check_global=False` to `compile_part()` or declare `baseline_tl_end` in the brief."
                    )
                return {
                    "line": 1,
                    "msg": (
                        f"Retry circuit breaker: this identical script (incl. its job/helper files) already failed "
                        f"{cnt} times in a row with signature `{sig}`; change the code or approach.{extra_hint} "
                        "If the Fusion document state genuinely changed since, add a line `# RETRY_REASON: <what changed>` "
                        "(which changes the fingerprint)."
                    ),
                }
        if "compile_part" in script or "run_path" in script:
            part_names, allow_retry = _extract_compile_part_candidates(script)
            if part_names and not allow_retry:
                for pname in part_names:
                    blk = _rs.part_compile_blocked(cid, pname)
                    if blk is not None:
                        hygiene_cnt, recent_sigs = _recent_part_failures(
                            cid, blk["part"], blk["fail_count"], retry_state_entry=st
                        )
                        effective_fails = max(0, int(blk["fail_count"]) - hygiene_cnt)
                        if effective_fails < int(blk["max_fails"]):
                            continue
                        latest_sig = recent_sigs[-1] if recent_sigs else "unknown"
                        hyg_note = (
                            f" ({hygiene_cnt} untouched-baseline hygiene failure(s) excluded)"
                            if hygiene_cnt > 0
                            else ""
                        )
                        return {
                            "line": 1,
                            "msg": (
                                f"Per-part compile budget exceeded for `{blk['part']}` "
                                f"({effective_fails} genuine `compile_part()` failure(s) >= max {blk['max_fails']}{hyg_note}; "
                                f"recent error signature: `{latest_sig}`). "
                                "Next action: inspect the part geometry failure/XOR overlay and fix the spec or ask the user "
                                "(add `# ALLOW_RETRY` if the user approved more attempts); "
                                "for untouched-baseline timeline hygiene noise (`ungrouped_custom_timeline_item` / `untrimmed_timeline_names`), "
                                "pass `check_global=False` to `compile_part()` or declare `baseline_tl_end` in the brief."
                            ),
                        }
        return None
    except Exception:
        return None


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        _deny([{"line": 1, "msg": "Empty stdin hook payload (fail-closed)."}], mode="fail_closed")
    try:
        data = json.loads(raw)
    except Exception as exc:
        _deny([{"line": 1, "msg": f"Malformed hook JSON (fail-closed): {exc}"}], mode="fail_closed")

    if not isinstance(data, dict):
        _deny([{"line": 1, "msg": "Hook JSON root must be object (fail-closed)."}], mode="fail_closed")

    tool_name = str(data.get("tool_name") or data.get("toolName") or "")
    tool_input = data.get("tool_input") if "tool_input" in data else data.get("arguments")
    if isinstance(tool_input, str):
        try:
            tool_input = json.loads(tool_input)
        except Exception as exc:
            if "fusion_mcp_execute" in tool_name or "CallDynamicTool" in tool_name:
                _deny([{"line": 1, "msg": f"Malformed `tool_input` JSON (fail-closed): {exc}"}], mode="fail_closed")
            _allow()

    # Unwrap CallDynamicTool envelopes before checking tool_name so dynamic-tool Fusion calls cannot bypass the guard
    if isinstance(tool_input, dict) and tool_input.get("toolName"):
        inner_name = str(tool_input.get("toolName") or "")
        if "fusion_mcp_execute" in inner_name:
            tool_name = inner_name
            tool_input = tool_input.get("arguments")
            if isinstance(tool_input, str):
                try:
                    tool_input = json.loads(tool_input)
                except Exception as exc:
                    _deny([{"line": 1, "msg": f"Malformed inner `arguments` JSON (fail-closed): {exc}"}], mode="fail_closed")

    if "fusion_mcp_execute" not in tool_name:
        _allow()

    if not isinstance(tool_input, dict):
        _deny([{"line": 1, "msg": "Missing/non-object `tool_input` (fail-closed)."}], mode="fail_closed")

    ftype = tool_input.get("featureType")
    obj = tool_input.get("object")
    if not isinstance(obj, dict):
        _deny([{"line": 1, "msg": "Missing/non-object `tool_input.object` (fail-closed)."}], mode="fail_closed")

    if ftype == "document":
        op = str(obj.get("operation") or "").lower()
        if op in ("save", "saveas", "save_as", "close"):
            _emit({
                "permission": "ask",
                "user_message": f"Confirm Fusion document '{op}' before executing.",
                "agent_message": f"Document `{op}` requires explicit user confirmation.",
            })
        _allow()

    if ftype != "script":
        _allow()

    script = obj.get("script")
    if not isinstance(script, str) or not script.strip():
        _deny([{"line": 1, "msg": "Empty/non-string script payload (fail-closed)."}], mode="fail_closed")

    doc_cid = _latest_doc_cid_for_conversation(data)
    is_read_only = obj.get("readOnly") is True

    busy_viol = _check_fusion_busy_after_timeout(read_only=is_read_only)
    if busy_viol is not None:
        _deny([busy_viol], payload=data, mode="busy", doc_cid=doc_cid)

    if is_read_only:
        ro_viols = _check_readonly_script_mutations(script)
        if ro_viols:
            _deny(ro_viols, payload=data, mode="readonly", doc_cid=doc_cid)
        retry_viol = _check_retry_circuit_breaker(data, script)
        if retry_viol is not None:
            _deny([retry_viol], payload=data, mode="retry", doc_cid=doc_cid)
        _allow()

    violations = lint_fusion_script(script, _doc_cid=doc_cid)
    if violations:
        _deny(violations, payload=data, mode="mutation", doc_cid=doc_cid)

    retry_viol = _check_retry_circuit_breaker(data, script)
    if retry_viol is not None:
        _deny([retry_viol], payload=data, mode="retry", doc_cid=doc_cid)
    _allow()


if __name__ == "__main__":
    main()

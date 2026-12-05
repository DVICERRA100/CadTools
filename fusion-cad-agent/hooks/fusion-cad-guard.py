#!/usr/bin/env python3
"""Cursor PreToolUse fail-closed AST guard for Autodesk Fusion MCP mutations."""

from __future__ import annotations

import json
import os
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
    "STAGE_0_SETUP",
)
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
_RELOAD_MODULES = frozenset(("cad_sdk", "cad_parity", "audit_design", "cad_compiler", "cad_idioms", "cad_blueprint"))
_BASE_CHECKED_CALLS = frozenset(("exec", "eval", "offset", "reload", "save", "saveAs", "close"))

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
    "revolveFeatures": (None, True, "Ban raw `revolveFeatures`; use `sdk.revolve_angle(...)` or `compile_part` `op='revolve'`."),
    "loftFeatures": (None, True, "Ban raw `loftFeatures`; use `sdk.loft_profiles(...)` or `compile_part` `op='loft'`."),
    "sweepFeatures": (None, True, "Ban raw `sweepFeatures`; use `sdk.sweep_profile(...)`."),
    "shellFeatures": (None, True, "Ban raw `shellFeatures`; use `sdk.apply_shell(...)` or `compile_part` `op='shell'`."),
    "splitBodyFeatures": (None, True, "Ban raw `splitBodyFeatures`; use `sdk.split_body(...)` or `compile_part` `op='split_body'`."),
    "mirrorFeatures": (None, True, "Ban raw `mirrorFeatures`; use `sdk.mirror_features(...)` or `compile_part` `op='mirror'`."),
    "circularPatternFeatures": (None, True, "Ban raw `circularPatternFeatures`; use `sdk.circular_pattern(...)` or `compile_part` `op='circular_pattern'`."),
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
}


def _emit(payload: dict) -> None:
    print(json.dumps(payload, separators=(",", ":")))
    sys.exit(0)


def _allow() -> None:
    _emit({"permission": "allow"})


def _deny(violations: list) -> None:
    bullets = "\n".join(f"- L{v['line']}: {v['msg']}" for v in violations)
    summary = "; ".join(f"L{v['line']}: {v['msg']}" for v in violations[:3])
    if len(violations) > 3:
        summary += f" (+{len(violations) - 3} more)"
    _emit({
        "permission": "deny",
        "user_message": f"CAD guard blocked {len(violations)} Fusion API violation(s): {summary}",
        "agent_message": f"CAD guard blocked:\n{bullets}\nUse `cad_sdk as sdk` verbs.",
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
    """Return job path if AST matches the strict 2-statement `runpy.run_path` loader, else None."""
    if not isinstance(tree, ast_mod.Module) or len(tree.body) != 2:
        return None
    st0, st1 = tree.body
    if not (
        isinstance(st0, ast_mod.Import)
        and len(st0.names) == 1
        and st0.names[0].name == "runpy"
        and st0.names[0].asname is None
    ):
        return None
    if not (
        isinstance(st1, ast_mod.FunctionDef)
        and st1.name == "run"
        and not st1.decorator_list
        and len(st1.body) == 1
    ):
        return None
    args = st1.args
    if (
        len(args.args) != 1
        or args.posonlyargs
        or args.kwonlyargs
        or args.vararg is not None
        or args.kwarg is not None
    ):
        return None
    param_name = args.args[0].arg

    body0 = st1.body[0]
    if not isinstance(body0, (ast_mod.Expr, ast_mod.Return)) or body0.value is None:
        return None
    outer = body0.value
    if not (
        isinstance(outer, ast_mod.Call)
        and not outer.keywords
        and len(outer.args) == 1
        and isinstance(outer.args[0], ast_mod.Name)
        and outer.args[0].id == param_name
    ):
        return None
    sub = outer.func
    if not (
        isinstance(sub, ast_mod.Subscript)
        and isinstance(sub.slice, ast_mod.Constant)
        and sub.slice.value == "run"
    ):
        return None
    inner = sub.value
    if not (
        isinstance(inner, ast_mod.Call)
        and not inner.keywords
        and len(inner.args) == 1
        and isinstance(inner.args[0], ast_mod.Constant)
        and isinstance(inner.args[0].value, str)
    ):
        return None
    fn = inner.func
    if not (
        isinstance(fn, ast_mod.Attribute)
        and isinstance(fn.value, ast_mod.Name)
        and fn.value.id == "runpy"
        and fn.attr == "run_path"
    ):
        return None
    return inner.args[0].value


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


def lint_fusion_script(script: str, *, _allow_job_loader: bool = True) -> list:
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
            sub_violations = lint_fusion_script(job_src, _allow_job_loader=False)
            return [{"line": v["line"], "msg": f"[{job_path}] {v['msg']}"} for v in sub_violations]
        non_blank = sum(1 for ln in script.splitlines() if ln.strip())
        if non_blank > 65:
            return [{
                "line": 1,
                "msg": f"Inline script is {non_blank} non-blank lines (>65 cap); write to `{CAD_JOBS_DIR}/<name>.py` and invoke via `runpy` loader.",
            }]

    violations = []
    directives = _extract_comment_directives(script)
    allow_save = "USER_APPROVED_SAVE" in directives
    allow_base_feature = "ALLOW_BASE_FEATURE_FALLBACK" in directives
    allow_sdk_reload = "ALLOW_SDK_RELOAD" in directives
    is_stage0 = "STAGE_0_SETUP" in directives
    has_assert_active_doc = False

    sdk_aliases = {"sdk", "cad_sdk", "cad_idioms", "ci"}
    builtins_aliases = {"builtins", "__builtins__"}
    direct_stage_names = set()
    direct_cleanup_stage_names = set()
    direct_assert_names = set()
    direct_reload_names = set()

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
                if alias.name in ("cad_sdk", "cad_idioms"):
                    sdk_aliases.add(alias.asname or alias.name)
                elif alias.name == "builtins":
                    builtins_aliases.add(alias.asname or alias.name)
                elif alias.name == "runpy":
                    violations.append({
                        "line": node.lineno,
                        "msg": "Use `runpy` only in the `/tmp/cad_jobs/<name>.py` loader.",
                    })
        elif isinstance(node, ast.ImportFrom):
            if node.module == "runpy":
                violations.append({
                    "line": node.lineno,
                    "msg": "Use `runpy` only in the `/tmp/cad_jobs/<name>.py` loader.",
                })
            if node.module in ("cad_sdk", "cad_idioms"):
                for alias in node.names:
                    bound = alias.asname or alias.name
                    if alias.name == "stage":
                        direct_stage_names.add(bound)
                    elif alias.name == "cleanup_stage":
                        direct_cleanup_stage_names.add(bound)
                    elif alias.name == "assert_active_document":
                        direct_assert_names.add(bound)
                    elif alias.name == "save_new_clean_document" and not allow_save:
                        violations.append({
                            "line": node.lineno,
                            "msg": "`save_new_clean_document` needs `# USER_APPROVED_SAVE`.",
                        })
            elif node.module == "importlib":
                for alias in node.names:
                    if alias.name == "reload":
                        direct_reload_names.add(alias.asname or alias.name)
            if node.module and "adsk" in node.module:
                for alias in node.names:
                    if alias.name == "TemporaryBRepManager" and not allow_base_feature:
                        violations.append({
                            "line": node.lineno,
                            "msg": "Ban `TemporaryBRepManager` in mutations; use readOnly or `# ALLOW_BASE_FEATURE_FALLBACK`.",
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

    # Conditional document-taint fixed-point (skipped when script has no .save/.saveAs/.close or save is allowed)
    tainted_doc_vars = set()
    if has_save_or_close and not allow_save:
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

    if not is_stage0:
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

    checked_calls = (_BASE_CHECKED_CALLS | direct_reload_names) if direct_reload_names else _BASE_CHECKED_CALLS
    _seen_attr_lines = set()
    for node in all_nodes:
        if isinstance(node, ast.Assign):
            if isinstance(node.value, ast.Constant) and node.value.value is True:
                for tgt in node.targets:
                    if isinstance(tgt, ast.Attribute) and tgt.attr == "isFixed":
                        violations.append({
                            "line": node.lineno,
                            "msg": "Ban `isFixed = True`; constrain to datums and call `sdk.finish_sketch(sk)`.",
                        })
        elif isinstance(node, ast.Attribute):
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
        elif isinstance(node, ast.Call):
            for kw in node.keywords:
                if kw.arg == "check_hygiene" and isinstance(kw.value, ast.Constant) and kw.value.value is False:
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `check_hygiene=False`; fix the timeline hygiene violation instead of disabling the gate.",
                    })
            fn = node.func
            last = fn.attr if isinstance(fn, ast.Attribute) else (fn.id if isinstance(fn, ast.Name) else "")
            if last not in checked_calls:
                continue
            chain = _attr_chain(fn, ast)

            if last in ("exec", "eval") and (
                len(chain) == 1 or (len(chain) == 2 and chain[0] in builtins_aliases)
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": f"Ban `{last}()`; put scripts in `{CAD_JOBS_DIR}/<name>.py` via `runpy` loader.",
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
            if last in _SAVE_CLOSE_ATTRS and not allow_save:
                recv_raw = chain[-2] if len(chain) >= 2 else ""
                recv = recv_raw.lower()
                joined = ".".join(chain) if len(chain) >= 2 else ""
                is_tainted = (recv_raw in tainted_doc_vars) or (bool(joined) and any(k in joined for k in _DOC_SOURCE_ATTRS))
                is_non_doc_name = recv in _NON_DOC_RECEIVERS or ("doc" not in recv and recv.endswith(_NON_DOC_SUFFIXES))
                if last == "saveAs" or is_tainted or not is_non_doc_name:
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban `{last}()` on `{recv_raw or '?'}`; ask user and tag `# USER_APPROVED_SAVE`.",
                    })

    if "ALLOW_LARGE_JOB" not in directives:
        code_lines = sum(
            1 for ln in script.splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")
        )
        if code_lines > 300:
            violations.append({
                "line": 1,
                "msg": f"Script has {code_lines} code lines (>300); emit a concise `sdk.compile_part(...)` spec (1 part per job) or tag `# ALLOW_LARGE_JOB`.",
            })

    if not has_assert_active_doc and not is_stage0:
        violations.append({
            "line": 1,
            "msg": "Add `sdk.assert_active_document` / `sdk.stage` / `cleanup_stage` or `# STAGE_0_SETUP`.",
        })

    return violations


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        _deny([{"line": 1, "msg": "Empty stdin hook payload (fail-closed)."}])
    try:
        data = json.loads(raw)
    except Exception as exc:
        _deny([{"line": 1, "msg": f"Malformed hook JSON (fail-closed): {exc}"}])

    if not isinstance(data, dict):
        _deny([{"line": 1, "msg": "Hook JSON root must be object (fail-closed)."}])

    tool_name = str(data.get("tool_name") or data.get("toolName") or "")
    if "fusion_mcp_execute" not in tool_name:
        _allow()

    tool_input = data.get("tool_input") if "tool_input" in data else data.get("arguments")
    if isinstance(tool_input, str):
        try:
            tool_input = json.loads(tool_input)
        except Exception as exc:
            _deny([{"line": 1, "msg": f"Malformed `tool_input` JSON (fail-closed): {exc}"}])

    if not isinstance(tool_input, dict):
        _deny([{"line": 1, "msg": "Missing/non-object `tool_input` (fail-closed)."}])

    ftype = tool_input.get("featureType")
    obj = tool_input.get("object")
    if not isinstance(obj, dict):
        _deny([{"line": 1, "msg": "Missing/non-object `tool_input.object` (fail-closed)."}])

    if ftype == "document":
        op = str(obj.get("operation") or "").lower()
        if op in ("save", "saveas", "save_as", "close"):
            _emit({
                "permission": "ask",
                "user_message": f"Confirm Fusion document '{op}' before executing.",
                "agent_message": f"Document `{op}` requires explicit user confirmation.",
            })
        _allow()

    if ftype != "script" or obj.get("readOnly") is True:
        _allow()

    script = obj.get("script")
    if not isinstance(script, str) or not script.strip():
        _deny([{"line": 1, "msg": "Empty/non-string script payload (fail-closed)."}])

    violations = lint_fusion_script(script)
    if violations:
        _deny(violations)
    _allow()


if __name__ == "__main__":
    main()

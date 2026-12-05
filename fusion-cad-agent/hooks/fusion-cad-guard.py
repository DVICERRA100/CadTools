#!/usr/bin/env python3
"""
Cursor PreToolUse fail-closed AST guard for Autodesk Fusion MCP mutations.

Reads hook JSON from stdin, inspects `fusion_mcp_execute` Python scripts with `ast.parse()`
and `tokenize` (directive tags are honored ONLY in real Python comments, never in string
literals), allows all `readOnly: true` scripts immediately, and blocks banned raw-API
anti-patterns (including aliased references) with 1-step self-correcting `agent_message`
guidance pointing to the exact `cad_sdk` verb.
"""

from __future__ import annotations

import io
import json
import os
import sys
import tokenize

CAD_JOBS_DIR = "/tmp/cad_jobs"


def _allow() -> None:
    print(json.dumps({"permission": "allow"}))
    sys.exit(0)


def _deny(violations: list) -> None:
    bullets = "\n".join(f"- L{v['line']}: {v['msg']}" for v in violations)
    agent_msg = f"CAD guard blocked:\n{bullets}\nUse `cad_sdk as sdk` verbs."
    user_msg = f"CAD guard blocked {len(violations)} Fusion API violation(s)."
    print(json.dumps({
        "permission": "deny",
        "user_message": user_msg,
        "agent_message": agent_msg,
    }))
    sys.exit(0)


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
    """Extract guard bypass/mode directives ONLY from actual `# ...` Python comments."""
    tags = {
        "USER_APPROVED_SAVE",
        "ALLOW_COTS_DEFEATURE",
        "ALLOW_RAW_REAL",
        "ALLOW_BASE_FEATURE_FALLBACK",
        "ALLOW_LOCAL_COTS_IMPORT",
        "ALLOW_SDK_RELOAD",
        "STAGE_0_SETUP",
    }
    found = set()
    try:
        for tok in tokenize.generate_tokens(io.StringIO(script).readline):
            if tok.type == tokenize.COMMENT:
                text = tok.string
                for tag in tags:
                    if tag in text:
                        found.add(tag)
    except tokenize.TokenError:
        pass
    return found


def _is_const_falsy(expr, ast_mod) -> bool:
    return isinstance(expr, ast_mod.Constant) and not bool(expr.value)


def _walk_reachable(node, ast_mod):
    """Yield AST nodes skipping statically dead branches (`if False:`, `if 0:`, `while False:`)."""
    yield node
    if isinstance(node, ast_mod.If) and _is_const_falsy(node.test, ast_mod):
        for stmt in node.orelse:
            yield from _walk_reachable(stmt, ast_mod)
        return
    if isinstance(node, ast_mod.While) and _is_const_falsy(node.test, ast_mod):
        for stmt in node.orelse:
            yield from _walk_reachable(stmt, ast_mod)
        return
    for child in ast_mod.iter_child_nodes(node):
        yield from _walk_reachable(child, ast_mod)


def _match_cad_job_loader(tree, ast_mod):
    """
    Strictly AST-validate the canonical 3-line `/tmp/cad_jobs/<name>.py` loader:

        import runpy
        def run(_context: str):
            runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](_context)

    Returns the literal path string if and only if the module matches this exact
    2-statement structure (zero extra statements, imports, decorators, or kwargs).
    Returns None otherwise.
    """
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
    """
    Fail-closed path validation & file read for `/tmp/cad_jobs/<name>.py`.
    Returns `(source_str, None)` on success or `(None, error_msg)` on failure.
    """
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
    """AST-lint a mutating Fusion Python script. Returns list of {line, msg} violations."""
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
                "msg": (
                    f"Inline mutating script is {non_blank} non-blank lines (>65 cap). "
                    "Write to `/tmp/cad_jobs/<name>.py`, patch via `StrReplace`, and invoke via the 3-line `runpy` loader."
                ),
            }]

    violations = []
    directives = _extract_comment_directives(script)
    allow_save = "USER_APPROVED_SAVE" in directives
    allow_cots_defeature = "ALLOW_COTS_DEFEATURE" in directives
    allow_raw_real = "ALLOW_RAW_REAL" in directives
    allow_base_feature = "ALLOW_BASE_FEATURE_FALLBACK" in directives
    allow_local_cots = "ALLOW_LOCAL_COTS_IMPORT" in directives
    allow_sdk_reload = "ALLOW_SDK_RELOAD" in directives
    is_stage0 = "STAGE_0_SETUP" in directives
    has_assert_active_doc = False

    # Build parent map so read-only collection probes (`comp.features.baseFeatures.count`) aren't false-blocked
    parent_map = {}
    for pnode in ast.walk(tree):
        for cnode in ast.iter_child_nodes(pnode):
            parent_map[cnode] = pnode

    _mutating_coll_attrs = {"add", "createInput", "deleteMe", "addRaw"}

    def _target_var_names(target) -> set:
        return {n.id for n in ast.walk(target) if isinstance(n, ast.Name)}

    def _body_mutates_collection(nodes, target_names: set, coll_attr: str) -> bool:
        for root_n in nodes:
            for sub in ast.walk(root_n):
                if isinstance(sub, ast.Attribute) and sub.attr in _mutating_coll_attrs:
                    if isinstance(sub.value, ast.Name) and sub.value.id in target_names:
                        return True
                    if isinstance(sub.value, ast.Attribute) and sub.value.attr == coll_attr:
                        return True
        return False

    def _is_readonly_collection_probe(attr_node) -> bool:
        """Return True ONLY for read-only `.count`/`.item*`, `for x in coll`, or `list(coll)` probes."""
        par = parent_map.get(attr_node)
        if isinstance(par, ast.Attribute) and par.value is attr_node:
            if par.attr == "count":
                return True
            if par.attr in ("item", "itemByName"):
                grand = parent_map.get(par)
                if isinstance(grand, ast.Call) and grand.func is par:
                    gg = parent_map.get(grand)
                    if isinstance(gg, ast.Attribute) and gg.attr in _mutating_coll_attrs:
                        return False
                    return True
            return False
        if isinstance(par, ast.For) and par.iter is attr_node:
            tnames = _target_var_names(par.target)
            return not _body_mutates_collection(par.body + par.orelse, tnames, attr_node.attr)
        if isinstance(par, ast.comprehension) and par.iter is attr_node:
            comp_node = parent_map.get(par)
            tnames = _target_var_names(par.target)
            if comp_node is not None and _body_mutates_collection([comp_node], tnames, attr_node.attr):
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
            if isinstance(grand, ast.Attribute) and grand.attr in _mutating_coll_attrs:
                return False
            if isinstance(grand, ast.For) and grand.iter is par:
                tnames = _target_var_names(grand.target)
                return not _body_mutates_collection(grand.body + grand.orelse, tnames, attr_node.attr)
            return True
        return False

    # Non-document receiver names/suffixes allowed to call .save()/.close() when untainted
    non_doc_receivers = {
        "f", "fp", "fh", "file", "img", "im", "image", "sheet", "fig", "plt",
        "buf", "bio", "sio", "stream", "zf", "zip", "tf", "tar", "conn", "sock",
        "proc", "writer", "reader", "out", "out_f", "out_img", "canvas", "tmp", "tmpf",
    }
    non_doc_suffixes = (
        "_file", "_f", "_fh", "_img", "_image", "_sheet", "_json", "_csv", "_png", "_jpg",
    )

    # Track cad_sdk / cad_idioms module aliases & direct imports
    sdk_aliases = {"sdk", "cad_sdk", "cad_idioms", "ci"}
    builtins_aliases = {"builtins", "__builtins__"}
    direct_stage_names = set()
    direct_cleanup_stage_names = set()
    direct_assert_names = set()
    direct_reload_names = set()

    # Document taint tracking (fixed-point across Assign, AnnAssign, NamedExpr, With, For)
    tainted_doc_vars = set()
    _doc_source_attrs = {"activeDocument", "documents", "parentDocument", "referencedDocument"}
    _non_doc_attrs = {"name", "creationId", "dataFile", "design", "products", "isSaved", "isModified", "version"}
    _non_doc_constructors = {"open", "Path", "str", "repr", "format", "BytesIO", "StringIO", "new", "frombytes", "fromarray"}

    def _is_doc_returning_expr(expr) -> bool:
        if isinstance(expr, ast.Name):
            return expr.id in tainted_doc_vars
        if isinstance(expr, ast.Attribute):
            if expr.attr in _doc_source_attrs:
                return True
            if expr.attr in _non_doc_attrs:
                return False
            return _is_doc_returning_expr(expr.value)
        if isinstance(expr, ast.Call):
            ch = _attr_chain(expr.func, ast)
            last_fn = ch[-1] if ch else ""
            if last_fn in _non_doc_constructors:
                return False
            if last_fn == "assert_active_document" or last_fn in direct_assert_names:
                return True
            if last_fn in ("item", "itemByName") and isinstance(expr.func, ast.Attribute) and _is_doc_returning_expr(expr.func.value):
                return True
            return any(a in _doc_source_attrs for a in ch)
        if isinstance(expr, ast.Subscript):
            return _is_doc_returning_expr(expr.value)
        return False

    def _taint_target(tgt, val_expr) -> bool:
        before = len(tainted_doc_vars)
        if isinstance(tgt, ast.Name):
            if _is_doc_returning_expr(val_expr):
                tainted_doc_vars.add(tgt.id)
        elif isinstance(tgt, (ast.Tuple, ast.List)):
            if isinstance(val_expr, (ast.Tuple, ast.List)) and len(val_expr.elts) == len(tgt.elts):
                for sub_t, sub_v in zip(tgt.elts, val_expr.elts):
                    _taint_target(sub_t, sub_v)
            elif _is_doc_returning_expr(val_expr):
                for sub_t in tgt.elts:
                    if isinstance(sub_t, ast.Name):
                        tainted_doc_vars.add(sub_t.id)
        return len(tainted_doc_vars) != before

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name in ("cad_sdk", "cad_idioms"):
                    sdk_aliases.add(alias.asname or alias.name)
                elif alias.name == "builtins":
                    builtins_aliases.add(alias.asname or alias.name)
                elif alias.name == "runpy":
                    violations.append({
                        "line": node.lineno,
                        "msg": "Use `runpy` only in the 3-line `/tmp/cad_jobs/<name>.py` loader.",
                    })
        elif isinstance(node, ast.ImportFrom):
            if node.module == "runpy":
                violations.append({
                    "line": node.lineno,
                    "msg": "Use `runpy` only in the 3-line `/tmp/cad_jobs/<name>.py` loader.",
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
            # Ban direct `from adsk.fusion import TemporaryBRepManager [as T]` aliasing cheat
            if node.module and "adsk" in node.module:
                for alias in node.names:
                    if alias.name == "TemporaryBRepManager" and not allow_base_feature:
                        violations.append({
                            "line": node.lineno,
                            "msg": "Ban `TemporaryBRepManager` in mutations; use readOnly or `# ALLOW_BASE_FEATURE_FALLBACK`.",
                        })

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

    # Fixed-point taint collection (handles reverse-order defs, AnnAssign, NamedExpr, For, With!)
    all_nodes = list(ast.walk(tree))
    for _ in range(6):
        changed = False
        for node in all_nodes:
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

    # Check reachable nodes for active-doc guard (so `if False: sdk.assert_active_document(...)` cannot bypass!)
    for rnode in _walk_reachable(tree, ast):
        if isinstance(rnode, ast.With):
            for item in rnode.items:
                if _is_valid_sdk_stage_call(item.context_expr):
                    has_assert_active_doc = True
        elif isinstance(rnode, ast.Call):
            ch = _attr_chain(rnode.func, ast)
            if (
                (len(ch) == 2 and ch[0] in sdk_aliases and ch[1] == "assert_active_document")
                or (len(ch) == 1 and ch[0] in direct_assert_names)
            ) and (len(rnode.args) + len(rnode.keywords) >= 1):
                has_assert_active_doc = True

    # Attribute-level bans catch 1-line aliasing (`bf = comp.features.baseFeatures; bf.add()`)!
    _seen_attr_lines = set()
    for node in all_nodes:
        # 1. Ban `*.isFixed = True` sketch cheat
        if isinstance(node, ast.Assign):
            is_true = isinstance(node.value, ast.Constant) and node.value.value is True
            if is_true:
                for tgt in node.targets:
                    if isinstance(tgt, ast.Attribute) and tgt.attr == "isFixed":
                        violations.append({
                            "line": node.lineno,
                            "msg": "Ban `isFixed = True`; constrain to datums and call `sdk.finish_sketch(sk)`.",
                        })

        # 1b. Ban attribute-level access to forbidden APIs (defeats 1-line aliasing while permitting read-only probes!)
        if isinstance(node, ast.Attribute):
            key = (node.lineno, node.attr)
            if key not in _seen_attr_lines:
                if node.attr == "baseFeatures" and not allow_base_feature and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `baseFeatures`; rebuild parametrically or tag `# ALLOW_BASE_FEATURE_FALLBACK`.",
                    })
                elif node.attr == "TemporaryBRepManager" and not allow_base_feature:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `TemporaryBRepManager` in mutations; use readOnly or `# ALLOW_BASE_FEATURE_FALLBACK`.",
                    })
                elif node.attr == "offsetFacesFeatures" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `offsetFacesFeatures`; use `sdk.add_interlocking_lip` or `sdk.offset_faces_param`.",
                    })
                elif node.attr == "deleteFaceFeatures" and not allow_cots_defeature and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `deleteFaceFeatures`; fix upstream or tag `# ALLOW_COTS_DEFEATURE`.",
                    })
                elif node.attr == "filletFeatures" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban raw `filletFeatures`; use `sdk.apply_fillet` or `sdk.apply_rule_fillet`.",
                    })
                elif node.attr == "chamferFeatures" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban raw `chamferFeatures`; use `sdk.apply_chamfer(...)`.",
                    })
                elif node.attr == "snapshots" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `snapshots`; model at Identity and use `sdk.add_as_built_joint(...)`.",
                    })
                elif node.attr == "copyPasteBodies":
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `copyPasteBodies`; use `sdk.instance_component(...)` or Derive.",
                    })
                elif node.attr == "addExistingComponent":
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `addExistingComponent`; use `sdk.instance_component` / `sdk.rehydrate_cots_manifest`.",
                    })
                elif node.attr == "createByReal" and not allow_raw_real:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Ban `createByReal`; use `ValueInput.createByString('...')` or `# ALLOW_RAW_REAL`.",
                    })
                elif node.attr in ("importToTarget", "importToTarget2") and not allow_local_cots:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban `{node.attr}`; use `sdk.insert_cots(linked=True)` or `# ALLOW_LOCAL_COTS_IMPORT`.",
                    })
                elif node.attr == "save_new_clean_document" and not allow_save:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "`save_new_clean_document` needs `# USER_APPROVED_SAVE`.",
                    })

        # 2. Inspect all function/method calls
        if isinstance(node, ast.Call):
            chain = _attr_chain(node.func, ast)
            joined = ".".join(chain)
            tail2 = ".".join(chain[-2:]) if len(chain) >= 2 else joined
            last = chain[-1] if chain else ""

            # Block dynamic code execution (`exec`, `eval`) which bypasses AST inspection
            if (
                (len(chain) == 1 and last in ("exec", "eval"))
                or (len(chain) == 2 and chain[0] in builtins_aliases and last in ("exec", "eval"))
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": f"Ban `{last}()`; put scripts in `{CAD_JOBS_DIR}/<name>.py` via 3-line `runpy` loader.",
                })

            # Raw sketch.offset(curves, dir_pt, float_cm[, isChainSelection]) creates unparameterized offsets
            _non_sketch_offset_receivers = (
                "sdk", "ci", "shape", "loop", "poly", "rect", "circle", "slot", "hull",
                "path", "cam", "plane", "pl", "face", "edge", "bbox", "mat", "vec", "pt", "cp",
            )
            _offset_recv = (chain[-2].lower() if len(chain) >= 2 else "")
            if (
                last == "offset"
                and (len(node.args) + len(node.keywords)) in (3, 4)
                and (not chain or chain[0] not in sdk_aliases)
                and _offset_recv not in _non_sketch_offset_receivers
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": "Ban raw `sketch.offset()`; use `sdk.project_and_offset(sk, ent, expr, pt_mm)`.",
                })

            # Block importlib.reload(sdk) or `from importlib import reload; reload(sdk)`
            is_reload_call = (tail2 == "importlib.reload") or (len(chain) == 1 and chain[0] in direct_reload_names)
            if (
                is_reload_call
                and not allow_sdk_reload
                and node.args
                and isinstance(node.args[0], ast.Name)
                and node.args[0].id in (sdk_aliases | {"cad_sdk", "cad_parity", "audit_design", "cad_compiler", "cad_idioms", "cad_blueprint"})
            ):
                violations.append({
                    "line": node.lineno,
                    "msg": "Ban `importlib.reload(sdk)` (wipes caches); omit or tag `# ALLOW_SDK_RELOAD`.",
                })

            # Protect user documents from unsanctioned save/close (blocks `d.save()`, `src.close()`, `.saveAs()`, AND tainted aliases!)
            if last in ("save", "saveAs", "close") and not allow_save:
                recv_raw = chain[-2] if len(chain) >= 2 else ""
                recv = recv_raw.lower()
                is_tainted = (recv_raw in tainted_doc_vars) or (len(chain) >= 2 and any(k in joined for k in _doc_source_attrs))
                is_non_doc_name = (
                    recv in non_doc_receivers
                    or ("doc" not in recv and recv.endswith(non_doc_suffixes))
                )
                if last == "saveAs" or is_tainted or not is_non_doc_name:
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Ban `{last}()` on `{recv_raw or '?'}`; ask user and tag `# USER_APPROVED_SAVE`.",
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

    # Gate native `document` save/close calls so unsanctioned saves/closes always require user confirmation
    if ftype == "document":
        op = str(obj.get("operation") or "").lower()
        if op in ("save", "saveas", "save_as", "close"):
            print(json.dumps({
                "permission": "ask",
                "user_message": f"Confirm Fusion document '{op}' before executing.",
                "agent_message": f"Document `{op}` requires explicit user confirmation.",
            }))
            sys.exit(0)
        _allow()

    if ftype != "script":
        _allow()

    # Always allow read-only inspection & audit scripts immediately
    if obj.get("readOnly") is True:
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

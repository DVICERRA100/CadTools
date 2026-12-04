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
import sys
import tokenize


def _allow() -> None:
    print(json.dumps({"permission": "allow"}))
    sys.exit(0)


def _deny(violations: list) -> None:
    bullets = "\n".join(f"- Line {v['line']}: {v['msg']}" for v in violations)
    agent_msg = (
        "Blocked by fusion-cad-guard (AST CAD invariant check). Fix these violations and retry:\n"
        f"{bullets}\n"
        "Import `cad_sdk as sdk` from `~/.cursor/skills/fusion-senior-cad/scripts` and use its guarded verbs."
    )
    user_msg = f"CAD guard blocked {len(violations)} Fusion API violation(s) before execution."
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


def lint_fusion_script(script: str) -> list:
    """AST-lint a mutating Fusion Python script. Returns list of {line, msg} violations."""
    import ast

    try:
        tree = ast.parse(script)
    except SyntaxError as e:
        return [{"line": e.lineno or 1, "msg": f"Python SyntaxError before Fusion execution: {e.msg}"}]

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

    def _is_readonly_collection_probe(attr_node) -> bool:
        """Return True ONLY if `attr_node` is strictly read via `.count` / `.item(...)` / `.itemByName(...)`."""
        par = parent_map.get(attr_node)
        if not isinstance(par, ast.Attribute) or par.value is not attr_node:
            return False
        if par.attr == "count":
            return True
        if par.attr in ("item", "itemByName"):
            grand = parent_map.get(par)
            # Ensure we don't chain `.item(0).deleteMe()` etc. on the returned feature collection
            if isinstance(grand, ast.Call) and grand.func is par:
                gg = parent_map.get(grand)
                if isinstance(gg, ast.Attribute) and gg.attr in ("deleteMe", "add", "createInput"):
                    return False
                return True
        return False

    # Non-document receiver names allowed to call .save()/.close() (images, files, streams, sockets)
    non_doc_receivers = {
        "f", "fp", "fh", "file", "img", "im", "image", "sheet", "fig", "plt",
        "buf", "bio", "sio", "stream", "zf", "zip", "tf", "tar", "conn", "sock",
        "proc", "writer", "reader", "out", "out_f", "tmp", "tmpf",
    }

    # Track cad_sdk / cad_idioms module aliases & direct imports
    sdk_aliases = {"sdk", "cad_sdk", "cad_idioms", "ci"}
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
        elif isinstance(node, ast.ImportFrom):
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
                            "msg": "Importing `save_new_clean_document` requires explicit 1-time user approval (`# USER_APPROVED_SAVE`).",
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
                            "msg": "Importing `TemporaryBRepManager` in a mutating script is blocked (use `readOnly: true` for parity diffing, or `# ALLOW_BASE_FEATURE_FALLBACK` strictly for approved organic seed fallback).",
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
                            "msg": "Banned `isFixed = True` sketch cheat. Constrain properly to Level-0/1 datums and validate with `sdk.finish_sketch(sk)`.",
                        })

        # 1b. Ban attribute-level access to forbidden APIs (defeats 1-line aliasing while permitting `.count`/`.item` reads!)
        if isinstance(node, ast.Attribute):
            key = (node.lineno, node.attr)
            if key not in _seen_attr_lines:
                if node.attr == "baseFeatures" and not allow_base_feature and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "`baseFeatures` creates non-parametric direct-modeling geometry (banned in parametric builds/cleanups). Rebuild parametrically with sketches + `sdk.*` verbs (or tag `# ALLOW_BASE_FEATURE_FALLBACK`).",
                    })
                elif node.attr == "TemporaryBRepManager" and not allow_base_feature:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "`TemporaryBRepManager` is restricted to `readOnly: true` parity/inspection scripts (or tag `# ALLOW_BASE_FEATURE_FALLBACK` strictly for approved organic seed fallback).",
                    })
                elif node.attr == "offsetFacesFeatures" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Raw `offsetFacesFeatures` is banned. Use `sdk.add_interlocking_lip(...)` or `sdk.offset_faces_param(...)` (<= 1.0 mm fx-bound only).",
                    })
                elif node.attr == "deleteFaceFeatures" and not allow_cots_defeature and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Raw `deleteFaceFeatures` is banned on custom geometry — fix the upstream sketch/feature (or add `# ALLOW_COTS_DEFEATURE` strictly for imported vendor STEP cleanup).",
                    })
                elif node.attr == "filletFeatures" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Direct `filletFeatures` mutation/aliasing bypasses FDM Print-Z & CNC tool-R DFM guards. Call `sdk.apply_fillet(...)` or `sdk.apply_rule_fillet(...)` instead.",
                    })
                elif node.attr == "chamferFeatures" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Direct `chamferFeatures` mutation/aliasing bypasses expression/health guards. Call `sdk.apply_chamfer(comp, edges, 'd_expr', name='CH_...')` instead.",
                    })
                elif node.attr == "snapshots" and not _is_readonly_collection_probe(node):
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "`snapshots` (Capture Position) is banned. Model components in-place at Identity from `SK_MASTER_*` and wire `sdk.add_as_built_joint(...)` in the Assembly Joints group.",
                    })
                elif node.attr == "copyPasteBodies":
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "`copyPasteBodies` is banned for repeated/variant parts. Use `sdk.instance_component(parent, comp)` or associative `Derive`.",
                    })
                elif node.attr == "addExistingComponent":
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Raw `occurrences.addExistingComponent` is banned (causes cross-design / linked-COTS double-transform displacement bugs). Use `sdk.instance_component(parent, comp, transform)` for local custom parts or `sdk.rehydrate_cots_manifest(...)` / `sdk.insert_cots(...)` for linked COTS/fasteners.",
                    })
                elif node.attr == "createByReal" and not allow_raw_real:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "Raw `ValueInput.createByReal()` risks Fusion cm/rad unit traps and creates unparameterized magic floats. Use `ValueInput.createByString('10 mm')`, an `fx` param expression, or a `sdk.*` verb (or tag `# ALLOW_RAW_REAL` strictly for unitless ratios).",
                    })
                elif node.attr in ("importToTarget", "importToTarget2") and not allow_local_cots:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Direct `{node.attr}` imports unlinked geometry and can bypass parametric rebuilds. Prefer linked `sdk.insert_cots(..., linked=True)`, or tag `# ALLOW_LOCAL_COTS_IMPORT` strictly for isolated local-only COTS fallback.",
                    })
                elif node.attr == "save_new_clean_document" and not allow_save:
                    _seen_attr_lines.add(key)
                    violations.append({
                        "line": node.lineno,
                        "msg": "`sdk.save_new_clean_document()` performs an initial `saveAs` and requires explicit 1-time user approval (`# USER_APPROVED_SAVE`).",
                    })

        # 2. Inspect all function/method calls
        if isinstance(node, ast.Call):
            chain = _attr_chain(node.func, ast)
            joined = ".".join(chain)
            tail2 = ".".join(chain[-2:]) if len(chain) >= 2 else joined
            last = chain[-1] if chain else ""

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
                    "msg": "Direct `sketch.offset()` creates non-parametric float dimensions. Call `sdk.project_and_offset(sk, entity, 'fx_param_expr', dir_pt_mm)` instead.",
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
                    "msg": "`importlib.reload(sdk)` wipes warm in-process CoreGraphics & DesignBrief caches. Omit `importlib.reload` unless actively editing the SDK itself (tag `# ALLOW_SDK_RELOAD` when intentionally reloading).",
                })

            # Protect user documents from unsanctioned save/close (blocks `d.save()`, `src.close()`, AND tainted aliases!)
            if last in ("save", "saveAs", "close") and not allow_save:
                recv_raw = chain[-2] if len(chain) >= 2 else ""
                recv = recv_raw.lower()
                is_tainted = (recv_raw in tainted_doc_vars) or (len(chain) >= 2 and any(k in joined for k in _doc_source_attrs))
                if is_tainted or recv not in non_doc_receivers:
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Document `{last}()` requires explicit user approval (receiver `{recv_raw or '?'}`). Ask the user first and mark with `# USER_APPROVED_SAVE`.",
                    })

    if not has_assert_active_doc and not is_stage0:
        violations.append({
            "line": 1,
            "msg": "Mutating script missing `sdk.assert_active_document(SESSION_CREATION_ID)`, `with sdk.stage(SESSION_CREATION_ID)`, or `with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID)` guard (prevents editing the wrong Fusion tab). Add one at the start of `run()`, or tag `# STAGE_0_SETUP` strictly for new/blank-doc Stage 0 setup.",
        })

    return violations


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        _deny([{"line": 1, "msg": "Empty hook payload received on stdin (fail-closed)."}])
    try:
        data = json.loads(raw)
    except Exception as exc:
        _deny([{"line": 1, "msg": f"Malformed hook JSON payload on stdin (fail-closed): {exc}"}])

    if not isinstance(data, dict):
        _deny([{"line": 1, "msg": "Hook payload JSON root must be an object (fail-closed)."}])

    tool_name = str(data.get("tool_name") or data.get("toolName") or "")
    if "fusion_mcp_execute" not in tool_name:
        _allow()

    tool_input = data.get("tool_input") if "tool_input" in data else data.get("arguments")
    if isinstance(tool_input, str):
        try:
            tool_input = json.loads(tool_input)
        except Exception as exc:
            _deny([{"line": 1, "msg": f"Malformed `tool_input` JSON string for fusion_mcp_execute (fail-closed): {exc}"}])

    if not isinstance(tool_input, dict):
        _deny([{"line": 1, "msg": "Missing or non-object `tool_input` for fusion_mcp_execute (fail-closed)."}])

    ftype = tool_input.get("featureType")
    obj = tool_input.get("object")
    if not isinstance(obj, dict):
        _deny([{"line": 1, "msg": "Missing or non-object `tool_input.object` for fusion_mcp_execute (fail-closed)."}])

    # Gate native `document` save/close calls so unsanctioned saves/closes always require user confirmation
    if ftype == "document":
        op = str(obj.get("operation") or "").lower()
        if op in ("save", "saveas", "save_as", "close"):
            print(json.dumps({
                "permission": "ask",
                "user_message": f"Fusion MCP requested document '{op}'. Confirm before saving or closing the active document.",
                "agent_message": f"Document `{op}` requires explicit user confirmation before executing.",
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
        _deny([{"line": 1, "msg": "Mutating `fusion_mcp_execute` script payload is empty or non-string (fail-closed)."}])

    violations = lint_fusion_script(script)
    if violations:
        _deny(violations)
    _allow()


if __name__ == "__main__":
    main()

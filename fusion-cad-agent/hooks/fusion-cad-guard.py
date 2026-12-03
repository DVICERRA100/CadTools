#!/usr/bin/env python3
"""
Cursor PreToolUse fail-closed AST guard for Autodesk Fusion MCP mutations.

Reads hook JSON from stdin, inspects `fusion_mcp_execute` Python scripts with `ast.parse()`
(never brittle regexes on comments/strings), allows all `readOnly: true` scripts immediately,
and blocks banned raw-API anti-patterns with 1-step self-correcting `agent_message` guidance
pointing to the exact `cad_sdk` verb.
"""

from __future__ import annotations

import ast
import json
import sys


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


def _attr_chain(node: ast.AST) -> list:
    parts = []
    cur = node
    while isinstance(cur, ast.Attribute):
        parts.append(cur.attr)
        cur = cur.value
    if isinstance(cur, ast.Name):
        parts.append(cur.id)
    parts.reverse()
    return parts


def lint_fusion_script(script: str) -> list:
    """AST-lint a mutating Fusion Python script. Returns list of {line, msg} violations."""
    try:
        tree = ast.parse(script)
    except SyntaxError as e:
        return [{"line": e.lineno or 1, "msg": f"Python SyntaxError before Fusion execution: {e.msg}"}]

    violations = []
    allow_save = "USER_APPROVED_SAVE" in script
    allow_cots_defeature = "ALLOW_COTS_DEFEATURE" in script
    allow_raw_real = "ALLOW_RAW_REAL" in script
    is_stage0 = "STAGE_0_SETUP" in script
    has_assert_active_doc = False

    for node in ast.walk(tree):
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

        # 2. Inspect all function/method calls
        if isinstance(node, ast.Call):
            chain = _attr_chain(node.func)
            joined = ".".join(chain)
            tail2 = ".".join(chain[-2:]) if len(chain) >= 2 else joined
            last = chain[-1] if chain else ""

            if last == "assert_active_document":
                has_assert_active_doc = True

            if tail2 in ("offsetFacesFeatures.add", "offsetFacesFeatures.createInput"):
                violations.append({
                    "line": node.lineno,
                    "msg": "Raw `offsetFacesFeatures` is banned. Use `sdk.add_interlocking_lip(comp, male, female, 'clr_seam')` or `sdk.offset_faces_param(comp, faces, 'clr_seam')` (<= 1.0 mm fx-bound only).",
                })

            if tail2 in ("deleteFaceFeatures.add", "deleteFaceFeatures.createInput") and not allow_cots_defeature:
                violations.append({
                    "line": node.lineno,
                    "msg": "Raw `deleteFaceFeatures` is banned on custom geometry — fix the upstream sketch/feature (or add `# ALLOW_COTS_DEFEATURE` strictly for imported vendor STEP cleanup).",
                })

            if tail2 == "snapshots.add":
                violations.append({
                    "line": node.lineno,
                    "msg": "`snapshots.add` (Capture Position) is banned. Model components in-place at Identity from `SK_MASTER_*` and wire `sdk.add_as_built_joint(...)` in GRP_N-1.",
                })

            if tail2 in ("copyPasteBodies.add", "copyPasteBodies.createInput"):
                violations.append({
                    "line": node.lineno,
                    "msg": "`copyPasteBodies` is banned for repeated/variant parts. Use `sdk.instance_component(parent, comp)` or associative `Derive`.",
                })

            if tail2 in ("filletFeatures.add", "filletFeatures.addRuleFillet", "filletFeatures.addFullRoundFillet"):
                violations.append({
                    "line": node.lineno,
                    "msg": f"Direct `{tail2}` bypasses FDM Print-Z & CNC tool-R DFM guards. Call `sdk.apply_fillet(...)` or `sdk.apply_rule_fillet(...)` instead.",
                })

            if tail2 == "chamferFeatures.add":
                violations.append({
                    "line": node.lineno,
                    "msg": "Direct `chamferFeatures.add` bypasses expression/health guards. Call `sdk.apply_chamfer(comp, edges, 'd_expr', name='CH_...')` instead.",
                })

            # Raw sketch.offset(curves, dir_pt, float_cm) creates unparameterized offsets
            if last == "offset" and len(node.args) == 3 and (not chain or chain[0] not in ("sdk", "ci")):
                violations.append({
                    "line": node.lineno,
                    "msg": "Direct `sketch.offset()` creates non-parametric float dimensions. Call `sdk.project_and_offset(sk, entity, 'fx_param_expr', dir_pt_mm)` instead.",
                })

            # Raw ValueInput.createByReal() passes un-united cm/rad magic numbers
            if tail2 == "ValueInput.createByReal" and not allow_raw_real:
                violations.append({
                    "line": node.lineno,
                    "msg": "Raw `ValueInput.createByReal()` risks Fusion cm/rad unit traps and creates unparameterized magic floats. Use `ValueInput.createByString('10 mm')`, an `fx` param expression, or a `sdk.*` verb (or tag `# ALLOW_RAW_REAL` strictly for unitless ratios).",
                })

            # Protect user documents from unsanctioned save/close
            if last in ("save", "saveAs", "close") and not allow_save:
                if any(k in joined.lower() for k in ("doc", "document")):
                    violations.append({
                        "line": node.lineno,
                        "msg": f"Document `{last}()` requires explicit user approval. Ask the user first and mark with `# USER_APPROVED_SAVE`.",
                    })

    if not has_assert_active_doc and not is_stage0:
        violations.append({
            "line": 1,
            "msg": "Mutating script missing `sdk.assert_active_document(SESSION_CREATION_ID)` guard (prevents editing the wrong Fusion tab). Add it at the start of `run()`, or tag `# STAGE_0_SETUP` strictly for new-doc creation.",
        })

    return violations


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        _allow()
    data = json.loads(raw)

    tool_name = str(data.get("tool_name") or data.get("toolName") or "")
    if "fusion_mcp_execute" not in tool_name:
        _allow()

    tool_input = data.get("tool_input") or data.get("arguments") or {}
    if isinstance(tool_input, str):
        try:
            tool_input = json.loads(tool_input)
        except Exception:
            _allow()

    if not isinstance(tool_input, dict):
        _allow()

    ftype = tool_input.get("featureType")
    obj = tool_input.get("object")
    if not isinstance(obj, dict):
        _allow()

    # Gate native `document` save/close calls so unsanctioned saves/closes always require user confirmation
    if ftype == "document":
        op = str(obj.get("operation") or "").lower()
        if op in ("save", "close"):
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
        _allow()

    violations = lint_fusion_script(script)
    if violations:
        _deny(violations)
    _allow()


if __name__ == "__main__":
    main()

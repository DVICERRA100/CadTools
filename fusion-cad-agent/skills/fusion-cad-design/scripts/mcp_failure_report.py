#!/usr/bin/env python3
"""Fusion MCP failure tracker & iterative convergence report generator.

Passive hook helper + CLI for `~/.cursor/cad-reports/`:
  - `mcp_events.jsonl`   : append-only log of Fusion MCP calls (ok / fail / blocked / timeout)
  - `scripts/<sha12>.py` : deduplicated failing scripts + immediate recovery scripts (for diffs)
  - `reports/latest.md`  : human- and agent-readable ranked troubleshooting report
  - `reports/latest.json`: machine-readable summary
  - `mcp_events.backfill.jsonl`: `--backfill` overlay correcting pre-fix events (raw log stays untouched)

Disable anytime with `CAD_FAILURE_REPORT=0`. Override output dir with `CAD_REPORTS_DIR`.
"""

from __future__ import annotations

import argparse
import ast
import collections
import datetime
import difflib
import glob
import hashlib
import json
import os
import re
import sys
import time
from typing import Any, Dict, Iterable, List, Optional, Set, Tuple

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

DEFAULT_REPORTS_DIR = os.path.expanduser("~/.cursor/cad-reports")
# v2: envelope-aware parser; v3: specific AttributeError/NameError signatures.
SCHEMA_V = 3
ACTIVE_WINDOW_DAYS = 14.0
_SKILLS_SCRIPTS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
_HOOKS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/hooks"))
_SDK_REV_FILES = (
    os.path.join(_SKILLS_SCRIPTS_DIR, "cad_sdk.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_sdk_signoff.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_sdk_blends.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "cad_compiler.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "cad_parity.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_parity_math.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_parity_triptych.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "cad_edit.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "cad_cleanup.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "cad_blueprint.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "audit_design.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_audit_hygiene.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_audit_report.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "shape2d.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_shape2d_geom.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_geom_math.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_part_visuals.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "_cg_render.py"),
    os.path.join(_SKILLS_SCRIPTS_DIR, "retry_state.py"),
    os.path.join(_HOOKS_DIR, "fusion-cad-guard.py"),
)
_REV_CACHE_PATH = "/tmp/cad_jobs/.sdk_rev_cache.json"
_LAST_FAIL_DIR = "/tmp/cad_jobs/.last_fail"
_PRUNE_MARKER_PATH = "/tmp/cad_jobs/.cad_reports_last_prune"
_SCRIPT_RETENTION_DAYS = 30
_DEFAULT_JOBS_DIR = "/tmp/cad_jobs"
_MAX_SAVED_HELPERS = 16
_HELPER_MAX_BYTES = 512 * 1024
_HELPER_TOTAL_MAX_BYTES = 2 * 1024 * 1024

EMPTY_OUTPUT_HINT = (
    "[fusion-cad] `fusion_mcp_execute` succeeded with empty output. "
    "Your script must emit a result via `sdk.emit(...)` or `print(...)`. "
    "If it already did, Fusion's MCP stdout wrapper likely swallowed output — "
    "call `sdk.heal_mcp_stdio()` first (or use `sdk.ctx()` / `sdk.emit()`, which heal automatically)."
)

_PART_PATH_RE = re.compile(r"/tmp/cad_jobs/parts/([a-zA-Z0-9_]+)\.py")
_RUNPY_PATH_RE = re.compile(r"run_path\(\s*['\"]([^'\"]+)['\"]")
_JOB_PATH_RE = re.compile(r"""["']((?:/private)?/tmp/cad_jobs/[^"'\n]+?\.py)["']""")
_SYS_PATH_RE = re.compile(r"""sys\.path\.(?:insert\(\s*-?\d+\s*,|append\()\s*["']([^"'\n]+)["']""")
_CID_RE = re.compile(r"\b([0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12})\b", re.I)
_FUSION_TOOL_RE = re.compile(r"fusion_mcp_[a-z0-9_]+", re.I)
_TRACEBACK_EXC_RE = re.compile(r"(?:^|\n)([A-Za-z_][A-Za-z0-9_.]*(?:Error|Exception))\s*:\s*([^\n]+)")
_FUSION_RT_RE = re.compile(r"RuntimeError:\s*(\d+)\s*:\s*([^\n]+)")
_TB_FRAME_RE = re.compile(r'File\s+"([^"]+)",\s+line\s+(\d+),\s+in\s+([^\n]+)')
_GUARD_RULE_RE = re.compile(r"\b(L\d+)\b")
_NUM_NORM_RE = re.compile(r"-?\d+(?:\.\d+)?")
_QUOTED_NORM_RE = re.compile(r"'[^']{1,80}'|\"[^\"]{1,80}\"")
_SDK_MODULES = tuple(
    os.path.splitext(os.path.basename(p))[0]
    for p in _SDK_REV_FILES
    if os.path.dirname(p) == _SKILLS_SCRIPTS_DIR
)
_ATTR_ERR_TYPE_RE = re.compile(r"type\s+object\s+['\"]([^'\"]+)['\"]\s+has\s+no\s+attribute\s+['\"]([^'\"]+)['\"]")
_ATTR_ERR_MOD_RE = re.compile(r"module\s+['\"]([^'\"]+)['\"]\s+has\s+no\s+attribute\s+['\"]([^'\"]+)['\"]")
_ATTR_ERR_OBJ_RE = re.compile(r"['\"]([^'\"]+)['\"]\s+object\s+has\s+no\s+attribute\s+['\"]([^'\"]+)['\"]")
_NAME_ERR_RE = re.compile(r"(?:free\s+variable|name)\s+['\"]([A-Za-z_][A-Za-z0-9_]*)['\"]")
_DESTRUCTIVE_PREFIXES = ("purge", "delete", "remove", "wipe", "reset", "destroy", "drop", "clear")
_BUILTIN_SKIP_TYPES = frozenset({
    "NoneType", "dict", "list", "tuple", "set", "frozenset", "str", "int", "float",
    "bool", "bytes", "bytearray", "function", "method", "builtin_function_or_method",
    "module", "type", "object",
})
_ENVELOPE_KEYS = frozenset({"content", "isError", "type", "text", "success", "message", "error", "stderr", "result"})

CATEGORY_FIX_TARGET: Dict[str, str] = {
    "sdk_internal_bug": "scripts/cad_sdk.py or cad_compiler.py + tests/",
    "sdk_signature_error": "scripts/cad_sdk.py ergonomics / reference.md",
    "cad_rule_error": "scripts/cad_sdk.py defaults / pre-flight messages",
    "fusion_api_error": "scripts/cad_sdk.py guarded wrapper / reference.md",
    "compile_fail": "scripts/cad_compiler.py / op_schema_card.md",
    "mcp_timeout": "ASM performance guardrails / bbox-filter helpers",
    "mcp_transport": "Fusion MCP add-in / server stability",
    "guard_block": "hooks/fusion-cad-guard.py or SKILL.md guidance",
    "script_error": "SKILL.md patterns / helper idioms",
    "truncated_traceback": "pre-fix log lost the exception line; see deepest frame + offending line",
}


def is_enabled() -> bool:
    return os.environ.get("CAD_FAILURE_REPORT", "1").strip().lower() not in ("0", "false", "no", "off")


def get_reports_dir(override: Optional[str] = None) -> str:
    return os.path.expanduser(override or os.environ.get("CAD_REPORTS_DIR") or DEFAULT_REPORTS_DIR)


def compute_sdk_rev(files: Optional[Iterable[str]] = None) -> str:
    """Fast 8-char content hash of core SDK + guard files (cached by mtime+size)."""
    paths = list(files) if files is not None else list(_SDK_REV_FILES)
    stat_sig: List[List[Any]] = []
    for p in paths:
        try:
            st = os.stat(p)
            stat_sig.append([p, int(st.st_mtime_ns), int(st.st_size)])
        except OSError:
            stat_sig.append([p, 0, 0])

    if files is None:
        try:
            with open(_REV_CACHE_PATH, "r", encoding="utf-8") as fh:
                cached = json.load(fh)
            if isinstance(cached, dict) and cached.get("sig") == stat_sig and isinstance(cached.get("rev"), str):
                return cached["rev"]
        except Exception:
            pass

    h = hashlib.sha256()
    for p, _, _ in stat_sig:
        h.update(os.path.basename(p).encode("utf-8"))
        try:
            with open(p, "rb") as fh:
                h.update(fh.read())
        except OSError:
            h.update(b"<missing>")
    rev = h.hexdigest()[:8]

    if files is None:
        try:
            os.makedirs(os.path.dirname(_REV_CACHE_PATH), exist_ok=True)
            with open(_REV_CACHE_PATH, "w", encoding="utf-8") as fh:
                json.dump({"sig": stat_sig, "rev": rev}, fh)
        except OSError:
            pass
    return rev


def _load_hook_common():
    if _HOOKS_DIR not in sys.path:
        sys.path.append(_HOOKS_DIR)
    try:
        import _hook_common as _hc
        return _hc
    except Exception:
        return None


def _get_conversation_id(payload: Any) -> str:
    hc = _load_hook_common()
    if hc is not None:
        return hc.get_conversation_id(payload)
    if not isinstance(payload, dict):
        return ""
    for key in ("conversation_id", "conversationId", "session_id", "sessionId"):
        val = payload.get(key)
        if val:
            return str(val)
    return ""


def _unwrap_tool_call(payload: Dict[str, Any]) -> Tuple[str, Any]:
    """Return (effective_tool_name, tool_input_dict_or_raw) unwrapping CallDynamicTool."""
    hc = _load_hook_common()
    if hc is not None:
        tool_name, tool_input = hc.unwrap_tool_call(payload)
    else:
        tool_name = str(payload.get("tool_name") or payload.get("toolName") or "")
        tool_input = payload.get("tool_input") if "tool_input" in payload else payload.get("arguments")
        if isinstance(tool_input, str):
            try:
                tool_input = json.loads(tool_input)
            except Exception:
                pass
        if isinstance(tool_input, dict) and tool_input.get("toolName"):
            tool_name = str(tool_input["toolName"])
            tool_input = tool_input.get("arguments", tool_input)
            if isinstance(tool_input, str):
                try:
                    tool_input = json.loads(tool_input)
                except Exception:
                    pass
    m = _FUSION_TOOL_RE.search(tool_name)
    if m:
        tool_name = m.group(0).lower()
    return tool_name, tool_input


def _extract_script_meta(tool_input: Any) -> Tuple[Optional[str], Optional[str], Optional[str], Optional[str], int, bool]:
    """Return (script, script_path, part_hint, doc_cid, script_lines, is_readonly)."""
    script: Optional[str] = None
    script_path: Optional[str] = None
    part_hint: Optional[str] = None
    doc_cid: Optional[str] = None
    is_readonly = False

    if isinstance(tool_input, dict):
        obj = tool_input.get("object")
        if isinstance(obj, dict):
            if isinstance(obj.get("script"), str):
                script = obj["script"]
            is_readonly = bool(obj.get("readOnly") is True)
        if script is None and isinstance(tool_input.get("script"), str):
            script = tool_input["script"]

    blob = script or (json.dumps(tool_input) if isinstance(tool_input, (dict, list)) else str(tool_input or ""))
    m_runpy = _RUNPY_PATH_RE.search(blob)
    if m_runpy:
        script_path = m_runpy.group(1)
    m_part = _PART_PATH_RE.search(blob)
    if m_part:
        part_hint = m_part.group(1)
    m_cid = _CID_RE.search(blob)
    if m_cid:
        doc_cid = m_cid.group(1).lower()

    lines = sum(1 for ln in (script or "").splitlines() if ln.strip()) if script else 0
    return script, script_path, part_hint, doc_cid, lines, is_readonly


_ERROR_PREFIX_RE = re.compile(r"^\s*Error:\s*(?=[\[{\"])")
_ERROR_TEXT_RE = re.compile(r"^\s*Error:\s")
_JSON_UNESCAPE_RE = re.compile(r"\\([\"\\/nrt])")
_JSON_UNESCAPES = {"n": "\n", "r": "\r", "t": "\t"}


def _decode_json_text(s: str) -> Tuple[Any, bool]:
    """Decode a (possibly `Error: `-prefixed, possibly double-encoded) JSON string -> (value, had_error_prefix)."""
    m = _ERROR_PREFIX_RE.match(s)
    had_prefix = bool(m)
    body = s[m.end():] if m else s
    val: Any = body
    for _ in range(3):
        if not isinstance(val, str):
            break
        t = val.strip()
        if not t or t[0] not in "[{\"":
            break
        try:
            val = json.loads(t)
        except Exception:
            break
    return (val if not isinstance(val, str) or val != body else s), had_prefix


def _unescape_json_levels(s: str, max_levels: int = 4) -> str:
    """Best-effort unescape of truncated (undecodable) nested JSON string text, one escape level at a time."""
    for _ in range(max_levels):
        nxt = _JSON_UNESCAPE_RE.sub(lambda m: _JSON_UNESCAPES.get(m.group(1), m.group(1)), s)
        if nxt == s:
            break
        s = nxt
    return s


def _json_objects(text: str) -> List[Dict[str, Any]]:
    """JSON objects in stdout: the whole text (pretty-printed) and every single-line object (`sdk.emit(...)`)."""
    out: List[Dict[str, Any]] = []
    whole = text.strip()
    if whole.startswith("{") and whole.endswith("}"):
        try:
            obj = json.loads(whole)
            if isinstance(obj, dict):
                out.append(obj)
        except Exception:
            pass
    for ln in text.splitlines():
        t = ln.strip()
        if t.startswith("{") and t.endswith("}") and t != whole:
            try:
                obj = json.loads(t)
            except Exception:
                continue
            if isinstance(obj, dict):
                out.append(obj)
    return out


def _is_failing_obj(obj: Dict[str, Any]) -> bool:
    hyg = obj.get("hygiene") or obj.get("hygiene_errors")
    return str(obj.get("verdict") or "").upper() == "FAIL" or (isinstance(hyg, list) and len(hyg) > 0)


def _extract_output_info(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Recursively unwrap hook output (`Error: ` prefix -> MCP `content[].text` envelope -> Fusion `{success,error,message}`)."""
    raw_out = None
    has_output_field = False
    for k in ("tool_output", "tool_response", "response", "result", "output"):
        if k in payload and payload[k] is not None:
            raw_out = payload[k]
            has_output_field = True
            break

    info: Dict[str, Any] = {
        "explicit_ok": None,
        "is_error_envelope": False,
        "error_prefix": False,
        "has_error_field": False,
        "has_output_field": has_output_field,
        "has_data_payload": False,
        "message": None,
        "errors": [],
        "texts": [],
        "parsed": None,
    }

    def _note_parsed(obj: Dict[str, Any]) -> None:
        cur = info["parsed"]
        if cur is None or (_is_failing_obj(obj) and not _is_failing_obj(cur)):
            info["parsed"] = obj
        elif not _is_failing_obj(cur) and "verdict" in obj and "verdict" not in cur:
            info["parsed"] = obj

    def _add_error(err: str) -> None:
        info["has_error_field"] = True
        dec, had_prefix = _decode_json_text(err)
        if isinstance(dec, (dict, list)):
            _consume(dec, 1)
            return
        info["errors"].append(dec if isinstance(dec, str) else err)

    def _consume(val: Any, depth: int = 0) -> None:
        if val is None or depth > 8:
            return
        if isinstance(val, dict):
            if any(k not in _ENVELOPE_KEYS for k in val):
                info["has_data_payload"] = True
            if isinstance(val.get("success"), bool) and info["explicit_ok"] is not False:
                info["explicit_ok"] = val["success"]
            if val.get("isError") is True:
                info["is_error_envelope"] = True
            if any(k in val for k in ("verdict", "success", "hygiene", "hygiene_errors")):
                _note_parsed(val)
            if isinstance(val.get("message"), str) and ("success" in val or info["message"] is None):
                info["message"] = val["message"]
                for obj in _json_objects(val["message"]):
                    _note_parsed(obj)
            if val.get("error"):
                if isinstance(val["error"], str):
                    _add_error(val["error"])
                elif isinstance(val["error"], (dict, list)):
                    info["has_error_field"] = True
                    _consume(val["error"], depth + 1)
            for subk in ("content", "text", "stderr", "result"):
                if val.get(subk) is not None:
                    _consume(val[subk], depth + 1)
            return
        if isinstance(val, list):
            for item in val:
                _consume(item, depth + 1)
            return
        if isinstance(val, str):
            s = val.strip()
            if not s:
                return
            dec, had_prefix = _decode_json_text(s)
            if isinstance(dec, (dict, list)):
                info["error_prefix"] = info["error_prefix"] or had_prefix
                _consume(dec, depth + 1)
                return
            undecoded = dec == s
            if isinstance(dec, str):
                s = dec.strip()
            if had_prefix or _ERROR_TEXT_RE.match(s):
                info["error_prefix"] = True
            if had_prefix and undecoded:
                s = _unescape_json_levels(_ERROR_PREFIX_RE.sub("", s, count=1))
            info["texts"].append(s)
            for obj in _json_objects(s):
                _note_parsed(obj)

    _consume(raw_out)
    for k in ("error", "error_message", "tool_error", "failure_reason"):
        v = payload.get(k)
        if v:
            _add_error(str(v))
    if payload.get("message"):
        info["texts"].append(str(payload["message"]))
    return info


def _extract_output_blob(payload: Dict[str, Any]) -> Tuple[Optional[bool], str, Optional[Dict[str, Any]]]:
    """Extract (explicit_success_bool, combined_text, parsed_json_obj) from hook output/error fields."""
    return _blob_from_info(_extract_output_info(payload))


def _blob_from_info(info: Dict[str, Any]) -> Tuple[Optional[bool], str, Optional[Dict[str, Any]]]:
    parts = list(info["errors"]) + list(info["texts"])
    if info["message"]:
        parts.append(info["message"])
    combined = "\n".join(dict.fromkeys(p for p in parts if p))
    return info["explicit_ok"], combined, info["parsed"]


def _slug(text: str, max_len: int = 44) -> str:
    s = _QUOTED_NORM_RE.sub("", text)
    s = _NUM_NORM_RE.sub("N", s)
    s = re.sub(r"[^A-Za-z0-9]+", "_", s).strip("_")
    return s[:max_len] or "unknown"


# Fusion MCP execute prepends its `_NsSanitizedWriter` preamble (27 lines) and appends `run(None)`.
FUSION_MCP_PREAMBLE_LINES = 27


def _fusion_line_offset(frames: List[Tuple[str, str, str]], n_lines: int) -> int:
    """Line offset between `<string>` traceback frames and the submitted script."""
    str_frames = [(int(ln), fn.strip()) for f, ln, fn in frames if f == "<string>"]
    if not str_frames or n_lines <= 0:
        return 0
    inner = [ln for ln, fn in str_frames if fn != "<module>"] or [str_frames[-1][0]]
    cands: List[int] = []
    if str_frames[0][1] == "<module>" and len(str_frames) > 1:
        # Appended `run(None)` sits 1-3 lines past the script; beyond that the preamble length changed.
        tail_gap = str_frames[0][0] - n_lines - FUSION_MCP_PREAMBLE_LINES
        if tail_gap > 3:
            d = str_frames[0][0] - n_lines
            cands.extend([d - 2, d - 1, d - 3])
    cands.extend([FUSION_MCP_PREAMBLE_LINES, 0])
    for off in cands:
        if off >= 0 and all(1 <= ln - off <= n_lines for ln in inner):
            return off
    return 0


def _extract_offending_line(tb_text: str, script: Optional[str]) -> Optional[str]:
    if not script or not tb_text:
        return None
    lines = script.splitlines()
    frames = _TB_FRAME_RE.findall(tb_text)
    off = _fusion_line_offset(frames, len(lines))
    for fname, lineno_s, fn in reversed(frames):
        if fname == "<string>":
            idx = int(lineno_s) - off - 1
            if 0 <= idx < len(lines):
                return lines[idx].strip()[:240]
    return None


def _extract_api_symbol(tb_text: str, offending_line: Optional[str]) -> Optional[str]:
    frames = _TB_FRAME_RE.findall(tb_text)
    for fname, _, fn_name in reversed(frames):
        base = os.path.basename(fname)
        if any(base.startswith(m) for m in _SDK_MODULES):
            return f"{os.path.splitext(base)[0]}.{fn_name.strip()}"
        if "adsk" in fname:
            return f"adsk.{fn_name.strip()}"
    if offending_line:
        m = re.search(r"\b((?:sdk|cc|adsk(?:\.[A-Za-z0-9_]+)?)\.[A-Za-z_][A-Za-z0-9_]*)", offending_line)
        if m:
            return m.group(1)
    return None


_CAD_SDK_NAMES_CACHE: Dict[str, Any] = {"sig": None, "names": []}


def _extract_export_strings(node: ast.AST) -> Set[str]:
    """Extract literal public identifier strings from export set/list/tuple/dict/frozenset AST expressions."""
    out: Set[str] = set()
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        if node.value.isidentifier() and not node.value.startswith("_"):
            out.add(node.value)
    elif isinstance(node, (ast.Set, ast.List, ast.Tuple)):
        for elt in node.elts:
            out.update(_extract_export_strings(elt))
    elif isinstance(node, ast.Dict):
        for k in node.keys:
            if k is not None:
                out.update(_extract_export_strings(k))
    elif isinstance(node, ast.Call):
        for arg in node.args:
            out.update(_extract_export_strings(arg))
    elif isinstance(node, ast.BinOp):
        out.update(_extract_export_strings(node.left))
        out.update(_extract_export_strings(node.right))
    return out


def _cad_sdk_public_names(sdk_path: Optional[str] = None) -> List[str]:
    """Top-level public names + lazy `*_EXPORTS` / `__getattr__` re-exports in `cad_sdk.py`, parsed via AST."""
    path = sdk_path or os.path.join(_SKILLS_SCRIPTS_DIR, "cad_sdk.py")
    try:
        st = os.stat(path)
        sig = (path, int(st.st_mtime_ns), int(st.st_size))
    except OSError:
        return []
    if _CAD_SDK_NAMES_CACHE.get("sig") == sig:
        return list(_CAD_SDK_NAMES_CACHE["names"])
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            tree = ast.parse(fh.read())
    except Exception:
        return []
    names: Set[str] = set()
    mod_dir = os.path.dirname(os.path.abspath(path))
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if not node.name.startswith("_"):
                names.add(node.name)
            elif isinstance(node, ast.FunctionDef) and node.name == "__getattr__":
                for sub in ast.walk(node):
                    if isinstance(sub, ast.Compare):
                        for comp in sub.comparators:
                            names.update(_extract_export_strings(comp))
                    elif isinstance(sub, ast.Dict):
                        names.update(_extract_export_strings(sub))
        elif isinstance(node, ast.Assign):
            for tgt in node.targets:
                if isinstance(tgt, ast.Name):
                    if not tgt.id.startswith("_"):
                        names.add(tgt.id)
                    if tgt.id.endswith("_EXPORTS") or tgt.id == "__all__":
                        names.update(_extract_export_strings(node.value))
        elif isinstance(node, ast.AnnAssign):
            if isinstance(node.target, ast.Name):
                if not node.target.id.startswith("_"):
                    names.add(node.target.id)
                if (node.target.id.endswith("_EXPORTS") or node.target.id == "__all__") and node.value is not None:
                    names.update(_extract_export_strings(node.value))
        elif isinstance(node, ast.ImportFrom) and node.module:
            top_mod = node.module.split(".", 1)[0]
            sib_path = os.path.join(mod_dir, f"{top_mod}.py")
            if os.path.isfile(sib_path):
                for alias in node.names:
                    bound = alias.asname or alias.name
                    if bound != "*" and not bound.startswith("_"):
                        names.add(bound)
    out = sorted(names)
    _CAD_SDK_NAMES_CACHE["sig"] = sig
    _CAD_SDK_NAMES_CACHE["names"] = out
    return out


def _is_destructive_name(name: str) -> bool:
    low = name.lower()
    for p in _DESTRUCTIVE_PREFIXES:
        if low == p or low.startswith(p + "_") or (low.startswith(p) and len(name) > len(p) and name[len(p)].isupper()):
            return True
    return False


def _filter_suggestions(attr: str, candidates: List[str], destructive_cutoff: float = 0.82) -> List[str]:
    """Never suggest destructive names alongside safe matches, or on weak similarity."""
    safe = [c for c in candidates if not _is_destructive_name(c)]
    if safe:
        return safe
    if len(candidates) == 1:
        ratio = difflib.SequenceMatcher(None, attr.lower(), candidates[0].lower()).ratio()
        if ratio >= destructive_cutoff:
            return candidates
    return []


def _close_matches(attr: str, pool: Iterable[str], n: int = 3, cutoff: float = 0.65) -> List[str]:
    items = list(pool)
    exact_ci = [m for m in items if m.lower() == attr.lower() and m != attr]
    rest = [m for m in difflib.get_close_matches(attr, items, n=n, cutoff=cutoff) if m != attr and m not in exact_ci]
    return _filter_suggestions(attr, (exact_ci + rest)[:n])


def _format_attr_hint(subject: str, attr: str, suggestions: List[str], owners: List[str]) -> Optional[str]:
    if not suggestions and not owners:
        return None
    parts: List[str] = []
    if suggestions:
        sugg_s = ", ".join(f"`{s}`" for s in suggestions)
        parts.append(f"`{subject}` has no `{attr}` — did you mean {sugg_s}?")
    if owners:
        own_s = ", ".join(f"`{c}`" for c in owners)
        if parts:
            parts.append(f"`{attr}` exists on: {own_s}.")
        else:
            parts.append(f"`{subject}` has no `{attr}` (`{attr}` exists on: {own_s}).")
    return " ".join(parts)


def suggest_attribute_error_hint(
    text: str,
    api_index: Optional[Dict[str, Any]] = None,
    cad_sdk_path: Optional[str] = None,
) -> Optional[str]:
    """Build a targeted hint for Fusion API or `cad_sdk` AttributeError messages; returns None if unavailable."""
    if not text or "has no attribute" not in text:
        return None

    m_mods = list(_ATTR_ERR_MOD_RE.finditer(text))
    if m_mods:
        m_mod = m_mods[-1]
        mod_name, attr = m_mod.group(1), m_mod.group(2)
        if mod_name == "cad_sdk":
            matches = _close_matches(attr, _cad_sdk_public_names(cad_sdk_path), n=4, cutoff=0.65)
            return _format_attr_hint("cad_sdk", attr, matches, [])
        if mod_name in ("adsk.fusion", "adsk.core"):
            try:
                import fusion_api_index as _fai
                idx = _fai.load_index() if api_index is None else api_index
                if not idx:
                    return None
                sugg = _close_matches(attr, idx.get("classes") or (), n=3, cutoff=0.65)
                owners = _fai.owners_of_member(attr, idx=idx)
                return _format_attr_hint(mod_name, attr, sugg, owners)
            except Exception:
                return None
        return None

    m_types = list(_ATTR_ERR_TYPE_RE.finditer(text))
    m_objs = list(_ATTR_ERR_OBJ_RE.finditer(text))
    m_cls = m_types[-1] if m_types else (m_objs[-1] if m_objs else None)
    if not m_cls:
        return None
    cls_name = m_cls.group(1).split(".")[-1]
    attr = m_cls.group(2)
    try:
        import fusion_api_index as _fai
        idx = _fai.load_index() if api_index is None else api_index
        if not idx:
            return None
        class_members = idx.get("class_members") or {}
        if cls_name not in class_members:
            if cls_name in _BUILTIN_SKIP_TYPES:
                return None
            owners = _fai.owners_of_member(attr, idx=idx)
            return _format_attr_hint(cls_name, attr, [], owners)
        raw_sugg = [s for s in _fai.suggest_members(cls_name, attr, idx=idx) if s != attr]
        sugg = _filter_suggestions(attr, raw_sugg)
        owners = [c for c in _fai.owners_of_member(attr, idx=idx) if c != cls_name]
        return _format_attr_hint(cls_name, attr, sugg, owners)
    except Exception:
        return None


def _sanitize_sig_token(token: str, allow_dots: bool = False, max_len: int = 40) -> str:
    pat = r"[^A-Za-z0-9_.]+" if allow_dots else r"[^A-Za-z0-9_]+"
    return re.sub(pat, "_", str(token or "")).strip("_.")[:max_len]


def _specific_exception_signature(exc_type: str, exc_msg: str) -> Optional[str]:
    """Preserve stable target names for AttributeError (`<Type>.<attr>` / `<mod>.<attr>`) and NameError (`<name>`)."""
    if exc_type == "AttributeError":
        m_mods = list(_ATTR_ERR_MOD_RE.finditer(exc_msg))
        if m_mods:
            mod = _sanitize_sig_token(m_mods[-1].group(1), allow_dots=True)
            attr = _sanitize_sig_token(m_mods[-1].group(2))
            if mod and attr:
                return f"AttributeError:{mod}.{attr}"
        m_types = list(_ATTR_ERR_TYPE_RE.finditer(exc_msg))
        m_objs = list(_ATTR_ERR_OBJ_RE.finditer(exc_msg))
        m_cls = m_types[-1] if m_types else (m_objs[-1] if m_objs else None)
        if m_cls:
            cls = _sanitize_sig_token(m_cls.group(1).split(".")[-1])
            attr = _sanitize_sig_token(m_cls.group(2))
            if cls and attr:
                return f"AttributeError:{cls}.{attr}"
    elif exc_type == "NameError":
        m_name = _NAME_ERR_RE.search(exc_msg)
        if m_name:
            nm = _sanitize_sig_token(m_name.group(1))
            if nm:
                return f"NameError:{nm}"
    return None


def classify_post_tool_use(
    payload: Dict[str, Any],
    script: Optional[str],
) -> Dict[str, Any]:
    """Classify a `postToolUse` Fusion MCP call into status + structured failure metadata."""
    info = _extract_output_info(payload)
    explicit_ok, text, parsed = _blob_from_info(info)
    is_empty = (
        not text.strip()
        and not info["has_data_payload"]
        and (explicit_ok is True or (explicit_ok is None and info["has_output_field"]))
    )
    return _classify_text(
        text,
        script,
        parsed=parsed,
        explicit_fail=(explicit_ok is False)
        or info["is_error_envelope"]
        or ((info["error_prefix"] or info["has_error_field"]) and explicit_ok is not True)
        or bool(payload.get("error")),
        empty_output=is_empty,
    )


def _traceback_tail(text: str, max_lines: int = 14, max_chars: int = 1500) -> Optional[str]:
    idx = text.rfind("Traceback (most recent call last):")
    if idx < 0:
        return None
    tail = "\n".join(text[idx:].rstrip().splitlines()[-max_lines:])
    return tail[-max_chars:]


def _classify_text(
    text: str,
    script: Optional[str],
    parsed: Optional[Dict[str, Any]] = None,
    explicit_fail: bool = False,
    empty_output: bool = False,
) -> Dict[str, Any]:

    # 1. Check compile_part verdict FAIL / hygiene_errors even if outer MCP call succeeded
    if isinstance(parsed, dict):
        verdict = str(parsed.get("verdict") or "").upper()
        failed_op = parsed.get("failed_op")
        hygiene = parsed.get("hygiene") or parsed.get("hygiene_errors")
        if verdict == "FAIL" or (isinstance(hygiene, list) and len(hygiene) > 0):
            if isinstance(hygiene, list) and hygiene:
                h0 = hygiene[0] if isinstance(hygiene[0], dict) else {"code": str(hygiene[0])}
                code = str(h0.get("code") or "HYGIENE")
                msg = str(h0.get("message") or h0)
                return {
                    "status": "fail",
                    "category": "compile_fail",
                    "signature": f"CompileFail:{_slug(code, 36)}",
                    "exception_type": code,
                    "api_symbol": "cad_compiler.compile_part",
                    "fusion_error_code": None,
                    "error_snippet": f"{code}: {msg}"[:400],
                    "offending_line": None,
                }
            if isinstance(failed_op, dict):
                op_err = str(failed_op.get("error") or "")
                op_name = str(failed_op.get("name") or "op")
                m_rt = _FUSION_RT_RE.search(op_err)
                fcode = int(m_rt.group(1)) if m_rt else None
                out_cf: Dict[str, Any] = {
                    "status": "fail",
                    "category": "compile_fail",
                    "signature": f"CompileFail:{_slug(op_err, 40)}",
                    "exception_type": op_err.split(":")[0].strip() if ":" in op_err else "CompileFail",
                    "api_symbol": f"compile_part.{op_name}",
                    "fusion_error_code": fcode,
                    "error_snippet": f"{op_name}: {op_err}"[:400],
                    "offending_line": None,
                }
                op_hint = suggest_attribute_error_hint(op_err)
                if op_hint:
                    out_cf["hint"] = op_hint
                return out_cf
            if verdict == "FAIL":
                reasons: List[str] = []
                for rkey in ("fail_reasons", "reasons"):
                    rval = parsed.get(rkey)
                    if isinstance(rval, list):
                        reasons.extend(str(r) for r in rval if r)
                    elif isinstance(rval, str) and rval.strip():
                        reasons.append(rval.strip())
                gate = parsed.get("gate")
                if isinstance(gate, dict):
                    greasons = gate.get("reasons")
                    if isinstance(greasons, list):
                        reasons.extend(str(r) for r in greasons if r)
                for skey in ("bbox_error", "error"):
                    sval = parsed.get(skey)
                    if isinstance(sval, str) and sval.strip():
                        reasons.append(sval.strip())
                reasons = list(dict.fromkeys(reasons))
                is_compile = any(k in parsed for k in ("part", "spec", "ops_completed", "bbox_error", "gate"))
                cat = "compile_fail" if is_compile else "cad_rule_error"
                sig_prefix = "CompileFail" if is_compile else "VerdictFail"
                first_reason = reasons[0] if reasons else "verdict_fail"
                snippet = "; ".join(reasons[:3])[:400] if reasons else "verdict=FAIL"
                out_vf: Dict[str, Any] = {
                    "status": "fail",
                    "category": cat,
                    "signature": f"{sig_prefix}:{_slug(first_reason, 40)}",
                    "exception_type": "VerdictFail",
                    "api_symbol": "cad_compiler.compile_part" if is_compile else "cad_sdk.verdict",
                    "fusion_error_code": None,
                    "error_snippet": snippet,
                    "offending_line": None,
                }
                if reasons:
                    out_vf["fail_reasons"] = reasons[:10]
                return out_vf

    # 2. Check explicit failure or Python traceback in response
    has_tb = "Traceback (most recent call last):" in text
    if not (explicit_fail or has_tb):
        return {"status": "ok", "empty_output": True} if empty_output else {"status": "ok"}

    # Extract final exception line
    exc_type = "Error"
    exc_msg = text.splitlines()[-1].strip() if text.strip() else "Unknown error"
    matches = _TRACEBACK_EXC_RE.findall(text)
    if matches:
        exc_type, exc_msg = matches[-1][0].split(".")[-1], matches[-1][1].strip()

    fusion_code: Optional[int] = None
    m_rt = _FUSION_RT_RE.search(text)
    if m_rt:
        fusion_code = int(m_rt.group(1))
        exc_type = "RuntimeError"
        exc_msg = m_rt.group(2).strip()

    offending_line = _extract_offending_line(text, script)
    api_symbol = _extract_api_symbol(text, offending_line)

    # Determine root-cause category
    frames = _TB_FRAME_RE.findall(text)
    last_frame_file = frames[-1][0] if frames else ""
    in_sdk_code = any(os.path.basename(f).startswith(m) for f, _, _ in frames for m in _SDK_MODULES)
    in_adsk_code = "adsk" in last_frame_file or "adsk." in text or fusion_code is not None or "VCS_" in exc_msg

    if exc_type in ("CADRuleError", "SequenceViolationError", "CADCompileError"):
        category = "cad_rule_error"
    elif in_sdk_code and exc_type not in ("TypeError", "ValueError") and (
        os.path.basename(last_frame_file).startswith(_SDK_MODULES) or "InternalValidationError" in exc_msg
    ):
        category = "sdk_internal_bug"
    elif exc_type in ("TypeError", "ValueError", "AttributeError") and (
        in_sdk_code or (api_symbol and any(api_symbol.startswith(p) for p in ("sdk.", "cc.", "cad_")))
    ):
        category = "sdk_signature_error"
    elif in_adsk_code:
        category = "fusion_api_error"
    else:
        category = "script_error"

    sym_part = _slug(api_symbol.split(".")[-1], 24) if api_symbol else ""
    specific_sig = _specific_exception_signature(exc_type, exc_msg)
    if fusion_code is not None:
        sig = f"RuntimeError:{fusion_code}:{_slug(exc_msg, 36)}"
    elif specific_sig:
        sig = specific_sig
    elif sym_part:
        sig = f"{exc_type}:{sym_part}:{_slug(exc_msg, 32)}"
    else:
        sig = f"{exc_type}:{_slug(exc_msg, 40)}"

    res: Dict[str, Any] = {
        "status": "fail",
        "category": category,
        "signature": sig,
        "exception_type": exc_type,
        "api_symbol": api_symbol,
        "fusion_error_code": fusion_code,
        "error_snippet": f"{exc_type}: {exc_msg}"[:400],
        "offending_line": offending_line,
        "traceback_tail": _traceback_tail(text),
    }
    if exc_type == "AttributeError" or "has no attribute" in text:
        hint = suggest_attribute_error_hint(text)
        if hint:
            res["hint"] = hint
    return res


def _save_script_artifact(script: str, reports_dir: str) -> Optional[str]:
    if not script or not script.strip():
        return None
    sha = hashlib.sha256(script.encode("utf-8")).hexdigest()[:12]
    sdir = os.path.join(reports_dir, "scripts")
    dst = os.path.join(sdir, f"{sha}.py")
    try:
        os.makedirs(sdir, exist_ok=True)
        if not os.path.exists(dst):
            with open(dst, "w", encoding="utf-8") as fh:
                fh.write(script)
        _maybe_prune_old_scripts(sdir)
        return dst
    except OSError:
        return None


def _maybe_prune_old_scripts(sdir: str) -> None:
    """Opportunistically delete saved scripts older than 30 days (at most once per day)."""
    now = time.time()
    try:
        if os.path.exists(_PRUNE_MARKER_PATH) and (now - os.path.getmtime(_PRUNE_MARKER_PATH)) < 86400:
            return
        os.makedirs(os.path.dirname(_PRUNE_MARKER_PATH), exist_ok=True)
        with open(_PRUNE_MARKER_PATH, "w", encoding="utf-8") as fh:
            fh.write(str(int(now)))
        cutoff = now - (_SCRIPT_RETENTION_DAYS * 86400)
        for fn in os.listdir(sdir):
            p = os.path.join(sdir, fn)
            try:
                if os.path.isfile(p) and os.path.getmtime(p) < cutoff:
                    os.remove(p)
            except OSError:
                pass
    except OSError:
        pass


def _conv_marker_path(conv_id: Optional[str]) -> Optional[str]:
    if not conv_id:
        return None
    h = hashlib.sha256(str(conv_id).encode("utf-8")).hexdigest()[:12]
    return os.path.join(_LAST_FAIL_DIR, f"{h}.json")


def _mark_last_failure(conv_id: Optional[str], signature: str, saved_script: Optional[str], ts: float) -> None:
    p = _conv_marker_path(conv_id)
    if not p:
        return
    try:
        os.makedirs(_LAST_FAIL_DIR, exist_ok=True)
        with open(p, "w", encoding="utf-8") as fh:
            json.dump({"ts": ts, "signature": signature, "script": saved_script}, fh)
    except OSError:
        pass


def _consume_last_failure(conv_id: Optional[str]) -> Optional[Dict[str, Any]]:
    p = _conv_marker_path(conv_id)
    if not p or not os.path.isfile(p):
        return None
    try:
        with open(p, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        os.remove(p)
        return data if isinstance(data, dict) else None
    except Exception:
        return None


_SYNTHETIC_CONV_RE = re.compile(r"^(?:conv[-_]|test[-_]|dummy|fake[-_]|pytest|unittest)", re.I)
_DEFAULT_LIVE_REPORTS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/cad-reports"))


def _append_event(rec: Dict[str, Any], reports_dir: str) -> None:
    # Reject synthetic unit-test conversation IDs when targeting the real live ~/.cursor/cad-reports directory
    cid = str(rec.get("conversation_id") or "")
    if cid and _SYNTHETIC_CONV_RE.match(cid) and os.path.realpath(os.path.expanduser(reports_dir)) == _DEFAULT_LIVE_REPORTS_DIR:
        return
    dst = os.path.join(reports_dir, "mcp_events.jsonl")
    try:
        os.makedirs(reports_dir, exist_ok=True)
        with open(dst, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec, separators=(",", ":")) + "\n")
    except OSError:
        pass


_SAFE_CONV_ID_RE = re.compile(r"[A-Za-z0-9_-]{1,80}")
_PARENT_CACHE: Dict[str, Optional[str]] = {}


def _transcript_roots() -> List[str]:
    env = os.environ.get("CAD_TRANSCRIPTS_ROOTS")
    pats = env.split(os.pathsep) if env else [
        "~/.grok/agent-host-daemon/projects/*/agent-transcripts",
        "~/.cursor/projects/*/agent-transcripts",
    ]
    roots: List[str] = []
    for pat in pats:
        roots.extend(sorted(glob.glob(os.path.expanduser(pat))))
    return roots


def resolve_parent_conversation(conv_id: Optional[str]) -> Optional[str]:
    """Return the parent conversation id when `conv_id` is a subagent (`<parent>/subagents/<conv_id>.jsonl`)."""
    if not conv_id or not _SAFE_CONV_ID_RE.fullmatch(str(conv_id)):
        return None
    cid = str(conv_id)
    if cid in _PARENT_CACHE:
        return _PARENT_CACHE[cid]
    parent: Optional[str] = None
    roots = _transcript_roots()
    if any(os.path.isfile(os.path.join(r, cid, f"{cid}.jsonl")) for r in roots):
        _PARENT_CACHE[cid] = None
        return None
    for root in roots:
        hits = glob.glob(os.path.join(glob.escape(root), "*", "subagents", f"{cid}.jsonl"))
        if hits:
            parent = os.path.basename(os.path.dirname(os.path.dirname(hits[0])))
            break
    if parent is not None:
        _PARENT_CACHE[cid] = parent
    return parent


def _base_record(
    payload: Dict[str, Any],
    tool_name: str,
    hook_name: str,
    tool_input: Any,
    now: Optional[float] = None,
) -> Tuple[Dict[str, Any], Optional[str]]:
    ts = round(now if now is not None else time.time(), 3)
    iso = datetime.datetime.fromtimestamp(ts, tz=datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    script, script_path, part_hint, doc_cid, script_lines, is_ro = _extract_script_meta(tool_input)
    conv_id = _get_conversation_id(payload) or None
    parent = payload.get("parent_agent_id") or payload.get("parent_conversation_id") or resolve_parent_conversation(conv_id)
    rec: Dict[str, Any] = {
        "schema_v": SCHEMA_V,
        "ts": ts,
        "iso": iso,
        "sdk_rev": compute_sdk_rev(),
        "conversation_id": str(conv_id) if conv_id else None,
        "is_subagent": bool(payload.get("is_subagent") or parent),
        "parent_conversation_id": str(parent) if parent else None,
        "tool": tool_name,
        "hook": hook_name,
        "read_only": is_ro,
        "doc_cid": doc_cid,
        "part_hint": part_hint,
        "script_path": script_path,
        "script_lines": script_lines,
    }
    return rec, script


def _should_skip_test_pollution(payload: Dict[str, Any], reports_dir: Optional[str]) -> bool:
    """Prevent unit tests (which omit conversation_id or point CAD_TELEMETRY_PATH at a tempdir) from polluting ~/.cursor/cad-reports/."""
    if reports_dir is not None or os.environ.get("CAD_REPORTS_DIR"):
        return False
    if os.environ.get("CAD_TELEMETRY_PATH") or os.environ.get("CAD_FUSION_TIMEOUT_MARKER"):
        return True
    if not _get_conversation_id(payload):
        return True
    return False


def record_guard_block(
    payload: Optional[Dict[str, Any]],
    violations: List[Dict[str, Any]],
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
) -> Optional[Dict[str, Any]]:
    """Log a PreToolUse CAD guard block (lightweight — no script dump)."""
    if not is_enabled() or not isinstance(payload, dict) or not violations:
        return None
    if _should_skip_test_pollution(payload, reports_dir):
        return None
    tool_name, tool_input = _unwrap_tool_call(payload)
    if not _FUSION_TOOL_RE.search(tool_name):
        return None
    rdir = get_reports_dir(reports_dir)
    rec, _ = _base_record(payload, tool_name, "preToolUse", tool_input, now=now)

    msgs = [str(v.get("msg") or "") for v in violations]
    first_msg = msgs[0] if msgs else "guard violation"
    # Normalize rule bucket from violation text (line numbers vary, message structure is stable)
    rule_codes = sorted({f"L{v.get('line')}" for v in violations if v.get("line") is not None})
    sig_slug = _slug(first_msg, 42)
    rec.update({
        "status": "blocked",
        "category": "guard_block",
        "signature": f"Guard:{sig_slug}",
        "rule_codes": rule_codes,
        "violation_count": len(violations),
        "error_snippet": "; ".join(msgs[:3])[:400],
    })
    _append_event(rec, rdir)
    return rec


_STDLIB_NAMES_CACHE: Optional[Set[str]] = None


def _stdlib_module_names() -> Set[str]:
    global _STDLIB_NAMES_CACHE
    if _STDLIB_NAMES_CACHE is not None:
        return _STDLIB_NAMES_CACHE
    names: Set[str] = set(sys.builtin_module_names) | {"adsk", "_frozen_importlib", "_frozen_importlib_external"}
    stdlib_attr = getattr(sys, "stdlib_module_names", None)
    if stdlib_attr:
        names.update(stdlib_attr)
    stdlib_dir = os.path.realpath(os.path.dirname(os.__file__))
    try:
        for entry in os.listdir(stdlib_dir):
            if entry.endswith(".py"):
                names.add(entry[:-3])
            elif os.path.isdir(os.path.join(stdlib_dir, entry)) and not entry.startswith("_"):
                names.add(entry)
    except OSError:
        pass
    _STDLIB_NAMES_CACHE = names
    return names


def _is_under_dir(path: str, base_dir: str) -> bool:
    if not path or not base_dir:
        return False
    rp = os.path.realpath(path)
    rb = os.path.realpath(base_dir)
    return rp == rb or rp.startswith(rb + os.sep)


def _extract_imports_and_sys_paths(src: str) -> Tuple[List[Tuple[int, str, List[str]]], List[str]]:
    """Return ([(level, module, names), ...], [literal sys.path dirs]) from Python source."""
    imports: List[Tuple[int, str, List[str]]] = []
    sys_dirs: List[str] = [os.path.realpath(os.path.expanduser(d)) for d in _SYS_PATH_RE.findall(src)]
    try:
        tree = ast.parse(src)
    except Exception:
        return imports, list(dict.fromkeys(sys_dirs))

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imports.append((0, alias.name, []))
        elif isinstance(node, ast.ImportFrom):
            names = [a.name for a in node.names if a.name != "*"]
            imports.append((int(node.level or 0), node.module or "", names))
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if node.func.attr in ("insert", "append") and isinstance(node.func.value, ast.Attribute):
                val = node.func.value
                if val.attr == "path" and isinstance(val.value, ast.Name) and val.value.id == "sys":
                    arg = node.args[1] if node.func.attr == "insert" and len(node.args) >= 2 else (node.args[0] if node.func.attr == "append" and node.args else None)
                    if isinstance(arg, ast.Constant) and isinstance(arg.value, str) and arg.value.strip():
                        sys_dirs.append(os.path.realpath(os.path.expanduser(arg.value)))
    return imports, list(dict.fromkeys(sys_dirs))


_SKILL_SCRIPTS_SUBPATH_RE = re.compile(r"/\.cursor/skills/[^/]+/scripts(?:/|$)")


def _is_skipped_helper_path(path: str, skip_dirs: List[str]) -> bool:
    rp = os.path.realpath(path)
    if any(_is_under_dir(rp, sd) for sd in skip_dirs):
        return True
    return bool(_SKILL_SCRIPTS_SUBPATH_RE.search(rp.replace(os.sep, "/")))


def _normalize_allowed_roots(
    allowed_roots: Optional[Iterable[str]] = None,
    jobs_dir: str = _DEFAULT_JOBS_DIR,
) -> List[str]:
    """Explicit realpath allowlist for readable job/helper scripts (defaults to `/tmp/cad_jobs`)."""
    raw = [jobs_dir] if allowed_roots is None else list(allowed_roots)
    return list(dict.fromkeys(os.path.realpath(os.path.expanduser(str(r))) for r in raw if r))


def _is_allowed_readable_path(
    path: str,
    allowed_roots: List[str],
    skip_dirs: Optional[List[str]] = None,
) -> Optional[str]:
    """Return resolved realpath only if it is an existing file under `allowed_roots` (post-symlink) and not skipped."""
    if not path or not allowed_roots:
        return None
    real = os.path.realpath(os.path.expanduser(str(path)))
    if not any(_is_under_dir(real, root) for root in allowed_roots):
        return None
    if skip_dirs and _is_skipped_helper_path(real, skip_dirs):
        return None
    if not os.path.isfile(real):
        return None
    return real


def _resolve_import_files(
    level: int,
    mod_name: str,
    imported_names: List[str],
    src_dir: Optional[str],
    search_dirs: List[str],
    skip_dirs: List[str],
    allowed_roots: Optional[List[str]] = None,
) -> List[str]:
    roots = _normalize_allowed_roots(allowed_roots)
    stdlib = _stdlib_module_names()
    if level > 0:
        if not src_dir:
            return []
        base = os.path.realpath(src_dir)
        for _ in range(level - 1):
            base = os.path.dirname(base)
        if not any(_is_under_dir(base, r) for r in roots):
            return []
        dirs = [base]
    else:
        top = mod_name.split(".", 1)[0]
        if not top or top in stdlib:
            return []
        dirs = [d for d in search_dirs if any(_is_under_dir(d, r) for r in roots)]
        if not dirs:
            return []

    def _allowed(cand: str) -> Optional[str]:
        return _is_allowed_readable_path(cand, roots, skip_dirs)

    found: List[str] = []
    if mod_name:
        mod_parts = mod_name.split(".")
        for d in dirs:
            direct = _allowed(os.path.join(d, *mod_parts) + ".py") or _allowed(os.path.join(d, *mod_parts, "__init__.py"))
            if direct:
                found.append(direct)
                break
        if imported_names:
            for nm in imported_names:
                for d in dirs:
                    sub = _allowed(os.path.join(d, *mod_parts, f"{nm}.py")) or _allowed(os.path.join(d, *mod_parts, nm, "__init__.py"))
                    if sub:
                        found.append(sub)
                        break
    elif imported_names:
        for nm in imported_names:
            for d in dirs:
                sub = _allowed(os.path.join(d, f"{nm}.py")) or _allowed(os.path.join(d, nm, "__init__.py"))
                if sub:
                    found.append(sub)
                    break
    return found


def collect_imported_helpers(
    script: str,
    rdir: str,
    script_path: Optional[str] = None,
    jobs_dir: str = _DEFAULT_JOBS_DIR,
    trusted_dir: str = _SKILLS_SCRIPTS_DIR,
    max_helpers: int = _MAX_SAVED_HELPERS,
    max_file_bytes: int = _HELPER_MAX_BYTES,
    max_total_bytes: int = _HELPER_TOTAL_MAX_BYTES,
    save: bool = True,
    allowed_roots: Optional[Iterable[str]] = None,
) -> List[Dict[str, str]]:
    """Resolve and save local helper modules imported by `script` and its `runpy` target within `allowed_roots`."""
    jobs_real = os.path.realpath(os.path.expanduser(jobs_dir))
    roots = _normalize_allowed_roots(allowed_roots, jobs_dir=jobs_real)
    base_dirs = [d for d in (jobs_real, os.path.join(jobs_real, "parts")) if any(_is_under_dir(d, r) for r in roots)]
    stdlib_dir = os.path.realpath(os.path.dirname(os.__file__))
    skip_dirs = [os.path.realpath(os.path.expanduser(trusted_dir)), stdlib_dir]

    excluded_paths: Set[str] = set()
    queue: List[Tuple[str, str, Optional[str]]] = [("<script>", str(script or ""), None)]
    if script_path:
        target_real = _is_allowed_readable_path(str(script_path), roots, skip_dirs)
        if target_real is not None:
            excluded_paths.add(target_real)
            target_body = _read_text(target_real)
            if target_body is not None:
                queue.append((target_real, target_body, os.path.dirname(target_real)))

    visited_sources: Set[str] = set()
    seen_hashes: Set[str] = set()
    discovered_sys_dirs: List[str] = []
    helpers: List[Dict[str, str]] = []
    total_bytes = 0

    while queue and len(helpers) < max_helpers:
        label, src, src_dir = queue.pop(0)
        if label in visited_sources:
            continue
        visited_sources.add(label)

        imports, new_sys_dirs = _extract_imports_and_sys_paths(src)
        for d in new_sys_dirs:
            if any(_is_under_dir(d, r) for r in roots) and d not in discovered_sys_dirs:
                discovered_sys_dirs.append(d)

        search_dirs: List[str] = []
        if src_dir and any(_is_under_dir(src_dir, r) for r in roots):
            search_dirs.append(src_dir)
        for d in discovered_sys_dirs + base_dirs:
            if d not in search_dirs:
                search_dirs.append(d)

        candidates: List[str] = []
        for level, mod_name, imported_names in imports:
            candidates.extend(_resolve_import_files(level, mod_name, imported_names, src_dir, search_dirs, skip_dirs, allowed_roots=roots))
        for raw_jp in _JOB_PATH_RE.findall(src):
            jp = _is_allowed_readable_path(raw_jp, roots, skip_dirs)
            if jp is not None and jp not in excluded_paths:
                candidates.append(jp)

        for cand in dict.fromkeys(candidates):
            if cand in visited_sources:
                continue
            try:
                sz = os.path.getsize(cand)
            except OSError:
                continue
            if sz > max_file_bytes:
                continue
            body = _read_text(cand)
            if body is None:
                continue
            queue.append((cand, body, os.path.dirname(cand)))
            if cand in excluded_paths or len(helpers) >= max_helpers:
                continue
            raw_bytes = body.encode("utf-8")
            if total_bytes + len(raw_bytes) > max_total_bytes:
                continue
            sha = hashlib.sha256(raw_bytes).hexdigest()[:12]
            if sha in seen_hashes:
                continue
            seen_hashes.add(sha)
            total_bytes += len(raw_bytes)
            saved = _save_script_artifact(body, rdir) if save else os.path.join(rdir, "scripts", f"{sha}.py")
            if saved:
                helpers.append({"path": cand, "saved": saved})

    return helpers


def format_retry_warning(st: Dict[str, Any], saved_script: Optional[str] = None) -> str:
    n = int(st.get("count", 0))
    sig = str(st.get("signature") or "unknown")
    where = f" (saved script: `{saved_script}`)" if saved_script else ""
    return (
        f"[fusion-cad] Retry warning: the identical script has now failed {n} times with signature `{sig}`{where}. "
        "A further identical attempt will be BLOCKED by the guard. "
        "Diagnose first (read the error, check the saved script, or inspect live state with a `readOnly: true` script) "
        "and change the code before retrying."
    )


def _is_script_execute_input(tool_input: Any, script: Optional[str]) -> bool:
    """True only for `fusion_mcp_execute` calls with `featureType == 'script'` and non-empty script text."""
    if not (isinstance(script, str) and script.strip()):
        return False
    if not isinstance(tool_input, dict):
        return False
    return str(tool_input.get("featureType") or "").strip().lower() == "script"


def _record_post_tool_use_impl(
    payload: Dict[str, Any],
    tool_name: str,
    tool_input: Any,
    cls: Dict[str, Any],
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
    allowed_roots: Optional[Iterable[str]] = None,
) -> Optional[Dict[str, Any]]:
    if not is_enabled() or _should_skip_test_pollution(payload, reports_dir):
        return None
    rdir = get_reports_dir(reports_dir)
    rec, script = _base_record(payload, tool_name, "postToolUse", tool_input, now=now)
    rec.update(cls)
    if rec.get("empty_output") and (tool_name != "fusion_mcp_execute" or not _is_script_execute_input(tool_input, script)):
        rec.pop("empty_output", None)

    conv_id = rec.get("conversation_id")
    if rec["status"] == "fail":
        saved = _save_script_artifact(script or "", rdir)
        rec["saved_script"] = saved
        _attach_target_script(rec, rdir, allowed_roots=allowed_roots)
        helpers = collect_imported_helpers(script or "", rdir, script_path=rec.get("script_path"), allowed_roots=allowed_roots)
        if helpers:
            rec["saved_helpers"] = helpers
        _mark_last_failure(conv_id, str(rec.get("signature") or "unknown"), saved, float(rec["ts"]))
    else:
        # Lightweight ok record — only save script if immediately recovering from a failure in same conversation!
        prev_fail = _consume_last_failure(conv_id)
        if prev_fail and script:
            rec["recovered_from"] = prev_fail.get("signature")
            rec["prev_failed_script"] = prev_fail.get("script")
            rec["saved_script"] = _save_script_artifact(script, rdir)

    _append_event(rec, rdir)
    return rec


def record_post_tool_use(
    payload: Dict[str, Any],
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
    allowed_roots: Optional[Iterable[str]] = None,
) -> Optional[Dict[str, Any]]:
    """Log a PostToolUse Fusion MCP event (`ok` or classified `fail`), saving failing + recovery scripts."""
    if not is_enabled() or not isinstance(payload, dict):
        return None
    if _should_skip_test_pollution(payload, reports_dir):
        return None
    tool_name, tool_input = _unwrap_tool_call(payload)
    if not _FUSION_TOOL_RE.search(tool_name):
        return None
    script = _extract_script_meta(tool_input)[0]
    cls = classify_post_tool_use(payload, script)
    return _record_post_tool_use_impl(
        payload, tool_name, tool_input, cls, reports_dir=reports_dir, now=now, allowed_roots=allowed_roots
    )


def handle_post_tool_use(
    payload: Dict[str, Any],
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
    allowed_roots: Optional[Iterable[str]] = None,
) -> Dict[str, Any]:
    """PostToolUse hook entrypoint: log event, update retry_state, and return any `additional_context`."""
    if not isinstance(payload, dict):
        return {}
    tool_name, tool_input = _unwrap_tool_call(payload)
    if not _FUSION_TOOL_RE.search(tool_name):
        return {}
    err_keys = ("error", "error_message", "tool_error", "message", "failure_reason")
    if any(is_guard_echo(str(payload.get(k) or "")) for k in err_keys):
        return {}
    script, _sp, part_hint, _cid, _lines, _ro = _extract_script_meta(tool_input)
    info = _extract_output_info(payload)
    explicit_ok, text, parsed = _blob_from_info(info)
    is_empty = (
        not text.strip()
        and not info["has_data_payload"]
        and (explicit_ok is True or (explicit_ok is None and info["has_output_field"]))
    )
    cls = _classify_text(
        text,
        script,
        parsed=parsed,
        explicit_fail=(explicit_ok is False)
        or info["is_error_envelope"]
        or ((info["error_prefix"] or info["has_error_field"]) and explicit_ok is not True)
        or bool(payload.get("error")),
        empty_output=is_empty,
    )
    if cls.get("status") == "blocked" or is_guard_echo(str(cls.get("error_snippet") or "")):
        return {}
    rec = _record_post_tool_use_impl(
        payload, tool_name, tool_input, cls, reports_dir=reports_dir, now=now, allowed_roots=allowed_roots
    )

    context_parts: List[str] = []
    if tool_name == "fusion_mcp_execute":
        try:
            import retry_state as _rs
            cid = _rs.conversation_id(payload)
            if cid and script is not None:
                if cls["status"] == "fail":
                    h = _rs.script_fingerprint(script)
                    sig = str(cls.get("signature") or "unknown")
                    st = _rs.record_failure(cid, sig, h, now=now)
                    if _rs.should_warn(st):
                        context_parts.append(format_retry_warning(st, rec.get("saved_script") if rec else None))
                elif cls["status"] == "ok" and os.path.isfile(_rs.state_path(cid)):
                    h = _rs.script_fingerprint(script)
                    _rs.record_success(cid, h)
            if cid:
                if isinstance(parsed, dict) and parsed.get("part") and parsed.get("verdict"):
                    part_nm = str(parsed["part"]).strip()
                    part_ok = str(parsed["verdict"]).strip().upper() == "PASS"
                    _rs.record_part_compile_attempt(cid, part_nm, ok=part_ok, now=now)
                elif cls["status"] == "fail" and part_hint and script and "compile_part" in script:
                    _rs.record_part_compile_attempt(cid, part_hint, ok=False, now=now)
        except Exception:
            pass
        if cls["status"] == "ok" and cls.get("empty_output") and _is_script_execute_input(tool_input, script):
            context_parts.append(EMPTY_OUTPUT_HINT)

    if cls.get("hint"):
        context_parts.append(f"[fusion-cad] Hint: {cls['hint']}")

    return {"additional_context": "\n\n".join(context_parts)} if context_parts else {}


_TARGET_SCRIPT_MAX_BYTES = 2 * 1024 * 1024


def _attach_target_script(
    rec: Dict[str, Any],
    rdir: str,
    allowed_roots: Optional[Iterable[str]] = None,
) -> None:
    """Save the `runpy.run_path(...)` target (only if under `allowed_roots`) and resolve its offending line."""
    sp = rec.get("script_path")
    if not sp:
        return
    roots = _normalize_allowed_roots(allowed_roots)
    path = _is_allowed_readable_path(str(sp), roots)
    if path is None:
        return
    try:
        if os.path.getsize(path) > _TARGET_SCRIPT_MAX_BYTES:
            return
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            body = fh.read()
    except OSError:
        return
    rec["saved_target_script"] = _save_script_artifact(body, rdir)
    lines = body.splitlines()
    for fname, lineno_s, _ in reversed(_TB_FRAME_RE.findall(rec.get("traceback_tail") or "")):
        if fname == "<string>":
            return
        if os.path.realpath(os.path.expanduser(fname)) == path:
            idx = int(lineno_s) - 1
            if 0 <= idx < len(lines):
                rec["offending_line"] = lines[idx].strip()[:240]
                if not rec.get("api_symbol"):
                    rec["api_symbol"] = _extract_api_symbol("", rec["offending_line"])
            return


def is_guard_echo(err_text: str) -> bool:
    """True for the `postToolUseFailure` echo of a preToolUse CAD guard deny (already logged as `blocked`)."""
    return str(err_text or "").lstrip().startswith("CAD guard blocked")


def _classify_tool_failure(payload: Dict[str, Any]) -> Tuple[bool, str, str]:
    err_keys = ("error", "error_message", "tool_error", "message", "failure_reason")
    err_blob = " ".join(str(payload.get(k) or "") for k in err_keys).strip()
    low = err_blob.lower()
    is_timeout = ("timed out" in low) or ("timeout" in low) or ("-32001" in low)
    sig = "MCP:-32001:timeout" if is_timeout else f"MCP:transport:{_slug(err_blob, 36)}"
    return is_timeout, sig, err_blob


def _record_tool_failure_impl(
    payload: Dict[str, Any],
    tool_name: str,
    tool_input: Any,
    is_timeout: bool,
    sig: str,
    err_blob: str,
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
    allowed_roots: Optional[Iterable[str]] = None,
) -> Optional[Dict[str, Any]]:
    if not is_enabled() or _should_skip_test_pollution(payload, reports_dir):
        return None
    rdir = get_reports_dir(reports_dir)
    rec, script = _base_record(payload, tool_name, "postToolUseFailure", tool_input, now=now)
    saved = _save_script_artifact(script or "", rdir)
    rec.update({
        "status": "timeout" if is_timeout else "fail",
        "category": "mcp_timeout" if is_timeout else "mcp_transport",
        "signature": sig,
        "exception_type": "MCPTimeout" if is_timeout else "MCPTransportError",
        "error_snippet": (err_blob or "MCP tool failure")[:400],
        "saved_script": saved,
    })
    _attach_target_script(rec, rdir, allowed_roots=allowed_roots)
    helpers = collect_imported_helpers(script or "", rdir, script_path=rec.get("script_path"), allowed_roots=allowed_roots)
    if helpers:
        rec["saved_helpers"] = helpers
    _mark_last_failure(rec.get("conversation_id"), sig, saved, float(rec["ts"]))
    _append_event(rec, rdir)
    return rec


def record_tool_failure(
    payload: Dict[str, Any],
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
    allowed_roots: Optional[Iterable[str]] = None,
) -> Optional[Dict[str, Any]]:
    """Log a PostToolUseFailure Fusion MCP event (timeout or transport error) + save failing script."""
    if not is_enabled() or not isinstance(payload, dict):
        return None
    if _should_skip_test_pollution(payload, reports_dir):
        return None
    tool_name, tool_input = _unwrap_tool_call(payload)
    if not _FUSION_TOOL_RE.search(tool_name):
        return None
    err_keys = ("error", "error_message", "tool_error", "message", "failure_reason")
    if any(is_guard_echo(str(payload.get(k) or "")) for k in err_keys):
        return None
    is_timeout, sig, err_blob = _classify_tool_failure(payload)
    return _record_tool_failure_impl(
        payload, tool_name, tool_input, is_timeout, sig, err_blob, reports_dir=reports_dir, now=now, allowed_roots=allowed_roots
    )


def handle_tool_failure(
    payload: Dict[str, Any],
    reports_dir: Optional[str] = None,
    now: Optional[float] = None,
) -> Dict[str, Any]:
    """PostToolUseFailure hook entrypoint: log failure, update retry_state, and emit retry warning if warranted."""
    if not isinstance(payload, dict):
        return {}
    tool_name, tool_input = _unwrap_tool_call(payload)
    if not _FUSION_TOOL_RE.search(tool_name):
        return {}
    err_keys = ("error", "error_message", "tool_error", "message", "failure_reason")
    if any(is_guard_echo(str(payload.get(k) or "")) for k in err_keys):
        return {}
    is_timeout, sig, err_blob = _classify_tool_failure(payload)
    rec = _record_tool_failure_impl(payload, tool_name, tool_input, is_timeout, sig, err_blob, reports_dir=reports_dir, now=now)

    if tool_name == "fusion_mcp_execute":
        try:
            import retry_state as _rs
            cid = _rs.conversation_id(payload)
            script, _sp, part_hint, _cid, _lines, _ro = _extract_script_meta(tool_input)
            if cid and script is not None:
                if part_hint and "compile_part" in script:
                    _rs.record_part_compile_attempt(cid, part_hint, ok=False, now=now)
                h = _rs.script_fingerprint(script)
                st = _rs.record_failure(cid, sig, h, now=now)
                if _rs.should_warn(st):
                    return {"additional_context": format_retry_warning(st, rec.get("saved_script") if rec else None)}
        except Exception:
            pass
    return {}


def _compact_diff(before_path: Optional[str], after_path: Optional[str], max_lines: int = 24) -> Optional[str]:
    if not before_path or not after_path or before_path == after_path:
        return None
    if not (os.path.isfile(before_path) and os.path.isfile(after_path)):
        return None
    try:
        with open(before_path, "r", encoding="utf-8") as fh:
            b_lines = fh.read().splitlines()
        with open(after_path, "r", encoding="utf-8") as fh:
            a_lines = fh.read().splitlines()
    except OSError:
        return None
    diff = list(difflib.unified_diff(
        b_lines, a_lines,
        fromfile=os.path.basename(before_path),
        tofile=os.path.basename(after_path),
        n=1, lineterm="",
    ))
    if not diff:
        return None
    if len(diff) > max_lines:
        diff = diff[:max_lines] + [f"... (+{len(diff) - max_lines} more diff lines)"]
    return "\n".join(diff)


BACKFILL_FILENAME = "mcp_events.backfill.jsonl"


def event_key(ev: Dict[str, Any]) -> str:
    return f"{ev.get('ts')}|{ev.get('hook')}|{ev.get('conversation_id')}|{ev.get('tool')}|{ev.get('script_lines')}"


def _read_jsonl(path: str) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    if not os.path.isfile(path):
        return out
    try:
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if not line:
                    continue
                try:
                    ev = json.loads(line)
                except Exception:
                    continue
                if isinstance(ev, dict):
                    out.append(ev)
    except OSError:
        return []
    return out


def _is_guard_echo_event(ev: Dict[str, Any]) -> bool:
    return ev.get("hook") == "postToolUseFailure" and is_guard_echo(str(ev.get("error_snippet") or ""))


def load_events(
    events_path: str,
    since_ts: Optional[float] = None,
    session_id: Optional[str] = None,
    overlay: bool = True,
) -> List[Dict[str, Any]]:
    """Load events, dropping historical guard-deny echoes and applying the sibling backfill overlay (if present)."""
    patches: Dict[str, Dict[str, Any]] = {}
    if overlay:
        for p in _read_jsonl(os.path.join(os.path.dirname(events_path), BACKFILL_FILENAME)):
            if p.get("key"):
                patches[str(p["key"])] = p
    out: List[Dict[str, Any]] = []
    for ev in _read_jsonl(events_path):
        if overlay:
            patch = patches.get(event_key(ev))
            if patch is not None:
                if patch.get("drop"):
                    continue
                ev = dict(ev)
                ev.update(patch.get("set") or {})
                ev["backfill_confidence"] = patch.get("confidence")
            elif _is_guard_echo_event(ev):
                continue
        if since_ts is not None and float(ev.get("ts") or 0) < since_ts:
            continue
        if session_id and str(ev.get("conversation_id") or "") != session_id:
            continue
        out.append(ev)
    return out


_NARRATION_FAIL_RE = re.compile(
    r"\b(fail(?:ed|s|ure)?|error(?:ed|s)?|traceback|exception|didn'?t work|"
    r"empty (?:output|message|result|response)|no output|returned nothing|blank output)\b",
    re.I,
)
_NARRATION_EXC_RE = re.compile(r"\b([A-Z][A-Za-z0-9_]*(?:Error|Exception))\b")
_NARRATION_NEGATION_RE = re.compile(r"\b(?:no|zero|without|fixed|resolved|0|any)\s+(?:\w+\s+)?$", re.I)


def _clip_around(text: str, pos: int, width: int = 400) -> str:
    start = max(0, min(pos - width // 3, len(text) - width))
    return text[start:start + width]


def _narration_failure_window(narration: str) -> Optional[str]:
    """Narration window around the first non-negated failure phrase (e.g. not "zero errors" / "fixed the error")."""
    for m in _NARRATION_FAIL_RE.finditer(narration):
        if not _NARRATION_NEGATION_RE.search(narration[max(0, m.start() - 24):m.start()]):
            return _clip_around(narration, m.start())
    return None
_ALIGN_LOOKAHEAD = 8


def _find_transcript(conv_id: str) -> Optional[str]:
    if not _SAFE_CONV_ID_RE.fullmatch(conv_id):
        return None
    for root in _transcript_roots():
        for cand in (
            os.path.join(root, conv_id, f"{conv_id}.jsonl"),
            os.path.join(root, f"{conv_id}.jsonl"),
        ):
            if os.path.isfile(cand):
                return cand
        hits = glob.glob(os.path.join(glob.escape(root), "*", "subagents", f"{conv_id}.jsonl"))
        if hits:
            return hits[0]
    return None


def _transcript_fusion_calls(path: str) -> List[Dict[str, Any]]:
    """Ordered Fusion MCP tool_use calls in a transcript, each with the assistant narration that followed it."""
    calls: List[Dict[str, Any]] = []
    for row in _read_jsonl(path):
        if row.get("role") != "assistant":
            if calls:
                calls[-1]["closed"] = True
            continue
        msg = row.get("message")
        blocks = msg.get("content") if isinstance(msg, dict) else None
        if not isinstance(blocks, list):
            continue
        for b in blocks:
            if not isinstance(b, dict):
                continue
            if b.get("type") == "tool_use":
                tname, tin = _unwrap_tool_call({"tool_name": b.get("name"), "tool_input": b.get("input")})
                if not _FUSION_TOOL_RE.search(tname):
                    if calls:
                        calls[-1]["closed"] = True
                    continue
                script, _, _, _, lines, ro = _extract_script_meta(tin)
                calls.append({
                    "tool": tname,
                    "read_only": ro,
                    "script_lines": lines,
                    "sha12": hashlib.sha256(script.encode("utf-8")).hexdigest()[:12] if script and script.strip() else None,
                    "script": script,
                    "narration": "",
                    "closed": False,
                })
            elif b.get("type") == "text" and calls and not calls[-1]["closed"]:
                if len(calls[-1]["narration"]) < 800:
                    calls[-1]["narration"] = (calls[-1]["narration"] + " " + str(b.get("text") or "")).strip()[:800]
    return calls


def _saved_sha12(ev: Dict[str, Any]) -> Optional[str]:
    sp = ev.get("saved_script")
    if not sp:
        return None
    base = os.path.splitext(os.path.basename(str(sp)))[0]
    return base if re.fullmatch(r"[0-9a-f]{12}", base) else None


def _align_events_to_calls(events: List[Dict[str, Any]], calls: List[Dict[str, Any]]) -> Dict[int, Tuple[Dict[str, Any], str]]:
    """Greedy monotonic alignment of logged events -> transcript calls. Returns {event_index: (call, 'sha'|'shape')}."""
    out: Dict[int, Tuple[Dict[str, Any], str]] = {}
    j = 0
    for i, ev in enumerate(events):
        want_sha = _saved_sha12(ev)
        for k in range(j, min(len(calls), j + _ALIGN_LOOKAHEAD)):
            c = calls[k]
            if c["tool"] != ev.get("tool"):
                continue
            if want_sha and c["sha12"] == want_sha:
                out[i] = (c, "sha")
                j = k + 1
                break
            if want_sha:
                continue
            if bool(c["read_only"]) == bool(ev.get("read_only")) and int(c["script_lines"]) == int(ev.get("script_lines") or 0):
                out[i] = (c, "shape")
                j = k + 1
                break
    return out


def _read_text(path: Optional[str]) -> Optional[str]:
    if not path or not os.path.isfile(str(path)):
        return None
    try:
        with open(str(path), "r", encoding="utf-8", errors="replace") as fh:
            return fh.read()
    except OSError:
        return None


def _reclassify_snippet(ev: Dict[str, Any], script: Optional[str]) -> Tuple[Dict[str, Any], str]:
    """Re-derive failure metadata from a stored (pre-fix, head-truncated, escaped) `error_snippet`."""
    snippet = str(ev.get("error_snippet") or "")
    dec, _ = _decode_json_text(snippet)
    if isinstance(dec, (dict, list)):
        text = _blob_from_info(_extract_output_info({"tool_output": dec}))[1]
    else:
        text = _unescape_json_levels(_ERROR_PREFIX_RE.sub("", snippet, count=1))
    code = ev.get("fusion_error_code")
    if code is not None and not _FUSION_RT_RE.search(text):
        text = re.sub(r"(?:^|(?<=\n))RuntimeError:\s*", f"RuntimeError: {int(code)} : ", text, count=1)
    exc_hits = [m for m in _TRACEBACK_EXC_RE.finditer(text) if m.group(1).split(".")[-1] != "Error"]
    rt_hit = _FUSION_RT_RE.search(text)
    if exc_hits or rt_hit:
        cls = _classify_text(text, script, explicit_fail=True)
        if not cls.get("offending_line") and ev.get("offending_line"):
            cls["offending_line"] = ev["offending_line"]
        last = exc_hits[-1] if exc_hits else rt_hit
        cut = not isinstance(dec, (dict, list)) and not text[last.end():].strip()
        return cls, "partial" if cut else "logged"
    frames = [f for f in _TB_FRAME_RE.findall(text) if not f[0].startswith("<frozen")]
    if frames:
        fname, lineno_s, fn = frames[-1]
        where = os.path.basename(fname) if fname != "<string>" else "script"
        extra: Dict[str, Any] = {}
        if fname == "<string>":
            offending = _extract_offending_line(text, script)
        else:
            offending = None
            job_path = os.path.realpath(os.path.expanduser(fname))
            if not os.path.basename(job_path).startswith(_SDK_MODULES):
                body = _read_text(job_path)
                idx = int(lineno_s) - 1
                if body is not None and 0 <= idx < len(body.splitlines()):
                    offending = body.splitlines()[idx].strip()[:240]
                    extra["offending_line_source"] = "current_file_may_be_stale"
        return {
            "status": "fail",
            "category": "truncated_traceback",
            "signature": f"Truncated:{_slug(where, 24)}:{_slug(fn, 20)}:L{lineno_s}",
            "exception_type": None,
            "api_symbol": _extract_api_symbol(text, offending),
            "error_snippet": f"(exception line lost to pre-fix truncation; deepest frame {where}:{lineno_s} in {fn.strip()})",
            "offending_line": offending,
            **extra,
        }, "frame"
    return {}, "none"


def build_backfill(reports_dir: Optional[str] = None, use_transcripts: bool = True) -> Dict[str, Any]:
    """Write `mcp_events.backfill.jsonl`: corrected overlays for pre-fix events (the raw log is never modified)."""
    rdir = get_reports_dir(reports_dir)
    raw = load_events(os.path.join(rdir, "mcp_events.jsonl"), overlay=False)
    patches: List[Dict[str, Any]] = []
    stats: collections.Counter = collections.Counter()

    kept: List[Tuple[int, Dict[str, Any]]] = []
    for idx, ev in enumerate(raw):
        if _is_guard_echo_event(ev):
            patches.append({"key": event_key(ev), "drop": True, "reason": "guard_echo", "confidence": "logged"})
            stats["dropped_guard_echo"] += 1
        else:
            kept.append((idx, ev))

    by_conv: Dict[str, List[Dict[str, Any]]] = collections.defaultdict(list)
    for _, ev in kept:
        by_conv[str(ev.get("conversation_id") or "")].append(ev)
    aligned: Dict[str, Tuple[Dict[str, Any], str]] = {}
    if use_transcripts:
        for cid, evs in by_conv.items():
            tpath = _find_transcript(cid) if cid else None
            if not tpath:
                continue
            evs_sorted = sorted(evs, key=lambda e: float(e.get("ts") or 0))
            for i, (call, how) in _align_events_to_calls(evs_sorted, _transcript_fusion_calls(tpath)).items():
                aligned[event_key(evs_sorted[i])] = (call, how)
        stats["aligned_sha"] = sum(1 for _, h in aligned.values() if h == "sha")
        stats["aligned_shape"] = sum(1 for _, h in aligned.values() if h == "shape")

    last_new_sig: Dict[str, Tuple[str, str]] = {}
    for _, ev in kept:
        key = event_key(ev)
        upd: Dict[str, Any] = {}
        confidence: Optional[str] = None
        parent = resolve_parent_conversation(ev.get("conversation_id"))
        if parent and not ev.get("parent_conversation_id"):
            upd.update({"is_subagent": True, "parent_conversation_id": parent})
            stats["subagent_relinked"] += 1
        match = aligned.get(key)
        narration = (match[0]["narration"] if match else "") or ""

        ev_schema = int(ev.get("schema_v") or 1)
        pre_fix = ev_schema < 2
        if pre_fix and ev.get("hook") == "postToolUse" and ev.get("status") == "fail" and ev.get("category") != "compile_fail":
            script = _read_text(ev.get("saved_script"))
            if not script and match and match[1] == "sha":
                script = match[0]["script"]
            cls, confidence = _reclassify_snippet(ev, script)
            if cls:
                upd.update(cls)
            stats[f"fail_{confidence}"] += 1
            if confidence in ("frame", "none") and match:
                m_exc = _NARRATION_EXC_RE.search(narration)
                upd["inferred_from_transcript"] = _clip_around(narration, m_exc.start() if m_exc else 0)
                upd["transcript_match"] = match[1]
                if m_exc:
                    upd["inferred_exception"] = m_exc.group(1)
                confidence = "inferred" if confidence == "none" else confidence
        elif ev_schema < 3 and ev.get("hook") == "postToolUse" and ev.get("status") == "fail" and ev.get("exception_type") in ("AttributeError", "NameError"):
            # v2 -> v3: upgrade coarse AttributeError/NameError signatures without touching other v2 records.
            snip = str(ev.get("error_snippet") or "")
            new_sig = _specific_exception_signature(str(ev["exception_type"]), snip)
            if new_sig and new_sig != ev.get("signature"):
                upd["signature"] = new_sig
                confidence = "logged"
                stats["sig_upgraded_v3"] += 1
            if ev.get("exception_type") == "AttributeError" and not ev.get("hint"):
                hint = suggest_attribute_error_hint(snip)
                if hint:
                    upd["hint"] = hint
                    confidence = confidence or "logged"
        elif ev.get("status") == "ok" and match:
            window = _narration_failure_window(narration)
            if window:
                upd.update({"suspect_ok": True, "inferred_from_transcript": window, "transcript_match": match[1]})
                confidence = "inferred"
                stats["suspect_ok"] += 1

        conv = str(ev.get("conversation_id") or "")
        if ev.get("status") == "ok":
            prev = last_new_sig.pop(conv, None)
            if prev and ev.get("recovered_from") == prev[0]:
                upd["recovered_from"] = prev[1]
        elif ev.get("hook") != "preToolUse":
            if upd.get("signature"):
                last_new_sig[conv] = (str(ev.get("signature") or ""), str(upd["signature"]))
            else:
                last_new_sig.pop(conv, None)

        if upd:
            patches.append({"key": key, "confidence": confidence or "structural", "set": upd})

    dst = os.path.join(rdir, BACKFILL_FILENAME)
    tmp = f"{dst}.{os.getpid()}.tmp"
    os.makedirs(rdir, exist_ok=True)
    with open(tmp, "w", encoding="utf-8") as fh:
        for p in patches:
            fh.write(json.dumps(p, separators=(",", ":")) + "\n")
    os.replace(tmp, dst)
    return {"path": dst, "patches": len(patches), "raw_events": len(raw), "stats": dict(stats)}


def build_report_data(
    events: List[Dict[str, Any]],
    current_rev: Optional[str] = None,
    now: Optional[float] = None,
    active_window_days: float = ACTIVE_WINDOW_DAYS,
) -> Dict[str, Any]:
    cur_rev = current_rev or compute_sdk_rev()
    ref_now = time.time() if now is None else float(now)
    window_s = float(active_window_days) * 86400.0
    total = len(events)
    counts = collections.Counter(ev.get("status", "unknown") for ev in events)
    sessions = {ev.get("conversation_id") for ev in events if ev.get("conversation_id")}

    # Per-revision convergence table (informational, ordered chronologically by first seen ts)
    rev_order: List[str] = []
    rev_stats: Dict[str, Dict[str, Any]] = {}
    for ev in events:
        rv = str(ev.get("sdk_rev") or "unknown")
        if rv not in rev_stats:
            rev_order.append(rv)
            rev_stats[rv] = {"sdk_rev": rv, "total": 0, "ok": 0, "fail": 0, "blocked": 0, "timeout": 0, "first_ts": ev.get("ts", 0)}
        st = str(ev.get("status") or "fail")
        rev_stats[rv]["total"] += 1
        if st in ("ok", "fail", "blocked", "timeout"):
            rev_stats[rv][st] += 1
    for rs in rev_stats.values():
        t = rs["total"]
        rs["success_rate_pct"] = round(100.0 * rs["ok"] / t, 1) if t else 0.0
        rs["wasted_calls"] = rs["fail"] + rs["blocked"] + rs["timeout"]

    # Map recovery diffs keyed by failure signature
    recovery_diffs: Dict[str, str] = {}
    ok_events: List[Tuple[float, int, Dict[str, Any]]] = []
    for idx, ev in enumerate(events):
        if ev.get("status") == "ok":
            ok_events.append((float(ev.get("ts") or 0), idx, ev))
        rf = ev.get("recovered_from")
        if rf and rf not in recovery_diffs:
            diff = _compact_diff(ev.get("prev_failed_script"), ev.get("saved_script"))
            if diff:
                recovery_diffs[str(rf)] = diff

    # Group failures by signature and track each signature's latest failure event
    sig_groups: Dict[str, Dict[str, Any]] = {}
    latest_fail_by_sig: Dict[str, Tuple[float, int, Dict[str, Any]]] = {}
    cat_counts_all: collections.Counter = collections.Counter()
    guard_reasons: collections.Counter = collections.Counter()
    timeouts: List[Dict[str, Any]] = []

    for idx, ev in enumerate(events):
        st = ev.get("status")
        if st == "ok":
            continue
        cat = str(ev.get("category") or "script_error")
        sig = str(ev.get("signature") or "unknown")
        rv = str(ev.get("sdk_rev") or "unknown")
        ev_ts = float(ev.get("ts") or 0)
        cat_counts_all[cat] += 1
        if cat == "guard_block":
            guard_reasons[sig] += 1
        if st == "timeout":
            timeouts.append({
                "iso": ev.get("iso"),
                "conversation_id": ev.get("conversation_id"),
                "tool": ev.get("tool"),
                "saved_script": ev.get("saved_script"),
                "error_snippet": ev.get("error_snippet"),
            })

        g = sig_groups.get(sig)
        if g is None:
            g = {
                "signature": sig,
                "category": cat,
                "count_all": 0,
                "count_current_rev": 0,
                "sessions": set(),
                "revs": set(),
                "read_only_hits": 0,
                "last_iso": ev.get("iso"),
                "last_ts": ev_ts,
                "sample_error": ev.get("error_snippet"),
                "sample_line": ev.get("offending_line"),
                "saved_script": ev.get("saved_script"),
                "hint": ev.get("hint"),
                "fix_target": CATEGORY_FIX_TARGET.get(cat, "scripts/cad_sdk.py"),
                "recovery_diff": recovery_diffs.get(sig),
            }
            sig_groups[sig] = g
        g["count_all"] += 1
        if rv == cur_rev:
            g["count_current_rev"] += 1
        if ev.get("conversation_id"):
            g["sessions"].add(ev["conversation_id"])
        g["revs"].add(rv)
        if ev.get("read_only"):
            g["read_only_hits"] += 1
        prev_latest = latest_fail_by_sig.get(sig)
        if prev_latest is None or (ev_ts, idx) >= (prev_latest[0], prev_latest[1]):
            latest_fail_by_sig[sig] = (ev_ts, idx, ev)
            g["last_ts"] = ev_ts
            g["last_iso"] = ev.get("iso") or g["last_iso"]
            if ev.get("error_snippet"):
                g["sample_error"] = ev["error_snippet"]
            if ev.get("saved_script"):
                g["saved_script"] = ev["saved_script"]
            if ev.get("hint"):
                g["hint"] = ev["hint"]
        if ev.get("offending_line") and not g["sample_line"]:
            g["sample_line"] = ev["offending_line"]

    # Detect retry loops (same signature >= 2 times in one conversation)
    conv_sig: collections.Counter = collections.Counter()
    for ev in events:
        if ev.get("status") != "ok" and ev.get("conversation_id") and ev.get("signature"):
            conv_sig[(str(ev["conversation_id"]), str(ev["signature"]))] += 1
    retry_loops = [
        {"conversation_id": cid, "signature": sig, "hits": cnt}
        for (cid, sig), cnt in conv_sig.most_common(10)
        if cnt >= 2
    ]

    # Classify each signature as active / resolved / stale based on recovery after its latest failure + recency window
    cat_counts_active: collections.Counter = collections.Counter()
    active_sigs: List[Dict[str, Any]] = []
    resolved_sigs: List[Dict[str, Any]] = []
    stale_sigs: List[Dict[str, Any]] = []

    for sig, g in sig_groups.items():
        fts, fidx, fev = latest_fail_by_sig[sig]
        fcid = fev.get("conversation_id")
        fsp = fev.get("script_path")
        recovered_ev: Optional[Dict[str, Any]] = None
        for ots, oidx, oev in ok_events:
            if (ots, oidx) <= (fts, fidx):
                continue
            if oev.get("recovered_from") == sig:
                recovered_ev = oev
                break
            if fcid and fsp and oev.get("conversation_id") == fcid and oev.get("script_path") == fsp:
                recovered_ev = oev
                break

        if recovered_ev is not None:
            sig_status = "resolved"
        elif (ref_now - fts) <= window_s:
            sig_status = "active"
        else:
            sig_status = "stale"

        rec_out = dict(g)
        rec_out["status"] = sig_status
        rec_out["count_active"] = g["count_all"] if sig_status == "active" else 0
        rec_out["session_count"] = len(g["sessions"])
        rec_out["revs"] = sorted(g["revs"])
        if recovered_ev is not None:
            rec_out["recovered_iso"] = recovered_ev.get("iso")
        del rec_out["sessions"]

        if sig_status == "active":
            cat_counts_active[g["category"]] += g["count_all"]
            active_sigs.append(rec_out)
        elif sig_status == "resolved":
            resolved_sigs.append(rec_out)
        else:
            stale_sigs.append(rec_out)

    active_sigs.sort(key=lambda x: (-x["count_all"], -x["last_ts"], x["signature"]))
    resolved_sigs.sort(key=lambda x: (-x["count_all"], x["signature"]))
    stale_sigs.sort(key=lambda x: (-x["count_all"], x["signature"]))
    retired_sigs = resolved_sigs + stale_sigs

    data_quality = {
        "backfill_confidence": dict(collections.Counter(
            str(ev["backfill_confidence"]) for ev in events if ev.get("backfill_confidence")
        )),
        "empty_output_ok": sum(1 for ev in events if ev.get("status") == "ok" and ev.get("empty_output")),
        "suspect_ok": sum(1 for ev in events if ev.get("suspect_ok")),
        "subagent_calls": sum(1 for ev in events if ev.get("is_subagent")),
        "truncated_failures": sum(1 for ev in events if ev.get("category") == "truncated_traceback"),
        "attribute_error_hints": sum(1 for ev in events if ev.get("hint")),
    }

    active_runtime_sigs = [s for s in active_sigs if s.get("category") != "guard_block"]
    active_guard_sigs = [s for s in active_sigs if s.get("category") == "guard_block"]

    return {
        "generated_iso": datetime.datetime.now(tz=datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "current_sdk_rev": cur_rev,
        "active_window_days": active_window_days,
        "total_calls": total,
        "sessions": len(sessions),
        "status_counts": dict(counts),
        "signature_status_counts": {
            "active": len(active_sigs),
            "resolved": len(resolved_sigs),
            "stale": len(stale_sigs),
        },
        "overall_success_rate_pct": round(100.0 * counts.get("ok", 0) / total, 1) if total else 0.0,
        "wasted_calls": total - counts.get("ok", 0),
        "revisions": [rev_stats[r] for r in rev_order],
        "categories_active": dict(cat_counts_active),
        "categories_all": dict(cat_counts_all),
        "active_failures": active_sigs,
        "active_runtime_failures": active_runtime_sigs,
        "active_guard_friction": active_guard_sigs,
        "resolved_failures": resolved_sigs,
        "stale_failures": stale_sigs,
        "retired_failures": retired_sigs,
        "guard_blocks": dict(guard_reasons.most_common(15)),
        "timeouts": timeouts[-15:],
        "retry_loops": retry_loops,
        "data_quality": data_quality,
    }


def render_markdown(data: Dict[str, Any]) -> str:
    cur_rev = data["current_sdk_rev"]
    sc = data["status_counts"]
    ssc = data.get("signature_status_counts") or {
        "active": len(data.get("active_failures") or []),
        "resolved": len(data.get("resolved_failures") or []),
        "stale": len(data.get("stale_failures") or []),
    }
    win_d = data.get("active_window_days", ACTIVE_WINDOW_DAYS)
    win_lbl = f"{int(win_d)}d" if float(win_d).is_integer() else f"{win_d}d"

    lines: List[str] = [
        "# Fusion MCP Failure & Convergence Report",
        "",
        f"- **Generated:** `{data['generated_iso']}` | **Current `sdk_rev`:** `{cur_rev}`",
        f"- **Total Calls:** `{data['total_calls']}` across `{data['sessions']}` session(s) — "
        f"`{sc.get('ok', 0)}` ok / `{sc.get('fail', 0)}` fail / `{sc.get('blocked', 0)}` blocked / `{sc.get('timeout', 0)}` timeout",
        f"- **Overall First-Pass Success Rate:** **{data['overall_success_rate_pct']}%** (`{data['wasted_calls']}` wasted retry calls)",
        f"- **Failure Signatures:** **{ssc.get('active', 0)}** active / **{ssc.get('resolved', 0)}** resolved / **{ssc.get('stale', 0)}** stale (active window: `{win_lbl}`)",
        "",
        "## Convergence by `sdk_rev` *(informational)*",
        "| `sdk_rev` | Total | OK | Fail | Blocked | Timeout | Success % | Wasted |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for rs in data["revisions"]:
        tag = " *(current)*" if rs["sdk_rev"] == cur_rev else ""
        lines.append(
            f"| `{rs['sdk_rev']}`{tag} | {rs['total']} | {rs['ok']} | {rs['fail']} | "
            f"{rs['blocked']} | {rs['timeout']} | **{rs['success_rate_pct']}%** | {rs['wasted_calls']} |"
        )

    lines.extend(["", f"## Active Failure Breakdown (Unrecovered Within `{win_lbl}`)"])
    if not data["categories_active"]:
        lines.append(f"_No active unrecovered failures within the last `{win_lbl}`._")
    else:
        lines.append("| Category | Active Hits | All-Time | Primary Fix Target |")
        lines.append("|---|---:|---:|---|")
        for cat, cnt in sorted(data["categories_active"].items(), key=lambda kv: -kv[1]):
            lines.append(
                f"| `{cat}` | {cnt} | {data['categories_all'].get(cat, cnt)} | `{CATEGORY_FIX_TARGET.get(cat, '')}` |"
            )

    lines.extend(["", "## Top Active Recurring Failures (Ranked by Impact)"])
    if not data["active_failures"]:
        lines.append(f"_Zero active unrecovered failures within the last `{win_lbl}`._")
    else:
        for idx, g in enumerate(data["active_failures"][:20], 1):
            ro_note = f", `{g['read_only_hits']}×` readOnly" if g["read_only_hits"] else ""
            revs_note = f", revs: `{','.join(g['revs'])}`" if g.get("revs") else ""
            lines.append(
                f"### {idx}. `{g['signature']}` — **{g['count_all']}× active** "
                f"(`{g['session_count']}` session(s){ro_note}{revs_note}) · `{g['category']}`"
            )
            lines.append(f"- **Fix target:** `{g['fix_target']}`")
            if g.get("sample_error"):
                lines.append(f"- **Error:** `{g['sample_error']}`")
            if g.get("hint"):
                lines.append(f"- **Hint:** {g['hint']}")
            if g.get("sample_line"):
                lines.append(f"- **Offending line:** `{g['sample_line']}`")
            if g.get("saved_script"):
                lines.append(f"- **Saved script:** `{g['saved_script']}`")
            if g.get("recovery_diff"):
                lines.append("- **Failure → Recovery diff:**")
                lines.append("```diff")
                lines.append(g["recovery_diff"])
                lines.append("```")
            lines.append("")

    if data["timeouts"]:
        lines.extend(["## Timeouts (`-32001`)", "| Timestamp (UTC) | Session | Tool | Saved Script |", "|---|---|---|---|"])
        for t in data["timeouts"]:
            cid = str(t.get("conversation_id") or "")[:8]
            lines.append(f"| `{t.get('iso')}` | `{cid}` | `{t.get('tool')}` | `{t.get('saved_script') or '-'}` |")
        lines.append("")

    if data["retry_loops"]:
        lines.extend(["## Retry Loops (Same Signature ≥ 2× in One Session)", "| Session | Signature | Hits |", "|---|---|---:|"])
        for rl in data["retry_loops"]:
            lines.append(f"| `{rl['conversation_id'][:8]}` | `{rl['signature']}` | {rl['hits']} |")
        lines.append("")

    dq = data.get("data_quality") or {}
    if any(dq.get(k) for k in ("backfill_confidence", "empty_output_ok", "suspect_ok", "truncated_failures", "attribute_error_hints")):
        conf = ", ".join(f"`{k}`={v}" for k, v in sorted((dq.get("backfill_confidence") or {}).items())) or "none"
        lines.extend([
            "## Data Quality",
            f"- **Backfilled records by confidence:** {conf} (`logged` = exact from log, `partial` = exception line cut mid-message, `frame` = deepest frame only, `inferred` = transcript narration, `structural` = subagent / recovery link only)",
            f"- **OK calls with empty stdout:** `{dq.get('empty_output_ok', 0)}` (Fusion MCP `_NsSanitizedWriter` stack; `sdk.emit` self-heals)",
            f"- **OK calls the agent narrated as failures:** `{dq.get('suspect_ok', 0)}` · **truncated pre-fix failures:** `{dq.get('truncated_failures', 0)}` · **AttributeError hints:** `{dq.get('attribute_error_hints', 0)}` · **subagent calls:** `{dq.get('subagent_calls', 0)}`",
            "",
        ])

    resolved = data.get("resolved_failures") or []
    if resolved:
        lines.extend(["## Resolved Failures (Recovered After Latest Hit)", "| Signature | Category | Hits | Last Failed | Recovered |", "|---|---|---:|---|---|"])
        for g in resolved[:15]:
            lines.append(f"| `{g['signature']}` | `{g['category']}` | {g['count_all']} | `{g['last_iso']}` | `{g.get('recovered_iso') or '-'}` |")
        lines.append("")

    stale = data.get("stale_failures") or []
    if stale:
        lines.extend([f"## Stale Failures (Unrecovered, Older Than `{win_lbl}`)", "| Signature | Category | Hits | Last Seen |", "|---|---|---:|---|"])
        for g in stale[:15]:
            lines.append(f"| `{g['signature']}` | `{g['category']}` | {g['count_all']} | `{g['last_iso']}` |")
        lines.append("")

    return "\n".join(lines).rstrip() + "\n"


def generate_report(
    reports_dir: Optional[str] = None,
    since_days: Optional[float] = None,
    session_id: Optional[str] = None,
    out_md: Optional[str] = None,
    out_json: Optional[str] = None,
    current_rev: Optional[str] = None,
    now: Optional[float] = None,
    active_window_days: float = ACTIVE_WINDOW_DAYS,
) -> Dict[str, Any]:
    rdir = get_reports_dir(reports_dir)
    events_path = os.path.join(rdir, "mcp_events.jsonl")
    since_ts = (time.time() - since_days * 86400.0) if since_days is not None else None
    events = load_events(events_path, since_ts=since_ts, session_id=session_id)
    data = build_report_data(events, current_rev=current_rev, now=now, active_window_days=active_window_days)
    md = render_markdown(data)

    rep_dir = os.path.join(rdir, "reports")
    md_path = out_md or os.path.join(rep_dir, "latest.md")
    json_path = out_json or os.path.join(rep_dir, "latest.json")
    try:
        os.makedirs(os.path.dirname(md_path), exist_ok=True)
        with open(md_path, "w", encoding="utf-8") as fh:
            fh.write(md)
        os.makedirs(os.path.dirname(json_path), exist_ok=True)
        with open(json_path, "w", encoding="utf-8") as fh:
            json.dump(data, fh, indent=2)
    except OSError:
        pass
    return {"md_path": md_path, "json_path": json_path, "data": data, "markdown": md}


def _parse_since(val: Optional[str]) -> Optional[float]:
    if not val:
        return None
    s = val.strip().lower()
    if s.endswith("d"):
        return float(s[:-1])
    if s.endswith("h"):
        return float(s[:-1]) / 24.0
    return float(s)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Generate Fusion MCP failure & convergence report.")
    ap.add_argument("--reports-dir", default=None, help="Reports directory (default: ~/.cursor/cad-reports)")
    ap.add_argument("--since", default=None, help="Window such as '7d', '24h', or days float")
    ap.add_argument("--session", default=None, help="Filter to a single conversation_id")
    ap.add_argument("--out-md", default=None, help="Output Markdown path")
    ap.add_argument("--out-json", default=None, help="Output JSON path")
    ap.add_argument("--print", dest="do_print", action="store_true", help="Print Markdown report to stdout")
    ap.add_argument("--backfill", action="store_true", help="Rebuild mcp_events.backfill.jsonl overlay before reporting")
    ap.add_argument("--no-transcripts", action="store_true", help="Backfill without transcript narration alignment")
    args = ap.parse_args(argv)

    if args.backfill:
        bf = build_backfill(reports_dir=args.reports_dir, use_transcripts=not args.no_transcripts)
        print(f"Wrote {bf['path']} ({bf['patches']} patches over {bf['raw_events']} raw events): {json.dumps(bf['stats'], sort_keys=True)}")

    res = generate_report(
        reports_dir=args.reports_dir,
        since_days=_parse_since(args.since),
        session_id=args.session,
        out_md=args.out_md,
        out_json=args.out_json,
    )
    if args.do_print:
        sys.stdout.write(res["markdown"])
    else:
        print(f"Wrote {res['md_path']} ({res['data']['total_calls']} calls, {res['data']['overall_success_rate_pct']}% ok)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

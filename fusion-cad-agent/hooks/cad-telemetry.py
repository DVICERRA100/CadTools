#!/usr/bin/env python3
"""Cursor PostToolUse telemetry hook for Fusion CAD runs.

Logs every `fusion_mcp_execute` and `Task` invocation (both parent and subagent)
to `/tmp/cad_jobs/run_telemetry.jsonl` so active working time, per-part spawn counts,
and true total tool calls (parent + subagents) are never miscounted or hidden.
"""

from __future__ import annotations

import json
import os
import re
import sys
import time
from typing import Any, Dict, Optional

_HOOKS_DIR = os.path.dirname(os.path.abspath(__file__))
if _HOOKS_DIR not in sys.path:
    sys.path.insert(0, _HOOKS_DIR)
import _hook_common as _hc

TELEMETRY_PATH = os.environ.get("CAD_TELEMETRY_PATH", "/tmp/cad_jobs/run_telemetry.jsonl")
_RUNPY_PATH_RE = re.compile(r"run_path\(\s*['\"]([^'\"]+)['\"]")


def extract_part_hint(tool_name: str, tool_input: Any) -> Optional[str]:
    text = json.dumps(tool_input) if not isinstance(tool_input, str) else tool_input
    hit = _hc.extract_generic_part_key(text)
    if hit:
        return hit
    if isinstance(tool_input, dict):
        desc = str(tool_input.get("description") or "")
        return _hc.extract_generic_part_key(desc)
    return None


def build_record(payload: Dict[str, Any], now: Optional[float] = None) -> Optional[Dict[str, Any]]:
    effective_tool, tool_input = _hc.unwrap_tool_call(payload)
    if "fusion_mcp_execute" not in effective_tool and effective_tool != "Task":
        return None

    script_path = None
    is_read_only = False
    if isinstance(tool_input, dict):
        obj = tool_input.get("object")
        if isinstance(obj, dict):
            is_read_only = obj.get("readOnly") is True
            if isinstance(obj.get("script"), str):
                m = _RUNPY_PATH_RE.search(obj["script"])
                if m:
                    script_path = m.group(1)

    return {
        "ts": round(now if now is not None else time.time(), 3),
        "tool": effective_tool,
        "conversation_id": _hc.get_conversation_id(payload) or None,
        "is_subagent": bool(payload.get("is_subagent") or payload.get("parent_agent_id")),
        "read_only": is_read_only,
        "part_hint": extract_part_hint(effective_tool, tool_input),
        "script_path": script_path,
    }


def record_telemetry(payload: Dict[str, Any], path: Optional[str] = None, now: Optional[float] = None) -> Optional[Dict[str, Any]]:
    rec = build_record(payload, now=now)
    if rec is None:
        return None
    dst = path or TELEMETRY_PATH
    try:
        parent = os.path.dirname(dst)
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(dst, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec, separators=(",", ":")) + "\n")
    except OSError:
        pass
    return rec


def main() -> None:
    out: Dict[str, Any] = {}
    raw = sys.stdin.read()
    if raw.strip():
        try:
            data = json.loads(raw)
            if isinstance(data, dict):
                record_telemetry(data)
                try:
                    scripts_dir = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
                    if scripts_dir not in sys.path:
                        sys.path.insert(0, scripts_dir)
                    import mcp_failure_report as _mfr
                    res = _mfr.handle_post_tool_use(data)
                    if isinstance(res, dict) and res.get("additional_context"):
                        out["additional_context"] = str(res["additional_context"])
                except Exception:
                    pass
        except Exception:
            pass
    print(json.dumps(out, separators=(",", ":")))


if __name__ == "__main__":
    main()

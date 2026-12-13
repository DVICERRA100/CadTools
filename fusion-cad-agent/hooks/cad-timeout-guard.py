#!/usr/bin/env python3
"""Cursor PostToolUseFailure hook for Autodesk Fusion MCP timeouts.

When `fusion_mcp_execute` times out (`-32001` / `timed out`), records a marker in
`/tmp/cad_jobs/.fusion_timeout.json` so `fusion-cad-guard.py` blocks double-queued
Fusion calls (both mutating and readOnly) while Fusion's ASM kernel is still pegged at high CPU.
"""

from __future__ import annotations

import json
import os
import sys
import time
from typing import Any, Dict, Optional

_HOOKS_DIR = os.path.dirname(os.path.abspath(__file__))
if _HOOKS_DIR not in sys.path:
    sys.path.insert(0, _HOOKS_DIR)
import _hook_common as _hc

TIMEOUT_MARKER_PATH = os.environ.get("CAD_FUSION_TIMEOUT_MARKER", "/tmp/cad_jobs/.fusion_timeout.json")


def _extract_read_only(tool_input: Any) -> bool:
    if isinstance(tool_input, dict):
        obj = tool_input.get("object")
        if isinstance(obj, dict) and isinstance(obj.get("readOnly"), bool):
            return obj["readOnly"]
        if isinstance(tool_input.get("readOnly"), bool):
            return tool_input["readOnly"]
    return False


def handle_failure(payload: Dict[str, Any], marker_path: Optional[str] = None, now: Optional[float] = None) -> bool:
    tool_name, tool_input = _hc.unwrap_tool_call(payload)
    if "fusion_mcp_execute" not in tool_name:
        return False

    err_blob = " ".join(
        str(payload.get(k) or "")
        for k in ("error", "error_message", "tool_error", "message", "failure_reason")
    ).lower()
    if "timed out" not in err_blob and "timeout" not in err_blob and "-32001" not in err_blob:
        return False

    dst = marker_path or TIMEOUT_MARKER_PATH
    try:
        _hc.atomic_write_json(
            dst,
            {
                "ts": round(now if now is not None else time.time(), 3),
                "tool": tool_name,
                "read_only": _extract_read_only(tool_input),
                "error": err_blob[:300],
            },
        )
    except OSError:
        return False
    return True


def main() -> None:
    out: Dict[str, Any] = {}
    raw = sys.stdin.read()
    if raw.strip():
        try:
            data = json.loads(raw)
            if isinstance(data, dict):
                handle_failure(data)
                try:
                    scripts_dir = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
                    if scripts_dir not in sys.path:
                        sys.path.insert(0, scripts_dir)
                    import mcp_failure_report as _mfr
                    res = _mfr.handle_tool_failure(data)
                    if isinstance(res, dict) and res.get("additional_context"):
                        out["additional_context"] = str(res["additional_context"])
                except Exception:
                    pass
        except Exception:
            pass
    print(json.dumps(out, separators=(",", ":")))


if __name__ == "__main__":
    main()

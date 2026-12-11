"""Shared lightweight helpers for Cursor CAD enforcement hooks."""

from __future__ import annotations

import hashlib
import json
import os
import re
from typing import Any, Dict, Optional, Tuple

_PART_FILE_RE = re.compile(r"/tmp/cad_jobs/parts/([a-zA-Z0-9_-]+)\.py")
_GENERIC_PART_RE = re.compile(
    r"(?:\bparts/([a-zA-Z0-9_-]{2,48})\b|\bpart(?:_name)?\s*[:=]\s*['\"]?([a-zA-Z0-9_-]{2,48})['\"]?)",
    re.I,
)


def get_conversation_id(payload: Any, default: str = "") -> str:
    if not isinstance(payload, dict):
        return default
    for key in ("conversation_id", "conversationId", "session_id", "sessionId"):
        val = payload.get(key)
        if val:
            return str(val)
    return default


def unwrap_tool_call(payload: Dict[str, Any]) -> Tuple[str, Any]:
    """Return `(effective_tool_name, effective_tool_input)`, unwrapping `CallDynamicTool` envelopes."""
    tool_name = str(payload.get("tool_name") or payload.get("toolName") or "")
    tool_input = payload.get("tool_input") if "tool_input" in payload else payload.get("arguments")
    if isinstance(tool_input, str):
        try:
            tool_input = json.loads(tool_input)
        except Exception:
            return tool_name, tool_input
    if isinstance(tool_input, dict) and tool_input.get("toolName"):
        inner_name = str(tool_input.get("toolName") or "")
        inner_args = tool_input.get("arguments")
        if isinstance(inner_args, str):
            try:
                inner_args = json.loads(inner_args)
            except Exception:
                return inner_name, inner_args
        return inner_name, inner_args
    return tool_name, tool_input


def atomic_write_json(path: str, data: Any, *, indent: Optional[int] = None) -> None:
    abs_p = os.path.abspath(path)
    parent = os.path.dirname(abs_p)
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp = f"{abs_p}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        if indent is not None:
            json.dump(data, fh, indent=indent)
        else:
            json.dump(data, fh, separators=(",", ":"))
    os.replace(tmp, abs_p)


def sha12(text: str) -> str:
    return hashlib.sha256(str(text).encode("utf-8")).hexdigest()[:12]


def extract_generic_part_key(blob: str) -> Optional[str]:
    m = _PART_FILE_RE.search(blob)
    if m:
        return m.group(1).lower()
    m2 = _GENERIC_PART_RE.search(blob)
    if m2:
        hit = m2.group(1) or m2.group(2)
        if hit:
            return hit.lower()
    return None

#!/usr/bin/env python3
"""Cursor SubagentStart hook enforcing the 3-round per-part delta budget.

Tracks CAD delta-worker spawns per (conversation_id, part_key) in
`/tmp/cad_jobs/round_counts/<sha12>.json` and denies round #4+ for the same part
unless the prompt carries `# OVERRIDE_ROUND_BUDGET`, forcing escalation instead of
silent 8-9 round spin loops.
"""

from __future__ import annotations

import fcntl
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

ROUND_STATE_DIR = "/tmp/cad_jobs/round_counts"
ROUND_STATE_PATH = os.environ.get("CAD_ROUND_BUDGET_PATH", "")
MAX_ROUNDS_PER_PART = int(os.environ.get("CAD_MAX_DELTA_ROUNDS", "3"))

_DELTA_SIGNALS_RE = re.compile(
    r"(?:delta\s+worker|delta\s+round|xor\s+residual|residual_faces|/tmp/cad_jobs/parts/|wave\d+_runner)",
    re.I,
)
_REVIEW_PROMPT_RE = re.compile(
    r"(?:\bfusion-cad-review\b|\breview_signoff(?:\.json)?\b|\bread[- ]only\s+(?:audit|review)\b|\bindependent\s+(?:cad\s+)?review\b|\bprincipal[- ]engineer\b)",
    re.I,
)
_DESC_PART_RE = re.compile(
    r"\b(?:refine|fix|rebuild|delta|converge)\s+([a-zA-Z0-9][a-zA-Z0-9 _-]{1,32}?)(?:\s+(?:delta|round|xor|part|worker|residual)\b|$)",
    re.I,
)


def extract_delta_part_key(prompt: str, description: str) -> Optional[str]:
    blob = f"{description}\n{prompt}"
    if _REVIEW_PROMPT_RE.search(blob) and not re.search(r"\b(?:delta\s+worker|delta\s+round)\b", description or "", re.I):
        return None
    if not _DELTA_SIGNALS_RE.search(blob):
        return None
    hit = _hc.extract_generic_part_key(blob)
    if hit:
        return hit
    m = _DESC_PART_RE.search(description or "") or _DESC_PART_RE.search(prompt or "")
    if m:
        slug = re.sub(r"[^a-z0-9]+", "_", m.group(1).strip().lower()).strip("_")
        if slug:
            return slug
    return None


def _resolve_round_state_path(conv_id: str, state_path: Optional[str]) -> str:
    if state_path:
        return state_path
    env_p = os.environ.get("CAD_ROUND_BUDGET_PATH", ROUND_STATE_PATH)
    if env_p:
        return env_p
    return os.path.join(ROUND_STATE_DIR, f"{_hc.sha12(conv_id)}.json")


def evaluate_subagent_start(
    payload: Dict[str, Any],
    state_path: Optional[str] = None,
    max_rounds: int = MAX_ROUNDS_PER_PART,
) -> Dict[str, Any]:
    prompt = str(payload.get("prompt") or "")
    desc = str(payload.get("description") or "")
    if "# OVERRIDE_ROUND_BUDGET" in prompt:
        return {"permission": "allow"}

    part_key = extract_delta_part_key(prompt, desc)
    if not part_key:
        return {"permission": "allow"}

    conv_id = _hc.get_conversation_id(payload, default="default")
    path = _resolve_round_state_path(conv_id, state_path)
    abs_path = os.path.abspath(path)
    parent = os.path.dirname(abs_path)
    lock_fh = None
    try:
        if parent:
            os.makedirs(parent, exist_ok=True)
        lock_fh = open(f"{abs_path}.lock", "a+", encoding="utf-8")
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_EX)
    except OSError:
        lock_fh = None

    try:
        state: Dict[str, Any] = {}
        if os.path.isfile(abs_path):
            try:
                with open(abs_path, "r", encoding="utf-8") as fh:
                    loaded = json.load(fh)
                    if isinstance(loaded, dict):
                        state = loaded
            except Exception:
                state = {}

        conv_counts = state.setdefault(conv_id, {})
        prev_count = int(conv_counts.get(part_key, 0))
        next_count = prev_count + 1
        if next_count > max_rounds:
            return {
                "permission": "deny",
                "user_message": (
                    f"CAD delta-round budget exceeded for `{part_key}` "
                    f"(attempt #{next_count} > max {max_rounds}). "
                    "Escalate residual XOR defects to the user instead of spinning another delta worker "
                    "(or add `# OVERRIDE_ROUND_BUDGET` if user explicitly approved)."
                ),
            }

        conv_counts[part_key] = next_count
        conv_counts["_updated_ts"] = round(time.time(), 1)
        try:
            _hc.atomic_write_json(abs_path, state, indent=2)
        except OSError:
            pass
        return {"permission": "allow"}
    finally:
        if lock_fh is not None:
            try:
                fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)
            except OSError:
                pass
            try:
                lock_fh.close()
            except OSError:
                pass


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        print(json.dumps({"permission": "allow"}))
        return
    try:
        data = json.loads(raw)
        res = evaluate_subagent_start(data) if isinstance(data, dict) else {"permission": "allow"}
    except Exception:
        res = {"permission": "allow"}
    print(json.dumps(res, separators=(",", ":")))


if __name__ == "__main__":
    main()

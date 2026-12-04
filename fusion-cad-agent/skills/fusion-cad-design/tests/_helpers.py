"""Shared path bootstrap and black-box CLI helpers for the Fusion CAD toolchain test suite."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SKILL_DIR = os.path.abspath(os.path.join(TESTS_DIR, ".."))
SCRIPTS_DIR = os.path.join(SKILL_DIR, "scripts")
REFERENCE_MD = os.path.join(SKILL_DIR, "reference.md")
REFERENCE_CLEANUP_MD = os.path.join(SKILL_DIR, "reference-cleanup.md")
REFERENCE_EDIT_MD = os.path.join(SKILL_DIR, "reference-edit.md")

_LOCAL_ROOT = os.path.abspath(os.path.join(SKILL_DIR, "..", ".."))
_REPO_HOOK = os.path.join(_LOCAL_ROOT, "hooks", "fusion-cad-guard.py")
_REPO_HOOKS_JSON = os.path.join(_LOCAL_ROOT, "hooks.json")

HOOK_PATH = _REPO_HOOK if os.path.exists(_REPO_HOOK) else os.path.expanduser("~/.cursor/hooks/fusion-cad-guard.py")
HOOKS_JSON = _REPO_HOOKS_JSON if os.path.exists(_REPO_HOOKS_JSON) else os.path.expanduser("~/.cursor/hooks.json")

if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)


def load_guard_module():
    """Load `fusion-cad-guard.py` directly as a Python module for unit-level lint checks."""
    spec = importlib.util.spec_from_file_location("fusion_cad_guard_mod", HOOK_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run_hook_cli(payload: dict) -> dict:
    """Invoke `fusion-cad-guard.py` as a real subprocess (black-box CLI contract)."""
    proc = subprocess.run(
        [HOOK_PATH],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        check=False,
    )
    assert proc.returncode == 0, f"Hook exited {proc.returncode}: {proc.stderr}"
    return json.loads(proc.stdout)


def mcp_script_payload(
    script: str,
    *,
    read_only: bool = False,
    tool_name: str = "MCP:fusion_mcp_execute",
) -> dict:
    """Build a Cursor PreToolUse payload for `fusion_mcp_execute` script execution."""
    return {
        "tool_name": tool_name,
        "tool_input": {
            "featureType": "script",
            "object": {"readOnly": read_only, "script": script},
        },
    }

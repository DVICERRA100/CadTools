#!/usr/bin/env python3
"""Cursor AfterFileEdit hook that auto-runs targeted CAD toolchain unit tests.

Fires only when an edited file is under `~/.cursor/skills/fusion-cad-design/scripts/`
or `~/.cursor/hooks/fusion-cad-guard.py`. Silent `{}` on pass; injects concise
failure context via `additional_context` immediately on regression.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from typing import Any, Dict, List, Optional

TESTS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/tests"))
SCRIPTS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
HOOKS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/hooks"))

_FILE_TO_TESTS: Dict[str, List[str]] = {
    "audit_design.py": ["test_audit_design.py", "test_audit_v5_fixes.py"],
    "_audit_hygiene.py": ["test_audit_design.py", "test_audit_v5_fixes.py"],
    "_audit_report.py": ["test_audit_design.py", "test_audit_v5_fixes.py"],
    "cad_parity.py": ["test_cad_parity_and_render.py"],
    "_parity_math.py": ["test_cad_parity_and_render.py"],
    "_parity_triptych.py": ["test_cad_parity_and_render.py"],
    "cad_blueprint.py": ["test_cad_blueprint.py", "test_blueprint_shape2d_v5.py"],
    "cad_cleanup.py": ["test_cad_cleanup.py"],
    "cad_sdk.py": ["test_cad_orchestration.py", "test_contracts.py", "test_sdk_v5_fixes.py"],
    "_sdk_signoff.py": ["test_cad_orchestration.py", "test_contracts.py", "test_sdk_v5_fixes.py"],
    "_sdk_blends.py": ["test_cad_orchestration.py", "test_contracts.py"],
    "cad_compiler.py": ["test_cad_orchestration.py"],
    "shape2d.py": ["test_shape2d.py", "test_blueprint_shape2d_v5.py"],
    "_shape2d_geom.py": ["test_shape2d.py", "test_blueprint_shape2d_v5.py"],
    "cad_edit.py": ["test_cad_edit.py"],
    "_geom_math.py": ["test_geom_math.py"],
    "_part_visuals.py": ["test_cad_parity_and_render.py"],
    "_cg_render.py": ["test_cad_parity_and_render.py"],
    "fusion_api_index.py": ["test_contracts.py"],
    "retry_state.py": ["test_retry_state.py"],
    "mcp_failure_report.py": ["test_mcp_failure_report.py"],
    "_hook_common.py": ["test_enforcement_hooks.py", "test_guard_hook.py"],
    "fusion-cad-guard.py": ["test_guard_hook.py", "test_enforcement_hooks.py", "test_hooks_v5_fixes.py"],
    "cad-telemetry.py": ["test_enforcement_hooks.py", "test_mcp_failure_report.py"],
    "cad-timeout-guard.py": ["test_enforcement_hooks.py", "test_mcp_failure_report.py", "test_hooks_v5_fixes.py"],
    "cad-verdict-gate.py": ["test_enforcement_hooks.py", "test_mcp_failure_report.py"],
}


def resolve_tests_for_path(file_path: str) -> List[str]:
    if not file_path:
        return []
    real = os.path.realpath(os.path.expanduser(file_path))
    if not (real.startswith(SCRIPTS_DIR + os.sep) or real.startswith(HOOKS_DIR + os.sep)):
        return []
    base = os.path.basename(real)
    candidates = _FILE_TO_TESTS.get(base, [])
    if not candidates and real.startswith(HOOKS_DIR + os.sep) and base.startswith("cad-"):
        candidates = ["test_enforcement_hooks.py"]
    return [c for c in candidates if os.path.isfile(os.path.join(TESTS_DIR, c))]


def run_targeted_tests(file_path: str, timeout_s: int = 8) -> Dict[str, Any]:
    tests = resolve_tests_for_path(file_path)
    if not tests:
        return {}
    cmd = [sys.executable, "-m", "unittest"] + [t[:-3] for t in tests]
    try:
        proc = subprocess.run(cmd, cwd=TESTS_DIR, capture_output=True, text=True, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        return {"additional_context": f"[cad-after-edit-test] Timed out (> {timeout_s}s) running {', '.join(tests)}."}
    if proc.returncode == 0:
        return {}
    tail = (proc.stderr or proc.stdout or "").strip().splitlines()[-18:]
    return {
        "additional_context": (
            f"[cad-after-edit-test] REGRESSION after editing `{os.path.basename(file_path)}` "
            f"in {', '.join(tests)}:\n" + "\n".join(tail)
        )
    }


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        print("{}")
        return
    try:
        data = json.loads(raw)
        fpath = str(
            data.get("file_path")
            or data.get("path")
            or (data.get("tool_input") or {}).get("path")
            or ""
        ) if isinstance(data, dict) else ""
        out = run_targeted_tests(fpath)
    except Exception:
        out = {}
    print(json.dumps(out, separators=(",", ":")))


if __name__ == "__main__":
    main()

"""Behavioral tests for V5 CAD hook fixes:
1. ASM-busy timeout guard enforced on BOTH mutating and readOnly: true calls + read_only marker metadata.
2. Baseline-hygiene false failures excluded from tripping per-part compile lockout + clear error/recovery messaging.
3. Crisp, copy-paste actionable block messages for top 4 Cricket V5 friction blocks.
"""

from __future__ import annotations

import json
import os
import stat
import subprocess
import sys
import tempfile
import time
import unittest
import uuid

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TESTS_DIR not in sys.path:
    sys.path.insert(0, _TESTS_DIR)

import _helpers
import retry_state as _rs

HOOKS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/hooks"))


def _run_hook_subprocess(filename: str, payload: dict, env_extra: dict | None = None) -> dict:
    path = os.path.join(HOOKS_DIR, filename)
    env = os.environ.copy()
    if env_extra:
        env.update(env_extra)
    proc = subprocess.run(
        [sys.executable, path],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        check=False,
        env=env,
    )
    assert proc.returncode == 0, f"{filename} exited {proc.returncode}: {proc.stderr}"
    return json.loads(proc.stdout)


def _install_fake_ps(bin_dir: str, cpu_pct: float) -> str:
    """Create a fake `ps` executable reporting Autodesk Fusion at `cpu_pct`% CPU."""
    ps_path = os.path.join(bin_dir, "ps")
    script = (
        "#!/bin/sh\n"
        "printf '%%CPU COMM\\n'\n"
        f"printf '{cpu_pct:.1f} /Applications/Autodesk Fusion.app/Contents/MacOS/Autodesk Fusion\\n'\n"
    )
    with open(ps_path, "w", encoding="utf-8") as fh:
        fh.write(script)
    os.chmod(ps_path, os.stat(ps_path).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return ps_path


class TestAsmBusyGuardReadOnlyAndMutating(unittest.TestCase):
    """Requirement 1: ASM-busy timeout guard applies to both mutating and readOnly calls."""

    def test_timeout_guard_records_read_only_boolean_in_marker(self):
        with tempfile.TemporaryDirectory() as td:
            mpath = os.path.join(td, ".fusion_timeout.json")
            rdir = os.path.join(td, "reports")
            retry_dir = os.path.join(td, "retry")
            env = {
                "CAD_FUSION_TIMEOUT_MARKER": mpath,
                "CAD_REPORTS_DIR": rdir,
                "CAD_RETRY_STATE_DIR": retry_dir,
            }

            # 1. readOnly: true timeout (direct tool call)
            ro_payload = {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-to-ro",
                "tool_input": {
                    "featureType": "script",
                    "object": {"readOnly": True, "script": "print('probe')\n"},
                },
                "error": "MCP error -32001: Request timed out",
            }
            _run_hook_subprocess("cad-timeout-guard.py", ro_payload, env_extra=env)
            with open(mpath, "r", encoding="utf-8") as fh:
                meta_ro = json.load(fh)
            self.assertIs(meta_ro.get("read_only"), True)
            self.assertIn("fusion_mcp_execute", meta_ro.get("tool", ""))

            # 2. readOnly: false timeout wrapped in CallDynamicTool
            rw_payload = {
                "tool_name": "CallDynamicTool",
                "conversation_id": "conv-to-rw",
                "tool_input": {
                    "namespace": "user-autodesk-fusion",
                    "toolName": "fusion_mcp_execute",
                    "arguments": {
                        "featureType": "script",
                        "object": {"readOnly": False, "script": "print('mut')\n"},
                    },
                },
                "error": "MCP error -32001: Request timed out",
            }
            _run_hook_subprocess("cad-timeout-guard.py", rw_payload, env_extra=env)
            with open(mpath, "r", encoding="utf-8") as fh:
                meta_rw = json.load(fh)
            self.assertIs(meta_rw.get("read_only"), False)

    def test_asm_busy_blocks_both_mutating_and_readonly_at_120_pct_and_clears_at_5_pct(self):
        mut_script = "import cad_sdk as sdk\nwith sdk.stage('cid-busy'):\n    x = 1\n"
        ro_script = "import math\nx = math.pi\n"

        with tempfile.TemporaryDirectory() as td:
            mpath = os.path.join(td, ".fusion_timeout.json")
            rdir = os.path.join(td, "reports")
            retry_dir = os.path.join(td, "retry")
            busy_bin = os.path.join(td, "bin_busy")
            idle_bin = os.path.join(td, "bin_idle")
            os.makedirs(busy_bin)
            os.makedirs(idle_bin)
            _install_fake_ps(busy_bin, 120.0)
            _install_fake_ps(idle_bin, 5.0)

            base_env = {
                "CAD_FUSION_TIMEOUT_MARKER": mpath,
                "CAD_REPORTS_DIR": rdir,
                "CAD_RETRY_STATE_DIR": retry_dir,
            }

            # Trigger timeout marker via cad-timeout-guard.py (readOnly: true prior timeout)
            _run_hook_subprocess(
                "cad-timeout-guard.py",
                {
                    "tool_name": "fusion_mcp_execute",
                    "conversation_id": "conv-busy-1",
                    "tool_input": {
                        "featureType": "script",
                        "object": {"readOnly": True, "script": ro_script},
                    },
                    "error": "MCP error -32001: Request timed out",
                },
                env_extra=base_env,
            )
            self.assertTrue(os.path.isfile(mpath))

            busy_env = dict(base_env, PATH=f"{busy_bin}:{os.environ.get('PATH', '')}")

            # At 120% CPU, BOTH mutating AND readOnly: true calls must be blocked
            res_ro_busy = _run_hook_subprocess(
                "fusion-cad-guard.py",
                _helpers.mcp_script_payload(ro_script, read_only=True),
                env_extra=busy_env,
            )
            self.assertEqual(res_ro_busy["permission"], "deny", res_ro_busy)
            self.assertIn("ASM busy guard", res_ro_busy["agent_message"])
            self.assertIn("120.0%", res_ro_busy["agent_message"])
            self.assertIn("readOnly", res_ro_busy["agent_message"])
            self.assertTrue(os.path.isfile(mpath), "Marker must stay active while Fusion is pegged")

            res_mut_busy = _run_hook_subprocess(
                "fusion-cad-guard.py",
                _helpers.mcp_script_payload(mut_script, read_only=False),
                env_extra=busy_env,
            )
            self.assertEqual(res_mut_busy["permission"], "deny", res_mut_busy)
            self.assertIn("ASM busy guard", res_mut_busy["agent_message"])
            self.assertIn("120.0%", res_mut_busy["agent_message"])
            self.assertTrue(os.path.isfile(mpath))

            # Once CPU drops to 5%, readOnly call passes and clears marker
            idle_env = dict(base_env, PATH=f"{idle_bin}:{os.environ.get('PATH', '')}")
            res_ro_idle = _run_hook_subprocess(
                "fusion-cad-guard.py",
                _helpers.mcp_script_payload(ro_script, read_only=True),
                env_extra=idle_env,
            )
            self.assertEqual(res_ro_idle["permission"], "allow", res_ro_idle)
            self.assertFalse(os.path.isfile(mpath), "Marker should be cleared once Fusion CPU drops idle")

            # Recreate marker and verify mutating call also passes and clears marker at 5% CPU
            with open(mpath, "w", encoding="utf-8") as fh:
                json.dump({"ts": time.time(), "tool": "fusion_mcp_execute", "read_only": False, "error": "timeout"}, fh)
            res_mut_idle = _run_hook_subprocess(
                "fusion-cad-guard.py",
                _helpers.mcp_script_payload(mut_script, read_only=False),
                env_extra=idle_env,
            )
            self.assertEqual(res_mut_idle["permission"], "allow", res_mut_idle)
            self.assertFalse(os.path.isfile(mpath))


class TestPerPartCompileBudgetBaselineHygiene(unittest.TestCase):
    """Requirement 2: Baseline-hygiene false failures do not trip per-part lockout; genuine lockouts are explicit."""

    def _compile_bracket_payload(self, conv_id: str, suffix: str = "") -> dict:
        script = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-part'):\n"
            "    spec = {'name': 'Bracket', 'ops': []}\n"
            f"    sdk.compile_part(root, spec){suffix}\n"
        )
        p = _helpers.mcp_script_payload(script)
        p["conversation_id"] = conv_id
        return p

    def _write_events(self, rdir: str, events: list[dict]) -> None:
        os.makedirs(rdir, exist_ok=True)
        with open(os.path.join(rdir, "mcp_events.jsonl"), "w", encoding="utf-8") as fh:
            for ev in events:
                fh.write(json.dumps(ev) + "\n")

    def test_baseline_hygiene_failures_do_not_trip_per_part_lockout(self):
        with tempfile.TemporaryDirectory() as td:
            rdir = os.path.join(td, "reports")
            retry_dir = os.path.join(td, "retry")
            env = {"CAD_REPORTS_DIR": rdir, "CAD_RETRY_STATE_DIR": retry_dir}
            old_rdir = os.environ.get("CAD_RETRY_STATE_DIR")
            os.environ["CAD_RETRY_STATE_DIR"] = retry_dir
            try:
                cid = "conv-hyg-only"
                for _ in range(3):
                    _rs.record_part_compile_attempt(cid, "Bracket", ok=False)
                self._write_events(
                    rdir,
                    [
                        {
                            "ts": 100.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:ungrouped_custom_timeline_item",
                            "error_snippet": "ungrouped_custom_timeline_item: 8 baseline items",
                        },
                        {
                            "ts": 110.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:untrimmed_timeline_names",
                            "error_snippet": "untrimmed_timeline_names: [' Base ']",
                        },
                        {
                            "ts": 120.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:ungrouped_custom_timeline_item",
                            "error_snippet": "ungrouped_custom_timeline_item: 8 baseline items",
                        },
                    ],
                )
                res = _run_hook_subprocess(
                    "fusion-cad-guard.py",
                    self._compile_bracket_payload(cid, suffix="  # check_global=False"),
                    env_extra=env,
                )
                self.assertEqual(res["permission"], "allow", res)

                # Mixed: 2 baseline-hygiene + 1 genuine geometry failure -> still below 3 genuine -> allowed
                cid_mix = "conv-hyg-mixed"
                for _ in range(3):
                    _rs.record_part_compile_attempt(cid_mix, "Bracket", ok=False)
                self._write_events(
                    rdir,
                    [
                        {
                            "ts": 200.0,
                            "conversation_id": cid_mix,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:untrimmed_timeline_names",
                        },
                        {
                            "ts": 210.0,
                            "conversation_id": cid_mix,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:ungrouped_custom_timeline_item",
                        },
                        {
                            "ts": 220.0,
                            "conversation_id": cid_mix,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:RuntimeError_fillet_failed",
                        },
                    ],
                )
                res_mix = _run_hook_subprocess(
                    "fusion-cad-guard.py",
                    self._compile_bracket_payload(cid_mix),
                    env_extra=env,
                )
                self.assertEqual(res_mix["permission"], "allow", res_mix)
            finally:
                if old_rdir is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old_rdir

    def test_genuine_per_part_failures_block_with_signature_and_recovery_actions(self):
        with tempfile.TemporaryDirectory() as td:
            rdir = os.path.join(td, "reports")
            retry_dir = os.path.join(td, "retry")
            env = {"CAD_REPORTS_DIR": rdir, "CAD_RETRY_STATE_DIR": retry_dir}
            old_rdir = os.environ.get("CAD_RETRY_STATE_DIR")
            os.environ["CAD_RETRY_STATE_DIR"] = retry_dir
            try:
                cid = "conv-genuine-lockout"
                # 1 baseline hygiene + 3 genuine geometry failures = 4 total (3 genuine -> BLOCK)
                for _ in range(4):
                    _rs.record_part_compile_attempt(cid, "Bracket", ok=False)
                self._write_events(
                    rdir,
                    [
                        {
                            "ts": 300.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:untrimmed_timeline_names",
                        },
                        {
                            "ts": 310.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:RuntimeError_fillet_failed",
                        },
                        {
                            "ts": 320.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:bbox_error_z_off_by_4mm",
                        },
                        {
                            "ts": 330.0,
                            "conversation_id": cid,
                            "hook": "postToolUse",
                            "status": "fail",
                            "category": "compile_fail",
                            "part_hint": "bracket",
                            "signature": "CompileFail:RuntimeError_shell_failed",
                            "fail_reasons": [
                                "3 untrimmed timeline/group name(s)",
                                "shell op failed: self-intersecting offset",
                            ],
                        },
                    ],
                )
                res = _run_hook_subprocess(
                    "fusion-cad-guard.py",
                    self._compile_bracket_payload(cid),
                    env_extra=env,
                )
                self.assertEqual(res["permission"], "deny", res)
                msg = res["agent_message"]
                self.assertIn("bracket", msg.lower())
                self.assertIn("CompileFail:RuntimeError_shell_failed", msg)
                self.assertIn("1 untouched-baseline hygiene failure(s) excluded", msg)
                self.assertIn("check_global=False", msg)
                self.assertIn("baseline_tl_end", msg)
                self.assertIn("# ALLOW_RETRY", msg)
            finally:
                if old_rdir is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old_rdir


class TestActionableBlockMessagesV5(unittest.TestCase):
    """Requirement 3: Crisp, copy-paste actionable block hints for top 4 Cricket V5 friction blocks."""

    def test_runpy_loader_block_includes_exact_working_2_statement_template(self):
        guard = _helpers.load_guard_module()
        # Mutating misuse
        res = _run_hook_subprocess(
            "fusion-cad-guard.py",
            _helpers.mcp_script_payload("import runpy, cad_sdk as sdk\nwith sdk.stage('c'):\n    runpy.run_path('/tmp/cad_jobs/x.py')\n"),
        )
        self.assertEqual(res["permission"], "deny")
        self.assertIn(guard._CAD_JOB_LOADER_TEMPLATE, res["agent_message"])
        self.assertIn("def run(_c):", res["agent_message"])

        # readOnly misuse also points to the 2-statement loader
        res_ro = _run_hook_subprocess(
            "fusion-cad-guard.py",
            _helpers.mcp_script_payload("import runpy\nrunpy.run_path('/tmp/cad_jobs/x.py')\n", read_only=True),
        )
        self.assertEqual(res_ro["permission"], "deny")
        self.assertIn(guard._CAD_JOB_LOADER_TEMPLATE, res_ro["agent_message"])

        # Copy-pasting the template with a real job file passes
        os.makedirs("/tmp/cad_jobs", exist_ok=True)
        stem = f"_v5_loader_test_{os.getpid()}_{uuid.uuid4().hex[:8]}"
        job_path = f"/tmp/cad_jobs/{stem}.py"
        try:
            with open(job_path, "w", encoding="utf-8") as fh:
                fh.write("import cad_sdk as sdk\ndef run(_c):\n    with sdk.stage('cid-v5'):\n        pass\n")
            loader_src = guard._CAD_JOB_LOADER_TEMPLATE.replace("<name>", stem)
            res_ok = _run_hook_subprocess("fusion-cad-guard.py", _helpers.mcp_script_payload(loader_src))
            self.assertEqual(res_ok["permission"], "allow", res_ok)
        finally:
            try:
                os.unlink(job_path)
            except OSError:
                pass

    def test_spec_from_file_location_block_explains_cache_reload_and_runpy_loader(self):
        guard = _helpers.load_guard_module()
        src = (
            "import importlib.util, cad_sdk as sdk\n"
            "with sdk.stage('cid-1'):\n"
            "    spec = importlib.util.spec_from_file_location('part_a', '/tmp/cad_jobs/parts/part_a.py')\n"
        )
        res = _run_hook_subprocess("fusion-cad-guard.py", _helpers.mcp_script_payload(src))
        self.assertEqual(res["permission"], "deny")
        msg = res["agent_message"]
        self.assertIn("sys.modules", msg)
        self.assertIn("importlib.reload(mod)", msg)
        self.assertIn("runpy.run_path", msg)
        self.assertIn(guard._CAD_JOB_LOADER_TEMPLATE, msg)

        # Verify suggested importlib.reload(mod) for non-SDK job module is actually allowed
        ok_reload = (
            "import importlib, cad_sdk as sdk, part_a\n"
            "with sdk.stage('cid-1'):\n"
            "    importlib.reload(part_a)\n"
        )
        res_ok = _run_hook_subprocess("fusion-cad-guard.py", _helpers.mcp_script_payload(ok_reload))
        self.assertEqual(res_ok["permission"], "allow", res_ok)

    def test_readonly_open_write_block_suggests_cad_readonly_path(self):
        res = _run_hook_subprocess(
            "fusion-cad-guard.py",
            _helpers.mcp_script_payload("open('/tmp/notes.json', 'w').write('{}')\n", read_only=True),
        )
        self.assertEqual(res["permission"], "deny")
        msg = res["agent_message"]
        self.assertIn("/tmp/cad_readonly/<filename>", msg)
        self.assertIn("open('/tmp/cad_readonly/report.json', 'w')", msg)

        # Following the exact suggestion passes
        res_ok = _run_hook_subprocess(
            "fusion-cad-guard.py",
            _helpers.mcp_script_payload("open('/tmp/cad_readonly/report.json', 'w').write('{}')\n", read_only=True),
        )
        self.assertEqual(res_ok["permission"], "allow", res_ok)

    def test_missing_sdk_stage_block_includes_copy_paste_stage_example(self):
        res = _run_hook_subprocess(
            "fusion-cad-guard.py",
            _helpers.mcp_script_payload("x = 1 + 2\n"),
        )
        self.assertEqual(res["permission"], "deny")
        msg = res["agent_message"]
        self.assertIn("import cad_sdk as sdk", msg)
        self.assertIn('with sdk.stage("<creationId>") as (doc, design, root):', msg)
        self.assertIn("readOnly: true", msg)

        # Following the exact copy-paste example passes
        ok_src = 'import cad_sdk as sdk\nwith sdk.stage("cid-real-1") as (doc, design, root):\n    x = 1 + 2\n'
        res_ok = _run_hook_subprocess("fusion-cad-guard.py", _helpers.mcp_script_payload(ok_src))
        self.assertEqual(res_ok["permission"], "allow", res_ok)


if __name__ == "__main__":
    unittest.main()

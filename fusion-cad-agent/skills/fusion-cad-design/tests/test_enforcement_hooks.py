"""End-to-end tests for all CAD enforcement hooks and preToolUse kill-switches."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TESTS_DIR not in sys.path:
    sys.path.insert(0, _TESTS_DIR)

import _helpers

HOOKS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/hooks"))


def _load_hook(filename: str):
    path = os.path.join(HOOKS_DIR, filename)
    spec = importlib.util.spec_from_file_location(filename.replace("-", "_").replace(".py", ""), path)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def _run_hook_script(filename: str, payload: dict, env_extra: dict | None = None) -> dict:
    path = os.path.join(HOOKS_DIR, filename)
    env = os.environ.copy()
    if env_extra:
        env.update(env_extra)
    proc = subprocess.run(
        [sys.executable, path],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        check=True,
        env=env,
    )
    return json.loads(proc.stdout)


class TestPreToolUseNewKillSwitches(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guard = _helpers.load_guard_module()

    def test_verify_false_on_compile_part_denied(self):
        src = (
            "import cad_sdk as sdk, cad_compiler as cc\n"
            "with sdk.stage('cid-1'):\n"
            "    cc.compile_part(root, spec, verify=False)\n"
        )
        viols = self.guard.lint_fusion_script(src)
        self.assertTrue(any("verify=False" in v["msg"] for v in viols), "Failed to block compile_part(verify=False)")

    def test_corner_type_blend_blocked_in_call_and_spec_dict(self):
        src_call = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-1'):\n"
            "    sdk.apply_chamfer(comp, edges, '1 mm', corner_type='blend')\n"
        )
        viols_call = self.guard.lint_fusion_script(src_call)
        self.assertTrue(any("corner_type='blend'" in v["msg"] for v in viols_call))

        src_dict = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-1'):\n"
            "    op = {'op': 'chamfer', 'corner_type': 'blend', 'dist': '1 mm'}\n"
        )
        viols_dict = self.guard.lint_fusion_script(src_dict)
        self.assertTrue(any("corner_type='blend'" in v["msg"] for v in viols_dict))

        src_allowed = "# ALLOW_BLEND_CHAMFER\n" + src_dict
        self.assertEqual(self.guard.lint_fusion_script(src_allowed), [])

    def test_large_job_over_300_code_lines_blocked_unless_overridden(self):
        filler = "\n".join(f"    x_{i} = {i}" for i in range(305))
        src = (
            "import cad_sdk as sdk, cad_compiler as cc\n"
            "with sdk.stage('cid-1'):\n"
            f"{filler}\n"
            "    cc.compile_part(root, spec)\n"
        )
        viols = self.guard.lint_fusion_script(src, _allow_job_loader=False)
        self.assertTrue(any(">300" in v["msg"] for v in viols), viols)

        src_ok = "# ALLOW_LARGE_JOB\n" + src
        self.assertEqual(self.guard.lint_fusion_script(src_ok, _allow_job_loader=False), [])

    def test_save_blocked_when_matching_signoff_bundle_failed(self):
        cid = "5ffa42a2-test-failing-doc"
        with tempfile.TemporaryDirectory() as td:
            bpath = os.path.join(td, "signoff_bundle.json")
            with open(bpath, "w", encoding="utf-8") as fh:
                json.dump({
                    "verdict": "FAIL",
                    "fail_reasons": ["7 cross-component solid interference(s)."],
                    "clean_fingerprint": {"creation_id": cid},
                }, fh)
            src = (
                "# USER_APPROVED_SAVE\n"
                "import cad_sdk as sdk\n"
                f"doc = sdk.assert_active_document('{cid}')\n"
                "doc.save('trying to save failing doc')\n"
            )
            res = _run_hook_script(
                "fusion-cad-guard.py",
                _helpers.mcp_script_payload(src),
                env_extra={"CAD_SIGNOFF_BUNDLE_PATH": bpath},
            )
            self.assertEqual(res["permission"], "deny")
            self.assertIn("verdict=FAIL", res["agent_message"])

            # Escape hatch works if user explicitly overrides
            src_override = "# ALLOW_SAVE_WITH_FAILING_SIGNOFF\n" + src
            res_ok = _run_hook_script(
                "fusion-cad-guard.py",
                _helpers.mcp_script_payload(src_override),
                env_extra={"CAD_SIGNOFF_BUNDLE_PATH": bpath},
            )
            self.assertEqual(res_ok["permission"], "allow")

    def test_asm_busy_guard_blocks_after_timeout_and_clears_when_idle(self):
        with tempfile.TemporaryDirectory() as td:
            mpath = os.path.join(td, ".fusion_timeout.json")
            tmod = _load_hook("cad-timeout-guard.py")
            wrote = tmod.handle_failure(
                {"tool_name": "fusion_mcp_execute", "error": "MCP error -32001: Request timed out"},
                marker_path=mpath,
                now=1000.0,
            )
            self.assertTrue(wrote)
            self.assertTrue(os.path.isfile(mpath))

            # While Fusion CPU is 98%, guard must block
            viol = self.guard._check_fusion_busy_after_timeout(
                marker_path=mpath, cpu_fn=lambda: 98.4, now=1045.0
            )
            self.assertIsNotNone(viol)
            self.assertIn("ASM busy guard", viol["msg"])

            # Once Fusion CPU drops to 2.1%, guard clears marker and allows
            viol_idle = self.guard._check_fusion_busy_after_timeout(
                marker_path=mpath, cpu_fn=lambda: 2.1, now=1090.0
            )
            self.assertIsNone(viol_idle)
            self.assertFalse(os.path.isfile(mpath))


class TestAuxiliaryEnforcementHooks(unittest.TestCase):
    def test_telemetry_logs_parent_and_subagent_calls(self):
        with tempfile.TemporaryDirectory() as td:
            tpath = os.path.join(td, "run_telemetry.jsonl")
            out = _run_hook_script(
                "cad-telemetry.py",
                {
                    "tool_name": "CallDynamicTool",
                    "conversation_id": "conv-1",
                    "is_subagent": True,
                    "tool_input": {
                        "toolName": "Task",
                        "arguments": {"description": "Refine Bottom Shell delta", "prompt": "/tmp/cad_jobs/parts/bottom_1.py"},
                    },
                },
                env_extra={"CAD_TELEMETRY_PATH": tpath},
            )
            self.assertEqual(out, {})
            with open(tpath, "r", encoding="utf-8") as fh:
                rec = json.loads(fh.readline())
            self.assertEqual(rec["tool"], "Task")
            self.assertTrue(rec["is_subagent"])
            self.assertEqual(rec["part_hint"], "bottom_1")

    def test_retry_state_writer_warns_on_second_failure_clears_on_ok_and_skips_guard_blocks(self):
        import retry_state as rs

        with tempfile.TemporaryDirectory() as td:
            rdir = os.path.join(td, "reports")
            retry_dir = os.path.join(td, "retry")
            tel_path = os.path.join(td, "tel.jsonl")
            marker_path = os.path.join(td, "timeout.json")
            env = {
                "CAD_REPORTS_DIR": rdir,
                "CAD_TELEMETRY_PATH": tel_path,
                "CAD_FUSION_TIMEOUT_MARKER": marker_path,
                "CAD_RETRY_STATE_DIR": retry_dir,
                "CAD_FAILURE_REPORT": "1",
            }
            conv = "conv-retry-warn-1"
            script = "def run(_c):\n    return 1 / 0\n"
            tb = 'Traceback (most recent call last):\n  File "<string>", line 2, in run\nZeroDivisionError: division by zero\n'
            fail_payload = {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {"featureType": "script", "object": {"script": script}},
                "tool_output": json.dumps({"content": [{"type": "text", "text": json.dumps({"error": tb, "success": False})}], "isError": False}),
            }

            # 1st failure: count=1, no retry warning yet
            out1 = _run_hook_script("cad-telemetry.py", fail_payload, env_extra=env)
            self.assertNotIn("Retry warning", out1.get("additional_context", ""))
            old = os.environ.get("CAD_RETRY_STATE_DIR")
            os.environ["CAD_RETRY_STATE_DIR"] = retry_dir
            try:
                st1 = rs.read_state(conv)
                self.assertIsNotNone(st1)
                self.assertEqual(st1["count"], 1)
                self.assertEqual(st1["script_hash"], rs.script_fingerprint(script))
            finally:
                if old is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old

            # 2nd identical failure: count=2 -> additional_context warning
            out2 = _run_hook_script("cad-telemetry.py", fail_payload, env_extra=env)
            ctx2 = out2.get("additional_context", "")
            self.assertIn("2 times", ctx2)
            self.assertIn("BLOCKED", ctx2)
            self.assertIn("readOnly", ctx2)
            self.assertIn("ZeroDivisionError", ctx2)

            # OK on a DIFFERENT script keeps existing retry state; OK on SAME script clears it
            ok_diff = {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {"featureType": "script", "object": {"script": "sdk.emit({'ok': 1})\n"}},
                "tool_output": {"success": True, "message": '{"ok":1}'},
            }
            _run_hook_script("cad-telemetry.py", ok_diff, env_extra=env)
            os.environ["CAD_RETRY_STATE_DIR"] = retry_dir
            try:
                self.assertIsNotNone(rs.read_state(conv))
            finally:
                if old is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old

            ok_same = {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {"featureType": "script", "object": {"script": script}},
                "tool_output": {"success": True, "message": '{"ok":1}'},
            }
            out_ok = _run_hook_script("cad-telemetry.py", ok_same, env_extra=env)
            self.assertEqual(out_ok, {})
            os.environ["CAD_RETRY_STATE_DIR"] = retry_dir
            try:
                self.assertIsNone(rs.read_state(conv))
            finally:
                if old is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old

            # Timeout guard: 1st timeout silent, 2nd identical timeout warns; guard echo NEVER recorded
            conv_to = "conv-timeout-retry"
            to_payload = {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv_to,
                "tool_input": {"featureType": "script", "object": {"script": "slow_op()\n"}},
                "error": "MCP error -32001: Request timed out",
            }
            out_to1 = _run_hook_script("cad-timeout-guard.py", to_payload, env_extra=env)
            self.assertEqual(out_to1, {})
            out_to2 = _run_hook_script("cad-timeout-guard.py", to_payload, env_extra=env)
            self.assertIn("MCP:-32001:timeout", out_to2.get("additional_context", ""))
            self.assertIn("BLOCKED", out_to2.get("additional_context", ""))

            conv_blk = "conv-guard-echo-only"
            guard_echo = {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv_blk,
                "tool_input": {"featureType": "script", "object": {"script": "bad()\n"}},
                "error": "CAD guard blocked 1 Fusion API violation(s): L1: Ban raw API.",
            }
            self.assertEqual(_run_hook_script("cad-timeout-guard.py", guard_echo, env_extra=env), {})
            self.assertEqual(_run_hook_script("cad-timeout-guard.py", guard_echo, env_extra=env), {})
            os.environ["CAD_RETRY_STATE_DIR"] = retry_dir
            try:
                self.assertIsNone(rs.read_state(conv_blk))
            finally:
                if old is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old

            # Breaker errors (unwritable retry_state dir pointing at a regular file) must NEVER break the hook
            bad_retry_file = os.path.join(td, "not_a_dir")
            with open(bad_retry_file, "w", encoding="utf-8") as fh:
                fh.write("x")
            env_bad = dict(env, CAD_RETRY_STATE_DIR=bad_retry_file)
            out_safe = _run_hook_script("cad-telemetry.py", fail_payload, env_extra=env_bad)
            self.assertIsInstance(out_safe, dict)
            out_safe_to = _run_hook_script("cad-timeout-guard.py", to_payload, env_extra=env_bad)
            self.assertIsInstance(out_safe_to, dict)

    def test_round_budget_allows_3_and_denies_4th_same_part(self):
        with tempfile.TemporaryDirectory() as td:
            spath = os.path.join(td, "round_counts.json")
            payload = {
                "conversation_id": "conv-rb",
                "description": "Bottom Shell delta round",
                "prompt": "Fix residual_faces in /tmp/cad_jobs/parts/bottom_1.py",
            }
            for attempt in range(1, 4):
                res = _run_hook_script("cad-round-budget.py", payload, env_extra={"CAD_ROUND_BUDGET_PATH": spath})
                self.assertEqual(res["permission"], "allow", f"Round {attempt} should be allowed")
            res4 = _run_hook_script("cad-round-budget.py", payload, env_extra={"CAD_ROUND_BUDGET_PATH": spath})
            self.assertEqual(res4["permission"], "deny")
            self.assertIn("budget exceeded", res4["user_message"])

            # Explicit override allowed
            payload_ov = dict(payload, prompt=payload["prompt"] + "\n# OVERRIDE_ROUND_BUDGET")
            res_ov = _run_hook_script("cad-round-budget.py", payload_ov, env_extra={"CAD_ROUND_BUDGET_PATH": spath})
            self.assertEqual(res_ov["permission"], "allow")

    def test_after_edit_resolves_targeted_tests_only_for_cad_files(self):
        mod = _load_hook("cad-after-edit-test.py")
        self.assertIn("test_audit_design.py", mod.resolve_tests_for_path(
            os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts/audit_design.py")
        ))
        self.assertIn("test_guard_hook.py", mod.resolve_tests_for_path(
            os.path.expanduser("~/.cursor/hooks/fusion-cad-guard.py")
        ))
        self.assertIn("test_retry_state.py", mod.resolve_tests_for_path(
            os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts/retry_state.py")
        ))
        sdk_tests = mod.resolve_tests_for_path(
            os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts/cad_sdk.py")
        )
        self.assertIn("test_cad_orchestration.py", sdk_tests)
        self.assertIn("test_contracts.py", sdk_tests)
        self.assertEqual(mod.resolve_tests_for_path("/tmp/unrelated_notes.md"), [])

    def test_verdict_gate_blocks_false_pass_and_missing_review(self):
        mod = _load_hook("cad-verdict-gate.py")
        with tempfile.TemporaryDirectory() as td:
            bpath = os.path.join(td, "signoff_bundle.json")
            rpath = os.path.join(td, "review_signoff.json")
            tpath = os.path.join(td, "telemetry.jsonl")
            now = time.time()
            with open(tpath, "w", encoding="utf-8") as fh:
                fh.write(json.dumps({"conversation_id": "conv-v", "tool": "fusion_mcp_execute"}) + "\n")

            # Case 1: FAIL bundle + misleading PASS response -> blocked via followup_message
            with open(bpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "FAIL", "fail_reasons": ["7 interferences"]}, fh)
            out1 = mod.evaluate_stop(
                {"conversation_id": "conv-v", "response": "Remaster is complete and verified across all 7 parity layers!"},
                bundle_path=bpath, review_path=rpath, telemetry_path=tpath, now=now,
            )
            self.assertIn("followup_message", out1)
            self.assertIn("FAIL", out1["followup_message"])

            # Case 2: FAIL bundle + honest FAIL disclosure -> allowed
            out2 = mod.evaluate_stop(
                {"conversation_id": "conv-v", "response": "Sign-off complete with overall verdict: FAIL (7 interferences)."},
                bundle_path=bpath, review_path=rpath, telemetry_path=tpath, now=now,
            )
            self.assertEqual(out2, {})

            # Case 3: PASS bundle without review_signoff.json -> requires independent review
            with open(bpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "fail_reasons": []}, fh)
            out3 = mod.evaluate_stop(
                {"conversation_id": "conv-v", "response": "Remaster complete and verified."},
                bundle_path=bpath, review_path=rpath, telemetry_path=tpath, now=now,
            )
            self.assertIn("followup_message", out3)
            self.assertIn("fusion-cad-review", out3["followup_message"])

            # Case 4: PASS bundle WITH fresh review_signoff.json -> clean exit
            with open(rpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "APPROVED"}, fh)
            out4 = mod.evaluate_stop(
                {"conversation_id": "conv-v", "response": "Remaster complete and verified."},
                bundle_path=bpath, review_path=rpath, telemetry_path=tpath, now=now + 1.0,
            )
            self.assertEqual(out4, {})

            # Case 5: Unrelated conversation (no Fusion telemetry) -> no-op
            out5 = mod.evaluate_stop(
                {"conversation_id": "other-chat", "response": "Verified and complete."},
                bundle_path=bpath, review_path=rpath, telemetry_path=tpath, now=now,
            )
            self.assertEqual(out5, {})


class TestW02VerdictGateAndTelemetry(unittest.TestCase):
    def test_verdict_gate_enforces_review_pass_fingerprint_and_readonly_skip(self):
        vg = _load_hook("cad-verdict-gate.py")
        tel = _load_hook("cad-telemetry.py")

        with tempfile.TemporaryDirectory() as td:
            bpath = os.path.join(td, "signoff_bundle.json")
            rpath = os.path.join(td, "review_signoff.json")
            tpath = os.path.join(td, "telemetry.jsonl")

            # Telemetry records read_only accurately
            rec_ro = tel.build_record({
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-ro",
                "tool_input": {"object": {"readOnly": True, "script": "print(1)"}},
            })
            self.assertTrue(rec_ro["read_only"])
            rec_rw = tel.build_record({
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-rw",
                "tool_input": {"object": {"readOnly": False, "script": "print(1)"}},
            })
            self.assertFalse(rec_rw["read_only"])

            with open(tpath, "w", encoding="utf-8") as fh:
                fh.write(json.dumps(rec_ro) + "\n")
                fh.write(json.dumps(rec_rw) + "\n")

            with open(bpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "clean_fingerprint": "fp-new", "audit": {"counts": {"custom_components": 3}}}, fh)

            # Read-only conversation is not treated as mutating Fusion builder session
            self.assertFalse(vg._conversation_touched_fusion("conv-ro", tpath))
            self.assertTrue(vg._conversation_touched_fusion("conv-rw", tpath))

            # Review FAIL must block PASS claim (including "PASS (CLEAN)")
            with open(rpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "FAIL", "clean_fingerprint": "fp-new", "summary": "missing chamfer"}, fh)
            out_fail = vg.evaluate_stop(
                {"conversation_id": "conv-rw", "response": "Result: PASS (CLEAN)"},
                bundle_path=bpath,
                review_path=rpath,
                telemetry_path=tpath,
            )
            self.assertIn("BLOCKED MISLEADING SUMMARY", out_fail.get("followup_message", ""))

            # Stale clean_fingerprint on review PASS must block
            with open(rpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "clean_fingerprint": "fp-old"}, fh)
            out_fp = vg.evaluate_stop(
                {"conversation_id": "conv-rw", "response": "Verified and signed off."},
                bundle_path=bpath,
                review_path=rpath,
                telemetry_path=tpath,
            )
            self.assertIn("clean_fingerprint", out_fp.get("followup_message", ""))

            # Matching PASS + clean_fingerprint passes cleanly
            with open(rpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "clean_fingerprint": "fp-new"}, fh)
            out_ok = vg.evaluate_stop(
                {"conversation_id": "conv-rw", "response": "Verified and signed off."},
                bundle_path=bpath,
                review_path=rpath,
                telemetry_path=tpath,
            )
            self.assertEqual(out_ok, {})

            # Single custom part greenfield with 0 COTS/0 joints is exempt from review_signoff.json
            os.unlink(rpath)
            with open(bpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "audit": {"counts": {"custom_components": 1, "cots_occurrences": 0}}}, fh)
            out_exempt = vg.evaluate_stop(
                {"conversation_id": "conv-rw", "response": "Verified and signed off."},
                bundle_path=bpath,
                review_path=rpath,
                telemetry_path=tpath,
            )
            self.assertEqual(out_exempt, {})

    def test_p0_2_and_p0_3_verdict_gate_fail_closed_cross_mode_single_part_and_camelcase(self):
        from unittest import mock

        vg = _load_hook("cad-verdict-gate.py")
        tel = _load_hook("cad-telemetry.py")
        rb = _load_hook("cad-round-budget.py")

        with tempfile.TemporaryDirectory() as td:
            m2_bundle = os.path.join(td, "signoff_bundle.json")
            m2_review = os.path.join(td, "review_signoff.json")
            m1_report = os.path.join(td, "cleanup_report.json")
            m1_review = os.path.join(td, "cleanup_review.json")
            tpath = os.path.join(td, "telemetry.jsonl")
            now = time.time()

            # 1. CamelCase conversationId logged by telemetry and recognized by verdict gate
            rec = tel.record_telemetry(
                {
                    "tool_name": "fusion_mcp_execute",
                    "conversationId": "conv-camel-99",
                    "tool_input": {"object": {"readOnly": False, "script": "print(1)"}},
                },
                path=tpath,
                now=now,
            )
            self.assertEqual(rec["conversation_id"], "conv-camel-99")

            # Also verify relative filename (empty dirname) in cad-telemetry.py does not crash
            old_cwd = os.getcwd()
            try:
                os.chdir(td)
                tel.record_telemetry(
                    {
                        "tool_name": "fusion_mcp_execute",
                        "conversationId": "conv-rel",
                        "tool_input": {"object": {"readOnly": False, "script": "print(1)"}},
                    },
                    path="bare_tel.jsonl",
                    now=now,
                )
                self.assertTrue(os.path.isfile(os.path.join(td, "bare_tel.jsonl")))
            finally:
                os.chdir(old_cwd)

            # 2. Missing clean_fingerprint in review_signoff.json -> fail-closed BLOCKED
            with open(m2_bundle, "w", encoding="utf-8") as fh:
                json.dump({
                    "verdict": "PASS",
                    "clean_fingerprint": "cid-1|2|abcdef",
                    "audit": {"top_level_occurrences": [{"name": "A:1"}, {"name": "B:1"}], "component_count": 3},
                }, fh)
            with open(m2_review, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS"}, fh)
            out_no_fp = vg.evaluate_stop(
                {"conversationId": "conv-camel-99", "response": "Verified and complete."},
                bundle_path=m2_bundle,
                review_path=m2_review,
                telemetry_path=tpath,
                now=now + 1.0,
            )
            self.assertIn("clean_fingerprint", out_no_fp.get("followup_message", ""))

            # 3. Cross-mode bypass blocked: Mode 2 bundle CANNOT accept Mode 1 cleanup review
            os.unlink(m2_review)
            with open(m1_review, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "clean_fingerprint": "cid-1|2|abcdef"}, fh)
            with mock.patch.object(vg, "DEFAULT_BUNDLE_PATH", m2_bundle), \
                 mock.patch.object(vg, "DEFAULT_ALT_BUNDLE_PATH", os.path.join(td, "no_alt.json")), \
                 mock.patch.object(vg, "DEFAULT_CLEANUP_REPORT_PATH", m1_report), \
                 mock.patch.object(vg, "DEFAULT_REVIEW_PATH", m2_review), \
                 mock.patch.object(vg, "DEFAULT_CLEANUP_REVIEW_PATH", m1_review):
                out_cross = vg.evaluate_stop(
                    {"conversationId": "conv-camel-99", "response": "Verified and complete."},
                    telemetry_path=tpath,
                    now=now + 2.0,
                )
                self.assertIn("followup_message", out_cross)
                self.assertIn(m2_review, out_cross["followup_message"])

                # Conversely, Mode 1 cleanup_report.json (newer) requires m1_review and ignores m2_review
                os.unlink(m1_review)
                with open(m2_review, "w", encoding="utf-8") as fh:
                    json.dump({"verdict": "PASS"}, fh)
                with open(m1_report, "w", encoding="utf-8") as fh:
                    json.dump({"mode": "in_place_native_cleanup", "verdict": "PASS", "fail_reasons": []}, fh)
                os.utime(m1_report, (now + 5.0, now + 5.0))
                out_m1_cross = vg.evaluate_stop(
                    {"conversationId": "conv-camel-99", "response": "Verified and complete."},
                    telemetry_path=tpath,
                    now=now + 6.0,
                )
                self.assertIn("followup_message", out_m1_cross)
                self.assertIn(m1_review, out_m1_cross["followup_message"])

            # 4. Real full_signoff_bundle() single-part exemption vs non-exempt cases
            real_single = {
                "verdict": "PASS",
                "clean_fingerprint": "cid-s|1|1111",
                "kinematic_sweep": {"status": "SKIPPED", "reason": "no_moving_joints", "poses": []},
                "audit": {
                    "component_count": 2,
                    "top_level_occurrences": [{"name": "Bracket:1", "linked": False, "child_occs": 0}],
                    "verified_hardware_fits_count": 0,
                    "kinematic_joints": [],
                },
            }
            self.assertTrue(vg._is_single_custom_part_exempt(real_single))
            self.assertTrue(vg._is_single_custom_part_exempt({"verdict": "PASS", "is_single_custom_part": True}))
            self.assertFalse(vg._is_single_custom_part_exempt({"verdict": "PASS", "is_single_custom_part": False}))
            self.assertFalse(vg._is_single_custom_part_exempt(dict(real_single, kinematic_sweep={"status": "PASS", "poses_deg": [0, 45]})))
            self.assertFalse(vg._is_single_custom_part_exempt(dict(real_single, parity={"verdict": "PASS"})))
            self.assertFalse(vg._is_single_custom_part_exempt({
                "verdict": "PASS",
                "audit": {
                    "component_count": 2,
                    "top_level_occurrences": [{"name": "Motor:1", "linked": True, "child_occs": 0}],
                    "verified_hardware_fits_count": 0,
                },
            }))
            self.assertFalse(vg._is_single_custom_part_exempt({
                "verdict": "PASS",
                "audit": {
                    "component_count": 3,
                    "top_level_occurrences": [
                        {"name": "Bracket:1", "linked": False, "child_occs": 0},
                        {"name": "Lid:1", "linked": False, "child_occs": 0},
                    ],
                    "verified_hardware_fits_count": 0,
                },
            }))

            # 5. cad-round-budget ignores fusion-cad-review prompts even if they reference /tmp/cad_jobs/parts/*.py
            self.assertIsNone(
                rb.extract_delta_part_key(
                    "Run independent read-only fusion-cad-review audit and inspect /tmp/cad_jobs/parts/bracket.py; write review_signoff.json",
                    "Independent CAD review",
                )
            )


if __name__ == "__main__":
    unittest.main()

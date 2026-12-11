"""Unit & end-to-end hook tests for Fusion MCP failure tracking and convergence reporting."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import unittest

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
_SCRIPTS_DIR = os.path.realpath(os.path.join(_TESTS_DIR, "..", "scripts"))
_HOOKS_DIR = os.path.realpath(os.path.expanduser("~/.cursor/hooks"))
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

import mcp_failure_report as mfr


def _run_hook(filename: str, payload: dict, env_extra: dict) -> dict:
    path = os.path.join(_HOOKS_DIR, filename)
    env = os.environ.copy()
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


def _envelope(inner: dict, prefix: bool = False) -> str:
    """Real Fusion MCP postToolUse `tool_output` shape: JSON string wrapping `content[].text` JSON."""
    s = json.dumps({"content": [{"type": "text", "text": json.dumps(inner, indent=4)}], "isError": False})
    return f"Error: {s}" if prefix else s


class TestMcpFailureReport(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.rdir = self._tmp.name
        self._orig_disable = os.environ.get("CAD_FAILURE_REPORT")
        os.environ["CAD_FAILURE_REPORT"] = "1"

    def tearDown(self):
        if self._orig_disable is None:
            os.environ.pop("CAD_FAILURE_REPORT", None)
        else:
            os.environ["CAD_FAILURE_REPORT"] = self._orig_disable
        self._tmp.cleanup()

    def test_classify_all_core_categories(self):
        # 1. Clean OK
        r_ok = mfr.classify_post_tool_use({"tool_output": {"success": True, "message": '{"ok":true}'}}, "x = 1\n")
        self.assertEqual(r_ok["status"], "ok")

        # 2. SDK signature error
        script_sig = "import cad_sdk as sdk\nsdk.add_simple_holes(lc, top_f, [[1,2,3]], '3 mm', depth_expr='6 mm')\n"
        tb_sig = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 2, in run\n'
            "TypeError: add_simple_holes() got multiple values for argument 'depth_expr'\n"
        )
        r_sig = mfr.classify_post_tool_use({"tool_output": {"success": False, "error": tb_sig}}, script_sig)
        self.assertEqual(r_sig["status"], "fail")
        self.assertEqual(r_sig["category"], "sdk_signature_error")
        self.assertEqual(r_sig["exception_type"], "TypeError")
        self.assertIn("add_simple_holes", r_sig["offending_line"])

        # 3. SDK internal bug (purge_part InternalValidationError inside cad_sdk.py)
        tb_bug = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 4, in run\n'
            '  File "/Users/x/.cursor/skills/fusion-cad-design/scripts/cad_sdk.py", line 4643, in purge_part\n'
            'RuntimeError: 2 : InternalValidationError : Xl::Utils::referenceKey(getComponent(), referenceKey)\n'
        )
        r_bug = mfr.classify_post_tool_use({"tool_output": {"success": False, "error": tb_bug}}, "cc.compile_part(root, spec)\n")
        self.assertEqual(r_bug["category"], "sdk_internal_bug")
        self.assertEqual(r_bug["fusion_error_code"], 2)
        self.assertEqual(r_bug["api_symbol"], "cad_sdk.purge_part")

        # 4. CADRuleError
        tb_rule = (
            'Traceback (most recent call last):\n'
            '  File "/Users/x/.cursor/skills/fusion-cad-design/scripts/cad_sdk.py", line 1881, in assert_healthy\n'
            "cad_sdk.CADRuleError: Feature 'FIX_CB' compute unhealthy (state=1): No target body!\n"
        )
        r_rule = mfr.classify_post_tool_use({"tool_output": {"success": False, "error": tb_rule}}, "sdk.extrude_distance(c, p, '4 mm')\n")
        self.assertEqual(r_rule["category"], "cad_rule_error")
        self.assertEqual(r_rule["exception_type"], "CADRuleError")

        # 5. Fusion API RuntimeError (e.g. Didn't roll editing feature back)
        tb_api = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 2, in run\n'
            '  File "/.../adsk/fusion.py", line 124767, in _set_startExtent\n'
            "RuntimeError: 3 : Didn't roll editing feature back.\n"
        )
        r_api = mfr.classify_post_tool_use({"tool_output": {"success": False, "error": tb_api}}, "x = 1\nf.startExtent = off\n")
        self.assertEqual(r_api["category"], "fusion_api_error")
        self.assertEqual(r_api["fusion_error_code"], 3)
        self.assertIn("RuntimeError:3:", r_api["signature"])

        # 6. compile_part FAIL / hygiene_errors even when MCP outer success=True
        r_comp = mfr.classify_post_tool_use(
            {"tool_output": {"success": True, "message": json.dumps({
                "verdict": "FAIL",
                "hygiene": [{"code": "HYGIENE_PLANE_BUDGET_EXCEEDED", "message": "4 planes > 3"}],
            })}},
            "cc.compile_part(root, spec)\n",
        )
        self.assertEqual(r_comp["status"], "fail")
        self.assertEqual(r_comp["category"], "compile_fail")
        self.assertIn("HYGIENE_PLANE_BUDGET_EXCEEDED", r_comp["signature"])

    def test_real_mcp_envelope_strings_are_unwrapped(self):
        ok = mfr.classify_post_tool_use({"tool_output": _envelope({"message": "", "success": True})}, "print('x')\n")
        self.assertEqual(ok, {"status": "ok", "empty_output": True})
        ok2 = mfr.classify_post_tool_use({"tool_output": _envelope({"message": '{"ok":true}\n', "success": True})}, "x\n")
        self.assertEqual(ok2, {"status": "ok"})

        script = "import adsk.core\n\ndef run(_c):\n    occ = root.occurrences.item(0)\n    print(occ.referencedDocument)\n"
        tb = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 34, in <module>\n'
            '  File "<string>", line 32, in run\n'
            "AttributeError: 'Occurrence' object has no attribute 'referencedDocument'\n"
        )
        fail = mfr.classify_post_tool_use({"tool_output": _envelope({"error": tb, "success": False}, prefix=True)}, script)
        self.assertEqual(fail["status"], "fail")
        self.assertEqual(fail["exception_type"], "AttributeError")
        self.assertEqual(fail["offending_line"], "print(occ.referencedDocument)")
        self.assertEqual(fail["signature"], "AttributeError:Occurrence.referencedDocument")
        self.assertTrue(fail["traceback_tail"].endswith("no attribute 'referencedDocument'"))

        tb_rt = 'Traceback (most recent call last):\n  File "<string>", line 2, in run\nRuntimeError: 3 : object is not a native object\n'
        rt = mfr.classify_post_tool_use({"tool_output": _envelope({"error": tb_rt, "success": False}, prefix=True)}, "x\ny\n")
        self.assertEqual(rt["category"], "fusion_api_error")
        self.assertEqual(rt["fusion_error_code"], 3)
        self.assertEqual(rt["error_snippet"], "RuntimeError: object is not a native object")

        verdict_msg = "stage ok\n" + json.dumps({"verdict": "FAIL", "failed_op": {"name": "boss", "error": "RuntimeError: 3 : bad"}}) + "\n"
        comp = mfr.classify_post_tool_use({"tool_output": _envelope({"message": verdict_msg, "success": True})}, "cc\n")
        self.assertEqual(comp["category"], "compile_fail")
        self.assertEqual(comp["fusion_error_code"], 3)

        silent_fail = mfr.classify_post_tool_use({"tool_output": _envelope({"message": "", "success": False})}, "x\n")
        self.assertEqual(silent_fail["status"], "fail")

    def test_review_regressions_verdict_plain_errors_and_line_offset(self):
        def cls(inner, prefix=False, script="x\n"):
            return mfr.classify_post_tool_use({"tool_output": _envelope(inner, prefix=prefix)}, script)

        pretty = json.dumps({"verdict": "FAIL", "hygiene": [{"code": "HYG_X", "message": "m"}]}, indent=2)
        self.assertEqual(cls({"message": pretty, "success": True})["category"], "compile_fail")
        pass_then_fail = '{"verdict":"PASS"}\n{"verdict":"FAIL","failed_op":{"name":"b","error":"RuntimeError: 3 : bad"}}\n'
        self.assertEqual(cls({"message": pass_then_fail, "success": True})["status"], "fail")
        hyg_only = '{"ok":true}\n{"hygiene_errors":[{"code":"HYG_Y"}]}\n'
        self.assertEqual(cls({"message": hyg_only, "success": True})["signature"], "CompileFail:HYG_Y")

        self.assertEqual(mfr.classify_post_tool_use({"tool_output": "Error: MCP error -32603: boom"}, "x\n")["status"], "fail")
        self.assertEqual(cls({"error": "An active command dialog is open"})["status"], "fail")
        self.assertEqual(cls({"max_chord_mm": 0.1, "error": 0.002})["status"], "ok")
        win = mfr.classify_post_tool_use({"tool_output": 'Error: "ValueError: path C:\\\\new\\\\t failed"'}, "x\n")
        self.assertEqual(win["error_snippet"], "ValueError: path C:\\new\\t failed")
        dbl = json.dumps('Traceback (most recent call last):\n  File "<string>", line 2, in run\nValueError: v\n')
        self.assertEqual(mfr.classify_post_tool_use({"tool_output": dbl}, "x\n")["exception_type"], "ValueError")

        script = "def run(_c):\n" + "".join(f"    a{i} = {i}\n" for i in range(9)) + "    b = 1 / 0\n    return a0"
        n = len(script.splitlines())
        tb = (f'Traceback (most recent call last):\n  File "<string>", line {n + 27 + 1}, in <module>\n'
              f'  File "<string>", line {27 + 11}, in run\nZeroDivisionError: division by zero\n')
        self.assertEqual(mfr._extract_offending_line(tb, script), "b = 1 / 0")
        helper = "def h():\n    return 1 / 0\n" + "x = 1\n" * 36 + "h()\n" + "y = 2\n"
        tb_h = ('Traceback (most recent call last):\n  File "<string>", line 66, in <module>\n'
                '  File "<string>", line 29, in h\nZeroDivisionError: division by zero\n')
        self.assertEqual(mfr._extract_offending_line(tb_h, helper), "return 1 / 0")

        self.assertIsNone(mfr._narration_failure_window("All checks passed with zero errors."))
        self.assertIsNone(mfr._narration_failure_window("I fixed the error and it works."))
        self.assertIn("empty message", mfr._narration_failure_window("x" * 600 + " returned an empty message"))

    def test_backfill_leaves_post_fix_compile_fail_untouched(self):
        ev = {"schema_v": 2, "ts": 5.0, "hook": "postToolUse", "status": "fail", "category": "compile_fail",
              "tool": "fusion_mcp_execute", "conversation_id": "c2", "signature": "CompileFail:RuntimeError_N_bad",
              "api_symbol": "compile_part.boss", "error_snippet": "boss: RuntimeError: 3 : bad"}
        with open(os.path.join(self.rdir, "mcp_events.jsonl"), "w", encoding="utf-8") as fh:
            fh.write(json.dumps(ev) + "\n")
        mfr.build_backfill(reports_dir=self.rdir, use_transcripts=False)
        mfr.build_backfill(reports_dir=self.rdir, use_transcripts=False)
        out = mfr.load_events(os.path.join(self.rdir, "mcp_events.jsonl"))
        self.assertEqual(out[0]["signature"], "CompileFail:RuntimeError_N_bad")
        self.assertNotIn("backfill_confidence", out[0])

    def test_guard_echo_skipped_and_historical_echo_dropped(self):
        payload = {
            "tool_name": "fusion_mcp_execute",
            "conversation_id": "conv-echo",
            "tool_input": {"featureType": "script", "object": {"script": "x\n"}},
            "error": "CAD guard blocked 1 Fusion API violation(s): L3: Ban raw `constructionPlanes`.",
        }
        self.assertIsNone(mfr.record_tool_failure(payload, reports_dir=self.rdir))
        ev_path = os.path.join(self.rdir, "mcp_events.jsonl")
        self.assertFalse(os.path.exists(ev_path))
        with open(ev_path, "w", encoding="utf-8") as fh:
            fh.write(json.dumps({"ts": 1.0, "hook": "preToolUse", "conversation_id": "c", "status": "blocked"}) + "\n")
            fh.write(json.dumps({"ts": 1.5, "hook": "postToolUseFailure", "conversation_id": "c", "status": "fail",
                                 "error_snippet": payload["error"]}) + "\n")
        self.assertEqual([e["status"] for e in mfr.load_events(ev_path)], ["blocked"])
        self.assertEqual(len(mfr.load_events(ev_path, overlay=False)), 2)

    def test_subagent_parent_and_runpy_target_script_saved(self):
        troot = os.path.join(self.rdir, "transcripts")
        os.makedirs(os.path.join(troot, "parent-1", "subagents"))
        open(os.path.join(troot, "parent-1", "subagents", "child-1.jsonl"), "w").close()
        target = os.path.join(self.rdir, "part_job.py")
        with open(target, "w", encoding="utf-8") as fh:
            fh.write("import cad_sdk as sdk\n\nsdk.extrude_distance(c, p, '-4 mm')\n")
        loader = f"import runpy\n\ndef run(_c):\n    runpy.run_path('{target}')\n"
        tb = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 4, in run\n'
            f'  File "{target}", line 3, in <module>\n'
            "KeyError: 'profile'\n"
        )
        old = os.environ.get("CAD_TRANSCRIPTS_ROOTS")
        os.environ["CAD_TRANSCRIPTS_ROOTS"] = troot
        mfr._PARENT_CACHE.clear()
        try:
            rec = mfr.record_post_tool_use(
                {
                    "tool_name": "MCP:fusion_mcp_execute",
                    "conversation_id": "child-1",
                    "tool_input": {"featureType": "script", "object": {"script": loader}},
                    "tool_output": _envelope({"error": tb, "success": False}, prefix=True),
                },
                reports_dir=self.rdir,
                allowed_roots=[self.rdir],
            )
            self.assertIsNone(mfr.resolve_parent_conversation("../etc"))
        finally:
            mfr._PARENT_CACHE.clear()
            if old is None:
                os.environ.pop("CAD_TRANSCRIPTS_ROOTS", None)
            else:
                os.environ["CAD_TRANSCRIPTS_ROOTS"] = old
        self.assertTrue(rec["is_subagent"])
        self.assertEqual(rec["parent_conversation_id"], "parent-1")
        self.assertEqual(rec["offending_line"], "sdk.extrude_distance(c, p, '-4 mm')")
        with open(rec["saved_target_script"], encoding="utf-8") as fh:
            self.assertIn("extrude_distance", fh.read())

    def test_backfill_overlay_relabels_pre_fix_events(self):
        conv = "conv-bf-1"
        troot = os.path.join(self.rdir, "transcripts")
        os.makedirs(os.path.join(troot, conv))
        s_logged = "def run(_c):\n    x = root.nope\n"
        s_trunc = "def run(_c):\n" + "".join(f"    v{i} = {i}\n" for i in range(30)) + "    sdk.fillet(edges, '9 mm')\n"
        s_ok = "def run(_c):\n    sdk.emit({'a': 1})\n"
        tb_logged = 'Traceback (most recent call last):\n  File "<string>", line 31, in <module>\n  File "<string>", line 29, in run\nAttributeError: nope\n'
        tb_trunc = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 61, in <module>\n'
            '  File "<string>", line 59, in run\n'
            '  File "/Users/x/.cursor/skills/fusion-cad-design/scripts/cad_sdk.py", line 2100, in fillet\n'
            + "    " + "x" * 300 + "\n"
            "cad_sdk.CADRuleError: fillet radius exceeds edge\n"
        )

        def _old_snippet(tb):
            return ("Error: " + _envelope({"error": tb, "success": False}))[:400]

        events = [
            {"ts": 10.0, "hook": "postToolUse", "status": "fail", "category": "script_error", "tool": "fusion_mcp_execute",
             "conversation_id": conv, "signature": "Error:junk", "error_snippet": _old_snippet(tb_logged),
             "saved_script": mfr._save_script_artifact(s_logged, self.rdir), "script_lines": 2, "read_only": False},
            {"ts": 20.0, "hook": "preToolUse", "status": "blocked", "category": "guard_block", "tool": "fusion_mcp_execute",
             "conversation_id": conv, "signature": "Guard:x", "script_lines": 1, "read_only": False},
            {"ts": 20.5, "hook": "postToolUseFailure", "status": "fail", "category": "mcp_transport", "tool": "fusion_mcp_execute",
             "conversation_id": conv, "error_snippet": "CAD guard blocked 1 Fusion API violation(s): L1: x"},
            {"ts": 30.0, "hook": "postToolUse", "status": "fail", "category": "script_error", "tool": "fusion_mcp_execute",
             "conversation_id": conv, "signature": "Error:junk2", "error_snippet": _old_snippet(tb_trunc),
             "saved_script": mfr._save_script_artifact(s_trunc, self.rdir), "script_lines": 32, "read_only": False},
            {"ts": 40.0, "hook": "postToolUse", "status": "ok", "tool": "fusion_mcp_execute",
             "conversation_id": conv, "script_lines": 2, "read_only": False},
            {"ts": 50.0, "hook": "postToolUse", "status": "fail", "category": "fusion_api_error", "tool": "fusion_mcp_execute",
             "conversation_id": "conv-no-transcript", "fusion_error_code": 3, "signature": "RuntimeError:3:junk",
             "error_snippet": 'RuntimeError: object is not a native object\\\\n\\",\\n    \\"success\\": false\\n}"}],"isError":false}'},
        ]
        self.assertNotIn("CADRuleError", events[3]["error_snippet"])
        with open(os.path.join(self.rdir, "mcp_events.jsonl"), "w", encoding="utf-8") as fh:
            for ev in events:
                fh.write(json.dumps(ev) + "\n")

        def _call(script, narration):
            return [
                {"role": "assistant", "message": {"content": [{"type": "tool_use", "name": "CallDynamicTool", "input": {
                    "toolName": "fusion_mcp_execute", "arguments": {"featureType": "script", "object": {"script": script}}}}]}},
                {"role": "assistant", "message": {"content": [{"type": "text", "text": narration}]}},
            ]

        rows = (
            _call(s_logged, "Fixing the attribute.")
            + _call("comp.constructionPlanes\n", "Guard blocked it.")
            + _call(s_trunc, "The fillet raised CADRuleError, shrinking radius.")
            + _call(s_ok, "Output came back empty, so the emit failed silently.")
        )
        with open(os.path.join(troot, conv, f"{conv}.jsonl"), "w", encoding="utf-8") as fh:
            for r in rows:
                fh.write(json.dumps(r) + "\n")

        old = os.environ.get("CAD_TRANSCRIPTS_ROOTS")
        os.environ["CAD_TRANSCRIPTS_ROOTS"] = troot
        try:
            bf = mfr.build_backfill(reports_dir=self.rdir)
        finally:
            if old is None:
                os.environ.pop("CAD_TRANSCRIPTS_ROOTS", None)
            else:
                os.environ["CAD_TRANSCRIPTS_ROOTS"] = old
        self.assertEqual(bf["stats"]["dropped_guard_echo"], 1)
        self.assertEqual(bf["stats"]["aligned_sha"], 2)

        evs = mfr.load_events(os.path.join(self.rdir, "mcp_events.jsonl"))
        self.assertEqual([e["status"] for e in evs], ["fail", "blocked", "fail", "ok", "fail"])
        logged, _, trunc, ok, rt = evs
        self.assertEqual(rt["category"], "fusion_api_error")
        self.assertEqual(rt["signature"], "RuntimeError:3:object_is_not_a_native_object")
        self.assertEqual(logged["backfill_confidence"], "logged")
        self.assertEqual(logged["exception_type"], "AttributeError")
        self.assertEqual(logged["offending_line"], "x = root.nope")
        self.assertEqual(trunc["backfill_confidence"], "frame")
        self.assertEqual(trunc["category"], "truncated_traceback")
        self.assertEqual(trunc["api_symbol"], "cad_sdk.fillet")
        self.assertEqual(trunc["inferred_exception"], "CADRuleError")
        self.assertTrue(ok["suspect_ok"])
        self.assertEqual(ok["backfill_confidence"], "inferred")

        data = mfr.generate_report(reports_dir=self.rdir)["data"]
        self.assertEqual(data["total_calls"], 5)
        self.assertEqual(data["data_quality"]["backfill_confidence"], {"logged": 2, "frame": 1, "inferred": 1})

    def test_failure_to_recovery_diff_and_rev_convergence(self):
        conv = "conv-diff-test-1"
        bad_script = "import cad_sdk as sdk\nwith sdk.stage('e757f931-0453-5ae6-baa9-2a8f9f4079a7') as (app, doc, design, root):\n    pass\n"
        good_script = "import cad_sdk as sdk\nwith sdk.stage('e757f931-0453-5ae6-baa9-2a8f9f4079a7') as (doc, design, root):\n    pass\n"
        tb = (
            'Traceback (most recent call last):\n'
            '  File "<string>", line 2, in run\n'
            "ValueError: not enough values to unpack (expected 4, got 3)\n"
        )

        # Record a failure then immediate recovery in same conversation
        rec_fail = mfr.record_post_tool_use(
            {
                "tool_name": "CallDynamicTool",
                "conversation_id": conv,
                "arguments": {"toolName": "fusion_mcp_execute", "arguments": {"featureType": "script", "object": {"script": bad_script}}},
                "tool_output": {"success": False, "error": tb},
            },
            reports_dir=self.rdir,
            now=1000.0,
        )
        self.assertIsNotNone(rec_fail)
        self.assertEqual(rec_fail["status"], "fail")
        self.assertTrue(os.path.isfile(rec_fail["saved_script"]))
        self.assertEqual(rec_fail["doc_cid"], "e757f931-0453-5ae6-baa9-2a8f9f4079a7")

        rec_ok = mfr.record_post_tool_use(
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {"featureType": "script", "object": {"script": good_script}},
                "tool_output": {"success": True, "message": '{"ok":true}'},
            },
            reports_dir=self.rdir,
            now=1010.0,
        )
        self.assertEqual(rec_ok["status"], "ok")
        self.assertEqual(rec_ok["recovered_from"], rec_fail["signature"])
        self.assertTrue(os.path.isfile(rec_ok["saved_script"]))

        # Failure then recovery -> resolved with recovery diff; later recurrence -> active again!
        # Also inject a recent failure on an older sdk_rev (must be active, NOT falsely retired)
        # and an old unrecovered failure (> 14d ago -> stale).
        ev_path = os.path.join(self.rdir, "mcp_events.jsonl")
        with open(ev_path, "a", encoding="utf-8") as fh:
            # Recurring hit of rec_fail's signature after its recovery -> makes it active with recovery diff
            fh.write(json.dumps({
                "schema_v": 2, "ts": 1020.0, "iso": "2026-12-09T00:17:00Z", "sdk_rev": mfr.compute_sdk_rev(),
                "conversation_id": "conv-diff-test-2", "tool": "fusion_mcp_execute", "hook": "postToolUse",
                "status": "fail", "category": "sdk_signature_error", "signature": rec_fail["signature"],
                "error_snippet": rec_fail["error_snippet"],
            }) + "\n")
            # Recent unrecovered failure on an old sdk_rev -> MUST be active (false-zero regression)
            fh.write(json.dumps({
                "schema_v": 1, "ts": 900.0, "iso": "2026-12-08T00:00:00Z", "sdk_rev": "oldrev01",
                "conversation_id": "conv-old", "tool": "fusion_mcp_execute", "hook": "postToolUse",
                "status": "fail", "category": "fusion_api_error", "signature": "RuntimeError:3:old_rev_still_active",
                "error_snippet": "RuntimeError: 3 : old rev still active",
            }) + "\n")
            # Stale unrecovered failure (> 14 days old relative to now=1050.0)
            fh.write(json.dumps({
                "schema_v": 1, "ts": 1050.0 - 20 * 86400.0, "iso": "2026-11-18T00:00:00Z", "sdk_rev": "oldrev00",
                "conversation_id": "conv-stale", "tool": "fusion_mcp_execute", "hook": "postToolUse",
                "status": "fail", "category": "fusion_api_error", "signature": "RuntimeError:3:ancient_bug",
                "error_snippet": "RuntimeError: 3 : ancient bug",
            }) + "\n")

        res = mfr.generate_report(reports_dir=self.rdir, now=1050.0)
        data = res["data"]
        md = res["markdown"]
        self.assertTrue(os.path.isfile(res["md_path"]))
        self.assertTrue(os.path.isfile(res["json_path"]))
        active_sigs = {g["signature"] for g in data["active_failures"]}
        self.assertEqual(active_sigs, {rec_fail["signature"], "RuntimeError:3:old_rev_still_active"})
        self.assertEqual([g["signature"] for g in data["stale_failures"]], ["RuntimeError:3:ancient_bug"])
        self.assertEqual(data["resolved_failures"], [])
        self.assertIn("Failure → Recovery diff", md)
        self.assertIn("-(app, doc, design, root)"[:12], md.replace("with sdk.stage('e757f931-0453-5ae6-baa9-2a8f9f4079a7') as ", ""))
        self.assertIn("Stale Failures", md)

    def test_kill_switch_disables_logging(self):
        os.environ["CAD_FAILURE_REPORT"] = "0"
        rec = mfr.record_post_tool_use(
            {
                "tool_name": "fusion_mcp_execute",
                "tool_input": {"featureType": "script", "object": {"script": "x = 1\n"}},
                "tool_output": {"success": True},
            },
            reports_dir=self.rdir,
        )
        self.assertIsNone(rec)
        self.assertFalse(os.path.exists(os.path.join(self.rdir, "mcp_events.jsonl")))

    def test_empty_output_detection_and_hook_hint(self):
        # Whitespace, missing message, and empty content all classify as empty_output=True
        for payload in (
            {"tool_output": _envelope({"message": "", "success": True})},
            {"tool_output": _envelope({"message": "   \n\t ", "success": True})},
            {"tool_output": _envelope({"success": True})},
            {"tool_output": ""},
            {"tool_output": "   \n"},
            {"tool_output": {"content": [], "isError": False}},
            {"tool_output": {"content": [{"type": "text", "text": "  \t "}], "isError": False}},
        ):
            with self.subTest(payload=payload):
                self.assertEqual(mfr.classify_post_tool_use(payload, "x = 1\n"), {"status": "ok", "empty_output": True})

        # Non-empty output or real data dict is NOT empty_output
        self.assertEqual(
            mfr.classify_post_tool_use({"tool_output": _envelope({"message": '{"ok":true}', "success": True})}, "x=1\n"),
            {"status": "ok"},
        )
        self.assertEqual(
            mfr.classify_post_tool_use({"tool_output": _envelope({"max_chord_mm": 0.1, "error": 0.002})}, "x=1\n"),
            {"status": "ok"},
        )

        # End-to-end via cad-telemetry.py
        retry_dir = os.path.join(self.rdir, "retry")
        env = {
            "CAD_REPORTS_DIR": self.rdir,
            "CAD_TELEMETRY_PATH": os.path.join(self.rdir, "tel.jsonl"),
            "CAD_RETRY_STATE_DIR": retry_dir,
            "CAD_FAILURE_REPORT": "1",
        }
        out_empty = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "CallDynamicTool",
                "conversation_id": "conv-empty",
                "tool_input": {
                    "toolName": "fusion_mcp_execute",
                    "arguments": {"featureType": "script", "object": {"script": "x = 1\n", "readOnly": True}},
                },
                "tool_output": _envelope({"message": "  \n", "success": True}),
            },
            env,
        )
        self.assertIn("additional_context", out_empty)
        self.assertIn("sdk.heal_mcp_stdio()", out_empty["additional_context"])
        self.assertIn("sdk.emit", out_empty["additional_context"])

        # Non-empty execute -> no hint
        out_ok = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-empty",
                "tool_input": {"featureType": "script", "object": {"script": "sdk.emit({'a':1})\n"}},
                "tool_output": _envelope({"message": '{"a":1}', "success": True}),
            },
            env,
        )
        self.assertEqual(out_ok, {})

        # Non-execute tool (fusion_mcp_read) with empty output -> no empty_output hint
        out_read = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_read",
                "conversation_id": "conv-empty",
                "tool_input": {"featureType": "document"},
                "tool_output": _envelope({"message": "", "success": True}),
            },
            env,
        )
        self.assertEqual(out_read, {})

        events = mfr.load_events(os.path.join(self.rdir, "mcp_events.jsonl"))
        self.assertTrue(events[0].get("empty_output"))
        self.assertFalse(events[1].get("empty_output"))

    def test_save_imported_helpers_bounds_dedupe_and_skips(self):
        jobs_dir = os.path.join(self.rdir, "jobs")
        parts_dir = os.path.join(jobs_dir, "parts")
        extra_dir = os.path.join(jobs_dir, "extra_sys")
        trusted_dir = os.path.join(self.rdir, "trusted_scripts")
        for d in (jobs_dir, parts_dir, extra_dir, trusted_dir):
            os.makedirs(d, exist_ok=True)

        # Trusted module should NEVER be saved
        with open(os.path.join(trusted_dir, "trusted_mod.py"), "w", encoding="utf-8") as fh:
            fh.write("TRUSTED = 1\n")
        # Helper in jobs_dir/extra_sys added via sys.path.append (inside allowed root)
        with open(os.path.join(extra_dir, "ext_helper.py"), "w", encoding="utf-8") as fh:
            fh.write("EXT = 'from_extra'\n")
        # Helper in parts/
        with open(os.path.join(parts_dir, "part_a.py"), "w", encoding="utf-8") as fh:
            fh.write("import ext_helper\nPART_A = 1\n")
        # Duplicate-content helper (same content hash as dup1)
        with open(os.path.join(jobs_dir, "dup1.py"), "w", encoding="utf-8") as fh:
            fh.write("SAME = 42\n")
        with open(os.path.join(jobs_dir, "dup2.py"), "w", encoding="utf-8") as fh:
            fh.write("SAME = 42\n")
        # Oversized helper (> max_file_bytes)
        with open(os.path.join(jobs_dir, "huge_mod.py"), "w", encoding="utf-8") as fh:
            fh.write("X = '" + "a" * 2048 + "'\n")
        # `import <x> as job` target that imports sibling + parts helper + stdlib + trusted
        with open(os.path.join(jobs_dir, "sibling_helper.py"), "w", encoding="utf-8") as fh:
            fh.write("SIB = 99\n")
        with open(os.path.join(jobs_dir, "my_job.py"), "w", encoding="utf-8") as fh:
            fh.write(
                "import os, json, math\n"
                "import trusted_mod\n"
                "import sibling_helper\n"
                "from parts import part_a\n"
                "import dup1, dup2, huge_mod\n"
                "def run(_c): pass\n"
            )

        loader = (
            "import sys\n"
            f"sys.path.insert(0, {trusted_dir!r})\n"
            f"sys.path.append({extra_dir!r})\n"
            "import my_job as job\n"
            "def run(_c): job.run(_c)\n"
        )
        helpers = mfr.collect_imported_helpers(
            loader,
            self.rdir,
            jobs_dir=jobs_dir,
            trusted_dir=trusted_dir,
            max_file_bytes=1024,
        )
        basenames = [os.path.basename(h["path"]) for h in helpers]
        self.assertIn("my_job.py", basenames)
        self.assertIn("sibling_helper.py", basenames)
        self.assertIn("part_a.py", basenames)
        self.assertIn("ext_helper.py", basenames)
        self.assertNotIn("trusted_mod.py", basenames)
        self.assertNotIn("huge_mod.py", basenames)
        # Content-hash dedupe: only one of dup1/dup2 appears
        self.assertEqual(sum(1 for b in basenames if b in ("dup1.py", "dup2.py")), 1)
        for h in helpers:
            self.assertTrue(os.path.isfile(h["saved"]))

        # Runpy target traversal: target itself is NOT duplicated in saved_helpers, but its imports ARE saved
        target_path = os.path.join(jobs_dir, "runpy_target.py")
        with open(target_path, "w", encoding="utf-8") as fh:
            fh.write("import sibling_helper\n")
        helpers_rp = mfr.collect_imported_helpers(
            f"import runpy\nrunpy.run_path({target_path!r})\n",
            self.rdir,
            script_path=target_path,
            jobs_dir=jobs_dir,
            trusted_dir=trusted_dir,
        )
        rp_names = [os.path.basename(h["path"]) for h in helpers_rp]
        self.assertNotIn("runpy_target.py", rp_names)
        self.assertIn("sibling_helper.py", rp_names)

        # Count bound <= 16
        many_dir = os.path.join(jobs_dir, "many")
        os.makedirs(many_dir, exist_ok=True)
        imp_lines = [f"sys.path.insert(0, {many_dir!r})"]
        for i in range(20):
            with open(os.path.join(many_dir, f"h_{i}.py"), "w", encoding="utf-8") as fh:
                fh.write(f"VAL = {i}\n")
            imp_lines.append(f"import h_{i}")
        helpers_capped = mfr.collect_imported_helpers(
            "import sys\n" + "\n".join(imp_lines) + "\n",
            self.rdir,
            jobs_dir=jobs_dir,
            trusted_dir=trusted_dir,
        )
        self.assertEqual(len(helpers_capped), 16)

        # Stored on failing event via record_post_tool_use (respecting allowed_roots)
        rec = mfr.record_post_tool_use(
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-helpers",
                "tool_input": {"featureType": "script", "object": {"script": (
                    f"import sys\nsys.path.insert(0, {extra_dir!r})\nimport ext_helper\n1/0\n"
                )}},
                "tool_output": _envelope({"error": "ZeroDivisionError: division by zero", "success": False}, prefix=True),
            },
            reports_dir=self.rdir,
            allowed_roots=[jobs_dir],
        )
        self.assertIsNotNone(rec)
        self.assertEqual(len(rec.get("saved_helpers") or []), 1)
        self.assertEqual(os.path.basename(rec["saved_helpers"][0]["path"]), "ext_helper.py")

    def test_helper_and_target_allowlist_blocks_outside_sys_path_symlinks_and_relative_climb(self):
        # P0-6: Enforce realpath allowlist against all 3 exfiltration vectors + runpy target outside root.
        outside_root = os.path.join(self.rdir, "private_repo")
        jobs_dir = os.path.join(self.rdir, "jobs")
        sub_dir = os.path.join(jobs_dir, "sub")
        for d in (outside_root, jobs_dir, sub_dir):
            os.makedirs(d, exist_ok=True)
        secret_file = os.path.join(outside_root, "secrets_cfg.py")
        with open(secret_file, "w", encoding="utf-8") as fh:
            fh.write("API_SECRET = 'TOP_SECRET_VALUE'\n")

        # (a) sys.path.insert pointing outside allowed_roots -> dropped
        helpers_a = mfr.collect_imported_helpers(
            f"import sys\nsys.path.insert(0, {outside_root!r})\nimport secrets_cfg\n",
            self.rdir,
            jobs_dir=jobs_dir,
        )
        self.assertEqual(helpers_a, [])

        # (b) Symlink inside jobs_dir pointing outside allowed_roots -> dropped via import, literal path, and _attach_target_script
        sym_in_jobs = os.path.join(jobs_dir, "sym_secret.py")
        os.symlink(secret_file, sym_in_jobs)
        helpers_b1 = mfr.collect_imported_helpers(
            "import sym_secret\n",
            self.rdir,
            jobs_dir=jobs_dir,
        )
        self.assertEqual(helpers_b1, [])
        helpers_b2 = mfr.collect_imported_helpers(
            f"p = {sym_in_jobs!r}\n",
            self.rdir,
            jobs_dir=jobs_dir,
        )
        self.assertEqual(helpers_b2, [])
        rec_sym = {"script_path": sym_in_jobs, "traceback_tail": ""}
        mfr._attach_target_script(rec_sym, self.rdir, allowed_roots=[jobs_dir])
        self.assertNotIn("saved_target_script", rec_sym)

        # (c) Relative import climbing above jobs_dir (from ...private_repo import secrets_cfg) -> dropped
        climber = os.path.join(sub_dir, "climber.py")
        with open(climber, "w", encoding="utf-8") as fh:
            fh.write("from ...private_repo import secrets_cfg\n")
        helpers_c = mfr.collect_imported_helpers(
            f"import runpy\nrunpy.run_path({climber!r})\n",
            self.rdir,
            script_path=climber,
            jobs_dir=jobs_dir,
        )
        self.assertEqual(helpers_c, [])

        # (d) runpy target outside allowed_roots -> _attach_target_script refuses to archive
        rec_out = {"script_path": secret_file, "traceback_tail": ""}
        mfr._attach_target_script(rec_out, self.rdir, allowed_roots=[jobs_dir])
        self.assertNotIn("saved_target_script", rec_out)

        # (e) Positive case with default allowed_roots (/tmp/cad_jobs): legit /tmp/cad_jobs/parts/<pid>.py IS captured
        parts_real = "/tmp/cad_jobs/parts"
        os.makedirs(parts_real, exist_ok=True)
        mod_name = f"_test_legit_helper_{os.getpid()}"
        legit_path = os.path.join(parts_real, f"{mod_name}.py")
        try:
            with open(legit_path, "w", encoding="utf-8") as fh:
                fh.write("LEGIT_HELPER = 123\n")
            helpers_ok = mfr.collect_imported_helpers(
                f"from parts import {mod_name}\n",
                self.rdir,
            )
            self.assertEqual([os.path.basename(h["path"]) for h in helpers_ok], [f"{mod_name}.py"])
            self.assertTrue(os.path.isfile(helpers_ok[0]["saved"]))
        finally:
            if os.path.exists(legit_path):
                os.unlink(legit_path)

    def test_cad_sdk_lazy_exports_and_destructive_suggestion_filter(self):
        # P1-8: union *_EXPORTS lazy re-exports and avoid suggesting destructive functions on weak similarity.
        fake_sdk = os.path.join(self.rdir, "fake_cad_sdk_exports.py")
        with open(fake_sdk, "w", encoding="utf-8") as fh:
            fh.write(
                "_COMPILER_EXPORTS = frozenset({\n"
                "    'compile_part',\n"
                "    'rig_joints_from_packet',\n"
                "})\n"
                "_SHAPE2D_EXPORTS = frozenset({'RoundedRect', 'TangentHull'})\n"
                "def purge_part(root, name): pass\n"
                "def delete_bodies(root): pass\n"
                "def remove_faces(root): pass\n"
            )
        names = mfr._cad_sdk_public_names(fake_sdk)
        self.assertIn("compile_part", names)
        self.assertIn("RoundedRect", names)

        # compile_prt MUST suggest compile_part (and never purge_part)
        h_comp = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'cad_sdk' has no attribute 'compile_prt'",
            cad_sdk_path=fake_sdk,
        )
        self.assertIsNotNone(h_comp)
        self.assertIn("`compile_part`", h_comp)
        self.assertNotIn("purge_part", h_comp)

        # Weak similarity to a destructive function alone -> NOT suggested (e.g. get_bodies must NOT suggest delete_bodies)
        h_weak = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'cad_sdk' has no attribute 'get_bodies'",
            cad_sdk_path=fake_sdk,
        )
        self.assertIsNone(h_weak)

        # Very close sole match to destructive function -> allowed
        h_close = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'cad_sdk' has no attribute 'purge_prt'",
            cad_sdk_path=fake_sdk,
        )
        self.assertIsNotNone(h_close)
        self.assertIn("`purge_part`", h_close)

        # Real staged cad_sdk.py also resolves compile_prt -> compile_part
        h_real = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'cad_sdk' has no attribute 'compile_prt'"
        )
        self.assertIsNotNone(h_real)
        self.assertIn("`compile_part`", h_real)
        self.assertNotIn("purge_part", h_real)

    def test_empty_output_hint_only_fires_for_script_feature_type(self):
        # P1-12(a): non-script fusion_mcp_execute calls (e.g. document save) must NOT emit script-only EMPTY_OUTPUT_HINT.
        retry_dir = os.path.join(self.rdir, "retry_p112a")
        env = {
            "CAD_REPORTS_DIR": self.rdir,
            "CAD_TELEMETRY_PATH": os.path.join(self.rdir, "tel_p112a.jsonl"),
            "CAD_RETRY_STATE_DIR": retry_dir,
            "CAD_FAILURE_REPORT": "1",
        }
        # 1. featureType: "document" save returning empty message -> no hint, no empty_output flag
        out_doc = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-doc-save",
                "tool_input": {"featureType": "document", "action": "save", "object": {"description": "save"}},
                "tool_output": _envelope({"message": "", "success": True}),
            },
            env,
        )
        self.assertEqual(out_doc, {})

        # 2. featureType: "document" even if object.script is present -> no hint
        out_doc_s = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-doc-save",
                "tool_input": {"featureType": "document", "object": {"script": "x = 1\n"}},
                "tool_output": _envelope({"message": "", "success": True}),
            },
            env,
        )
        self.assertEqual(out_doc_s, {})

        # 3. featureType: "script" with empty script text -> no hint
        out_empty_script = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-doc-save",
                "tool_input": {"featureType": "script", "object": {"script": "   \n"}},
                "tool_output": _envelope({"message": "", "success": True}),
            },
            env,
        )
        self.assertEqual(out_empty_script, {})

        # 4. featureType: "script" with real script returning empty message -> DOES emit hint
        out_script = _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": "conv-doc-save",
                "tool_input": {"featureType": "script", "object": {"script": "print('hi')\n"}},
                "tool_output": _envelope({"message": "", "success": True}),
            },
            env,
        )
        self.assertIn("sdk.heal_mcp_stdio()", out_script.get("additional_context", ""))

        events = mfr.load_events(os.path.join(self.rdir, "mcp_events.jsonl"))
        self.assertFalse(events[0].get("empty_output"))
        self.assertFalse(events[1].get("empty_output"))
        self.assertFalse(events[2].get("empty_output"))
        self.assertTrue(events[3].get("empty_output"))

    def test_specific_attribute_and_name_error_signatures_and_v2_backfill_upgrade(self):
        # P1-12(b): preserve type/module + attribute in AttributeError and name in NameError signatures.
        cases = [
            ("AttributeError: 'Occurrence' object has no attribute 'referencedDocument'", "AttributeError:Occurrence.referencedDocument"),
            ("AttributeError: 'Vector3D' object has no attribute 'distanceTo'", "AttributeError:Vector3D.distanceTo"),
            ("AttributeError: type object 'Design' has no attribute 'rigidGroups'", "AttributeError:Design.rigidGroups"),
            ("AttributeError: module 'cad_sdk' has no attribute 'compile_prt'", "AttributeError:cad_sdk.compile_prt"),
            ("AttributeError: module 'adsk.fusion' has no attribute 'NewBodyFeatureOperation'", "AttributeError:adsk.fusion.NewBodyFeatureOperation"),
            ("NameError: name 'missing_var' is not defined", "NameError:missing_var"),
        ]
        for line, want_sig in cases:
            with self.subTest(line=line):
                tb = f'Traceback (most recent call last):\n  File "<string>", line 2, in run\n{line}\n'
                cls = mfr.classify_post_tool_use({"tool_output": _envelope({"error": tb, "success": False}, prefix=True)}, "x\ny\n")
                self.assertEqual(cls["signature"], want_sig)

        # Recovering Occurrence.referencedDocument must NOT resolve Vector3D.distanceTo
        now = 2_000_000_000.0
        evs = [
            {"ts": now - 100, "iso": "2026-12-09T00:00:00Z", "sdk_rev": "r1", "conversation_id": "c1",
             "status": "fail", "category": "script_error", "signature": "AttributeError:Vector3D.distanceTo",
             "error_snippet": "AttributeError: 'Vector3D' object has no attribute 'distanceTo'"},
            {"ts": now - 50, "iso": "2026-12-09T00:00:50Z", "sdk_rev": "r1", "conversation_id": "c1",
             "status": "fail", "category": "script_error", "signature": "AttributeError:Occurrence.referencedDocument",
             "error_snippet": "AttributeError: 'Occurrence' object has no attribute 'referencedDocument'"},
            {"ts": now - 40, "iso": "2026-12-09T00:01:00Z", "sdk_rev": "r1", "conversation_id": "c1",
             "status": "ok", "recovered_from": "AttributeError:Occurrence.referencedDocument"},
        ]
        rep = mfr.build_report_data(evs, now=now)
        self.assertEqual([g["signature"] for g in rep["active_failures"]], ["AttributeError:Vector3D.distanceTo"])
        self.assertEqual([g["signature"] for g in rep["resolved_failures"]], ["AttributeError:Occurrence.referencedDocument"])

        # Backfill upgrades v2 coarse AttributeError/NameError signatures + recovered_from, while leaving v3 untouched
        ev_path = os.path.join(self.rdir, "mcp_events.jsonl")
        with open(ev_path, "w", encoding="utf-8") as fh:
            fh.write(json.dumps({
                "schema_v": 2, "ts": 10.0, "hook": "postToolUse", "status": "fail", "category": "script_error",
                "tool": "fusion_mcp_execute", "conversation_id": "c-v2", "exception_type": "AttributeError",
                "signature": "AttributeError:object_has_no_attribute",
                "error_snippet": "AttributeError: 'Design' object has no attribute 'rigidGroups'",
            }) + "\n")
            fh.write(json.dumps({
                "schema_v": 2, "ts": 15.0, "hook": "postToolUse", "status": "ok",
                "tool": "fusion_mcp_execute", "conversation_id": "c-v2",
                "recovered_from": "AttributeError:object_has_no_attribute",
            }) + "\n")
            fh.write(json.dumps({
                "schema_v": 2, "ts": 20.0, "hook": "postToolUse", "status": "fail", "category": "script_error",
                "tool": "fusion_mcp_execute", "conversation_id": "c-v2", "exception_type": "NameError",
                "signature": "NameError:name_is_not_defined",
                "error_snippet": "NameError: name 'foo_bar' is not defined",
            }) + "\n")
            fh.write(json.dumps({
                "schema_v": 3, "ts": 30.0, "hook": "postToolUse", "status": "fail", "category": "script_error",
                "tool": "fusion_mcp_execute", "conversation_id": "c-v3", "exception_type": "NameError",
                "signature": "NameError:already_v3",
                "error_snippet": "NameError: name 'already_v3' is not defined",
            }) + "\n")
        mfr.build_backfill(reports_dir=self.rdir, use_transcripts=False)
        loaded = mfr.load_events(ev_path)
        self.assertEqual(loaded[0]["signature"], "AttributeError:Design.rigidGroups")
        self.assertEqual(loaded[1]["recovered_from"], "AttributeError:Design.rigidGroups")
        self.assertEqual(loaded[2]["signature"], "NameError:foo_bar")
        self.assertEqual(loaded[3]["signature"], "NameError:already_v3")
        self.assertNotIn("backfill_confidence", loaded[3])

    def test_signature_based_active_resolved_stale_and_false_zero_regression(self):
        now = 2_000_000_000.0
        day = 86400.0
        events = [
            # 1. Old sdk_rev failure within 14d, never recovered -> MUST be active (false-zero regression)
            {"ts": now - 2 * day, "iso": "2026-12-07T00:00:00Z", "sdk_rev": "oldrev01", "conversation_id": "c1",
             "status": "fail", "category": "fusion_api_error", "signature": "Sig:OldRevActive", "error_snippet": "e1"},
            # 2. Failure followed by ok linked via recovered_from -> resolved
            {"ts": now - 3 * day, "iso": "2026-12-06T00:00:00Z", "sdk_rev": "oldrev01", "conversation_id": "c2",
             "status": "fail", "category": "script_error", "signature": "Sig:ResolvedViaLink", "error_snippet": "e2"},
            {"ts": now - 3 * day + 10, "iso": "2026-12-06T00:00:10Z", "sdk_rev": "oldrev01", "conversation_id": "c2",
             "status": "ok", "recovered_from": "Sig:ResolvedViaLink"},
            # 3. Failure followed by ok in same conversation + same script_path -> resolved
            {"ts": now - 1 * day, "iso": "2026-12-08T00:00:00Z", "sdk_rev": "currev99", "conversation_id": "c3",
             "script_path": "/tmp/cad_jobs/part_x.py",
             "status": "fail", "category": "compile_fail", "signature": "Sig:ResolvedViaScriptPath", "error_snippet": "e3"},
            {"ts": now - 1 * day + 30, "iso": "2026-12-08T00:00:30Z", "sdk_rev": "currev99", "conversation_id": "c3",
             "script_path": "/tmp/cad_jobs/part_x.py", "status": "ok"},
            # 4. Recovered once, then recurred on an old sdk_rev -> active again!
            {"ts": now - 5 * day, "iso": "2026-12-04T00:00:00Z", "sdk_rev": "oldrev01", "conversation_id": "c4",
             "status": "fail", "category": "cad_rule_error", "signature": "Sig:RecurredAfterRecovery", "error_snippet": "e4"},
            {"ts": now - 5 * day + 20, "iso": "2026-12-04T00:00:20Z", "sdk_rev": "oldrev01", "conversation_id": "c4",
             "status": "ok", "recovered_from": "Sig:RecurredAfterRecovery"},
            {"ts": now - 1 * day, "iso": "2026-12-08T00:00:00Z", "sdk_rev": "oldrev02", "conversation_id": "c5",
             "status": "fail", "category": "cad_rule_error", "signature": "Sig:RecurredAfterRecovery", "error_snippet": "e4b"},
            # 5. Unrecovered failure older than 14 days -> stale
            {"ts": now - 20 * day, "iso": "2026-11-19T00:00:00Z", "sdk_rev": "oldrev00", "conversation_id": "c6",
             "status": "fail", "category": "mcp_timeout", "signature": "Sig:StaleOld", "error_snippet": "e5"},
            # 6. Recovered failure older than 14 days -> still resolved (not stale)
            {"ts": now - 25 * day, "iso": "2026-11-14T00:00:00Z", "sdk_rev": "oldrev00", "conversation_id": "c7",
             "status": "fail", "category": "script_error", "signature": "Sig:OldResolved", "error_snippet": "e6"},
            {"ts": now - 25 * day + 15, "iso": "2026-11-14T00:00:15Z", "sdk_rev": "oldrev00", "conversation_id": "c7",
             "status": "ok", "recovered_from": "Sig:OldResolved"},
        ]

        data = mfr.build_report_data(events, current_rev="brandnew_rev", now=now, active_window_days=14.0)
        self.assertEqual(data["signature_status_counts"], {"active": 2, "resolved": 3, "stale": 1})
        self.assertEqual({g["signature"] for g in data["active_failures"]}, {"Sig:OldRevActive", "Sig:RecurredAfterRecovery"})
        self.assertEqual(
            {g["signature"] for g in data["resolved_failures"]},
            {"Sig:ResolvedViaLink", "Sig:ResolvedViaScriptPath", "Sig:OldResolved"},
        )
        self.assertEqual([g["signature"] for g in data["stale_failures"]], ["Sig:StaleOld"])
        # categories_active reflects active signature hits even though brandnew_rev has 0 events
        self.assertEqual(data["categories_active"], {"fusion_api_error": 1, "cad_rule_error": 2})

        md = mfr.render_markdown(data)
        self.assertIn("**2** active / **3** resolved / **1** stale", md)
        self.assertIn("Sig:OldRevActive", md)
        self.assertIn("## Resolved Failures", md)
        self.assertIn("## Stale Failures", md)

    def test_attribute_error_suggestions_with_temp_stubs_and_cad_sdk(self):
        import fusion_api_index as fai

        stub_dir = os.path.join(self.rdir, "adsk")
        os.makedirs(stub_dir, exist_ok=True)
        with open(os.path.join(stub_dir, "core.py"), "w", encoding="utf-8") as fh:
            fh.write(
                "class Point3D:\n"
                "    def distanceTo(self, other): ...\n"
                "class Vector3D:\n"
                "    def dotProduct(self, other): ...\n"
            )
        with open(os.path.join(stub_dir, "fusion.py"), "w", encoding="utf-8") as fh:
            fh.write(
                "class FeatureOperations:\n"
                "    NewBodyFeatureOperation = 0\n"
                "class DocumentReference:\n"
                "    @property\n    def referencedDocument(self): ...\n"
                "class Occurrence:\n"
                "    @property\n    def isGrounded(self): ...\n"
                "    def deleteMe(self): ...\n"
            )
        fake_sdk = os.path.join(self.rdir, "fake_cad_sdk.py")
        with open(fake_sdk, "w", encoding="utf-8") as fh:
            fh.write("def heal_mcp_stdio(): pass\ndef apply_fillet(): pass\ndef _private(): pass\nNEW_WORKER_C_FN = 1\n")

        idx = fai.load_index(stub_dir=stub_dir, cache_path=os.path.join(self.rdir, "api_cache.json"))

        # 1. '<Cls>' object has no attribute: close member suggestion
        h1 = mfr.suggest_attribute_error_hint(
            "AttributeError: 'Occurrence' object has no attribute 'isGroundToParent'", api_index=idx
        )
        self.assertIsNotNone(h1)
        self.assertIn("`Occurrence`", h1)
        self.assertIn("`isGrounded`", h1)

        # 2. '<Cls>' object has no attribute: exists on another class
        h2 = mfr.suggest_attribute_error_hint(
            "AttributeError: 'Occurrence' object has no attribute 'referencedDocument'", api_index=idx
        )
        self.assertIsNotNone(h2)
        self.assertIn("DocumentReference", h2)

        # 3. type object '<Cls>' has no attribute
        h3 = mfr.suggest_attribute_error_hint(
            "AttributeError: type object 'Vector3D' has no attribute 'distanceTo'", api_index=idx
        )
        self.assertIsNotNone(h3)
        self.assertIn("Point3D", h3)

        # 4. module 'adsk.fusion' / 'adsk.core' has no attribute (enum owner + class close match)
        h4 = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'adsk.fusion' has no attribute 'NewBodyFeatureOperation'", api_index=idx
        )
        self.assertIsNotNone(h4)
        self.assertIn("FeatureOperations", h4)
        h5 = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'adsk.core' has no attribute 'Point3d'", api_index=idx
        )
        self.assertIsNotNone(h5)
        self.assertIn("Point3D", h5)

        # 5. module 'cad_sdk' has no attribute (dynamically derived from AST)
        h6 = mfr.suggest_attribute_error_hint(
            "AttributeError: module 'cad_sdk' has no attribute 'heal_mcp_stdout'", cad_sdk_path=fake_sdk
        )
        self.assertIsNotNone(h6)
        self.assertIn("heal_mcp_stdio", h6)

        # 6. Builtin NoneType -> None (no bogus Fusion API hints)
        self.assertIsNone(
            mfr.suggest_attribute_error_hint("AttributeError: 'NoneType' object has no attribute 'distanceTo'", api_index=idx)
        )

        # 7. Missing stubs degrade gracefully to None
        self.assertIsNone(
            mfr.suggest_attribute_error_hint("AttributeError: 'Occurrence' object has no attribute 'isGrounded'", api_index={})
        )

        # 8. Integrated into handle_post_tool_use -> hint on event + additional_context
        orig_load = fai.load_index
        fai.load_index = lambda *a, **kw: idx
        try:
            tb = (
                'Traceback (most recent call last):\n'
                '  File "<string>", line 2, in run\n'
                "AttributeError: 'Vector3D' object has no attribute 'distanceTo'\n"
            )
            old_rdir = os.environ.get("CAD_RETRY_STATE_DIR")
            os.environ["CAD_RETRY_STATE_DIR"] = os.path.join(self.rdir, "retry_attr")
            try:
                out = mfr.handle_post_tool_use(
                    {
                        "tool_name": "fusion_mcp_execute",
                        "conversation_id": "conv-attr",
                        "tool_input": {"featureType": "script", "object": {"script": "v.distanceTo(p)\n"}},
                        "tool_output": _envelope({"error": tb, "success": False}, prefix=True),
                    },
                    reports_dir=self.rdir,
                )
            finally:
                if old_rdir is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old_rdir
        finally:
            fai.load_index = orig_load

        self.assertIn("additional_context", out)
        self.assertIn("Point3D", out["additional_context"])
        evs = mfr.load_events(os.path.join(self.rdir, "mcp_events.jsonl"))
        self.assertIn("Point3D", evs[-1].get("hint") or "")

    def test_end_to_end_hooks_log_to_reports_dir(self):
        tel_path = os.path.join(self.rdir, "tel.jsonl")
        marker_path = os.path.join(self.rdir, "timeout.json")
        retry_dir = os.path.join(self.rdir, "retry_e2e")
        env = {
            "CAD_REPORTS_DIR": self.rdir,
            "CAD_TELEMETRY_PATH": tel_path,
            "CAD_FUSION_TIMEOUT_MARKER": marker_path,
            "CAD_RETRY_STATE_DIR": retry_dir,
            "CAD_FAILURE_REPORT": "1",
        }
        conv = "conv-e2e-99"

        # 1. preToolUse guard block
        out_guard = _run_hook(
            "fusion-cad-guard.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {
                    "featureType": "script",
                    "object": {"script": "import cad_sdk as sdk\nwith sdk.stage('c'):\n    comp.features.combineFeatures.add(x)\n"},
                },
            },
            env,
        )
        self.assertEqual(out_guard["permission"], "deny")

        # 2. postToolUseFailure timeout
        _run_hook(
            "cad-timeout-guard.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {"featureType": "script", "object": {"script": "analyzeInterference()\n"}},
                "error": "MCP error -32001: Request timed out",
            },
            env,
        )
        self.assertTrue(os.path.isfile(marker_path))

        # 3. postToolUse ok on fusion_mcp_read
        _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_read",
                "conversation_id": conv,
                "tool_input": {"featureType": "document"},
                "tool_output": {"success": True, "message": '{"ok":true}'},
            },
            env,
        )

        # 4. stop hook generates latest.md automatically when conversation touched fusion_mcp_execute
        _run_hook(
            "cad-telemetry.py",
            {
                "tool_name": "fusion_mcp_execute",
                "conversation_id": conv,
                "tool_input": {"featureType": "script", "object": {"script": "sdk.emit({'ok':True})\n"}},
                "tool_output": {"success": True, "message": '{"ok":true}'},
            },
            env,
        )
        _run_hook(
            "cad-verdict-gate.py",
            {"conversation_id": conv, "response": "Just checking status."},
            env,
        )

        events = mfr.load_events(os.path.join(self.rdir, "mcp_events.jsonl"))
        statuses = [e["status"] for e in events]
        self.assertEqual(statuses, ["blocked", "timeout", "ok", "ok"])
        self.assertTrue(os.path.isfile(os.path.join(self.rdir, "reports", "latest.md")))
        self.assertTrue(os.path.isfile(os.path.join(self.rdir, "reports", "latest.json")))

    def test_w2_sdk_rev_coverage_lazy_fingerprint_and_guard_separation(self):
        # 1. _SDK_REV_FILES hashes all active scripts beyond just 4 files
        names = {os.path.basename(p) for p in mfr._SDK_REV_FILES}
        for expected in (
            "cad_sdk.py", "cad_compiler.py", "cad_parity.py", "cad_edit.py",
            "cad_cleanup.py", "cad_blueprint.py", "audit_design.py", "shape2d.py",
            "retry_state.py", "fusion-cad-guard.py",
        ):
            self.assertIn(expected, names)

        # 2. Clean ok call with no existing retry state skips script_fingerprint
        import retry_state as _rs
        from unittest import mock
        with mock.patch.object(_rs, "script_fingerprint", side_effect=AssertionError("should be lazy")):
            out = mfr.handle_post_tool_use(
                {
                    "tool_name": "fusion_mcp_execute",
                    "conversation_id": "lazy-ok-conv-1234",
                    "tool_input": {"featureType": "script", "object": {"script": "x = 1\n"}},
                    "tool_output": {"success": True, "message": '{"ok": true}'},
                },
                reports_dir=self.rdir,
            )
            self.assertEqual(out, {})

        # 3. aggregate separates active_runtime_failures from active_guard_friction
        import time as _t
        cur_rev = mfr.compute_sdk_rev()
        now = _t.time()
        ev = [
            {
                "ts": now, "conversation_id": "c1", "sdk_rev": cur_rev,
                "status": "blocked", "category": "guard_block", "signature": "guard_block:raw_save",
                "summary": "blocked save",
            },
            {
                "ts": now, "conversation_id": "c1", "sdk_rev": cur_rev,
                "status": "fail", "category": "fusion_api_error", "signature": "fusion_api_error:boom",
                "summary": "boom",
            },
        ]
        agg = mfr.build_report_data(ev, current_rev=cur_rev, now=now)
        self.assertEqual(len(agg["active_runtime_failures"]), 1)
        self.assertEqual(len(agg["active_guard_friction"]), 1)
        self.assertEqual(agg["active_runtime_failures"][0]["signature"], "fusion_api_error:boom")
        self.assertEqual(agg["active_guard_friction"][0]["signature"], "guard_block:raw_save")

        # 4. Synthetic conv IDs are rejected ONLY for the default live ~/.cursor/cad-reports path
        live_sim = os.path.join(self.rdir, "live_sim")
        os.makedirs(live_sim, exist_ok=True)
        with mock.patch.object(mfr, "_DEFAULT_LIVE_REPORTS_DIR", os.path.realpath(live_sim)):
            mfr._append_event({"conversation_id": "conv-fake-1", "status": "ok"}, live_sim)
            self.assertFalse(os.path.isfile(os.path.join(live_sim, "mcp_events.jsonl")))
            mfr._append_event({"conversation_id": "real-uuid-1234", "status": "ok"}, live_sim)
            self.assertTrue(os.path.isfile(os.path.join(live_sim, "mcp_events.jsonl")))

    def test_p1_split_modules_verdict_fail_unwrap_and_part_compile_budget_wiring(self):
        import retry_state as _rs

        # 1. _SDK_MODULES includes all W3-2 split modules and helper modules
        for mod in (
            "_sdk_signoff", "_sdk_blends", "_audit_hygiene", "_audit_report",
            "_parity_math", "_parity_triptych", "_shape2d_geom",
            "_geom_math", "_cg_render", "_part_visuals",
        ):
            self.assertIn(mod, mfr._SDK_MODULES)

        # 2. _cad_sdk_public_names includes re-exported split callables (apply_filet -> apply_fillet, full_signoff_bundl -> full_signoff_bundle)
        h_fillet = mfr.suggest_attribute_error_hint("AttributeError: module 'cad_sdk' has no attribute 'apply_filet'")
        self.assertIsNotNone(h_fillet)
        self.assertIn("`apply_fillet`", h_fillet)
        h_signoff = mfr.suggest_attribute_error_hint("AttributeError: module 'cad_sdk' has no attribute 'full_signoff_bundl'")
        self.assertIsNotNone(h_signoff)
        self.assertIn("`full_signoff_bundle`", h_signoff)

        # 3. verdict: FAIL without failed_op or hygiene classifies as fail (cad_rule_error or compile_fail)
        r_rule = mfr.classify_post_tool_use(
            {"tool_output": _envelope({"success": True, "message": json.dumps({"verdict": "FAIL", "fail_reasons": ["clearance < 0.5mm"]})})},
            "sdk.full_signoff_bundle(design)\n",
        )
        self.assertEqual(r_rule["status"], "fail")
        self.assertEqual(r_rule["category"], "cad_rule_error")
        self.assertEqual(r_rule["fail_reasons"], ["clearance < 0.5mm"])

        r_comp = mfr.classify_post_tool_use(
            {"tool_output": _envelope({"success": True, "message": json.dumps({"verdict": "FAIL", "part": "Bracket", "bbox_error": "X off by 2mm"})})},
            "sdk.compile_part(root, spec)\n",
        )
        self.assertEqual(r_comp["status"], "fail")
        self.assertEqual(r_comp["category"], "compile_fail")
        self.assertIn("X off by 2mm", r_comp["error_snippet"])

        # 4. _unwrap_tool_call parses stringified inner arguments inside CallDynamicTool
        tname, tin = mfr._unwrap_tool_call({
            "tool_name": "CallDynamicTool",
            "tool_input": {
                "toolName": "fusion_mcp_execute",
                "arguments": json.dumps({"featureType": "script", "object": {"script": "print(1)\n"}}),
            },
        })
        self.assertEqual(tname, "fusion_mcp_execute")
        self.assertIsInstance(tin, dict)
        self.assertEqual(tin["featureType"], "script")

        # 5. _should_skip_test_pollution recognizes camelCase conversationId/sessionId
        old_rdir = os.environ.pop("CAD_REPORTS_DIR", None)
        old_tel = os.environ.pop("CAD_TELEMETRY_PATH", None)
        old_to = os.environ.pop("CAD_FUSION_TIMEOUT_MARKER", None)
        try:
            self.assertFalse(mfr._should_skip_test_pollution({"conversationId": "real-camel-1"}, None))
            self.assertFalse(mfr._should_skip_test_pollution({"sessionId": "real-sess-1"}, None))
            self.assertTrue(mfr._should_skip_test_pollution({}, None))
        finally:
            if old_rdir is not None:
                os.environ["CAD_REPORTS_DIR"] = old_rdir
            if old_tel is not None:
                os.environ["CAD_TELEMETRY_PATH"] = old_tel
            if old_to is not None:
                os.environ["CAD_FUSION_TIMEOUT_MARKER"] = old_to

        # 6. handle_post_tool_use wires record_part_compile_attempt on compile_part verdict FAIL/PASS
        old_retry = os.environ.get("CAD_RETRY_STATE_DIR")
        os.environ["CAD_RETRY_STATE_DIR"] = os.path.join(self.rdir, "retry_part_wire")
        try:
            cid = "conv-part-wire-1"
            for i in range(1, 4):
                mfr.handle_post_tool_use(
                    {
                        "tool_name": "fusion_mcp_execute",
                        "conversationId": cid,
                        "tool_input": {"featureType": "script", "object": {"script": f"sdk.compile_part(root, spec_{i})\n"}},
                        "tool_output": _envelope({"success": True, "message": json.dumps({"part": "Bracket", "verdict": "FAIL", "fail_reasons": [f"err {i}"]})}),
                    },
                    reports_dir=self.rdir,
                )
            blk = _rs.part_compile_blocked(cid, "Bracket")
            self.assertIsNotNone(blk)
            self.assertEqual(blk["fail_count"], 3)

            # PASS clears the per-part budget
            mfr.handle_post_tool_use(
                {
                    "tool_name": "fusion_mcp_execute",
                    "conversationId": cid,
                    "tool_input": {"featureType": "script", "object": {"script": "sdk.compile_part(root, spec_ok)\n"}},
                    "tool_output": _envelope({"success": True, "message": json.dumps({"part": "Bracket", "verdict": "PASS"})}),
                },
                reports_dir=self.rdir,
            )
            self.assertIsNone(_rs.part_compile_blocked(cid, "Bracket"))
        finally:
            if old_retry is None:
                os.environ.pop("CAD_RETRY_STATE_DIR", None)
            else:
                os.environ["CAD_RETRY_STATE_DIR"] = old_retry


if __name__ == "__main__":
    unittest.main()

"""Black-box CLI and AST tests for the fail-closed `fusion-cad-guard.py` PreToolUse hook."""

from __future__ import annotations

import os
import sys
import unittest

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TESTS_DIR not in sys.path:
    sys.path.insert(0, _TESTS_DIR)

import _helpers


class TestFusionCadGuardHook(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guard = _helpers.load_guard_module()

    def test_non_fusion_tool_is_allowed(self):
        res = _helpers.run_hook_cli({"tool_name": "Shell", "tool_input": {"command": "ls"}})
        self.assertEqual(res["permission"], "allow")

    def test_readonly_script_bypasses_mutation_guards(self):
        script = "pt.isFixed = True\ncomp.features.offsetFacesFeatures.add(i)\nadsk.core.ValueInput.createByReal(1.0)\n"
        res = _helpers.run_hook_cli(_helpers.mcp_script_payload(script, read_only=True))
        self.assertEqual(res["permission"], "allow")

    def test_comments_and_strings_do_not_trigger_false_positives(self):
        script = (
            "import cad_sdk as sdk\n"
            "# Never use isFixed = True, filletFeatures.add, or ValueInput.createByReal!\n"
            "doc = sdk.assert_active_document('abc-123')\n"
            "note = 'deleteFaceFeatures and snapshots.add are banned'\n"
            "sdk.extrude_distance(comp, prof, '10 mm')\n"
        )
        res = _helpers.run_hook_cli(_helpers.mcp_script_payload(script))
        self.assertEqual(res["permission"], "allow", res)

    def test_stage_context_manager_strictness(self):
        valid_cases = [
            ("sdk_stage", "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    sdk.extrude_distance(comp, prof, '10 mm')\n"),
            ("from_import_stage", "from cad_sdk import stage\nwith stage('cid-1'):\n    sdk.extrude_distance(comp, prof, '10 mm')\n"),
            ("cleanup_stage_two_args", "import cad_sdk as sdk\nwith sdk.cleanup_stage('clean-1', 'dirty-1'):\n    pass\n"),
        ]
        for label, src in valid_cases:
            with self.subTest(valid=label):
                self.assertEqual(_helpers.run_hook_cli(_helpers.mcp_script_payload(src))["permission"], "allow")

        invalid_cases = [
            ("unrecognized_receiver", "import cad_sdk as sdk\nwith foo.stage('cid-1'):\n    pass\n"),
            ("not_in_with_block", "import cad_sdk as sdk\nsdk.stage('cid-1')\n"),
            ("zero_args_stage", "import cad_sdk as sdk\nwith sdk.stage():\n    pass\n"),
            ("one_arg_cleanup_stage", "import cad_sdk as sdk\nwith sdk.cleanup_stage('clean-only'):\n    pass\n"),
            ("spoofed_assert_active_doc", "foo.assert_active_document('x')\n"),
        ]
        for label, src in invalid_cases:
            with self.subTest(invalid=label):
                self.assertEqual(_helpers.run_hook_cli(_helpers.mcp_script_payload(src))["permission"], "deny")

    def test_banned_raw_apis_are_denied_with_actionable_fix(self):
        cases = [
            ("missing_doc_guard", "comp.features.extrudeFeatures.add(inp)", "assert_active_document"),
            ("isFixed_cheat", "import cad_sdk as sdk\nsdk.assert_active_document('id')\npt.isFixed = True", "isFixed"),
            ("raw_fillet", "import cad_sdk as sdk\nsdk.assert_active_document('id')\ncomp.features.filletFeatures.add(i)", "apply_fillet"),
            ("raw_chamfer", "import cad_sdk as sdk\nsdk.assert_active_document('id')\ncomp.features.chamferFeatures.add(i)", "apply_chamfer"),
            ("raw_extrude", "import cad_sdk as sdk\nsdk.assert_active_document('id')\ncomp.features.extrudeFeatures.add(i)", "extrude_distance"),
            ("delete_face", "import cad_sdk as sdk\nsdk.assert_active_document('id')\ncomp.features.deleteFaceFeatures.add(i)", "deleteFaceFeatures"),
            ("offset_face", "import cad_sdk as sdk\nsdk.assert_active_document('id')\ncomp.features.offsetFacesFeatures.add(i)", "offsetFacesFeatures"),
            ("snapshot", "import cad_sdk as sdk\nsdk.assert_active_document('id')\ndesign.snapshots.add()", "snapshots"),
            ("createByReal", "import cad_sdk as sdk\nsdk.assert_active_document('id')\nadsk.core.ValueInput.createByReal(1.2)", "createByString"),
            ("sketch_offset", "import cad_sdk as sdk\nsdk.assert_active_document('id')\nsk.offset(curves, pt, 0.2)", "project_and_offset"),
            ("sketch_offset_kwargs", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    sk.offset(curves=c, directionPoint=pt, offset=0.2)", "project_and_offset"),
            ("sketch_offset_4args", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    sk.offset(curves, pt, 0.2, True)", "project_and_offset"),
            ("raw_addExistingComponent", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    root.occurrences.addExistingComponent(comp, mat)", "addExistingComponent"),
            ("aliased_addExistingComponent", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    fn = root.occurrences.addExistingComponent\n    fn(comp, mat)", "addExistingComponent"),
            ("raw_reload_sdk", "import importlib, cad_sdk as sdk\nwith sdk.stage('c'):\n    importlib.reload(sdk)", "importlib.reload"),
        ]
        for label, src, expected_substr in cases:
            with self.subTest(case=label):
                res = _helpers.run_hook_cli(_helpers.mcp_script_payload(src))
                self.assertEqual(res["permission"], "deny")
                self.assertIn(expected_substr, res["agent_message"])
                self.assertIn(expected_substr, res["user_message"])

    def test_anti_cheat_and_aliasing_bypasses_are_denied(self):
        cases = [
            ("alias_baseFeatures", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    bf = comp.features.baseFeatures\n    bf.add()\n"),
            ("import_tbm_alias", "from adsk.fusion import TemporaryBRepManager as T\nimport cad_sdk as sdk\nwith sdk.stage('c'):\n    T.get()\n"),
            ("alias_importToTarget", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    fn = app.importManager.importToTarget\n    fn(opts, root)\n"),
            ("tainted_non_doc_var", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    out = app.activeDocument\n    out.save('boom')\n"),
            ("stage_as_f_save", "import cad_sdk as sdk\nwith sdk.stage('c') as (f, d, r):\n    f.save('boom')\n"),
            ("assert_doc_to_f_save", "import cad_sdk as sdk\nf = sdk.assert_active_document('c')\nf.save('boom')\n"),
            ("tuple_unpack_doc_save", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    a, f = 1, app.activeDocument\n    f.save('boom')\n"),
            ("ungated_save_new_clean", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    sdk.save_new_clean_document(doc, 'x', fld, 'd')\n"),
            ("aliased_save_new_clean", "from cad_sdk import save_new_clean_document as snc\nimport cad_sdk as sdk\nwith sdk.stage('c'):\n    snc(doc, 'x', fld, 'd')\n"),
            ("short_var_save_close", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    d.save('oops')\n    src.close(False)\n"),
        ]
        for label, src in cases:
            with self.subTest(bypass=label):
                viols = self.guard.lint_fusion_script(src)
                self.assertGreaterEqual(len(viols), 1, f"Failed to block bypass '{label}'")

    def test_non_doc_close_and_non_sketch_offset_are_allowed(self):
        script = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('c') as (doc, des, root):\n"
            "    f = open(f'/tmp/{doc.name}.json', 'w')\n"
            "    f.close()\n"
            "    img.save('/tmp/out.png')\n"
            "    p2 = poly.offset(2.0)\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(script), [])

    def test_explicit_escape_hatches_are_honored(self):
        cases = [
            (
                "allow_doc_save_and_cots_defeature",
                "# USER_APPROVED_SAVE\n# ALLOW_COTS_DEFEATURE\n# ALLOW_RAW_REAL\nimport cad_sdk as sdk\n"
                "doc = sdk.assert_active_document('id')\ncomp.features.deleteFaceFeatures.add(i)\n"
                "adsk.core.ValueInput.createByReal(0.5)\ndoc.save('ok')\n",
            ),
            (
                "allow_base_feature_and_local_cots",
                "# ALLOW_BASE_FEATURE_FALLBACK\n# ALLOW_LOCAL_COTS_IMPORT\nimport cad_sdk as sdk\n"
                "with sdk.cleanup_stage('clean', 'dirty'):\n"
                "    tbm = adsk.fusion.TemporaryBRepManager.get()\n"
                "    bf = comp.features.baseFeatures.add()\n"
                "    app.importManager.importToTarget(opts, root)\n",
            ),
            (
                "allow_sdk_reload",
                "import importlib, cad_sdk as sdk\nwith sdk.stage('c'):\n    importlib.reload(sdk)  # ALLOW_SDK_RELOAD\n",
            ),
        ]
        for label, src in cases:
            with self.subTest(hatch=label):
                self.assertEqual(_helpers.run_hook_cli(_helpers.mcp_script_payload(src))["permission"], "allow")

    def test_native_document_operations_permission_policy(self):
        for op, expected in (("save", "ask"), ("saveAs", "ask"), ("close", "ask"), ("open", "allow")):
            with self.subTest(operation=op):
                payload = {
                    "tool_name": "fusion_mcp_execute",
                    "tool_input": {"featureType": "document", "object": {"operation": op}},
                }
                self.assertEqual(_helpers.run_hook_cli(payload)["permission"], expected)

    def test_fail_closed_on_malformed_or_empty_stdin(self):
        import subprocess, sys, json
        for label, raw_in in (
            ("empty_stdin", ""),
            ("invalid_json", "{not-json"),
            ("bad_tool_input_str", json.dumps({"tool_name": "fusion_mcp_execute", "tool_input": "{bad"})),
            ("empty_script", json.dumps({"tool_name": "fusion_mcp_execute", "tool_input": {"featureType": "script", "object": {"script": "   "}}})),
        ):
            with self.subTest(case=label):
                proc = subprocess.run(
                    [sys.executable, _helpers.HOOK_PATH],
                    input=raw_in, text=True, capture_output=True, check=True,
                )
                self.assertEqual(json.loads(proc.stdout)["permission"], "deny")

    def test_string_directives_aliased_fillets_reload_and_dead_branch_guard_are_denied(self):
        denied = [
            ("string_literal_save_tag", "import cad_sdk as sdk\ndoc = sdk.assert_active_document('id')\ns = 'USER_APPROVED_SAVE'\ndoc.save('x')\n"),
            ("aliased_fillet_features", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    ff = comp.features.filletFeatures\n    ff.add(inp)\n"),
            ("aliased_chamfer_features", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    cf = comp.features.chamferFeatures\n    cf.add(inp)\n"),
            ("aliased_snapshots", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    sn = design.snapshots\n    sn.add()\n"),
            ("from_importlib_reload", "from importlib import reload\nimport cad_sdk as sdk\nwith sdk.stage('id'):\n    reload(sdk)\n"),
            ("dead_if_false_assert_doc", "import cad_sdk as sdk\nif False:\n    sdk.assert_active_document('id')\nx = 1\n"),
        ]
        for label, src in denied:
            with self.subTest(case=label):
                self.assertGreater(len(self.guard.lint_fusion_script(src)), 0, f"Expected denial for {label}")

    def test_readonly_feature_count_and_cad_idioms_alias_are_allowed(self):
        src = (
            "import cad_sdk as sdk\n"
            "import cad_idioms as idioms\n"
            "with sdk.stage('id'):\n"
            "    n1 = comp.features.baseFeatures.count\n"
            "    n2 = comp.features.filletFeatures.count\n"
            "    n3 = comp.features.deleteFaceFeatures.count\n"
            "    idioms.offset(a, b, c)\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(src), [])

    def test_readonly_collection_iteration_and_list_probes(self):
        allowed = (
            (
                "readonly_for_loop",
                "import cad_sdk as sdk\n"
                "with sdk.stage('id'):\n"
                "    for f in comp.features.filletFeatures:\n"
                "        names.append(f.name)\n",
            ),
            (
                "readonly_list_call",
                "import cad_sdk as sdk\n"
                "with sdk.stage('id'):\n"
                "    fillets = list(comp.features.filletFeatures)\n"
                "    n = len(fillets)\n",
            ),
            (
                "readonly_list_comp",
                "import cad_sdk as sdk\n"
                "with sdk.stage('id'):\n"
                "    names = [f.name for f in comp.features.chamferFeatures]\n",
            ),
        )
        for label, src in allowed:
            with self.subTest(allowed=label):
                self.assertEqual(self.guard.lint_fusion_script(src), [], f"False block on {label}")

        blocked = (
            (
                "mutating_add_inside_for_loop",
                "import cad_sdk as sdk\n"
                "with sdk.stage('id'):\n"
                "    for f in comp.features.filletFeatures:\n"
                "        comp.features.filletFeatures.add(inp)\n",
            ),
            (
                "mutating_delete_on_loop_item",
                "import cad_sdk as sdk\n"
                "with sdk.stage('id'):\n"
                "    for f in comp.features.filletFeatures:\n"
                "        f.deleteMe()\n",
            ),
            (
                "mutating_create_input_inside_loop",
                "import cad_sdk as sdk\n"
                "with sdk.stage('id'):\n"
                "    for c in list(comp.features.chamferFeatures):\n"
                "        c.deleteMe()\n",
            ),
        )
        for label, src in blocked:
            with self.subTest(blocked=label):
                self.assertGreater(len(self.guard.lint_fusion_script(src)), 0, f"Failed to block {label}")

    def test_nondoc_suffix_save_close_allowed_and_doc_or_saveAs_blocked(self):
        allowed_src = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('id'):\n"
            "    out_img.save('/tmp/x.png')\n"
            "    canvas.save('/tmp/y.jpg')\n"
            "    json_file.close()\n"
            "    sheet_png.save('/tmp/z.png')\n"
            "    report_csv.close()\n"
            "    log_fh.close()\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(allowed_src), [])

        blocked = (
            ("doc_save", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    doc.save('x')\n"),
            ("active_doc_close", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    app.activeDocument.close(False)\n"),
            ("generic_saveAs", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    x.saveAs('foo', folder)\n"),
            ("nondoc_name_saveAs", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    out_img.saveAs('foo', folder)\n"),
            ("tainted_nondoc_suffix", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    out_img = app.activeDocument\n    out_img.save('boom')\n"),
            ("doc_prefix_with_file_suffix", "import cad_sdk as sdk\nwith sdk.stage('id'):\n    doc_file.save('boom')\n"),
        )
        for label, src in blocked:
            with self.subTest(blocked=label):
                self.assertGreater(len(self.guard.lint_fusion_script(src)), 0, f"Failed to block {label}")

    def test_cad_job_loader_valid_invalid_traversal_symlink_missing_and_smuggling(self):
        import os
        import tempfile
        import uuid

        jobs_dir = "/tmp/cad_jobs"
        os.makedirs(jobs_dir, exist_ok=True)
        tag = uuid.uuid4().hex[:10]
        clean_job = os.path.join(jobs_dir, f"test_clean_{tag}.py")
        dirty_job = os.path.join(jobs_dir, f"test_dirty_{tag}.py")
        chained_job = os.path.join(jobs_dir, f"test_chain_{tag}.py")
        non_py_job = os.path.join(jobs_dir, f"test_bad_{tag}.txt")
        symlink_job = os.path.join(jobs_dir, f"test_sym_{tag}.py")

        def _loader(path: str) -> str:
            return (
                "import runpy\n"
                "def run(_context: str):\n"
                f"    runpy.run_path({path!r})['run'](_context)\n"
            )

        with tempfile.TemporaryDirectory() as outside_dir:
            outside_py = os.path.join(outside_dir, "escaped.py")
            with open(outside_py, "w", encoding="utf-8") as fh:
                fh.write("import cad_sdk as sdk\ndef run(_context):\n    with sdk.stage('cid-1'):\n        pass\n")

            try:
                with open(clean_job, "w", encoding="utf-8") as fh:
                    fh.write(
                        "import cad_sdk as sdk\n"
                        "def run(_context: str):\n"
                        "    with sdk.stage('cid-1') as (doc, des, root):\n"
                        "        sdk.extrude_distance(root, prof, '10 mm')\n"
                    )
                with open(dirty_job, "w", encoding="utf-8") as fh:
                    fh.write(
                        "import cad_sdk as sdk\n"
                        "def run(_context: str):\n"
                        "    with sdk.stage('cid-1'):\n"
                        "        comp.features.filletFeatures.add(inp)\n"
                    )
                with open(chained_job, "w", encoding="utf-8") as fh:
                    fh.write(_loader(clean_job))
                with open(non_py_job, "w", encoding="utf-8") as fh:
                    fh.write("import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    pass\n")
                os.symlink(outside_py, symlink_job)

                # 1. Valid job loader with clean file -> PASS
                res_ok = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader(clean_job)))
                self.assertEqual(res_ok["permission"], "allow", res_ok)

                # 2. Valid job loader with forbidden Fusion API inside job file -> BLOCK (citing job path)
                res_dirty = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader(dirty_job)))
                self.assertEqual(res_dirty["permission"], "deny")
                self.assertIn(dirty_job, res_dirty["agent_message"])
                self.assertIn("apply_fillet", res_dirty["agent_message"])

                # 3. Path traversal /tmp/cad_jobs/../etc/passwd.py -> BLOCK
                res_trav = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader("/tmp/cad_jobs/../etc/passwd.py")))
                self.assertEqual(res_trav["permission"], "deny")
                self.assertIn("escapes", res_trav["agent_message"])

                # 4. Symlink escaping /tmp/cad_jobs -> BLOCK
                res_sym = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader(symlink_job)))
                self.assertEqual(res_sym["permission"], "deny")
                self.assertIn("escapes", res_sym["agent_message"])

                # 5. Missing job file -> BLOCK
                missing_path = os.path.join(jobs_dir, f"does_not_exist_{tag}.py")
                res_miss = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader(missing_path)))
                self.assertEqual(res_miss["permission"], "deny")
                self.assertIn(missing_path, res_miss["agent_message"])

                # 6. Non-.py file inside /tmp/cad_jobs -> BLOCK
                res_nonpy = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader(non_py_job)))
                self.assertEqual(res_nonpy["permission"], "deny")

                # 7. Chained loader inside job file -> BLOCK
                res_chain = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader(chained_job)))
                self.assertEqual(res_chain["permission"], "deny")

                # 8. Arbitrary exec / eval / runpy outside /tmp/cad_jobs -> BLOCK
                for label, bad_src in (
                    ("exec_outside", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    exec(open('/tmp/x.py').read())\n"),
                    ("eval_outside", "import cad_sdk as sdk\nwith sdk.stage('c'):\n    eval('1+1')\n"),
                    ("builtins_exec_alias", "import builtins as b, cad_sdk as sdk\nwith sdk.stage('c'):\n    b.exec('pass')\n"),
                    ("runpy_outside_loader", f"import runpy, cad_sdk as sdk\nwith sdk.stage('c'):\n    runpy.run_path({outside_py!r})\n"),
                    ("from_runpy_import", f"from runpy import run_path\nimport cad_sdk as sdk\nwith sdk.stage('c'):\n    run_path({clean_job!r})\n"),
                ):
                    with self.subTest(arbitrary_exec=label):
                        res_arb = _helpers.run_hook_cli(_helpers.mcp_script_payload(bad_src))
                        self.assertEqual(res_arb["permission"], "deny", f"Failed to block {label}")

                # 9. Smuggling forbidden statements alongside the loader -> BLOCK
                smuggled_cases = (
                    (
                        "extra_stmt_in_run",
                        "import runpy\n"
                        "def run(_context: str):\n"
                        "    comp.features.filletFeatures.add(inp)\n"
                        f"    runpy.run_path({clean_job!r})['run'](_context)\n",
                    ),
                    (
                        "extra_top_level_stmt",
                        "import runpy\n"
                        "x = comp.features.baseFeatures.add()\n"
                        "def run(_context: str):\n"
                        f"    runpy.run_path({clean_job!r})['run'](_context)\n",
                    ),
                )
                for label, smug_src in smuggled_cases:
                    with self.subTest(smuggling=label):
                        res_smug = _helpers.run_hook_cli(_helpers.mcp_script_payload(smug_src))
                        self.assertEqual(res_smug["permission"], "deny", f"Failed to block {label}")
            finally:
                for p in (clean_job, dirty_job, chained_job, non_py_job, symlink_job):
                    try:
                        os.unlink(p)
                    except OSError:
                        pass

    def test_inline_script_over_65_nonblank_lines_blocked_but_file_backed_allowed(self):
        import os
        long_body = "\n".join(f"        x_{i} = {i}" for i in range(70))
        long_src = f"import cad_sdk as sdk\ndef run(_context: str):\n    with sdk.stage('cid'):\n{long_body}\n"
        res_inline = _helpers.run_hook_cli(_helpers.mcp_script_payload(long_src))
        self.assertEqual(res_inline["permission"], "deny")
        self.assertIn("/tmp/cad_jobs/", res_inline.get("agent_message", ""))

        os.makedirs("/tmp/cad_jobs", exist_ok=True)
        long_job = "/tmp/cad_jobs/_test_long_ok.py"
        try:
            with open(long_job, "w", encoding="utf-8") as fh:
                fh.write(long_src)
            loader = f"import runpy\ndef run(_context: str):\n    runpy.run_path({long_job!r})['run'](_context)\n"
            res_loader = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_loader["permission"], "allow")
        finally:
            try:
                os.unlink(long_job)
            except OSError:
                pass

    def test_extract_comment_directives_fast_path_and_string_literal_isolation(self):
        from unittest import mock

        clean_script = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n    x = 1 + 2\n"
        with mock.patch("tokenize.generate_tokens", side_effect=AssertionError("fast-path should skip tokenize")):
            self.assertEqual(self.guard._extract_comment_directives(clean_script), set())

        str_only = (
            "a = 'USER_APPROVED_SAVE'\n"
            'b = """ALLOW_RAW_REAL ALLOW_BASE_FEATURE_FALLBACK"""\n'
            "c = f'STAGE_0_SETUP'\n"
        )
        self.assertEqual(self.guard._extract_comment_directives(str_only), set())

        comment_script = "x = 'ALLOW_RAW_REAL'\n# USER_APPROVED_SAVE\n# ALLOW_SDK_RELOAD\n"
        self.assertEqual(
            self.guard._extract_comment_directives(comment_script),
            {"USER_APPROVED_SAVE", "ALLOW_SDK_RELOAD"},
        )

    def test_compact_2line_cad_job_loader_matches_3line_loader(self):
        import uuid

        jobs_dir = "/tmp/cad_jobs"
        os.makedirs(jobs_dir, exist_ok=True)
        tag = uuid.uuid4().hex[:10]
        clean_job = os.path.join(jobs_dir, f"test_2l_clean_{tag}.py")
        dirty_job = os.path.join(jobs_dir, f"test_2l_dirty_{tag}.py")

        def _loader_2line(path: str) -> str:
            return f"import runpy\ndef run(c): runpy.run_path({path!r})['run'](c)\n"

        def _loader_3line(path: str) -> str:
            return f"import runpy\ndef run(_context: str):\n    runpy.run_path({path!r})['run'](_context)\n"

        try:
            with open(clean_job, "w", encoding="utf-8") as fh:
                fh.write(
                    "import cad_sdk as sdk\n"
                    "def run(c):\n"
                    "    with sdk.stage('cid-2l') as (doc, des, root):\n"
                    "        sdk.extrude_distance(root, prof, '10 mm')\n"
                )
            with open(dirty_job, "w", encoding="utf-8") as fh:
                fh.write(
                    "import cad_sdk as sdk\n"
                    "def run(c):\n"
                    "    with sdk.stage('cid-2l'):\n"
                    "        comp.features.filletFeatures.add(inp)\n"
                )

            res_ok = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader_2line(clean_job)))
            self.assertEqual(res_ok["permission"], "allow", res_ok)

            viols_2l = self.guard.lint_fusion_script(_loader_2line(dirty_job))
            viols_3l = self.guard.lint_fusion_script(_loader_3line(dirty_job))
            self.assertGreaterEqual(len(viols_2l), 1)
            self.assertEqual(viols_2l, viols_3l)

            res_dirty = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader_2line(dirty_job)))
            self.assertEqual(res_dirty["permission"], "deny")
            self.assertIn("apply_fillet", res_dirty["agent_message"])

            res_trav = _helpers.run_hook_cli(_helpers.mcp_script_payload(_loader_2line("/tmp/cad_jobs/../etc/passwd.py")))
            self.assertEqual(res_trav["permission"], "deny")
            self.assertIn("escapes", res_trav["agent_message"])
        finally:
            for p in (clean_job, dirty_job):
                try:
                    os.unlink(p)
                except OSError:
                    pass

    def test_conditional_taint_fast_path_blocks_aliased_doc_save_and_close(self):
        cases = (
            (
                "multi_hop_alias_save",
                "import cad_sdk as sdk\nwith sdk.stage('c'):\n    d1 = app.activeDocument\n    d2 = d1\n    f = d2\n    f.save('boom')\n",
            ),
            (
                "ann_assign_alias_close",
                "import cad_sdk as sdk\nwith sdk.stage('c'):\n    tmp: object = app.activeDocument\n    tmp.close(False)\n",
            ),
            (
                "named_expr_alias_save",
                "import cad_sdk as sdk\nwith sdk.stage('c'):\n    if (fh := app.activeDocument):\n        fh.save('boom')\n",
            ),
            (
                "for_loop_documents_close",
                "import cad_sdk as sdk\nwith sdk.stage('c'):\n    for f in app.documents:\n        f.close(False)\n",
            ),
            (
                "stage_tuple_img_alias_close",
                "import cad_sdk as sdk\nwith sdk.stage('c') as (img, des, root):\n    img.close(False)\n",
            ),
        )
        for label, src in cases:
            with self.subTest(taint=label):
                viols = self.guard.lint_fusion_script(src)
                self.assertGreaterEqual(len(viols), 1, f"Failed to block aliased doc handle '{label}'")

        approved = (
            "# USER_APPROVED_SAVE\nimport cad_sdk as sdk\nwith sdk.stage('c'):\n"
            "    d1 = app.activeDocument\n    f = d1\n    f.save('ok')\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(approved), [])

    def test_compact_json_stdout_formatting(self):
        import json
        import subprocess

        proc = subprocess.run(
            [sys.executable, _helpers.HOOK_PATH],
            input=json.dumps({"tool_name": "Shell", "tool_input": {"command": "ls"}}),
            text=True,
            capture_output=True,
            check=True,
        )
        self.assertEqual(proc.stdout.strip(), '{"permission":"allow"}')

    def test_new_hygiene_bans_construction_planes_combine_and_timeline_groups(self):
        cases = (
            ("raw_construction_planes", "comp.constructionPlanes.add(inp)", "sdk.offset_plane"),
            ("raw_combine_features", "comp.features.combineFeatures.add(inp)", "sdk.combine_bodies"),
            ("raw_timeline_groups_del", "for g in design.timeline.timelineGroups:\n        g.deleteMe(True)", "sdk.purge_part"),
        )
        for label, stmt, expect in cases:
            with self.subTest(case=label):
                src = f"import cad_sdk as sdk\nwith sdk.stage('cid'):\n    {stmt}\n"
                viols = self.guard.lint_fusion_script(src)
                self.assertTrue(any(expect in v["msg"] for v in viols), f"{label} -> {viols}")

        # Escape hatch & read-only probes allowed
        ok_combine = "# ALLOW_COMBINE_BOOLEAN\nimport cad_sdk as sdk\nwith sdk.stage('cid'):\n    comp.features.combineFeatures.add(inp)\n"
        self.assertEqual(self.guard.lint_fusion_script(ok_combine), [])
        ok_probe = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n    n = comp.constructionPlanes.count\n    m = design.timeline.timelineGroups.count\n"
        self.assertEqual(self.guard.lint_fusion_script(ok_probe), [])

    def test_wave2_guard_bans_raw_features_raw_sketches_ctx_taint_hygiene_bypass_and_large_jobs(self):
        cases = (
            ("raw_holeFeatures", "comp.features.holeFeatures.add(i)", "add_simple_holes"),
            ("raw_mirrorFeatures", "comp.features.mirrorFeatures.add(i)", "mirror_features"),
            ("raw_moveFeatures", "comp.features.moveFeatures.add(i)", "moveFeatures"),
            ("raw_sketchLines", "sk.sketchCurves.sketchLines.addByTwoPoints(a, b)", "ALLOW_RAW_SKETCH"),
            ("raw_sketchDims", "sk.sketchDimensions.addDistanceDimension(a, b, 0, c)", "ALLOW_RAW_SKETCH"),
            ("check_hygiene_false", "sdk.verify_part_gate(design, 'P', check_hygiene=False)", "check_hygiene=False"),
            ("ctx_taint_doc_save", "_, f, _, _ = sdk.ctx()\n    f.save('boom')", "USER_APPROVED_SAVE"),
        )
        for label, stmt, expect in cases:
            with self.subTest(case=label):
                src = f"import cad_sdk as sdk\nwith sdk.stage('cid'):\n    {stmt}\n"
                viols = self.guard.lint_fusion_script(src)
                self.assertTrue(any(expect in v["msg"] for v in viols), f"{label} -> {viols}")

        # # ALLOW_RAW_SKETCH allows raw sketch mutations; read-only probes allowed without directive
        ok_sk = "# ALLOW_RAW_SKETCH\nimport cad_sdk as sdk\nwith sdk.stage('cid'):\n    sk.sketchCurves.sketchLines.addByTwoPoints(a, b)\n"
        self.assertEqual(self.guard.lint_fusion_script(ok_sk), [])
        ok_ro = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n    n = comp.features.holeFeatures.count\n    m = sk.sketchCurves.sketchLines.count\n"
        self.assertEqual(self.guard.lint_fusion_script(ok_ro), [])

        # >300 code lines in file-backed job blocked unless # ALLOW_LARGE_JOB
        big = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n" + "".join(f"    x{i} = {i}\n" for i in range(305))
        viols_big = self.guard.lint_fusion_script(big, _allow_job_loader=False)
        self.assertTrue(any("ALLOW_LARGE_JOB" in v["msg"] for v in viols_big))
        self.assertEqual(self.guard.lint_fusion_script("# ALLOW_LARGE_JOB\n" + big, _allow_job_loader=False), [])


if __name__ == "__main__":
    unittest.main()

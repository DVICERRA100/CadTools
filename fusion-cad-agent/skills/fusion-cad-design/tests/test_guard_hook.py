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
        # Genuine readOnly inspection (e.g., TemporaryBRepManager, ValueInput.createByReal, benign Python) is allowed,
        # while runtime escape hatches (e.g. executeTextCommand, doc.save, writes outside allowed /tmp/cad_* roots) are blocked.
        script_ok = (
            "tbm = adsk.fusion.TemporaryBRepManager.get()\n"
            "v = adsk.core.ValueInput.createByReal(1.0)\n"
            "inp.areCoincidentFacesIncluded = True\n"
        )
        res_ok = _helpers.run_hook_cli(_helpers.mcp_script_payload(script_ok, read_only=True))
        self.assertEqual(res_ok["permission"], "allow", res_ok)

        script_bad = "app.executeTextCommand('TextCommands.List')\ndoc.save('x')\n"
        res_bad = _helpers.run_hook_cli(_helpers.mcp_script_payload(script_bad, read_only=True))
        self.assertEqual(res_bad["permission"], "deny", res_bad)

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

    def test_readonly_feature_count_and_sdk_alias_are_allowed(self):
        src = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('id'):\n"
            "    n1 = comp.features.baseFeatures.count\n"
            "    n2 = comp.features.filletFeatures.count\n"
            "    n3 = comp.features.deleteFaceFeatures.count\n"
            "    sdk.offset_plane(a, b, c)\n"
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

    def test_inline_script_over_200_nonblank_lines_blocked_but_medium_and_file_backed_allowed(self):
        import os
        # 1. Medium 100-line inline script is now allowed without runpy ceremony
        med_body = "\n".join(f"        x_{i} = {i}" for i in range(95))
        med_src = f"import cad_sdk as sdk\ndef run(_context: str):\n    with sdk.stage('cid'):\n{med_body}\n"
        res_med = _helpers.run_hook_cli(_helpers.mcp_script_payload(med_src))
        self.assertEqual(res_med["permission"], "allow", res_med)

        # 2. >200 non-blank lines inline is still directed to /tmp/cad_jobs/
        long_body = "\n".join(f"        x_{i} = {i}" for i in range(205))
        long_src = f"import cad_sdk as sdk\ndef run(_context: str):\n    with sdk.stage('cid'):\n{long_body}\n"
        res_inline = _helpers.run_hook_cli(_helpers.mcp_script_payload(long_src))
        self.assertEqual(res_inline["permission"], "deny")
        self.assertIn("/tmp/cad_jobs/", res_inline.get("agent_message", ""))

        os.makedirs("/tmp/cad_jobs", exist_ok=True)
        long_job = "/tmp/cad_jobs/_test_long_ok.py"
        try:
            with open(long_job, "w", encoding="utf-8") as fh:
                fh.write(long_src)
            for label, loader in (
                ("canonical", f"import runpy\ndef run(_context: str):\n    runpy.run_path({long_job!r})['run'](_context)\n"),
                ("from_import", f"from runpy import run_path\ndef run(_c):\n    return run_path({long_job!r})['run'](_c)\n"),
                ("two_step_ns", f'"""Run job."""\nimport runpy\ndef run(_c):\n    ns = runpy.run_path({long_job!r})\n    return ns["run"](_c)\n'),
            ):
                with self.subTest(loader=label):
                    res_loader = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
                    self.assertEqual(res_loader["permission"], "allow", res_loader)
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

    def test_banned_feature_messages_recommend_real_sdk_methods(self):
        import re
        import cad_sdk

        cases = (
            ("revolveFeatures", "comp.features.revolveFeatures.add(i)", "sdk.revolve_profile", "revolve_angle"),
            ("shellFeatures", "comp.features.shellFeatures.add(i)", "sdk.shell_body", "apply_shell"),
            (
                "circularPatternFeatures",
                "comp.features.circularPatternFeatures.add(i)",
                "sdk.circular_pattern_features",
                "sdk.circular_pattern(",
            ),
        )
        for label, stmt, expect_real, forbid_phantom in cases:
            with self.subTest(feature=label):
                src = f"import cad_sdk as sdk\nwith sdk.stage('cid'):\n    {stmt}\n"
                res = _helpers.run_hook_cli(_helpers.mcp_script_payload(src))
                self.assertEqual(res["permission"], "deny")
                self.assertIn(expect_real, res["agent_message"])
                self.assertNotIn(forbid_phantom, res["agent_message"])

        # Every `sdk.<symbol>` referenced in `_BANNED_ATTRS` messages must exist on live `cad_sdk`
        for attr, (_tag, _probe, msg) in self.guard._BANNED_ATTRS.items():
            for sym in re.findall(r"sdk\.([A-Za-z_]\w*)", msg):
                with self.subTest(attr=attr, sdk_symbol=sym):
                    self.assertTrue(
                        hasattr(cad_sdk, sym),
                        f"_BANNED_ATTRS[{attr!r}] recommends non-existent `sdk.{sym}`",
                    )

    def test_thin_wave_runner_importing_clean_pure_data_specs_is_allowed(self):
        import shutil
        import uuid

        jobs_dir = "/tmp/cad_jobs"
        os.makedirs(jobs_dir, exist_ok=True)
        tag = uuid.uuid4().hex[:10]
        spec_a_name = f"spec_part_a_{tag}"
        pkg_name = f"parts_{tag}"
        spec_a_path = os.path.join(jobs_dir, f"{spec_a_name}.py")
        pkg_dir = os.path.join(jobs_dir, pkg_name)
        runner_path = os.path.join(jobs_dir, f"wave1_runner_{tag}.py")

        try:
            os.makedirs(pkg_dir, exist_ok=True)
            # Pure-data spec module (even >300 data lines, no sdk.stage inside spec)
            segs = ",\n".join(f"    ['L', {i}, 0, {i + 1}, 0]" for i in range(320))
            with open(spec_a_path, "w", encoding="utf-8") as fh:
                fh.write(
                    "import cad_sdk as sdk\n"
                    f"SEGS = [\n{segs}\n]\n"
                    "SPEC = {\n"
                    "    'name': 'Housing',\n"
                    "    'material': {'name': ['PA6-CF'], 'density_g_cm3': 1.15},\n"
                    "    'ops': [{'op': 'extrude', 'name': 'EXT_Base', 'plane': 'xy', 'distance': 't', 'shape': sdk.Loop2D(SEGS)}],\n"
                    "}\n"
                )
            with open(os.path.join(pkg_dir, "__init__.py"), "w", encoding="utf-8") as fh:
                fh.write("# Pure-data parts package\n")
            with open(os.path.join(pkg_dir, "spec_part_b.py"), "w", encoding="utf-8") as fh:
                fh.write(
                    "import shape2d as s2\n"
                    "SPEC = {\n"
                    "    'name': 'Bracket',\n"
                    "    'ops': [{'op': 'extrude', 'name': 'EXT_B', 'plane': 'xz', 'distance': '4 mm', 'shape': s2.Rect(0, 0, 20, 10)}],\n"
                    "}\n"
                )

            runner_src = (
                "import sys\n"
                f"sys.path.insert(0, {jobs_dir!r})\n"
                "import cad_sdk as sdk\n"
                "import cad_compiler\n"
                f"import {spec_a_name} as spec_a\n"
                f"from {pkg_name} import spec_part_b\n"
                "def run(_c):\n"
                "    with sdk.cleanup_stage('clean-1', 'dirty-1') as (doc, design, root):\n"
                "        res = cad_compiler.compile_part(\n"
                "            root, spec_a.SPEC, packet_path='/tmp/pkt.json', check_global=False\n"
                "        )\n"
                "        sdk.emit(res)\n"
            )
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(runner_src)

            loader = f"import runpy\ndef run(c): runpy.run_path({runner_path!r})['run'](c)\n"
            res_loader = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_loader["permission"], "allow", res_loader)

            res_inline = _helpers.run_hook_cli(_helpers.mcp_script_payload(runner_src))
            self.assertEqual(res_inline["permission"], "allow", res_inline)

            # Thin Stage-3 COTS wave-runner calling rehydrate_cots_manifest + anchor_rehydrated_cots(mode='rigid_group')
            cots_runner = (
                "import cad_sdk as sdk\n"
                "def run(_c):\n"
                "    with sdk.cleanup_stage('clean-1', 'dirty-1') as (doc, design, root):\n"
                "        cots = sdk.rehydrate_cots_manifest(root, [], deduplicate=True, suppress_viewport=True)\n"
                "        anc = sdk.anchor_rehydrated_cots(root, cots['occurrences'], mode='rigid_group')\n"
                "        sdk.emit({'cots': cots['inserted_count'], 'anc': anc})\n"
            )
            res_cots = _helpers.run_hook_cli(_helpers.mcp_script_payload(cots_runner))
            self.assertEqual(res_cots["permission"], "allow", res_cots)
        finally:
            for p in (spec_a_path, runner_path):
                try:
                    os.unlink(p)
                except OSError:
                    pass
            shutil.rmtree(pkg_dir, ignore_errors=True)

    def test_wave_runner_importing_smuggled_spec_module_is_denied(self):
        import shutil
        import tempfile
        import uuid

        jobs_dir = "/tmp/cad_jobs"
        os.makedirs(jobs_dir, exist_ok=True)
        tag = uuid.uuid4().hex[:10]
        pkg_name = f"smug_pkg_{tag}"
        pkg_dir = os.path.join(jobs_dir, pkg_name)
        runner_path = os.path.join(jobs_dir, f"wave_smug_{tag}.py")
        cleanup_files = [runner_path]

        smuggled_specs = (
            ("raw_extrude", "def _bad(comp, ctx):\n    comp.features.extrudeFeatures.add(i)\nSPEC = {'name': 'X', 'ops': [{'fn': _bad}]}\n"),
            ("doc_save", "def _bad(comp, ctx):\n    doc.save('smuggled')\nSPEC = {'name': 'X', 'ops': []}\n"),
            ("doc_save_with_directive_in_spec", "# USER_APPROVED_SAVE\ndef _bad(comp, ctx):\n    doc.save('smuggled')\nSPEC = {'name': 'X', 'ops': []}\n"),
            ("dirty_doc_access", "import adsk.core\ndef _bad(comp, ctx):\n    d = adsk.core.Application.get().activeDocument\n    d.name\nSPEC = {'name': 'X', 'ops': []}\n"),
            ("hygiene_bypass", "import cad_sdk as sdk\ndef _bad(comp, ctx):\n    sdk.verify_part_gate(design, 'X', check_hygiene=False)\nSPEC = {'name': 'X', 'ops': []}\n"),
            ("base_feature_cheat", "def _bad(comp, ctx):\n    comp.features.baseFeatures.add()\nSPEC = {'name': 'X', 'ops': []}\n"),
            ("raw_sketch_lines", "def _bad(comp, ctx):\n    sk.sketchCurves.sketchLines.addByTwoPoints(a, b)\nSPEC = {'name': 'X', 'ops': []}\n"),
        )

        with tempfile.TemporaryDirectory() as outside_dir:
            outside_spec = os.path.join(outside_dir, "escaped_spec.py")
            with open(outside_spec, "w", encoding="utf-8") as fh:
                fh.write("SPEC = {'name': 'Escaped', 'ops': []}\n")

            try:
                for label, spec_src in smuggled_specs:
                    mod_name = f"bad_spec_{label}_{tag}"
                    mod_path = os.path.join(jobs_dir, f"{mod_name}.py")
                    cleanup_files.append(mod_path)
                    with open(mod_path, "w", encoding="utf-8") as fh:
                        fh.write(spec_src)

                    runner_src = (
                        "import sys\n"
                        f"sys.path.insert(0, {jobs_dir!r})\n"
                        "import cad_sdk as sdk, cad_compiler\n"
                        f"import {mod_name}\n"
                        "def run(_c):\n"
                        "    with sdk.cleanup_stage('clean-1', 'dirty-1') as (doc, design, root):\n"
                        f"        sdk.emit(cad_compiler.compile_part(root, {mod_name}.SPEC))\n"
                    )
                    with open(runner_path, "w", encoding="utf-8") as fh:
                        fh.write(runner_src)
                    loader = f"import runpy\ndef run(c): runpy.run_path({runner_path!r})['run'](c)\n"

                    with self.subTest(loader_smuggle=label):
                        res = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
                        self.assertEqual(res["permission"], "deny", f"Failed to block loader smuggling '{label}'")
                        self.assertIn(mod_path, res["agent_message"])

                    with self.subTest(inline_smuggle=label):
                        res_in = _helpers.run_hook_cli(_helpers.mcp_script_payload(runner_src))
                        self.assertEqual(res_in["permission"], "deny", f"Failed to block inline smuggling '{label}'")

                # Package __init__.py smuggling
                os.makedirs(pkg_dir, exist_ok=True)
                with open(os.path.join(pkg_dir, "__init__.py"), "w", encoding="utf-8") as fh:
                    fh.write("comp.features.filletFeatures.add(inp)\n")
                with open(os.path.join(pkg_dir, "clean_part.py"), "w", encoding="utf-8") as fh:
                    fh.write("SPEC = {'name': 'Clean', 'ops': []}\n")
                pkg_runner = (
                    "import sys\n"
                    f"sys.path.insert(0, {jobs_dir!r})\n"
                    "import cad_sdk as sdk, cad_compiler\n"
                    f"from {pkg_name} import clean_part\n"
                    "def run(_c):\n"
                    "    with sdk.cleanup_stage('clean-1', 'dirty-1') as (doc, design, root):\n"
                    "        sdk.emit(cad_compiler.compile_part(root, clean_part.SPEC))\n"
                )
                with self.subTest(smuggle="package_init"):
                    res_pkg = _helpers.run_hook_cli(_helpers.mcp_script_payload(pkg_runner))
                    self.assertEqual(res_pkg["permission"], "deny")

                # Transitive import smuggling (runner -> mod_a -> mod_b_evil)
                mod_b = f"trans_b_{tag}"
                mod_a = f"trans_a_{tag}"
                for mp, src in (
                    (os.path.join(jobs_dir, f"{mod_b}.py"), "comp.features.extrudeFeatures.add(i)\nVAL = 1\n"),
                    (os.path.join(jobs_dir, f"{mod_a}.py"), f"import {mod_b}\nSPEC = {{'name': 'T', 'ops': []}}\n"),
                ):
                    cleanup_files.append(mp)
                    with open(mp, "w", encoding="utf-8") as fh:
                        fh.write(src)
                trans_runner = (
                    "import sys\n"
                    f"sys.path.insert(0, {jobs_dir!r})\n"
                    "import cad_sdk as sdk, cad_compiler\n"
                    f"import {mod_a}\n"
                    "def run(_c):\n"
                    "    with sdk.cleanup_stage('clean-1', 'dirty-1') as (doc, design, root):\n"
                    f"        sdk.emit(cad_compiler.compile_part(root, {mod_a}.SPEC))\n"
                )
                with self.subTest(smuggle="transitive_import"):
                    res_tr = _helpers.run_hook_cli(_helpers.mcp_script_payload(trans_runner))
                    self.assertEqual(res_tr["permission"], "deny")

                # Symlink escape inside /tmp/cad_jobs
                sym_mod = f"sym_spec_{tag}"
                sym_path = os.path.join(jobs_dir, f"{sym_mod}.py")
                cleanup_files.append(sym_path)
                os.symlink(outside_spec, sym_path)
                sym_runner = (
                    "import sys\n"
                    f"sys.path.insert(0, {jobs_dir!r})\n"
                    "import cad_sdk as sdk, cad_compiler\n"
                    f"import {sym_mod}\n"
                    "def run(_c):\n"
                    "    with sdk.cleanup_stage('clean-1', 'dirty-1') as (doc, design, root):\n"
                    f"        sdk.emit(cad_compiler.compile_part(root, {sym_mod}.SPEC))\n"
                )
                with self.subTest(smuggle="symlink_escape"):
                    res_sym = _helpers.run_hook_cli(_helpers.mcp_script_payload(sym_runner))
                    self.assertEqual(res_sym["permission"], "deny")

                # Dynamic import smuggling (__import__ / importlib.import_module)
                for label, dyn_stmt in (
                    ("dunder_import", "m = __import__('evil_mod')"),
                    ("dynamic_import_module", "import importlib\n    name = 'evil'\n    m = importlib.import_module(name)"),
                ):
                    dyn_runner = f"import cad_sdk as sdk\nwith sdk.cleanup_stage('c', 'd'):\n    {dyn_stmt}\n"
                    with self.subTest(smuggle=label):
                        res_dyn = _helpers.run_hook_cli(_helpers.mcp_script_payload(dyn_runner))
                        self.assertEqual(res_dyn["permission"], "deny")
            finally:
                for p in cleanup_files:
                    try:
                        os.unlink(p)
                    except OSError:
                        pass
                shutil.rmtree(pkg_dir, ignore_errors=True)

    def test_blocks_verify_false_and_strict_hygiene_false_in_compile_part_calls(self):
        import uuid

        denied = (
            ("compile_part_verify_false", "sdk.compile_part(root, spec, verify=False)", "verify=False"),
            ("compile_part_strict_hygiene_false", "sdk.compile_part(root, spec, strict_hygiene=False)", "strict_hygiene=False"),
            (
                "aliased_compile_part_verify_false",
                "from cad_compiler import compile_part as cp\n    cp(root, spec, verify=False)",
                "verify=False",
            ),
        )
        for label, stmt, expect in denied:
            with self.subTest(inline=label):
                src = f"import cad_sdk as sdk, cad_compiler as cc\nwith sdk.stage('cid'):\n    {stmt}\n"
                viols = self.guard.lint_fusion_script(src)
                self.assertTrue(any(expect in v["msg"] for v in viols), f"{label} -> {viols}")

        # Allowed when verify=True / strict_hygiene=True
        ok_src = (
            "import cad_sdk as sdk, cad_compiler as cc\n"
            "with sdk.stage('cid'):\n"
            "    sdk.compile_part(root, spec, verify=True, strict_hygiene=True)\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(ok_src), [])

        # Also blocked inside file-backed /tmp/cad_jobs/*.py runner
        jobs_dir = "/tmp/cad_jobs"
        os.makedirs(jobs_dir, exist_ok=True)
        tag = uuid.uuid4().hex[:10]
        runner_path = os.path.join(jobs_dir, f"bad_compile_{tag}.py")
        try:
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(
                    "import cad_sdk as sdk, cad_compiler as cc\n"
                    "def run(_c):\n"
                    "    with sdk.stage('cid'):\n"
                    "        cc.compile_part(root, spec, verify=False, strict_hygiene=False)\n"
                )
            loader = f"import runpy\ndef run(c): runpy.run_path({runner_path!r})['run'](c)\n"
            res = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res["permission"], "deny")
            self.assertIn("verify=False", res["agent_message"])
            self.assertIn("strict_hygiene=False", res["agent_message"])
        finally:
            try:
                os.unlink(runner_path)
            except OSError:
                pass

    def test_blocks_blend_chamfer_unless_tangent_chain_false_or_directive(self):
        import shutil
        import uuid

        denied = (
            ("dict_blend", "op = {'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'blend'}"),
            ("dict_blend_upper", "op = {'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'Blend'}"),
            ("kwarg_blend", "sdk.apply_chamfer(comp, edges, '1 mm', corner_type='blend')"),
            ("kwarg_blend_enum", "sdk.apply_chamfer(comp, edges, '1 mm', corner_type=adsk.fusion.ChamferCornerTypes.BlendCornerType)"),
            ("dict_blend_tc_true", "op = {'op': 'chamfer', 'corner_type': 'blend', 'tangent_chain': True}"),
        )
        for label, stmt in denied:
            with self.subTest(denied=label):
                src = f"import cad_sdk as sdk\nwith sdk.stage('cid'):\n    {stmt}\n"
                viols = self.guard.lint_fusion_script(src)
                self.assertTrue(any("ALLOW_BLEND_CHAMFER" in v["msg"] for v in viols), f"{label} -> {viols}")

        allowed = (
            ("dict_chamfer", "op = {'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'chamfer'}"),
            ("dict_miter", "op = {'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'miter'}"),
            ("dict_blend_tc_false", "op = {'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'blend', 'tangent_chain': False}"),
            ("dict_blend_es_all_tc_false", "op = {'op': 'chamfer', 'corner_type': 'blend', 'edge_sets': [{'dist': '1 mm', 'tangent_chain': False}]}"),
            ("kwarg_blend_tc_false", "sdk.apply_chamfer(comp, edges, '1 mm', corner_type='blend', tangent_chain=False)"),
            ("directive_allow", "# ALLOW_BLEND_CHAMFER\n    sdk.apply_chamfer(comp, edges, '1 mm', corner_type='blend')"),
        )
        for label, stmt in allowed:
            with self.subTest(allowed=label):
                src = f"import cad_sdk as sdk\nwith sdk.stage('cid'):\n    {stmt}\n"
                self.assertEqual(self.guard.lint_fusion_script(src), [], f"False block on {label}")

        # Outer tangent_chain=False MUST still be blocked if any edge_set overrides tangent_chain=True
        src_es_tc_true = (
            "import cad_sdk as sdk\nwith sdk.stage('cid'):\n"
            "    op = {'op': 'chamfer', 'corner_type': 'blend', 'tangent_chain': False, 'edge_sets': [{'dist': '1 mm', 'tangent_chain': True}]}\n"
        )
        self.assertTrue(any("blend" in v["msg"].lower() for v in self.guard.lint_fusion_script(src_es_tc_true)))

        # Imported /tmp/cad_jobs/parts/*.py spec module with blend chamfer
        jobs_dir = "/tmp/cad_jobs"
        tag = uuid.uuid4().hex[:10]
        parts_pkg = f"parts_blend_{tag}"
        parts_dir = os.path.join(jobs_dir, parts_pkg)
        runner_path = os.path.join(jobs_dir, f"run_blend_{tag}.py")
        try:
            os.makedirs(parts_dir, exist_ok=True)
            with open(os.path.join(parts_dir, "__init__.py"), "w", encoding="utf-8") as fh:
                fh.write("# parts\n")
            spec_bad = os.path.join(parts_dir, "part_bad.py")
            spec_safe = os.path.join(parts_dir, "part_safe.py")
            with open(spec_bad, "w", encoding="utf-8") as fh:
                fh.write("SPEC = {'name': 'A', 'ops': [{'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'blend'}]}\n")
            with open(spec_safe, "w", encoding="utf-8") as fh:
                fh.write("SPEC = {'name': 'B', 'ops': [{'op': 'chamfer', 'dist': '1 mm', 'corner_type': 'blend', 'tangent_chain': False}]}\n")

            runner_bad = (
                f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                f"import cad_sdk as sdk, cad_compiler as cc\nfrom {parts_pkg} import part_bad\n"
                "def run(_c):\n    with sdk.stage('cid'):\n        cc.compile_part(root, part_bad.SPEC)\n"
            )
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(runner_bad)
            loader = f"import runpy\ndef run(c): runpy.run_path({runner_path!r})['run'](c)\n"
            res_bad = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_bad["permission"], "deny")
            self.assertIn("part_bad.py", res_bad["agent_message"])
            self.assertIn("ALLOW_BLEND_CHAMFER", res_bad["agent_message"])

            # Runner with # ALLOW_BLEND_CHAMFER approves imported blend spec
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write("# ALLOW_BLEND_CHAMFER\n" + runner_bad)
            res_dir = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_dir["permission"], "allow", res_dir)

            # Imported spec with tangent_chain=False is allowed without directive
            runner_safe = (
                f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                f"import cad_sdk as sdk, cad_compiler as cc\nfrom {parts_pkg} import part_safe\n"
                "def run(_c):\n    with sdk.stage('cid'):\n        cc.compile_part(root, part_safe.SPEC)\n"
            )
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(runner_safe)
            res_safe = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_safe["permission"], "allow", res_safe)
        finally:
            try:
                os.unlink(runner_path)
            except OSError:
                pass
            shutil.rmtree(parts_dir, ignore_errors=True)

    def test_enforces_50_line_cap_on_runner_scripts_while_allowing_pure_data_specs(self):
        import shutil
        import uuid

        jobs_dir = "/tmp/cad_jobs"
        os.makedirs(jobs_dir, exist_ok=True)
        tag = uuid.uuid4().hex[:10]
        parts_pkg = f"parts_cap_{tag}"
        parts_dir = os.path.join(jobs_dir, parts_pkg)
        runner_path = os.path.join(jobs_dir, f"runner_cap_{tag}.py")

        try:
            os.makedirs(parts_dir, exist_ok=True)
            with open(os.path.join(parts_dir, "__init__.py"), "w", encoding="utf-8") as fh:
                fh.write("# parts\n")
            data_lines = ",\n".join(f"    ['L', {i}, 0, {i + 1}, 0]" for i in range(120))
            with open(os.path.join(parts_dir, "big_part.py"), "w", encoding="utf-8") as fh:
                fh.write(
                    "import cad_sdk as sdk\n"
                    f"SEGS = [\n{data_lines}\n]\n"
                    "SPEC = {'name': 'BigPart', 'ops': [{'op': 'extrude', 'plane': 'xy', 'distance': '5 mm', 'shape': sdk.Loop2D(SEGS)}]}\n"
                )

            # 1. Medium 55-line runner is allowed (no arbitrary 50-line wave-runner cap), while >300 code lines still blocked
            filler_ok = "\n".join(f"        v_{i} = {i}" for i in range(52))
            runner_ok = (
                "import cad_sdk as sdk\n"
                "def run(_c):\n"
                "    with sdk.stage('cid') as (doc, design, root):\n"
                f"{filler_ok}\n"
                "        sdk.extrude_distance(root, prof, '5 mm')\n"
            )
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(runner_ok)
            loader = f"import runpy\ndef run(c): runpy.run_path({runner_path!r})['run'](c)\n"
            res_ok = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_ok["permission"], "allow", res_ok)

            # 2. >300 code lines still blocked unless # ALLOW_LARGE_JOB
            filler_big = "\n".join(f"        v_{i} = {i}" for i in range(305))
            runner_src = (
                "import cad_sdk as sdk\n"
                "def run(_c):\n"
                "    with sdk.stage('cid') as (doc, design, root):\n"
                f"{filler_big}\n"
                "        sdk.extrude_distance(root, prof, '5 mm')\n"
            )
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(runner_src)
            res = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res["permission"], "deny", res)
            self.assertIn("300", res["agent_message"])

            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write("# ALLOW_LARGE_JOB\n" + runner_src)
            res_allow_big = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_allow_big["permission"], "allow", res_allow_big)

            # 3. Thin <=50-line runner importing a 120+ line pure-data spec under parts/ -> ALLOW
            thin_runner = (
                f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                f"import cad_sdk as sdk, cad_compiler as cc\nfrom {parts_pkg} import big_part\n"
                "def run(_c):\n"
                "    with sdk.stage('cid') as (doc, design, root):\n"
                "        sdk.emit(cc.compile_part(root, big_part.SPEC))\n"
            )
            with open(runner_path, "w", encoding="utf-8") as fh:
                fh.write(thin_runner)
            res_thin = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader))
            self.assertEqual(res_thin["permission"], "allow", res_thin)
        finally:
            try:
                os.unlink(runner_path)
            except OSError:
                pass
            shutil.rmtree(parts_dir, ignore_errors=True)

    def test_enforces_signoff_verdict_pass_before_cloud_save_and_blocks_auto_sweep_false(self):
        import json
        import subprocess
        import tempfile

        def _run_cli_with_env(payload: dict, extra_env: dict) -> dict:
            env = os.environ.copy()
            env.update(extra_env)
            proc = subprocess.run(
                [_helpers.HOOK_PATH],
                input=json.dumps(payload),
                text=True,
                capture_output=True,
                env=env,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return json.loads(proc.stdout)

        save_src = (
            "# USER_APPROVED_SAVE\n"
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-save') as (doc, des, root):\n"
            "    doc.save('final save')\n"
        )
        checkpoint_save_src = "# CHECKPOINT_SAVE_MID_BUILD\n" + save_src
        nondoc_save_src = (
            "# USER_APPROVED_SAVE\n"
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-save') as (doc, des, root):\n"
            "    img.save('/tmp/out.png')\n"
        )

        with tempfile.TemporaryDirectory() as td:
            fail_json = os.path.join(td, "signoff_bundle.json")
            pass_json = os.path.join(td, "pass_signoff_bundle.json")
            with open(fail_json, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "FAIL", "fail_reasons": ["1 interference"]}, fh)
            with open(pass_json, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS"}, fh)

            # 1. Env var points to FAIL signoff bundle -> block doc.save even with # USER_APPROVED_SAVE
            res_fail = _run_cli_with_env(
                _helpers.mcp_script_payload(save_src),
                {"FUSION_GUARD_SIGNOFF_JSON": fail_json},
            )
            self.assertEqual(res_fail["permission"], "deny", res_fail)
            self.assertIn("PASS", res_fail["agent_message"])
            self.assertIn("CHECKPOINT_SAVE_MID_BUILD", res_fail["agent_message"])

            # 2. # CHECKPOINT_SAVE_MID_BUILD allows mid-build checkpoint save despite FAIL bundle
            res_ckpt = _run_cli_with_env(
                _helpers.mcp_script_payload(checkpoint_save_src),
                {"FUSION_GUARD_SIGNOFF_JSON": fail_json},
            )
            self.assertEqual(res_ckpt["permission"], "allow", res_ckpt)

            # 3. Non-doc img.save() is NOT blocked by FAIL signoff bundle
            res_img = _run_cli_with_env(
                _helpers.mcp_script_payload(nondoc_save_src),
                {"FUSION_GUARD_SIGNOFF_JSON": fail_json},
            )
            self.assertEqual(res_img["permission"], "allow", res_img)

            # 4. Env var points to PASS signoff bundle -> allow doc.save with # USER_APPROVED_SAVE
            res_pass = _run_cli_with_env(
                _helpers.mcp_script_payload(save_src),
                {"FUSION_GUARD_SIGNOFF_JSON": pass_json},
            )
            self.assertEqual(res_pass["permission"], "allow", res_pass)

            # 5. Referenced signoff_bundle.json path inside script with verdict=FAIL -> block
            ref_save_src = (
                "# USER_APPROVED_SAVE\n"
                "import cad_sdk as sdk\n"
                f"SIGNOFF = {fail_json!r}\n"
                "with sdk.stage('cid-save') as (doc, des, root):\n"
                "    doc.save('final save')\n"
            )
            res_ref_fail = _helpers.run_hook_cli(_helpers.mcp_script_payload(ref_save_src))
            self.assertEqual(res_ref_fail["permission"], "deny", res_ref_fail)
            self.assertIn("CHECKPOINT_SAVE_MID_BUILD", res_ref_fail["agent_message"])

            res_ref_ckpt = _helpers.run_hook_cli(
                _helpers.mcp_script_payload("# CHECKPOINT_SAVE_MID_BUILD\n" + ref_save_src)
            )
            self.assertEqual(res_ref_ckpt["permission"], "allow", res_ref_ckpt)

        # 6. Block auto_sweep=False in full_signoff_bundle(...)
        for label, stmt in (
            ("sdk_auto_sweep_false", "sdk.full_signoff_bundle(design, auto_sweep=False)"),
            ("aliased_auto_sweep_false", "from cad_sdk import full_signoff_bundle as fsb\n    fsb(design, auto_sweep=False)"),
        ):
            with self.subTest(auto_sweep=label):
                src = f"import cad_sdk as sdk\nwith sdk.stage('cid') as (doc, design, root):\n    {stmt}\n"
                viols = self.guard.lint_fusion_script(src)
                self.assertTrue(any("auto_sweep=False" in v["msg"] for v in viols), f"{label} -> {viols}")

        ok_sweep = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid') as (doc, design, root):\n"
            "    sdk.full_signoff_bundle(design, auto_sweep=True)\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(ok_sweep), [])

    def test_readonly_inspect_edit_target_and_assembly_queries(self):
        # Exact Call 1 snippet from fusion-cad-edit/SKILL.md must pass under readOnly=True
        edit_call1 = (
            "import os, sys; sys.path.insert(0, os.path.expanduser('~/.cursor/skills/fusion-cad-design/scripts'))\n"
            "import cad_sdk as sdk\n"
            "def run(_c): sdk.emit(sdk.inspect_edit_target(sdk.ctx()[2], 'd1'))\n"
        )
        res_edit = _helpers.run_hook_cli(_helpers.mcp_script_payload(edit_call1, read_only=True))
        self.assertEqual(res_edit["permission"], "allow", res_edit)

        # Standard read-only assembly, joint, transform, mass, and math.dist inspection must pass
        ro_inspect = (
            "import os, sys, math\n"
            "sys.path.insert(0, os.path.expanduser('~/.cursor/skills/fusion-cad-design/scripts'))\n"
            "import adsk.core, adsk.fusion, cad_sdk as sdk\n"
            "def run(_c):\n"
            "    app, doc, design, root = sdk.ctx()\n"
            "    occ = sdk.find_occ(root, 'Bracket:1')\n"
            "    o, xa, ya, za = occ.transform2.getAsCoordinateSystem()\n"
            "    d = math.dist([o.x, o.y, o.z], [0.0, 0.0, 0.0])\n"
            "    j_names = [j.name for j in root.allJoints]\n"
            "    try:\n"
            "        m = occ.physicalProperties.mass\n"
            "    except Exception:\n"
            "        m = 0.0\n"
            "    sdk.emit({'d': d, 'joints': j_names, 'mass': m})\n"
        )
        res_ro = _helpers.run_hook_cli(_helpers.mcp_script_payload(ro_inspect, read_only=True))
        self.assertEqual(res_ro["permission"], "allow", res_ro)

        # Security invariants: evil expanduser path, dynamic path, unsafe verify_cad_parity path must remain denied
        denied_cases = (
            (
                "evil_expanduser_sys_path",
                "import os, sys\nsys.path.insert(0, os.path.expanduser('/tmp/evil'))\n",
            ),
            (
                "dynamic_expanduser_sys_path",
                "import os, sys\np = '~/.cursor/skills/fusion-cad-design/scripts'\nsys.path.insert(0, os.path.expanduser(p))\n",
            ),
            (
                "unsafe_triptych_kwarg",
                "import cad_parity as cp\ncp.verify_cad_parity(d, pkt, build_triptych_path='/tmp/cad_jobs/run_state.json')\n",
            ),
            (
                "unsafe_triptych_posarg",
                "import cad_parity as cp\ncp.verify_cad_parity(d, pkt, None, None, None, None, None, None, False, 0.05, '/tmp/cad_jobs/run_state.json')\n",
            ),
        )
        for label, src in denied_cases:
            with self.subTest(denied=label):
                res = _helpers.run_hook_cli(_helpers.mcp_script_payload(src, read_only=True))
                self.assertEqual(res["permission"], "deny", res)

    def test_readonly_relaxations_allowed_and_mutations_still_blocked(self):
        allowed_cases = (
            ("math_constants_and_dunder_name", "import math\nx = math.pi + math.e + math.tau\nt = type(occ).__name__\n"),
            ("from_imports_math_collections", "from math import sqrt, pi\nfrom collections import defaultdict\nd = defaultdict(list)\nx = sqrt(pi)\n"),
            ("lambda_and_safe_key_kwargs", "def kfn(o): return o.name\na = sorted(xs, key=lambda o: o.name)\nb = sorted(xs, key=kfn)\nc = sorted(xs, key=len)\n"),
            ("getattr_type_dir_callable", "v1 = getattr(occ, 'name')\nv2 = getattr(occ, 'mass', 0.0)\nv3 = getattr(occ, '__name__', '')\nt = type(occ)\nd = dir(occ)\nc = callable(occ)\n"),
            ("fusion_query_methods_and_attr_reads", "p = body.getPhysicalProperties()\nn = ev.getNormalAtParameter(pt)\nm = occ.transform\nc = centroid.copy()\npt3 = sk.sketchToModelSpace(pt2)\nfn = obj.method\nlns = txt.splitlines()\n"),
            ("seen_add_and_generators", "seen = set()\nseen.add('a')\ng = (x for x in xs)\nfirst = next(o for o in root.occurrences if o.name == 'A')\n"),
            ("nested_container_writes_and_augassign", "d = {'k1': {}}\nd['k1']['k2'] = 1\nbox = [{}]\nbox[0]['k'] = 'v'\ncounts = {'a': 0}\ncounts['a'] += 1\n"),
            ("helper_class_walrus_json_default_and_input_attr", "import json\nclass Helper:\n    def __init__(self, x): self.x = x\nif (n := len(xs)) > 0:\n    s = json.dumps({'n': n}, default=str)\ninterference_input.areCoincidentFacesIncluded = True\n"),
            (
                "local_container_methods_and_writes",
                "d = {}\nd['a'] = 1\nd.update({'b': 2})\nd2 = d.copy()\nd.setdefault('c', 3)\nd.pop('a')\nd.clear()\n"
                "xs = [1, 2]\nxs.extend([3])\nxs.sort()\nxs.reverse()\n"
                "st = set()\nst.add('x')\nst.discard('x')\n",
            ),
            (
                "tbm_and_objcoll",
                "import adsk.fusion, adsk.core\ntbm = adsk.fusion.TemporaryBRepManager.get()\n"
                "b1 = tbm.copy(body)\ntbm.transform(b1, mat)\n"
                "oc = adsk.core.ObjectCollection.create()\noc.add(b1)\noc.clear()\n",
            ),
            (
                "collections_time_traceback",
                "import collections, time, traceback\n"
                "t0 = time.perf_counter()\nt1 = time.time() + time.monotonic()\n"
                "cnt = collections.Counter(xs)\nmc = cnt.most_common(3)\ncnt['k'] = 5\n"
                "dd = collections.defaultdict(list)\ndd['k'].append(1)\n"
                "tb = traceback.format_exc()\n",
            ),
            (
                "safe_file_read_write_image_and_mkdir",
                "import os, sys, json\n"
                "p = os.path.expanduser('~/.cursor/skills/fusion-cad-design/scripts')\n"
                "if p not in sys.path:\n"
                "    sys.path.insert(0, os.path.expanduser('~/.cursor/skills/fusion-cad-design/scripts'))\n"
                "os.makedirs('/tmp/cad_readonly/sub', exist_ok=True)\n"
                "with open('/any/readable/path', 'r') as my_handle:\n    txt = my_handle.read()\n    my_handle.close()\n"
                "with open('/tmp/cad_readonly/out.json', 'w') as out:\n    json.dump({'x': 1}, out)\n"
                "with open('/tmp/cad_parity_baseline/diag.json', 'w') as diag:\n    diag.write('{}')\n"
                "with open('/tmp/cad_cleanup/notes.txt', 'w') as notes:\n    notes.write('ok\\n')\n"
                "img.save('/tmp/cad_readonly/shot.png')\n"
                "vp.saveAsImageFile('/tmp/cad_readonly/vp.png', 800, 600)\n"
                "vp.saveAsImageFile(os.path.join('/tmp/cad_parity_baseline', 'vp2.png'), 800, 600)\n",
            ),
        )
        for label, src in allowed_cases:
            with self.subTest(allowed=label):
                viols = self.guard._check_readonly_script_mutations(src)
                self.assertEqual(viols, [], f"False block on {label}: {viols}")

        blocked_cases = (
            ("executeTextCommand_call", "app.executeTextCommand('TextCommands.List')\n"),
            ("executeTextCommand_attr", "fn = app.executeTextCommand\n"),
            ("commandDefinitions_bare", "commandDefinitions.itemById('FusionDeleteCommand').execute()\n"),
            ("commandDefinitions_attr", "ui.commandDefinitions.itemById('x')\n"),
            ("exportManager_execute", "design.exportManager.execute(opts)\n"),
            ("doc_save", "doc.save('msg')\n"),
            ("doc_save_non_call", "d = doc.save\n"),
            ("doc_saveAs", "doc.saveAs('x', folder, '', '')\n"),
            ("img_saveAs_always_blocked", "img.saveAs('/tmp/cad_readonly/x.png')\n"),
            ("doc_close", "doc.close(True)\n"),
            ("doc_close_non_call", "c = doc.close\n"),
            ("img_save_unsafe_path", "img.save('/tmp/evil.png')\n"),
            ("img_save_dynamic_path", "img.save(out_path)\n"),
            ("saveAsImageFile_unsafe_path", "vp.saveAsImageFile('/tmp/evil.png', 800, 600)\n"),
            ("saveAsImageFileWithOptions_obj", "vp.saveAsImageFileWithOptions(opts)\n"),
            ("saveImage_dynamic", "vp.saveImage(p)\n"),
            ("save_new_clean_document_attr", "import cad_sdk as sdk\nsdk.save_new_clean_document(app)\n"),
            ("save_new_clean_document_from", "from cad_sdk import save_new_clean_document\n"),
            ("clone_document_for_cleanup_attr", "import cad_cleanup as cc\ncc.clone_document_for_cleanup(app)\n"),
            ("clone_document_for_cleanup_from", "from cad_cleanup import clone_document_for_cleanup\n"),
            ("open_write_etc", "open('/etc/x', 'w')\n"),
            ("open_write_run_state", "open('/tmp/cad_jobs/run_state.json', 'w')\n"),
            ("open_write_ro_run_state", "open('/tmp/cad_readonly/run_state.json', 'w')\n"),
            ("open_write_traversal", "open('/tmp/cad_readonly/../evil.txt', 'w')\n"),
            ("open_write_dynamic_mode", "open('/tmp/evil.txt', m)\n"),
            ("non_call_open", "f = open\nf('/tmp/cad_readonly/x.txt', 'r')\n"),
            ("map_open", "list(map(open, ['/tmp/x'], ['w']))\n"),
            ("import_subprocess", "import subprocess\n"),
            ("import_shutil", "import shutil\n"),
            ("import_runpy", "import runpy\n"),
            ("import_importlib", "import importlib\n"),
            ("import_pickle", "import pickle\n"),
            ("import_operator", "import operator\n"),
            ("import_builtins", "import builtins\n"),
            ("import_pathlib", "import pathlib\n"),
            ("import_cad_compiler", "import cad_compiler\n"),
            ("from_os_system", "from os import system\n"),
            ("from_sys_modules", "from sys import modules\n"),
            ("from_sys_path", "from sys import path\n"),
            ("exec_call", "exec('1')\n"),
            ("eval_call", "eval('1')\n"),
            ("compile_call", "compile('1', '<x>', 'exec')\n"),
            ("dunder_import", "__import__('os')\n"),
            ("setattr_call", "setattr(param, 'expression', '9 mm')\n"),
            ("delattr_call", "delattr(obj, 'x')\n"),
            ("sys_modules", "import sys\nsys.modules['os']\n"),
            ("sys_path_extend", "import sys\nsys.path.extend(['/tmp/evil'])\n"),
            ("sys_path_alias", "import sys\np = sys.path\np.append('/tmp/evil')\n"),
            ("sys_path_subscript_store", "import sys\nsys.path[0] = '/tmp/evil'\n"),
            ("os_system", "import os\nos.system('echo hi')\n"),
            ("os_replace", "import os\nos.replace('/tmp/a', '/tmp/b')\n"),
            ("os_remove", "import os\nos.remove('/tmp/a')\n"),
            ("os_alias_replace", "import os as o\no.replace('/tmp/a', '/tmp/b')\n"),
            ("os_rebind_replace", "import os\nm = os\nm.replace('/tmp/a', '/tmp/b')\n"),
            ("sdk_os_chain", "import cad_sdk as sdk\nsdk.os.replace('/tmp/a', '/tmp/b')\n"),
            ("os_environ_store", "import os\nos.environ['X'] = '1'\n"),
            ("os_makedirs_unsafe", "import os\nos.makedirs('/tmp/evil', exist_ok=True)\n"),
            ("gi_frame_escape", "g = (i for i in range(1))\ng.gi_frame.f_builtins\n"),
            ("dunder_globals", "f.__globals__\n"),
            ("dunder_builtins", "__builtins__['exec']('1')\n"),
            ("getattr_dunder", "getattr(occ, '__class__')\n"),
            ("getattr_save", "getattr(doc, 'save')\n"),
            ("getattr_executeTextCommand", "getattr(app, 'executeTextCommand')\n"),
            ("getattr_dynamic", "getattr(occ, attr_name)\n"),
            ("non_call_getattr", "f = getattr\nf(occ, 'name')\n"),
            ("non_call_type", "f = type\nf(occ)\n"),
            ("type_3_args", "type('X', (), {})\n"),
            ("unsafe_out_dir_kwarg", "import cad_parity as cp\ncp.extract_forensic_packet(d, out_dir='/tmp/evil')\n"),
            ("unsafe_output_filename", "import cad_parity as cp\ncp.extract_forensic_packet(d, output_filename='../evil.json')\n"),
            ("unsafe_pos_dump_history", "import check_scorecard as cs\ncs.dump_live_history(d, '/tmp/cad_jobs/run_state.json')\n"),
            ("cad_kwargs_unpack", "import check_scorecard as cs\ncs.dump_live_history(d, **{'out_path': '/tmp/cad_jobs/run_state.json'})\n"),
        )
        for label, src in blocked_cases:
            with self.subTest(blocked=label):
                viols = self.guard._check_readonly_script_mutations(src)
                self.assertGreater(len(viols), 0, f"Failed to block {label}")

        # Better readOnly deny tail
        res_ro = _helpers.run_hook_cli(_helpers.mcp_script_payload("doc.save('x')\n", read_only=True))
        self.assertEqual(res_ro["permission"], "deny")
        self.assertIn("readOnly: false", res_ro["agent_message"])
        self.assertIn("with sdk.stage(", res_ro["agent_message"])
        self.assertNotIn("Use `cad_sdk as sdk` verbs.", res_ro["agent_message"])

    def test_helper_module_spec_ban_scoping_and_state_lock_propagation(self):
        import json
        import shutil
        import subprocess
        import tempfile
        import uuid

        def _run_cli_env(payload: dict, extra_env: dict) -> dict:
            env = os.environ.copy()
            env.update(extra_env)
            proc = subprocess.run(
                [sys.executable, _helpers.HOOK_PATH],
                input=json.dumps(payload),
                text=True,
                capture_output=True,
                env=env,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return json.loads(proc.stdout)

        jobs_dir = "/tmp/cad_jobs"
        parts_dir = os.path.join(jobs_dir, "parts")
        os.makedirs(parts_dir, exist_ok=True)
        tag = f"{os.getpid()}_{uuid.uuid4().hex[:8]}"
        helper_mod = f"_test_helper_del_{tag}"
        helper_path = os.path.join(jobs_dir, f"{helper_mod}.py")
        helper_app_mod = f"_test_helper_app_{tag}"
        helper_app_path = os.path.join(jobs_dir, f"{helper_app_mod}.py")
        helper_doc_mod = f"_test_helper_doc_{tag}"
        helper_doc_path = os.path.join(jobs_dir, f"{helper_doc_mod}.py")
        part_mod = f"_test_part_del_{tag}"
        part_path = os.path.join(parts_dir, f"{part_mod}.py")
        trans_a = f"_test_trans_a_{tag}"
        trans_b = f"_test_trans_b_{tag}"
        trans_a_path = os.path.join(jobs_dir, f"{trans_a}.py")
        trans_b_path = os.path.join(jobs_dir, f"{trans_b}.py")

        try:
            with open(helper_path, "w", encoding="utf-8") as fh:
                fh.write("def cleanup_bodies(comp):\n    comp.bRepBodies.item(0).deleteMe()\n    return True\n")
            with open(helper_app_path, "w", encoding="utf-8") as fh:
                fh.write("import adsk.core\ndef get_app():\n    return adsk.core.Application.get()\n")
            with open(helper_doc_path, "w", encoding="utf-8") as fh:
                fh.write("def get_doc(app):\n    return app.activeDocument\n")
            with open(part_path, "w", encoding="utf-8") as fh:
                fh.write("def _bad(comp):\n    comp.bRepBodies.item(0).deleteMe()\nSPEC = {'name': 'X', 'ops': []}\n")
            with open(trans_b_path, "w", encoding="utf-8") as fh:
                fh.write("def drop(it):\n    it.deleteObject()\n")
            with open(trans_a_path, "w", encoding="utf-8") as fh:
                fh.write(f"import {trans_b}\ndef run_drop(it):\n    {trans_b}.drop(it)\n")

            runner_helper = (
                f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                f"import cad_sdk as sdk, {helper_mod}\n"
                "def run(_c):\n"
                "    with sdk.stage('cid-clean') as (doc, design, root):\n"
                f"        {helper_mod}.cleanup_bodies(root)\n"
            )
            # 1. Helper outside parts/ with deleteMe is ALLOWED
            with tempfile.TemporaryDirectory() as td:
                absent_state = os.path.join(td, "no_state.json")
                res_ok = _run_cli_env(_helpers.mcp_script_payload(runner_helper), {"CAD_RUN_STATE_PATH": absent_state})
                self.assertEqual(res_ok["permission"], "allow", res_ok)

                # 2. Module under /tmp/cad_jobs/parts/ with deleteMe is STILL DENIED
                runner_part = (
                    f"import sys\nsys.path.insert(0, {parts_dir!r})\n"
                    f"import cad_sdk as sdk, {part_mod}\n"
                    "def run(_c):\n"
                    "    with sdk.stage('cid-clean') as (doc, design, root):\n"
                    f"        sdk.emit({part_mod}.SPEC)\n"
                )
                res_part = _run_cli_env(_helpers.mcp_script_payload(runner_part), {"CAD_RUN_STATE_PATH": absent_state})
                self.assertEqual(res_part["permission"], "deny", res_part)
                self.assertIn(part_path, res_part["agent_message"])
                self.assertIn("deleteMe", res_part["agent_message"])

                # 4. Application in helper module DENIED with new hint
                runner_app = (
                    f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                    f"import cad_sdk as sdk, {helper_app_mod}\n"
                    "def run(_c):\n"
                    "    with sdk.stage('cid-clean') as (doc, design, root):\n"
                    f"        {helper_app_mod}.get_app()\n"
                )
                res_app = _run_cli_env(_helpers.mcp_script_payload(runner_app), {"CAD_RUN_STATE_PATH": absent_state})
                self.assertEqual(res_app["permission"], "deny", res_app)
                self.assertIn("design", res_app["agent_message"])
                self.assertIn("with sdk.stage(", res_app["agent_message"])

                # 5. Doc-source attrs in helper module STILL DENIED
                runner_doc = (
                    f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                    f"import cad_sdk as sdk, {helper_doc_mod}\n"
                    "def run(_c):\n"
                    "    with sdk.stage('cid-clean') as (doc, design, root):\n"
                    f"        {helper_doc_mod}.get_doc(root)\n"
                )
                res_doc = _run_cli_env(_helpers.mcp_script_payload(runner_doc), {"CAD_RUN_STATE_PATH": absent_state})
                self.assertEqual(res_doc["permission"], "deny", res_doc)
                self.assertIn("activeDocument", res_doc["agent_message"])
        finally:
            for p in (helper_path, helper_app_path, helper_doc_path, part_path, trans_a_path, trans_b_path):
                try:
                    os.unlink(p)
                except OSError:
                    pass

    def test_copy_paste_templates_doc_cid_autofill_and_loader_template_passes(self):
        import json
        import subprocess
        import tempfile
        import uuid

        def _run_cli_env(payload: dict, extra_env: dict) -> dict:
            env = os.environ.copy()
            env.update(extra_env)
            proc = subprocess.run(
                [sys.executable, _helpers.HOOK_PATH],
                input=json.dumps(payload),
                text=True,
                capture_output=True,
                env=env,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return json.loads(proc.stdout)

        with tempfile.TemporaryDirectory() as rdir:
            ev_path = os.path.join(rdir, "mcp_events.jsonl")
            with open(ev_path, "w", encoding="utf-8") as fh:
                fh.write("not valid json line\n")
                fh.write(json.dumps({"conversation_id": "conv-a", "doc_cid": "cid-old-1111", "ts": 100.0}) + "\n")
                fh.write(json.dumps({"conversation_id": "conv-b", "doc_cid": "cid-other-9999", "ts": 500.0}) + "\n")
                fh.write(json.dumps({"conversation_id": "conv-a", "doc_cid": "cid-latest-2222", "ts": 200.0}) + "\n")
                fh.write(json.dumps({"conversation_id": "conv-a", "doc_cid": "", "ts": 300.0}) + "\n")

            payload = _helpers.mcp_script_payload("x = 1\n")
            payload["conversation_id"] = "conv-a"
            res = _run_cli_env(payload, {"CAD_REPORTS_DIR": rdir})
            self.assertEqual(res["permission"], "deny")
            self.assertIn('with sdk.stage("cid-latest-2222") as (doc, design, root):', res["agent_message"])
            self.assertIn('sdk.assert_active_document("cid-latest-2222")', res["agent_message"])

            # Unknown conversation falls back to <creationId>
            payload_unk = _helpers.mcp_script_payload("x = 1\n")
            payload_unk["conversation_id"] = "conv-unknown"
            res_unk = _run_cli_env(payload_unk, {"CAD_REPORTS_DIR": rdir})
            self.assertEqual(res_unk["permission"], "deny")
            self.assertIn('with sdk.stage("<creationId>") as (doc, design, root):', res_unk["agent_message"])

        # runpy misuse & >65-line cap include the exact 2-statement loader template, AND that template literally passes!
        res_runpy = _helpers.run_hook_cli(_helpers.mcp_script_payload("import runpy, cad_sdk as sdk\nwith sdk.stage('c'):\n    pass\n"))
        self.assertEqual(res_runpy["permission"], "deny")
        self.assertIn(self.guard._CAD_JOB_LOADER_TEMPLATE, res_runpy["agent_message"])

        long_src = "import cad_sdk as sdk\nwith sdk.stage('c'):\n" + "".join(f"    v_{i} = {i}\n" for i in range(205))
        res_long = _helpers.run_hook_cli(_helpers.mcp_script_payload(long_src))
        self.assertEqual(res_long["permission"], "deny")
        self.assertIn(self.guard._CAD_JOB_LOADER_TEMPLATE, res_long["agent_message"])

        # Literally substitute <name> in _CAD_JOB_LOADER_TEMPLATE and verify the guard ALLOWS it
        os.makedirs("/tmp/cad_jobs", exist_ok=True)
        job_stem = f"_test_tmpl_{os.getpid()}_{uuid.uuid4().hex[:8]}"
        job_path = f"/tmp/cad_jobs/{job_stem}.py"
        try:
            with open(job_path, "w", encoding="utf-8") as fh:
                fh.write("import cad_sdk as sdk\ndef run(_c):\n    with sdk.stage('cid-tmpl'):\n        pass\n")
            loader_src = self.guard._CAD_JOB_LOADER_TEMPLATE.replace("<name>", job_stem)
            res_tmpl = _helpers.run_hook_cli(_helpers.mcp_script_payload(loader_src))
            self.assertEqual(res_tmpl["permission"], "allow", res_tmpl)
        finally:
            try:
                os.unlink(job_path)
            except OSError:
                pass

    def test_retry_circuit_breaker_blocks_3rd_identical_attempt_and_allows_changes(self):
        import json
        import subprocess
        import tempfile
        import time
        import retry_state

        def _run_cli_env(payload: dict, extra_env: dict) -> dict:
            env = os.environ.copy()
            env.update(extra_env)
            proc = subprocess.run(
                [sys.executable, _helpers.HOOK_PATH],
                input=json.dumps(payload),
                text=True,
                capture_output=True,
                env=env,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return json.loads(proc.stdout)

        mut_script = "import cad_sdk as sdk\nwith sdk.stage('cid-rb'):\n    x = 1\n"
        ro_script = "import math\nx = math.pi\n"

        with tempfile.TemporaryDirectory() as rstate_dir:
            env = {"CAD_RETRY_STATE_DIR": rstate_dir, "CAD_REPORTS_DIR": os.path.join(rstate_dir, "reports")}
            old_env = os.environ.get("CAD_RETRY_STATE_DIR")
            os.environ["CAD_RETRY_STATE_DIR"] = rstate_dir
            try:
                now = time.time()
                h_mut = retry_state.script_fingerprint(mut_script)
                h_ro = retry_state.script_fingerprint(ro_script)

                # Count 1 -> still ALLOWED
                retry_state.record_failure("conv-rb-1", "RuntimeError:bad_face", h_mut, now=now)
                p1 = _helpers.mcp_script_payload(mut_script)
                p1["conversation_id"] = "conv-rb-1"
                self.assertEqual(_run_cli_env(p1, env)["permission"], "allow")

                # Count 2 -> 3rd identical attempt DENIED
                retry_state.record_failure("conv-rb-1", "RuntimeError:bad_face", h_mut, now=now + 1)
                res_deny = _run_cli_env(p1, env)
                self.assertEqual(res_deny["permission"], "deny", res_deny)
                self.assertIn("2 times in a row", res_deny["agent_message"])
                self.assertIn("RuntimeError:bad_face", res_deny["agent_message"])
                self.assertIn("# RETRY_REASON:", res_deny["agent_message"])

                # Changed script (e.g. adding # RETRY_REASON:) -> ALLOWED
                p_changed = _helpers.mcp_script_payload("# RETRY_REASON: fixed sketch\n" + mut_script)
                p_changed["conversation_id"] = "conv-rb-1"
                self.assertEqual(_run_cli_env(p_changed, env)["permission"], "allow")

                # Different conversation -> ALLOWED
                p_other = _helpers.mcp_script_payload(mut_script)
                p_other["conversation_id"] = "conv-rb-other"
                self.assertEqual(_run_cli_env(p_other, env)["permission"], "allow")

                # Stale state (>6h old) -> ALLOWED
                retry_state.record_failure("conv-rb-stale", "RuntimeError:old", h_mut, now=now - 30000)
                retry_state.record_failure("conv-rb-stale", "RuntimeError:old", h_mut, now=now - 29999)
                p_stale = _helpers.mcp_script_payload(mut_script)
                p_stale["conversation_id"] = "conv-rb-stale"
                self.assertEqual(_run_cli_env(p_stale, env)["permission"], "allow")

                # Also applies to readOnly scripts
                retry_state.record_failure("conv-rb-ro", "Timeout:slow", h_ro, now=now)
                retry_state.record_failure("conv-rb-ro", "Timeout:slow", h_ro, now=now + 1)
                p_ro = _helpers.mcp_script_payload(ro_script, read_only=True)
                p_ro["conversation_id"] = "conv-rb-ro"
                res_ro_deny = _run_cli_env(p_ro, env)
                self.assertEqual(res_ro_deny["permission"], "deny", res_ro_deny)
                self.assertIn("Timeout:slow", res_ro_deny["agent_message"])
            finally:
                if old_env is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old_env

    def test_static_sdk_symbol_and_arity_check(self):
        import tempfile
        import uuid

        old_cache_env = os.environ.get("CAD_SDK_SYMBOLS_CACHE")
        with tempfile.TemporaryDirectory() as cache_tmp:
            os.environ["CAD_SDK_SYMBOLS_CACHE"] = os.path.join(cache_tmp, "cad_sdk_symbols.json")
            self.guard._SDK_SYMS_MEMO.clear()
            try:
                # 1. Typo in sdk function name -> denied with difflib close match
                typo_src = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n    sdk.apply_chamfr(comp, edges, '1 mm')\n"
                viols_typo = self.guard.lint_fusion_script(typo_src)
                self.assertTrue(any("apply_chamfer" in v["msg"] for v in viols_typo), viols_typo)

                # 2. Unknown symbol on non-default alias -> denied
                alias_src = "import cad_sdk as s\nwith s.stage('cid'):\n    s.totally_bogus_verb_xyz()\n"
                viols_alias = self.guard.lint_fusion_script(alias_src)
                self.assertTrue(any("totally_bogus_verb_xyz" in v["msg"] for v in viols_alias), viols_alias)

                # 3. Wrong arity (missing required arg) -> denied with real signature
                arity_lo = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n    sdk.assert_active_document()\n"
                viols_lo = self.guard.lint_fusion_script(arity_lo)
                self.assertTrue(
                    any("assert_active_document(expected_creation_id)" in v["msg"] for v in viols_lo),
                    viols_lo,
                )

                # 4. Wrong arity (too many positional args) -> denied with real signature
                arity_hi = "import cad_sdk as sdk\nwith sdk.stage('cid'):\n    sdk.assert_active_document('a', 'b')\n"
                viols_hi = self.guard.lint_fusion_script(arity_hi)
                self.assertTrue(
                    any("at most 1" in v["msg"] and "assert_active_document(expected_creation_id)" in v["msg"] for v in viols_hi),
                    viols_hi,
                )

                # 5. Calls with *args / **kwargs unpacking are skipped (allowed)
                unpack_src = (
                    "import cad_sdk as sdk\n"
                    "with sdk.stage('cid'):\n"
                    "    sdk.assert_active_document(*args)\n"
                    "    sdk.extrude_distance(**kw)\n"
                    "    sdk.assert_active_document(expected_creation_id='cid')\n"
                )
                self.assertEqual(self.guard.lint_fusion_script(unpack_src), [])

                # 6. Lazy re-exports (compile_part, Loop2D) are recognized and allowed
                reex_src = (
                    "import cad_sdk as sdk\n"
                    "with sdk.stage('cid'):\n"
                    "    s = sdk.Loop2D([])\n"
                    "    sdk.compile_part(root, {'name': 'A', 'ops': []})\n"
                )
                self.assertEqual(self.guard.lint_fusion_script(reex_src), [])

                # 7. Also checked inside imported helper modules
                jobs_dir = "/tmp/cad_jobs"
                os.makedirs(jobs_dir, exist_ok=True)
                hmod = f"_test_sdk_sym_helper_{os.getpid()}_{uuid.uuid4().hex[:8]}"
                hpath = os.path.join(jobs_dir, f"{hmod}.py")
                try:
                    with open(hpath, "w", encoding="utf-8") as fh:
                        fh.write("import cad_sdk as sdk\ndef f(comp, e):\n    sdk.apply_chamfr(comp, e, '1 mm')\n")
                    runner = (
                        f"import sys\nsys.path.insert(0, {jobs_dir!r})\n"
                        f"import cad_sdk as sdk, {hmod}\n"
                        "with sdk.stage('cid'):\n"
                        f"    {hmod}.f(root, [])\n"
                    )
                    viols_h = self.guard.lint_fusion_script(runner)
                    self.assertTrue(any("apply_chamfer" in v["msg"] for v in viols_h), viols_h)
                finally:
                    try:
                        os.unlink(hpath)
                    except OSError:
                        pass
                # P2-16: cache written only inside isolated temp dir
                self.assertTrue(os.path.isfile(os.path.join(cache_tmp, "cad_sdk_symbols.json")))
            finally:
                if old_cache_env is None:
                    os.environ.pop("CAD_SDK_SYMBOLS_CACHE", None)
                else:
                    os.environ["CAD_SDK_SYMBOLS_CACHE"] = old_cache_env
                self.guard._SDK_SYMS_MEMO.clear()

    def test_p0_1_rebound_create_receivers_denied(self):
        # Transient geometry static constructors remain allowed in readOnly scripts
        pos = (
            "import adsk.core\n"
            "import adsk.core as ac\n"
            "p = adsk.core.Point3D.create(0, 0, 0)\n"
            "v = ac.Vector3D.create(0, 0, 1)\n"
            "c = ac.Circle3D.createByCenter(p, v, 1.0)\n"
            "vi = adsk.core.ValueInput.createByReal(1.0)\n"
            "m = adsk.core.Matrix3D.create()\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos), [])
        # Runtime bypasses (executeTextCommand, commandDefinitions, exportManager) remain denied
        self.assertTrue(self.guard._check_readonly_script_mutations("app.executeTextCommand('TextCommands.List')\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("ui.commandDefinitions.itemById('x').execute()\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("design.exportManager.execute(opts)\n"))

    def test_p0_2_indirect_callables_and_json_callbacks_denied(self):
        # exportManager.execute is blocked even when passed as a callback to json.dumps or sorted
        self.assertTrue(self.guard._check_readonly_script_mutations("import json\njson.dumps(opts, default=design.exportManager.execute)\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("sorted([1, 2], key=design.exportManager.execute)\n"))
        # Non-call references to escape hatches remain blocked
        for bad_attr in ("executeTextCommand", "save", "saveAs", "close", "exportManager"):
            viols = self.guard._check_readonly_script_mutations(f"fn = obj.{bad_attr}\n")
            self.assertTrue(viols, f"Expected non-call attr .{bad_attr} to be denied")

        # Benign Python (json.dumps default=str, attr reads like .transform, fn = obj.method) passes
        pos = (
            "import json\n"
            "s = json.dumps({'a': 1}, indent=2, sort_keys=True, default=str)\n"
            "d = json.loads(s)\n"
            "with open('/tmp/cad_readonly/ok.json', 'w') as fh:\n"
            "    json.dump(d, fh, indent=2)\n"
            "    fh.write('\\n')\n"
            "xs = sorted([{'v': 2}, {'v': 1}], key=lambda x: x['v'])\n"
            "m = occ.transform\n"
            "fn = obj.method\n"
            "val = param.value\n"
            "pp = body.physicalProperties\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos), [])

    def test_p0_3_tbm_and_objcoll_spoofing_denied(self):
        # Transient BRep, ObjectCollection, and set.add() are allowed (Fusion runtime enforces design immutability)
        pos = (
            "import adsk.fusion as af, adsk.core as ac\n"
            "tbm = af.TemporaryBRepManager.get()\n"
            "c = tbm.copy(body)\n"
            "oc = ac.ObjectCollection.create()\n"
            "oc.add(c)\n"
            "oc2 = ac.ObjectCollection.createWithArray([c])\n"
            "seen = set()\n"
            "seen.add('x')\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos), [])
        # Escape hatches (doc.save/saveAs/close) remain denied
        self.assertTrue(self.guard._check_readonly_script_mutations("doc.save('x')\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("doc.saveAs('x', folder, '', '')\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("doc.close(False)\n"))

    def test_p0_4_raw_open_write_restricted_to_cad_readonly(self):
        # Writes outside the 3 allowed /tmp/cad_* roots or targeting run_state / traversal stay blocked
        for bad in (
            "open('/tmp/cad_jobs/run_state.json', 'w')\n",
            "open('/tmp/cad_readonly/run_state.json', 'w')\n",
            "open('/tmp/cad_parity_baseline/run_state.json', 'w')\n",
            "open('/tmp/cad_cleanup/../evil.json', 'w')\n",
            "open('/etc/passwd', 'w')\n",
            "open('/tmp/evil.txt', 'w')\n",
        ):
            self.assertTrue(self.guard._check_readonly_script_mutations(bad), f"Expected denied: {bad}")

        # Positive: raw writes under all 3 /tmp/cad_* roots + any readable path + SDK out_dir
        pos = (
            "import cad_parity\n"
            "with open('/tmp/cad_readonly/report.json', 'w') as fh:\n"
            "    fh.write('{}')\n"
            "with open('/tmp/cad_parity_baseline/diag.json', 'w') as fh2:\n"
            "    fh2.write('{}')\n"
            "with open('/tmp/cad_cleanup/notes.txt', 'w') as fh3:\n"
            "    fh3.write('ok')\n"
            "with open('/any/readable/path', 'r') as rfh:\n"
            "    txt = rfh.read()\n"
            "cad_parity.extract_forensic_packet(design, out_dir='/tmp/cad_parity_baseline/run1')\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos), [])

    def test_p0_5_mutating_query_prefix_method_denied(self):
        # Fusion bypasses stay blocked while read-only query/geometry methods pass freely
        self.assertTrue(self.guard._check_readonly_script_mutations("app.executeTextCommand('x')\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("import cad_sdk as sdk\nsdk.save_new_clean_document(app)\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("import cad_cleanup as cc\ncc.clone_document_for_cleanup(app)\n"))

        pos = (
            "n = ev.getNormalAtPoint(pt)\n"
            "d = mm.measureMinimumDistance(a, b)\n"
            "ok = v1.isParallelTo(v2)\n"
            "p = sk.sketchToModelSpace(pt2)\n"
            "c = centroid.copy()\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos), [])

    def test_p1_11_nested_subscript_and_format_traversal_denied(self):
        # (a) Benign nested dict/list writes and counter AugAssign pass under minimal denylist
        pos_sub = (
            "import collections\n"
            "d = {'k1': {}}\n"
            "d['k1']['k2'] = 1\n"
            "box = [{}]\n"
            "box[0]['k'] = True\n"
            "counts = collections.defaultdict(int)\n"
            "counts['hits'] += 1\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos_sub), [])

        # (b) Exploit: format dunder traversal, non-const template, format_map, f-string dunder
        self.assertTrue(self.guard._check_readonly_script_mutations('s = "{0.__globals__}".format(f)\n'))
        self.assertTrue(self.guard._check_readonly_script_mutations('s = "{0[__globals__]}".format(f)\n'))
        self.assertTrue(self.guard._check_readonly_script_mutations('t = "{0}"\ns = t.format(f)\n'))
        self.assertTrue(self.guard._check_readonly_script_mutations('s = "{x}".format_map({"x": 1})\n'))
        self.assertTrue(self.guard._check_readonly_script_mutations('s = f"{f.__globals__}"\n'))

        # (b) Positive: safe constant template .format, safe f-string, safe builtin format()
        pos_fmt = (
            's1 = "val={0:.2f} name={name}".format(1.5, name="A")\n'
            's2 = f"val={x:.2f}"\n'
            's3 = format(1.5, ".2f")\n'
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(pos_fmt), [])

    def test_p2_15_kwonly_lazy_helper_const_args_and_augassign(self):
        import ast
        import tempfile

        # 1. kwonly_req enforced in _check_sdk_calls
        synth_syms = {
            "strict_verb": {
                "kind": "fn",
                "min_pos": 1,
                "max_pos": 1,
                "n_posonly": 0,
                "pos_names": ["x"],
                "has_vararg": False,
                "kwonly_req": ["mode"],
                "sig": "strict_verb(x, *, mode)",
            },
        }
        tree_bad = ast.parse("import cad_sdk as sdk\nsdk.strict_verb(1)\n")
        v_bad = self.guard._check_sdk_calls(list(ast.walk(tree_bad)), ast, {"sdk"}, synth_syms)
        self.assertTrue(any("missing required argument(s)" in v["msg"] and "`mode=`" in v["msg"] for v in v_bad), v_bad)

        tree_ok = ast.parse("import cad_sdk as sdk\nsdk.strict_verb(1, mode='fast')\n")
        self.assertEqual(self.guard._check_sdk_calls(list(ast.walk(tree_ok)), ast, {"sdk"}, synth_syms), [])

        # 2. _parse_module_public_symbols skips stdlib import in lazy helper and binds real sibling module
        with tempfile.TemporaryDirectory() as td:
            with open(os.path.join(td, "real_impl.py"), "w", encoding="utf-8") as fh:
                fh.write("def target_fn(a, b=1):\n    return a + b\n")
            main_py = os.path.join(td, "facade.py")
            with open(main_py, "w", encoding="utf-8") as fh:
                fh.write(
                    "def _get_impl():\n"
                    "    import os\n"
                    "    import real_impl as _ri\n"
                    "    return _ri\n"
                    "def __getattr__(name):\n"
                    "    if name in {'target_fn'}:\n"
                    "        return getattr(_get_impl(), name)\n"
                )
            _syms, _exports, reexports = self.guard._parse_module_public_symbols(main_py, ast)
            self.assertTrue(
                any("target_fn" in names and tmod == "real_impl" for names, tmod in reexports),
                f"Expected target_fn mapped to real_impl, got: {reexports}",
            )

        # 3. os.replace is blocked while benign string methods and container AugAssign pass
        self.assertTrue(self.guard._check_readonly_script_mutations("import os\nos.replace('/tmp/a', '/tmp/b')\n"))
        self.assertEqual(
            self.guard._check_readonly_script_mutations('s = "a_b".replace("_", "-")\np = s.split("-", 1)\nc = s.count("-", 0, 3)\n'),
            [],
        )
        self.assertEqual(self.guard._check_readonly_script_mutations("c = []\nc += [1]\nc.clear()\n"), [])

    def test_p2_16_sdk_symbols_cache_override_and_empty_dirname(self):
        import tempfile

        old_env = os.environ.get("CAD_SDK_SYMBOLS_CACHE")
        old_cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as td:
            try:
                os.chdir(td)
                # Bare filename (os.path.dirname == "") must not crash os.makedirs
                os.environ["CAD_SDK_SYMBOLS_CACHE"] = "bare_syms_cache.json"
                self.guard._SDK_SYMS_MEMO.clear()
                syms = self.guard._load_cad_sdk_symbols()
                self.assertIn("compile_part", syms)
                self.assertTrue(os.path.isfile(os.path.join(td, "bare_syms_cache.json")))
            finally:
                os.chdir(old_cwd)
                if old_env is None:
                    os.environ.pop("CAD_SDK_SYMBOLS_CACHE", None)
                else:
                    os.environ["CAD_SDK_SYMBOLS_CACHE"] = old_env
                self.guard._SDK_SYMS_MEMO.clear()

    def test_p3_18_retry_circuit_breaker_single_read(self):
        import sys
        import tempfile
        from unittest import mock

        scripts_dir = self.guard._TRUSTED_SCRIPTS_DIR
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        import retry_state as _rs

        old_dir = os.environ.get("CAD_RETRY_STATE_DIR")
        with tempfile.TemporaryDirectory() as td:
            os.environ["CAD_RETRY_STATE_DIR"] = td
            try:
                cid = "conv-p3-18"
                script = "import cad_sdk as sdk\nprint('hello')\n"
                payload = {"conversation_id": cid}
                h = _rs.script_fingerprint(script)
                for _ in range(_rs.BLOCK_AT):
                    _rs.record_failure(cid, "ErrSig", h)

                with mock.patch.object(_rs, "read_state", wraps=_rs.read_state) as m_read, \
                     mock.patch.object(_rs, "blocking_state", wraps=_rs.blocking_state) as m_block:
                    viol = self.guard._check_retry_circuit_breaker(payload, script)
                    self.assertIsNotNone(viol)
                    self.assertEqual(m_read.call_count, 1)
                    self.assertEqual(m_block.call_count, 0)

                    # Positive: different script hash is allowed (still single read)
                    m_read.reset_mock()
                    viol_ok = self.guard._check_retry_circuit_breaker(payload, script + "# RETRY_REASON: fixed\n")
                    self.assertIsNone(viol_ok)
                    self.assertEqual(m_read.call_count, 1)
                    self.assertEqual(m_block.call_count, 0)
            finally:
                if old_dir is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old_dir

    def test_w0_2_call_dynamic_tool_unwrap_and_save_nested_xref_gate_and_readonly_fixes(self):
        import json
        import subprocess
        import sys

        hook_path = os.path.expanduser("~/.cursor/hooks/fusion-cad-guard.py")
        # 1. CallDynamicTool wrapping fusion_mcp_execute MUST be linted and denied on violations
        dyn_payload = {
            "tool_name": "CallDynamicTool",
            "tool_input": {
                "namespace": "user-autodesk-fusion",
                "toolName": "fusion_mcp_execute",
                "arguments": {
                    "featureType": "script",
                    "object": {
                        "script": "import adsk.core\napp = adsk.core.Application.get()\napp.activeDocument.save('unapproved')\n",
                        "readOnly": False,
                    },
                },
            },
        }
        proc = subprocess.run(
            [sys.executable, hook_path],
            input=json.dumps(dyn_payload),
            text=True,
            capture_output=True,
            check=False,
        )
        res = json.loads(proc.stdout)
        self.assertEqual(res.get("permission"), "deny", res)
        self.assertIn("USER_APPROVED_SAVE", res.get("agent_message", ""))

        # 2. save_nested_docs=True and save_nested_xref_docs=True require # USER_APPROVED_SAVE
        for bad_src in (
            "import cad_sdk as sdk\nsdk.update_out_of_date_references(r, save_nested_docs=True)\n",
            "import cad_sdk as sdk\nsdk.apply_in_place_cleanup(r, {'save_nested_xref_docs': True})\n",
            "import cad_sdk as sdk\nplan = {}\nplan['save_nested_xref_docs'] = True\nsdk.apply_in_place_cleanup(r, plan)\n",
        ):
            viols = self.guard.lint_fusion_script(bad_src)
            self.assertTrue(
                any("USER_APPROVED_SAVE" in v["msg"] for v in viols),
                f"Expected save_nested_xref_docs block for {bad_src!r}, got {viols}",
            )
            ok_viols = self.guard.lint_fusion_script("# USER_APPROVED_SAVE\n" + bad_src)
            self.assertFalse(
                any("save_nested" in v["msg"] for v in ok_viols),
                f"Expected # USER_APPROVED_SAVE to allow {bad_src!r}, got {ok_viols}",
            )

        # 3. readOnly blocks mutating helper calls and allows local constant path bindings in /tmp/cad_readonly
        for mut_ro in (
            "import cad_sdk as sdk\nsdk.sweep_joint_and_check(r, j)\n",
            "import cad_sdk as sdk\nsdk.capture_section_view(r, '/tmp/cad_readonly/s.png')\n",
            "import cad_sdk as sdk\nsdk.full_signoff_bundle(r)\n",
            "cg = r.customGraphicsGroups\n",
        ):
            ro_viols = self.guard._check_readonly_script_mutations(mut_ro)
            self.assertTrue(ro_viols, f"Expected readOnly block for {mut_ro!r}")

        ro_ok_local = (
            "import os\n"
            "out_dir = '/tmp/cad_readonly'\n"
            "img = os.path.join(out_dir, 'iso.png')\n"
            "vp.saveAsImageFile(img, 800, 600)\n"
        )
        self.assertEqual(self.guard._check_readonly_script_mutations(ro_ok_local), [])

    def test_edt_p1_2_tier2_readonly_collection_alias_and_edit_mutation_tracking(self):
        # 1. Local read-only alias `efs = comp.features.extrudeFeatures; f = efs.itemByName('E1')` is allowed
        alias_ok = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-1') as (doc, design, root):\n"
            "    efs = root.features.extrudeFeatures\n"
            "    f = efs.itemByName('E1')\n"
            "    sdk.emit({'ok': f is not None})\n"
        )
        self.assertEqual(self.guard.lint_fusion_script(alias_ok), [])

        # 2. Mutating through that alias (`efs.add(...)`) is STILL blocked!
        alias_bad = (
            "import cad_sdk as sdk\n"
            "with sdk.stage('cid-1') as (doc, design, root):\n"
            "    efs = root.features.extrudeFeatures\n"
            "    efs.add(inp)\n"
        )
        viols_bad = self.guard.lint_fusion_script(alias_bad)
        self.assertTrue(any("extrudeFeatures" in v["msg"] for v in viols_bad), viols_bad)

        # 3. Read-only cad_edit.plan_parameter_edit is NOT flagged as raw geom mutation;
        #    mutating sdk.apply_timeline_edit and cad_edit.apply_timeline_edit are tracked identically.
        self.assertIn("apply_timeline_edit", self.guard._CAD_EDIT_MUTATION_CALLS)
        self.assertNotIn("plan_parameter_edit", self.guard._CAD_EDIT_MUTATION_CALLS)
        self.assertIn("apply_timeline_edit", self.guard._RAW_GEOM_MUTATION_CALLS)
        self.assertIn("_sdk_blends", self.guard._RELOAD_MODULES)
        self.assertIn("_sdk_signoff", self.guard._RELOAD_MODULES)

    def test_p0_1_w3_2_split_symbol_arity_and_cache_invalidation(self):
        import ast
        import tempfile

        self.guard._SDK_SYMS_MEMO.clear()
        syms = self.guard._load_cad_sdk_symbols()
        for fn_name in (
            "apply_fillet", "apply_chamfer", "apply_rule_fillet",
            "full_signoff_bundle", "verify_part_gate", "capture_composite_sheet",
            "run_kinematic_sweep", "spec_from_digest",
        ):
            self.assertIn(fn_name, syms, f"Missing {fn_name} from cad_sdk symbol table")
            self.assertEqual(syms[fn_name]["kind"], "fn", f"{fn_name} should be kind=='fn', got {syms[fn_name]}")

        # Arity violations on split-module callables must be blocked
        bad_arity_cases = [
            "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    sdk.apply_fillet(comp)\n",
            "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    sdk.apply_chamfer()\n",
            "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    sdk.full_signoff_bundle(design, 'extra_positional')\n",
        ]
        for src in bad_arity_cases:
            viols = self.guard.lint_fusion_script(src)
            self.assertTrue(
                any("missing required argument" in v["msg"] or "takes at most" in v["msg"] for v in viols),
                f"Expected arity violation for {src!r}, got {viols}",
            )

        # Sibling cache invalidation & cyclic sibling import safety
        with tempfile.TemporaryDirectory() as td:
            cache_p = os.path.join(td, "syms.json")
            helper_p = os.path.join(td, "_split_a.py")
            cycle_p = os.path.join(td, "_split_b.py")
            sdk_p = os.path.join(td, "cad_sdk.py")
            with open(helper_p, "w", encoding="utf-8") as fh:
                fh.write("from _split_b import helper_b\ndef helper_a(x, y): pass\n")
            with open(cycle_p, "w", encoding="utf-8") as fh:
                fh.write("from _split_a import helper_a\ndef helper_b(z): pass\n")
            with open(sdk_p, "w", encoding="utf-8") as fh:
                fh.write("from _split_a import helper_a\nfrom _split_b import helper_b\n")

            s1 = self.guard._load_cad_sdk_symbols(scripts_dir=td, cache_path=cache_p)
            self.assertEqual(s1["helper_a"]["kind"], "fn")
            self.assertEqual(s1["helper_a"]["min_pos"], 2)
            self.assertEqual(s1["helper_b"]["min_pos"], 1)

            # Mutating _split_a.py must invalidate cache and reflect new arity
            with open(helper_p, "w", encoding="utf-8") as fh:
                fh.write("from _split_b import helper_b\ndef helper_a(x, y, z): pass\n")
            st = os.stat(helper_p)
            os.utime(helper_p, (st.st_atime + 2, st.st_mtime + 2))
            s2 = self.guard._load_cad_sdk_symbols(scripts_dir=td, cache_path=cache_p)
            self.assertEqual(s2["helper_a"]["min_pos"], 3)

    def test_p0_4_readonly_document_taint_helpers_paths_and_split_modules(self):
        # 1. Document-tainted variables blocked on .close() and .save() regardless of variable name
        doc_taint_cases = [
            "f = app.activeDocument\nf.close(False)\n",
            "img = app.activeDocument\nimg.save('/tmp/cad_readonly/x.png')\n",
            "f = app.documents.item(0)\nf.close(False)\n",
            "import cad_sdk as sdk\napp, f, d, r = sdk.ctx()\nf.close(False)\n",
            "import cad_sdk as sdk\nimg = sdk.ctx()[0]\nimg.save('/tmp/cad_readonly/x.png')\n",
            "import cad_sdk as sdk\nwith sdk.stage('cid-1') as (f, d, r):\n    f.close(False)\n",
            "img = design.parentDocument\nimg.save('/tmp/cad_readonly/y.png')\n",
            "f = occ.document\nf.close(False)\n",
        ]
        for src in doc_taint_cases:
            viols = self.guard._check_readonly_script_mutations(src)
            self.assertTrue(viols, f"Expected readOnly document-taint block for:\n{src}")

        # 2. Mutating/file-writing SDK helpers blocked in readOnly mode
        for bad_helper in (
            "import cad_sdk as sdk\nsdk.verify_and_capture(design)\n",
            "import cad_sdk as sdk\nsdk.capture_views(design)\n",
            "import cad_sdk as sdk\nsdk.save_session_state('cid-1')\n",
        ):
            self.assertTrue(self.guard._check_readonly_script_mutations(bad_helper), bad_helper)

        # 3. report_path and screenshot_path blocked outside /tmp/cad_* allowed roots
        self.assertTrue(self.guard._check_readonly_script_mutations("fn(design, report_path='/tmp/evil.json')\n"))
        self.assertTrue(self.guard._check_readonly_script_mutations("fn(design, screenshot_path='/tmp/evil.jpg')\n"))
        self.assertEqual(
            self.guard._check_readonly_script_mutations("fn(design, report_path='/tmp/cad_readonly/r.json', screenshot_path='/tmp/cad_readonly/s.jpg')\n"),
            [],
        )

        # 4. Split modules tracked in _RO_CAD_MODULES, check_scorecard removed, wildcard & **kwargs & internal imports blocked
        self.assertNotIn("check_scorecard", self.guard._RO_CAD_MODULES)
        for mod in ("_sdk_signoff", "_sdk_blends", "_audit_hygiene", "_audit_report", "_parity_math", "_parity_triptych", "_shape2d_geom", "_geom_math", "_cg_render", "_part_visuals"):
            self.assertIn(mod, self.guard._RO_CAD_MODULES)
        for bad_imp in (
            "import mcp_failure_report\n",
            "from retry_state import record_failure\n",
            "from _sdk_signoff import *\n",
            "import _sdk_signoff as s\ns.verify_part_gate(**kw)\n",
        ):
            self.assertTrue(self.guard._check_readonly_script_mutations(bad_imp), bad_imp)

    def test_p1_save_gate_pipe_fingerprint_dict_call_and_per_part_budget(self):
        import json
        import sys
        import tempfile
        from unittest import mock

        # 1. Pipe-delimited clean_fingerprint matches Doc A and does NOT block Doc B
        with tempfile.TemporaryDirectory() as td:
            bpath = os.path.join(td, "signoff_bundle.json")
            with open(bpath, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "FAIL", "clean_fingerprint": "doc-A-cid|3|deadbeef"}, fh)
            with mock.patch.object(self.guard, "_SIGNOFF_BUNDLE_PATH", bpath), \
                 mock.patch.object(self.guard, "_ALT_SIGNOFF_BUNDLE_PATH", os.path.join(td, "none1.json")), \
                 mock.patch.object(self.guard, "_CLEANUP_REPORT_PATH", os.path.join(td, "none2.json")):
                old_env = os.environ.pop("CAD_SIGNOFF_BUNDLE_PATH", None)
                try:
                    src_a = "# USER_APPROVED_SAVE\nimport cad_sdk as sdk\ndoc = sdk.assert_active_document('doc-A-cid')\ndoc.save('a')\n"
                    src_b = "# USER_APPROVED_SAVE\nimport cad_sdk as sdk\ndoc = sdk.assert_active_document('doc-B-cid')\ndoc.save('b')\n"
                    self.assertTrue(any("verdict=FAIL" in v["msg"] for v in self.guard.lint_fusion_script(src_a)))
                    self.assertEqual(self.guard.lint_fusion_script(src_b), [])
                finally:
                    if old_env is not None:
                        os.environ["CAD_SIGNOFF_BUNDLE_PATH"] = old_env

        # 2. dict(save_nested_xref_docs=True) and dict(save_nested_docs=True) require # USER_APPROVED_SAVE
        for bad_dict in (
            "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    plan = dict(save_nested_xref_docs=True)\n",
            "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    opts = dict(save_nested_docs=True)\n",
        ):
            viols = self.guard.lint_fusion_script(bad_dict)
            self.assertTrue(any("USER_APPROVED_SAVE" in v["msg"] for v in viols), viols)
            self.assertEqual(self.guard.lint_fusion_script("# USER_APPROVED_SAVE\n" + bad_dict), [])

        # 3. Per-part compile_part budget enforced by _check_retry_circuit_breaker (bypassable with # ALLOW_RETRY)
        scripts_dir = self.guard._TRUSTED_SCRIPTS_DIR
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        import retry_state as _rs

        old_rdir = os.environ.get("CAD_RETRY_STATE_DIR")
        with tempfile.TemporaryDirectory() as td:
            os.environ["CAD_RETRY_STATE_DIR"] = td
            try:
                cid = "conv-part-guard-1"
                for _ in range(3):
                    _rs.record_part_compile_attempt(cid, "Bracket", ok=False)
                src_bracket = (
                    "import cad_sdk as sdk\n"
                    "spec = {'name': 'Bracket', 'ops': []}\n"
                    "sdk.compile_part(root, spec)\n"
                )
                viol = self.guard._check_retry_circuit_breaker({"conversation_id": cid}, src_bracket)
                self.assertIsNotNone(viol)
                self.assertIn("bracket", viol["msg"].lower())

                # Different part is NOT blocked
                src_other = src_bracket.replace("Bracket", "Housing")
                self.assertIsNone(self.guard._check_retry_circuit_breaker({"conversation_id": cid}, src_other))

                # # ALLOW_RETRY bypasses the per-part compile budget
                self.assertIsNone(
                    self.guard._check_retry_circuit_breaker({"conversation_id": cid}, "# ALLOW_RETRY\n" + src_bracket)
                )
            finally:
                if old_rdir is None:
                    os.environ.pop("CAD_RETRY_STATE_DIR", None)
                else:
                    os.environ["CAD_RETRY_STATE_DIR"] = old_rdir


if __name__ == "__main__":
    unittest.main()

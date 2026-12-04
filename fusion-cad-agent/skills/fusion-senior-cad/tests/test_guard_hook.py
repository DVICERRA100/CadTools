"""Black-box CLI and AST tests for the fail-closed `fusion-cad-guard.py` PreToolUse hook."""

from __future__ import annotations

import unittest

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
            ("sdk_stage", "import cad_sdk as sdk\nwith sdk.stage('cid-1'):\n    comp.features.extrudeFeatures.add(i)\n"),
            ("from_import_stage", "from cad_sdk import stage\nwith stage('cid-1'):\n    comp.features.extrudeFeatures.add(i)\n"),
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


if __name__ == "__main__":
    unittest.main()

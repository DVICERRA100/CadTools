"""Contract & static-analysis tests: doc<->code signature parity, fail-closed hook schema, AST safety, and DesignBrief."""

from __future__ import annotations

import ast
import inspect
import json
import os
import re
import unittest

import _helpers

import audit_design
import cad_cleanup
import cad_parity
import cad_sdk


class TestToolchainContracts(unittest.TestCase):
    def test_hooks_json_declares_fail_closed_guard(self):
        with open(_helpers.HOOKS_JSON, encoding="utf-8") as f:
            cfg = json.load(f)
        self.assertEqual(cfg["version"], 1)
        entries = cfg["hooks"]["preToolUse"]
        self.assertTrue(
            any(e.get("failClosed") is True and "fusion_mcp_execute" in e.get("matcher", "") for e in entries)
        )

    def _assert_signature_card_matches_live_modules(self, doc_path: str, min_symbols: int) -> int:
        with open(doc_path, encoding="utf-8") as f:
            text = f.read()
        match = re.search(r"## (?:2\. Exact `cad_sdk`|Typed Signature Card).*?```python\n(.*?)```", text, re.S)
        self.assertIsNotNone(match, f"Missing typed signature card in {doc_path}")
        mods = {"sdk": cad_sdk, "cad_cleanup": cad_cleanup, "cad_parity": cad_parity, "audit_design": audit_design}
        checked = 0
        for line in match.group(1).splitlines():
            code = line.split("#", 1)[0].strip()
            if not code:
                continue
            for call_m in re.finditer(r"\b(sdk|cad_cleanup|cad_parity|audit_design)\.([A-Za-z_]\w*)\(", code):
                mod_name, fn_name = call_m.group(1), call_m.group(2)
                mod = mods[mod_name]
                with self.subTest(doc=os.path.basename(doc_path), symbol=f"{mod_name}.{fn_name}"):
                    self.assertTrue(hasattr(mod, fn_name), f"{doc_path} documents missing {mod_name}.{fn_name}")
                    fn = getattr(mod, fn_name)
                    checked += 1
                    start = call_m.end()
                    depth, pos = 1, start
                    while pos < len(code) and depth > 0:
                        if code[pos] == "(":
                            depth += 1
                        elif code[pos] == ")":
                            depth -= 1
                        pos += 1
                    raw_args = code[start : pos - 1].strip()
                    if "..." in raw_args or "[" in raw_args:
                        continue
                    sig = inspect.signature(fn)
                    sig_params = list(sig.parameters.keys())
                    doc_args, d2, cur = [], 0, []
                    for ch in raw_args:
                        if ch in "([{":
                            d2 += 1
                        elif ch in ")]}":
                            d2 -= 1
                        elif ch == "," and d2 == 0:
                            doc_args.append("".join(cur).strip())
                            cur = []
                            continue
                        cur.append(ch)
                    if cur and "".join(cur).strip():
                        doc_args.append("".join(cur).strip())
                    for dn in (a.split("=", 1)[0].strip() for a in doc_args if a):
                        if dn == "*":
                            self.assertTrue(
                                any(p.kind == inspect.Parameter.KEYWORD_ONLY for p in sig.parameters.values()),
                                f"`*` listed for {mod_name}.{fn_name} which has no keyword-only params",
                            )
                            continue
                        dn = dn.lstrip("*")
                        self.assertIn(dn, sig_params, f"`{dn}` missing from {mod_name}.{fn_name}({sig_params})")
        self.assertGreaterEqual(checked, min_symbols, f"{doc_path} checked only {checked} symbols (< {min_symbols})")
        return checked

    def test_reference_signature_card_matches_live_modules(self):
        self._assert_signature_card_matches_live_modules(_helpers.REFERENCE_MD, min_symbols=60)
        self._assert_signature_card_matches_live_modules(_helpers.REFERENCE_CLEANUP_MD, min_symbols=5)
        self._assert_signature_card_matches_live_modules(_helpers.REFERENCE_EDIT_MD, min_symbols=5)

    def test_reference_trimmed_and_skill_snippets_use_compact_print_json(self):
        with open(_helpers.REFERENCE_MD, encoding="utf-8") as f:
            ref_text = f.read()
        self.assertNotIn("Native Fusion MCP Tools", ref_text)
        self.assertIn("reference-cleanup.md", ref_text)
        self.assertIn("reference-edit.md", ref_text)

        skills_root = os.path.abspath(os.path.join(_helpers.SKILL_DIR, ".."))
        md_paths = [
            _helpers.REFERENCE_MD,
            _helpers.REFERENCE_CLEANUP_MD,
            _helpers.REFERENCE_EDIT_MD,
            os.path.join(skills_root, "fusion-cad-design", "SKILL.md"),
            os.path.join(skills_root, "fusion-cad-cleanup", "SKILL.md"),
            os.path.join(skills_root, "fusion-cad-edit", "SKILL.md"),
            os.path.join(skills_root, "fusion-cad-review", "SKILL.md"),
        ]
        for p in md_paths:
            with open(p, encoding="utf-8") as fh:
                content = fh.read()
            self.assertNotIn("return json.dumps(", content, f"`return json.dumps(` found in {p}")
            self.assertNotRegex(content, r"json\.dumps\([^)]*indent\s*=", f"Unminified json.dumps(indent=...) found in {p}")

    def test_cad_sdk_has_no_unbound_lazy_globals(self):
        """PEP 562 module __getattr__ does not intercept internal LOAD_GLOBAL inside cad_sdk.py."""
        sdk_path = os.path.join(_helpers.SCRIPTS_DIR, "cad_sdk.py")
        with open(sdk_path, encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=sdk_path)
        lazy_names = (
            set(cad_sdk._SHAPE2D_EXPORTS)
            | set(cad_sdk._PARITY_EXPORTS)
            | set(cad_sdk._CLEANUP_EXPORTS)
            | set(cad_sdk._COMPILER_EXPORTS)
            | set(cad_sdk._EDIT_EXPORTS)
        )
        defined_top = set()
        for node in tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                defined_top.add(node.name)
            elif isinstance(node, ast.Assign):
                for tgt in node.targets:
                    if isinstance(tgt, ast.Name):
                        defined_top.add(tgt.id)
        unbound = []
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef):
                local_assigned = {a.arg for a in node.args.args + node.args.kwonlyargs}
                for sub in ast.walk(node):
                    if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Store):
                        local_assigned.add(sub.id)
                    elif isinstance(sub, ast.ImportFrom):
                        for al in sub.names:
                            local_assigned.add(al.asname or al.name)
                for sub in ast.walk(node):
                    if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Load):
                        if sub.id in lazy_names and sub.id not in local_assigned and sub.id not in defined_top:
                            unbound.append((node.name, sub.lineno, sub.id))
        self.assertEqual(unbound, [], f"Unbound lazy global(s) inside cad_sdk.py: {unbound}")

    def test_all_scripts_have_no_undefined_globals(self):
        """AST scope-check every scripts/*.py module so NameErrors (e.g. typos/missing imports) fail CI immediately."""
        import builtins
        builtin_names = set(dir(builtins)) | {"__file__", "__name__", "__doc__", "__package__", "__spec__"}
        lazy_by_file = {
            "cad_sdk.py": (
                set(cad_sdk._SHAPE2D_EXPORTS)
                | set(cad_sdk._PARITY_EXPORTS)
                | set(cad_sdk._CLEANUP_EXPORTS)
                | set(cad_sdk._COMPILER_EXPORTS)
                | set(cad_sdk._EDIT_EXPORTS)
            ),
        }

        def _bound_in_block(stmts):
            names = set()
            for st in stmts:
                if isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                    names.add(st.name)
                elif isinstance(st, ast.Import):
                    for al in st.names:
                        names.add(al.asname or al.name.split(".")[0])
                elif isinstance(st, ast.ImportFrom):
                    for al in st.names:
                        if al.name != "*":
                            names.add(al.asname or al.name)
                elif isinstance(st, (ast.Assign, ast.AnnAssign, ast.AugAssign, ast.For, ast.AsyncFor, ast.With, ast.AsyncWith, ast.Try, ast.If, ast.While)):
                    for sub in ast.walk(st):
                        if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Store):
                            names.add(sub.id)
                        elif isinstance(sub, ast.ExceptHandler) and sub.name:
                            names.add(sub.name)
                        elif isinstance(sub, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                            names.add(sub.name)
                        elif isinstance(sub, ast.Import):
                            for al in sub.names:
                                names.add(al.asname or al.name.split(".")[0])
                        elif isinstance(sub, ast.ImportFrom):
                            for al in sub.names:
                                if al.name != "*":
                                    names.add(al.asname or al.name)
            return names

        undefined_all = []
        for fname in sorted(os.listdir(_helpers.SCRIPTS_DIR)):
            if not fname.endswith(".py"):
                continue
            fpath = os.path.join(_helpers.SCRIPTS_DIR, fname)
            with open(fpath, encoding="utf-8") as fh:
                tree = ast.parse(fh.read(), filename=fpath)
            mod_scope = builtin_names | _bound_in_block(tree.body) | lazy_by_file.get(fname, set())

            def _check_func(fn_node, outer_scope):
                local_scope = set(outer_scope)
                for a in (
                    list(fn_node.args.posonlyargs)
                    + list(fn_node.args.args)
                    + list(fn_node.args.kwonlyargs)
                ):
                    local_scope.add(a.arg)
                if fn_node.args.vararg:
                    local_scope.add(fn_node.args.vararg.arg)
                if fn_node.args.kwarg:
                    local_scope.add(fn_node.args.kwarg.arg)
                local_scope |= _bound_in_block(fn_node.body)

                # Walk non-nested expressions/statements; recurse with extended scope into nested defs/lambdas/comps
                def _visit(node, scope):
                    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                        _check_func(node, scope)
                        return
                    if isinstance(node, ast.Lambda):
                        lscope = set(scope)
                        for a in list(node.args.posonlyargs) + list(node.args.args) + list(node.args.kwonlyargs):
                            lscope.add(a.arg)
                        if node.args.vararg:
                            lscope.add(node.args.vararg.arg)
                        if node.args.kwarg:
                            lscope.add(node.args.kwarg.arg)
                        _visit(node.body, lscope)
                        return
                    if isinstance(node, (ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)):
                        cscope = set(scope)
                        for gen in node.generators:
                            _visit(gen.iter, cscope)
                            for sub in ast.walk(gen.target):
                                if isinstance(sub, ast.Name) and isinstance(sub.ctx, ast.Store):
                                    cscope.add(sub.id)
                            for cond in gen.ifs:
                                _visit(cond, cscope)
                        if isinstance(node, ast.DictComp):
                            _visit(node.key, cscope)
                            _visit(node.value, cscope)
                        else:
                            _visit(node.elt, cscope)
                        return
                    if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
                        if node.id not in scope:
                            undefined_all.append((fname, fn_node.name, node.lineno, node.id))
                        return
                    # Skip type annotations (PEP 563 `from __future__ import annotations`)
                    if isinstance(node, ast.AnnAssign):
                        if node.value is not None:
                            _visit(node.value, scope)
                        return
                    for ch in ast.iter_child_nodes(node):
                        _visit(ch, scope)

                for st in fn_node.body:
                    _visit(st, local_scope)

            for top in tree.body:
                if isinstance(top, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    _check_func(top, mod_scope)
                elif isinstance(top, ast.ClassDef):
                    cls_scope = mod_scope | _bound_in_block(top.body)
                    for item in top.body:
                        if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef)):
                            _check_func(item, cls_scope)

        self.assertEqual(undefined_all, [], f"Undefined global name(s) in scripts/: {undefined_all}")

    def test_no_duplicate_top_level_function_definitions_in_scripts(self):
        """Catch shadowed/stub duplicate top-level `def` definitions (e.g. `_coalesce_coplanar_extrude_ops`)."""
        dupes = []
        for fname in sorted(os.listdir(_helpers.SCRIPTS_DIR)):
            if not fname.endswith(".py"):
                continue
            fpath = os.path.join(_helpers.SCRIPTS_DIR, fname)
            with open(fpath, encoding="utf-8") as fh:
                tree = ast.parse(fh.read(), filename=fpath)
            seen = {}
            for node in tree.body:
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    if node.name in seen:
                        dupes.append((fname, node.name, seen[node.name], node.lineno))
                    else:
                        seen[node.name] = node.lineno
        self.assertEqual(dupes, [], f"Shadowed duplicate top-level def(s): {dupes}")


class TestDesignBriefContract(unittest.TestCase):
    @staticmethod
    def _valid_brief() -> dict:
        return {
            "design_name": "Test Actuator",
            "up_axis": [0, 1, 0],
            "architecture": "pattern_b_skeleton",
            "parts": {
                "Motor Mount": {"process": "fdm", "material": "PA6-CF", "primary_axis": [0, 1, 0]},
                "Heat Spreader": {"process": "cnc", "material": "Aluminum 6061", "primary_axis": [0, 1, 0]},
            },
            "clearances": [{"a": "Motor Mount", "b": "Stator", "min_mm": 0.3}],
        }

    def test_valid_brief_normalizes_and_passes(self):
        out = cad_sdk.validate_brief(self._valid_brief())
        self.assertEqual(out["architecture"], "pattern_b_skeleton")
        self.assertEqual(out["up_axis"], [0.0, 1.0, 0.0])

    def test_invalid_brief_variants_raise(self):
        cases = [
            ("invalid_architecture", lambda b: b.update({"architecture": "Z"})),
            ("fdm_missing_primary_axis", lambda b: b["parts"]["Motor Mount"].pop("primary_axis")),
            ("invalid_process", lambda b: b["parts"]["Heat Spreader"].update({"process": "MAGIC_LASER"})),
            ("empty_parts", lambda b: b.update({"parts": {}})),
        ]
        for label, mutate in cases:
            with self.subTest(case=label):
                brief = self._valid_brief()
                mutate(brief)
                with self.assertRaises(cad_sdk.CADRuleError):
                    cad_sdk.validate_brief(brief)

    def test_sdk_emit_and_pep562_parity_exports(self):
        import io
        from contextlib import redirect_stdout

        buf = io.StringIO()
        with redirect_stdout(buf):
            s = cad_sdk.emit({"ok": True, "n": [1, 2]})
        self.assertEqual(s, '{"ok":true,"n":[1,2]}')
        self.assertEqual(buf.getvalue().strip(), s)
        for name in ("inspect_for_cleanup", "clone_document_for_cleanup", "apply_in_place_cleanup", "verify_cleanup_delta"):
            self.assertIs(getattr(cad_sdk, name), getattr(cad_cleanup, name))
        for name in ("inspect_part_blueprints", "summarize_part_blueprint", "verify_part_parity", "render_part_reference"):
            self.assertIs(getattr(cad_sdk, name), getattr(cad_parity, name))

    def test_heal_mcp_stdio_collapses_stale_sanitized_writer_stack(self):
        import io
        import sys

        class _Writer:
            def __init__(self, original, written=0, truncated=False):
                self._original = original
                self._written = written
                self._truncated = truncated

            def write(self, s):
                if self._truncated:
                    return 0
                return self._original.write(s)

            def flush(self):
                return self._original.flush()

        base_out, base_err = io.StringIO(), io.StringIO()
        stale_out = _Writer(_Writer(base_out, 1048000, True), 900)
        stale_err = _Writer(_Writer(base_err, 1048000, True), 900)
        old = sys.stdout, sys.stderr
        sys.stdout, sys.stderr = _Writer(stale_out), _Writer(stale_err)
        try:
            print("dropped")
            self.assertEqual(base_out.getvalue(), "")
            self.assertEqual(cad_sdk.heal_mcp_stdio(), {"stdout": 3, "stderr": 3})
            s = cad_sdk.emit({"ok": True})
            self.assertEqual(cad_sdk.heal_mcp_stdio(), {"stdout": 1, "stderr": 1})
        finally:
            sys.stdout, sys.stderr = old
        self.assertEqual(base_out.getvalue().strip(), s)
        self.assertEqual(cad_sdk.heal_mcp_stdio(), {"stdout": 0, "stderr": 0})

        class _Tee:
            def __init__(self, original):
                self._original = original

            def write(self, s):
                return self._original.write(s)

            def flush(self):
                pass

        tee_base = io.StringIO()
        tee = _Tee(_Writer(_Writer(tee_base)))
        cyc_a = _Writer(None)
        cyc_b = _Writer(cyc_a)
        cyc_a._original = cyc_b
        sys.stdout, sys.stderr = tee, cyc_a
        try:
            self.assertEqual(cad_sdk.heal_mcp_stdio(), {"stdout": 0, "stderr": -1})
        finally:
            sys.stdout, sys.stderr = old
        self.assertIs(cyc_a._original, cyc_b)
        self.assertIsInstance(tee._original, _Writer)

    def test_ctx_returns_named_tuple_and_invokes_heal_mcp_stdio(self):
        import io
        import sys
        import types
        import fakes_fusion as ff

        class _Writer:
            def __init__(self, original, written=0, truncated=False):
                self._original = original
                self._written = written
                self._truncated = truncated

            def write(self, s):
                return 0 if self._truncated else self._original.write(s)

            def flush(self):
                return self._original.flush()

        fake_adsk = ff.build_fake_adsk()
        root = types.SimpleNamespace(name="Root")
        des = types.SimpleNamespace(rootComponent=root)
        doc = types.SimpleNamespace(name="CleanDoc")
        app = fake_adsk.core.Application.get()
        app.activeDocument = doc
        app.activeProduct = des
        fake_adsk.fusion.Design = types.SimpleNamespace(cast=lambda p: p)

        base_out = io.StringIO()
        stale = _Writer(_Writer(base_out, 1048576, True), 100)
        outer = _Writer(stale)
        old_out = sys.stdout
        sys.stdout = outer
        try:
            with ff.patch_adsk([cad_sdk], fake_adsk):
                res = cad_sdk.ctx()
                # Idempotent second call
                res2 = cad_sdk.ctx()
            self.assertIs(outer._original, base_out)
            self.assertEqual(cad_sdk.heal_mcp_stdio()["stdout"], 1)
        finally:
            sys.stdout = old_out

        self.assertIsInstance(res, cad_sdk.CadContext)
        self.assertIsInstance(res, tuple)
        self.assertEqual(len(res), 4)
        self.assertEqual((res[0], res[1], res[2], res[3]), (app, doc, des, root))
        u_app, u_doc, u_des, u_root = res
        self.assertEqual((u_app, u_doc, u_des, u_root), (app, doc, des, root))
        self.assertIs(res.app, app)
        self.assertIs(res.doc, doc)
        self.assertIs(res.design, des)
        self.assertIs(res.root, root)
        self.assertEqual(res, res2)

        # heal_mcp_stdio must never raise even on pathological stdout objects
        class _HostileStream:
            @property
            def __dict__(self):
                raise RuntimeError("boom")

        old_pair = sys.stdout, sys.stderr
        sys.stdout = _HostileStream()
        try:
            depths = cad_sdk.heal_mcp_stdio()
            self.assertEqual(depths["stdout"], 0)
        finally:
            sys.stdout, sys.stderr = old_pair

    def test_audit_design_entry_points_invoke_heal_mcp_stdio(self):
        import io
        import sys
        import types
        from unittest import mock
        import fakes_fusion as ff

        class _Writer:
            def __init__(self, original, written=0, truncated=False):
                self._original = original
                self._written = written
                self._truncated = truncated

            def write(self, s):
                return 0 if self._truncated else self._original.write(s)

            def flush(self):
                return self._original.flush()

        # 1. audit_design.run() heals stdio before printing JSON
        base_out = io.StringIO()
        outer = _Writer(_Writer(_Writer(base_out, 1048576, True)))
        fake_adsk = ff.build_fake_adsk()
        fake_adsk.core.Application.get().activeDocument = None
        old_out = sys.stdout
        sys.stdout = outer
        try:
            with ff.patch_adsk([audit_design], fake_adsk):
                audit_design.run()
        finally:
            sys.stdout = old_out
        self.assertIs(outer._original, base_out)
        self.assertIn("No active document", base_out.getvalue())

        # 2. audit_design.forensic_triage() and audit() call heal_mcp_stdio and never fail if it raises
        with mock.patch.object(cad_sdk, "heal_mcp_stdio", return_value={"stdout": 0, "stderr": 0}) as m_heal:
            audit_design.forensic_triage(None, report={"cleanup_triage": {"bucket": "CLEAN"}})
            self.assertGreaterEqual(m_heal.call_count, 1)

        with mock.patch.object(cad_sdk, "heal_mcp_stdio", return_value={"stdout": 0, "stderr": 0}) as m_heal_audit:
            # Trigger audit() entry path (will stop after heal_mcp_stdio on minimal dummy object)
            with self.assertRaises(AttributeError):
                audit_design.audit(object())
            self.assertEqual(m_heal_audit.call_count, 1)

        with mock.patch.object(cad_sdk, "heal_mcp_stdio", side_effect=RuntimeError("heal-err")):
            res = audit_design.forensic_triage(None, report={"cleanup_triage": {"bucket": "CLEAN"}})
            self.assertEqual(res["bucket"], "CLEAN")

    def test_module_getattr_suggests_close_matches_and_preserves_lazy_exports(self):
        # Close typo of direct top-level function
        with self.assertRaises(AttributeError) as cm:
            _ = getattr(cad_sdk, "apply_chamfr")
        msg = str(cm.exception)
        self.assertTrue(
            msg.startswith("module 'cad_sdk' has no attribute 'apply_chamfr'. Did you mean: apply_chamfer"),
            msg,
        )
        self.assertTrue(msg.endswith("?"), msg)

        # Close typo of lazy export
        with self.assertRaises(AttributeError) as cm_lazy:
            _ = getattr(cad_sdk, "compile_prt")
        self.assertIn("Did you mean:", str(cm_lazy.exception))
        self.assertIn("compile_part", str(cm_lazy.exception))

        # Unrelated unknown attribute has no suggestion
        with self.assertRaises(AttributeError) as cm_none:
            _ = getattr(cad_sdk, "zzz_totally_nonexistent_xyz")
        self.assertNotIn("Did you mean:", str(cm_none.exception))

        # hasattr semantics preserved for missing, direct, lazy, and dunder attrs
        self.assertFalse(hasattr(cad_sdk, "apply_chamfr"))
        self.assertFalse(hasattr(cad_sdk, "__nonexistent_dunder__"))
        self.assertTrue(hasattr(cad_sdk, "apply_chamfer"))
        self.assertTrue(hasattr(cad_sdk, "compile_part"))
        self.assertTrue(hasattr(cad_sdk, "RoundedRect"))
        self.assertIs(getattr(cad_sdk, "forensic_triage"), audit_design.forensic_triage)

    def test_prompt_docs_stay_within_token_budget_and_line_indices_valid(self):
        skills_root = os.path.abspath(os.path.join(_helpers.SKILL_DIR, ".."))
        caps = {
            os.path.join(skills_root, "fusion-cad-design", "SKILL.md"): 9500,
            os.path.join(skills_root, "fusion-cad-edit", "SKILL.md"): 5500,
            os.path.join(skills_root, "fusion-cad-cleanup", "SKILL.md"): 8000,
            os.path.join(skills_root, "fusion-cad-review", "SKILL.md"): 7200,
            _helpers.REFERENCE_MD: 16500,
            _helpers.REFERENCE_CLEANUP_MD: 4000,
            _helpers.REFERENCE_EDIT_MD: 2600,
            os.path.join(_helpers.SKILL_DIR, "standards.md"): 7200,
        }
        for path, cap in caps.items():
            with open(path, encoding="utf-8") as fh:
                sz = len(fh.read())
            self.assertLessEqual(sz, cap, f"{os.path.basename(path)} exceeded prompt budget ({sz} > {cap} chars)")

        with open(os.path.join(_helpers.SKILL_DIR, "standards.md"), encoding="utf-8") as fh:
            std_lines = fh.read().splitlines()
        std_text = "\n".join(std_lines)
        for m in re.finditer(r"L(\d+)[–-](\d+)", std_text):
            s_ln, e_ln = int(m.group(1)), int(m.group(2))
            self.assertGreaterEqual(s_ln, 1)
            self.assertLessEqual(e_ln, len(std_lines))
            self.assertTrue(std_lines[s_ln - 1].startswith("## "), f"standards.md L{s_ln} is not a heading: {std_lines[s_ln - 1]!r}")

    def test_skill_frontmatter_yaml_valid_and_timeline_order_matches_audit(self):
        import subprocess
        skills_root = os.path.abspath(os.path.join(_helpers.SKILL_DIR, ".."))
        skill_names = ("fusion-cad-design", "fusion-cad-edit", "fusion-cad-cleanup", "fusion-cad-review")
        for sname in skill_names:
            spath = os.path.join(skills_root, sname, "SKILL.md")
            with open(spath, encoding="utf-8") as fh:
                raw = fh.read()
            m = re.match(r"^---\n(.*?)\n---\n", raw, re.DOTALL)
            self.assertIsNotNone(m, f"{sname}/SKILL.md missing YAML frontmatter")
            fm = m.group(1)
            # Parse with Ruby Psych (macOS built-in YAML parser) to catch unquoted ': ' bugs like XC-P0-1
            proc = subprocess.run(
                ["ruby", "-ryaml", "-rjson", "-e", "d = YAML.safe_load(STDIN.read); puts JSON.generate(d)"],
                input=fm, text=True, capture_output=True, check=False,
            )
            self.assertEqual(proc.returncode, 0, f"{sname}/SKILL.md YAML parse failed: {proc.stderr}")
            parsed = json.loads(proc.stdout)
            self.assertEqual(parsed.get("name"), sname)
            self.assertTrue(str(parsed.get("description") or "").strip(), f"{sname}/SKILL.md empty description")

        # Verify canonical Purchased Hardware timeline order agrees with audit_design._LATE_ASSEMBLY_GROUP_TOKENS
        self.assertIn("purchased hardware", audit_design._LATE_ASSEMBLY_GROUP_TOKENS)
        with open(os.path.join(skills_root, "fusion-cad-design", "SKILL.md"), encoding="utf-8") as fh:
            des_doc = fh.read()
        self.assertLess(des_doc.index("[<Part Name>]"), des_doc.index("[Purchased Hardware]"))
        with open(os.path.join(skills_root, "fusion-cad-review", "SKILL.md"), encoding="utf-8") as fh:
            rev_doc = fh.read()
        self.assertLess(rev_doc.index("`<Part Name>`"), rev_doc.index("`Purchased Hardware`"))
        with open(os.path.join(skills_root, "fusion-cad-cleanup", "SKILL.md"), encoding="utf-8") as fh:
            cln_doc = fh.read()
        self.assertNotIn("assert_active_document(app,", cln_doc)

    def test_w3_full_signoff_bundle_enforces_waiver_cap_fingerprint_and_moving_sweep(self):
        from unittest import mock
        import tempfile
        import types

        design = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="SignoffDoc", creationId="cid-s1"),
            rootComponent=types.SimpleNamespace(occurrences=types.SimpleNamespace(count=0)),
        )
        fake_audit = {
            "verdict": "PASS",
            "clean_fingerprint": "fp-audit-1",
            "fail_reasons": [],
            "kinematic_joints": [{"name": "Hinge", "motion": "Revolute", "is_suppressed": False}],
            "counts": {},
            "response_format": "concise",
        }
        fake_parity = {
            "verdict": "PASS",
            "clean_fingerprint": "fp-parity-DIFFERENT",
            "layers": {},
        }
        with tempfile.TemporaryDirectory() as td:
            jpath = os.path.join(td, "signoff.json")
            spath = os.path.join(td, "sheet.jpg")
            ppath = os.path.join(td, "spec_packet.json")
            with open(ppath, "w", encoding="utf-8") as fh:
                json.dump({"meta": {"creation_id": "dirty"}}, fh)
            with (
                mock.patch.object(cad_sdk, "load_brief", return_value=None),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={}),
                mock.patch.object(cad_sdk, "_precollect_signoff_solids", return_value={}),
                mock.patch.object(cad_sdk, "auto_section_plane", return_value=None),
                mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=spath),
                mock.patch.object(audit_design, "audit", return_value=fake_audit),
                mock.patch("cad_parity.verify_cad_parity", return_value=fake_parity),
            ):
                res = cad_sdk.full_signoff_bundle(
                    design,
                    sheet_path=spath,
                    json_path=jpath,
                    parity_packet_path=ppath,
                    auto_sweep=False,
                    waived_regions=[{"center_mm": [0, 0, 0], "radius_mm": 25.0, "reason": ""}],
                    resume_parity=False,
                )
        self.assertEqual(res["verdict"], "FAIL")
        joined = " | ".join(res["fail_reasons"])
        self.assertIn("kinematic_sweep_skipped_with_moving_joints", joined)
        self.assertIn("waived_region_excessive_radius", joined)
        self.assertIn("waived_region_missing_reason", joined)
        self.assertIn("clean_fingerprint_mismatch", joined)

    def test_split_module_registry_stays_in_lockstep_across_guard_telemetry_and_docs(self):
        import glob
        import importlib.util
        import inspect
        import mcp_failure_report as mfr

        scripts_dir = _helpers.SCRIPTS_DIR
        hooks_dir = os.path.expanduser("~/.cursor/hooks")
        spec = importlib.util.spec_from_file_location(
            "fcg_contract", os.path.join(hooks_dir, "fusion-cad-guard.py")
        )
        fcg = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fcg)

        tooling_only = {"mcp_failure_report", "retry_state", "fusion_api_index", "__init__"}
        runtime_mods = {
            os.path.splitext(os.path.basename(p))[0]
            for p in glob.glob(os.path.join(scripts_dir, "*.py"))
            if os.path.splitext(os.path.basename(p))[0] not in tooling_only
        }
        self.assertGreaterEqual(len(runtime_mods), 18)

        self.assertTrue(
            runtime_mods.issubset(set(fcg._RELOAD_MODULES)),
            f"Missing from _RELOAD_MODULES: {sorted(runtime_mods - set(fcg._RELOAD_MODULES))}",
        )
        self.assertTrue(
            runtime_mods.issubset(set(fcg._RO_CAD_MODULES) | set(fcg._RO_BANNED_IMPORTS)),
            f"Missing from _RO_CAD_MODULES|_RO_BANNED_IMPORTS: {sorted(runtime_mods - (set(fcg._RO_CAD_MODULES) | set(fcg._RO_BANNED_IMPORTS)))}",
        )
        self.assertTrue(
            runtime_mods.issubset(set(mfr._SDK_MODULES)),
            f"Missing from mcp_failure_report._SDK_MODULES: {sorted(runtime_mods - set(mfr._SDK_MODULES))}",
        )
        rev_basenames = {os.path.splitext(os.path.basename(p))[0] for p in mfr._SDK_REV_FILES}
        self.assertTrue(
            runtime_mods.issubset(rev_basenames),
            f"Missing from _SDK_REV_FILES: {sorted(runtime_mods - rev_basenames)}",
        )
        with open(_helpers.REFERENCE_CLEANUP_MD, encoding="utf-8") as fh:
            rc_lines = fh.read().splitlines()
        reload_line = next((ln for ln in rc_lines if "importlib.reload" in ln), "")
        self.assertTrue(reload_line, "reference-cleanup.md missing importlib.reload line")
        for mod in sorted(runtime_mods):
            self.assertRegex(reload_line, rf"\b{re.escape(mod)}\b", f"reference-cleanup.md reload loop omits {mod}")

        guard_syms = fcg._load_cad_sdk_symbols()
        mfr_names = set(mfr._cad_sdk_public_names())
        for fn_name in (
            "apply_fillet",
            "apply_chamfer",
            "apply_rule_fillet",
            "full_signoff_bundle",
            "verify_part_gate",
            "capture_composite_sheet",
            "run_kinematic_sweep",
            "spec_from_digest",
        ):
            self.assertTrue(callable(getattr(cad_sdk, fn_name, None)), f"cad_sdk.{fn_name} not callable")
            self.assertEqual(
                (guard_syms.get(fn_name) or {}).get("kind"),
                "fn",
                f"fusion-cad-guard downgraded cad_sdk.{fn_name} from fn: {guard_syms.get(fn_name)}",
            )
            self.assertIn(fn_name, mfr_names, f"mcp_failure_report._cad_sdk_public_names() missing {fn_name}")

        for fn_name, obj in inspect.getmembers(cad_sdk, inspect.isfunction):
            if fn_name.startswith("_") or getattr(obj, "__module__", "") not in runtime_mods:
                continue
            self.assertEqual(
                (guard_syms.get(fn_name) or {}).get("kind"),
                "fn",
                f"Public cad_sdk function {fn_name} is not kind=='fn' in guard cache",
            )

    def test_producer_to_consumer_signoff_and_cleanup_bundles_into_verdict_gate(self):
        import importlib.util
        import tempfile
        import types
        from unittest import mock
        import cad_cleanup

        hooks_dir = os.path.expanduser("~/.cursor/hooks")
        spec = importlib.util.spec_from_file_location(
            "cvg_contract", os.path.join(hooks_dir, "cad-verdict-gate.py")
        )
        cvg = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cvg)

        design = types.SimpleNamespace(
            parentDocument=types.SimpleNamespace(name="PartDoc", creationId="cid-p1"),
            rootComponent=types.SimpleNamespace(occurrences=types.SimpleNamespace(count=1)),
        )
        single_audit = {
            "document": "PartDoc",
            "creation_id": "cid-p1",
            "saved_to_project": True,
            "design_type": "ParametricDesignType",
            "units": "mm",
            "design_brief_declared": False,
            "verdict": "PASS",
            "clean_fingerprint": "cid-p1|8|1|1500.0",
            "fail_reasons": [],
            "component_count": 2,
            "top_level_occurrences": ["Bracket:1"],
            "rule1_root_bodies": 0,
            "timeline_count": 8,
            "timeline_leaf_count": 8,
            "timeline_groups": 1,
            "user_parameters": [],
            "banned_features": [],
            "snapshots": [],
            "checked_interference_bodies": 1,
            "kinematic_joints": [],
            "cots_occurrences": [],
            "linked_components": [],
            "fastener_occurrences": [],
            "verified_hardware_fits_count": 0,
            "counts": {},
            "response_format": "detailed",
        }
        multi_audit = dict(
            single_audit,
            component_count=4,
            top_level_occurrences=["Housing:1", "Cover:1", "M3_SHCS:1"],
            cots_occurrences=["M3_SHCS:1"],
            clean_fingerprint="cid-p1|32|3|9500.0",
        )
        with tempfile.TemporaryDirectory() as td:
            j_single = os.path.join(td, "single_bundle.json")
            j_multi = os.path.join(td, "multi_bundle.json")
            r_multi = os.path.join(td, "multi_review.json")
            spath = os.path.join(td, "sheet.jpg")
            with (
                mock.patch.object(cad_sdk, "load_brief", return_value=None),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={}),
                mock.patch.object(cad_sdk, "_precollect_signoff_solids", return_value={}),
                mock.patch.object(cad_sdk, "auto_section_plane", return_value=None),
                mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=spath),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED"}),
                mock.patch.object(audit_design, "audit", return_value=single_audit),
            ):
                res_s = cad_sdk.full_signoff_bundle(design, sheet_path=spath, json_path=j_single, auto_sweep=False)
            self.assertEqual(res_s["verdict"], "PASS")
            self.assertTrue(res_s["is_single_custom_part"])
            stop_s = cvg.evaluate_stop(
                {"conversation_id": "c-single", "response": "Build complete and verified PASS (CLEAN)."},
                bundle_path=j_single,
                review_path=os.path.join(td, "absent.json"),
                require_fusion_telemetry=False,
            )
            self.assertEqual(stop_s, {}, f"Real single-part bundle should be exempt, got: {stop_s}")

            with (
                mock.patch.object(cad_sdk, "load_brief", return_value=None),
                mock.patch.object(cad_sdk, "set_clean_viewport_state", return_value={}),
                mock.patch.object(cad_sdk, "_precollect_signoff_solids", return_value={}),
                mock.patch.object(cad_sdk, "auto_section_plane", return_value=None),
                mock.patch.object(cad_sdk, "capture_composite_sheet", return_value=spath),
                mock.patch.object(cad_sdk, "run_kinematic_sweep", return_value={"status": "SKIPPED"}),
                mock.patch.object(audit_design, "audit", return_value=multi_audit),
            ):
                res_m = cad_sdk.full_signoff_bundle(design, sheet_path=spath, json_path=j_multi, auto_sweep=False)
            self.assertEqual(res_m["verdict"], "PASS")
            self.assertFalse(res_m["is_single_custom_part"])

            with open(r_multi, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS"}, fh)
            stop_no_fp = cvg.evaluate_stop(
                {"conversation_id": "c-multi", "response": "Build complete and verified PASS (CLEAN)."},
                bundle_path=j_multi,
                review_path=r_multi,
                require_fusion_telemetry=False,
            )
            self.assertIn("followup_message", stop_no_fp, "Review missing clean_fingerprint must be blocked")

            with open(r_multi, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "clean_fingerprint": multi_audit["clean_fingerprint"]}, fh)
            stop_ok = cvg.evaluate_stop(
                {"conversation_id": "c-multi", "response": "Build complete and verified PASS (CLEAN)."},
                bundle_path=j_multi,
                review_path=r_multi,
                require_fusion_telemetry=False,
            )
            self.assertEqual(stop_ok, {}, f"Matching review fingerprint should pass, got: {stop_ok}")

            rep_path = os.path.join(td, "cleanup_report.json")
            rev_cln = os.path.join(td, "cleanup_review.json")
            before_snap = {
                "clean_fingerprint": "cid-c1|10|2|5000.0",
                "body_fingerprint": {"bodies": {}},
                "counts": {"solid_interferences": 0, "fastener_crashes": 0, "keepout_violations": 0, "unhealthy_features": 0, "ungrouped_timeline_items": 0, "failures": 0, "dfm_findings": 0},
                "check_errors": [],
                "timeline_hygiene": {},
            }
            after_snap = dict(before_snap, clean_fingerprint="cid-c1|12|2|5000.0")
            with mock.patch.object(cad_cleanup, "inspect_for_cleanup", return_value=after_snap):
                cln_rep = cad_cleanup.verify_cleanup_delta(
                    design,
                    before_snap,
                    cleanup_receipt={"verdict": "PASS", "deleted_orphans": []},
                    report_path=rep_path,
                    include_sheet=False,
                )
            self.assertEqual(cln_rep["verdict"], "PASS")
            self.assertEqual(cln_rep.get("clean_fingerprint"), "cid-c1|12|2|5000.0")
            with open(rev_cln, "w", encoding="utf-8") as fh:
                json.dump({"verdict": "PASS", "clean_fingerprint": "WRONG_FP"}, fh)
            stop_cln_bad = cvg.evaluate_stop(
                {"conversation_id": "c-cln", "response": "Cleanup complete and verified PASS."},
                bundle_path=rep_path,
                review_path=rev_cln,
                require_fusion_telemetry=False,
            )
            self.assertIn("followup_message", stop_cln_bad, "Stale cleanup review fingerprint must be blocked")

    def test_documented_signatures_match_live_python_signatures(self):
        import inspect
        import cad_blueprint
        import cad_cleanup

        vps_sig = inspect.signature(cad_blueprint.validate_part_spec)
        self.assertNotIn("script_source", vps_sig.parameters)
        self.assertEqual(vps_sig.parameters["user_params"].kind, inspect.Parameter.KEYWORD_ONLY)
        with open(_helpers.REFERENCE_MD, encoding="utf-8") as fh:
            ref_text = fh.read()
        self.assertNotIn("script_source", ref_text)
        self.assertIn("validate_part_spec(spec, *,", ref_text)

        aic_sig = inspect.signature(cad_cleanup.apply_in_place_cleanup)
        self.assertNotIn("update_nested_xref_docs", aic_sig.parameters)
        self.assertNotIn("save_nested_xref_docs", aic_sig.parameters)
        skills_root = os.path.abspath(os.path.join(_helpers.SKILL_DIR, ".."))
        with open(os.path.join(skills_root, "fusion-cad-cleanup", "SKILL.md"), encoding="utf-8") as fh:
            cln_text = fh.read()
        self.assertNotIn("Pass update_nested_xref_docs=True", cln_text)


if __name__ == "__main__":
    unittest.main()

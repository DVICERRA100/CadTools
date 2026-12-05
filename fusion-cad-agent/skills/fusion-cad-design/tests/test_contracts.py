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
        mods = {"sdk": cad_sdk, "cad_parity": cad_parity, "audit_design": audit_design}
        checked = 0
        for line in match.group(1).splitlines():
            code = line.split("#", 1)[0].strip()
            if not code:
                continue
            for call_m in re.finditer(r"\b(sdk|cad_parity|audit_design)\.([A-Za-z_]\w*)\(", code):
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
                    sig_params = list(inspect.signature(fn).parameters.keys())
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
                        self.assertIn(dn, sig_params, f"`{dn}` missing from {mod_name}.{fn_name}({sig_params})")
        self.assertGreaterEqual(checked, min_symbols, f"{doc_path} checked only {checked} symbols (< {min_symbols})")
        return checked

    def test_reference_signature_card_matches_live_modules(self):
        self._assert_signature_card_matches_live_modules(_helpers.REFERENCE_MD, min_symbols=60)
        self._assert_signature_card_matches_live_modules(_helpers.REFERENCE_CLEANUP_MD, min_symbols=10)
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
        for name in ("inspect_part_blueprint", "summarize_part_blueprint", "verify_part_parity"):
            self.assertIs(getattr(cad_sdk, name), getattr(cad_parity, name))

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


if __name__ == "__main__":
    unittest.main()

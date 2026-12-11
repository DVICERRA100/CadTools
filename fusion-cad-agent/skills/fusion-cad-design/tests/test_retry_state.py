import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts"))

import fusion_api_index as fai
import retry_state as rs


class RetryStateContractTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self._old = os.environ.get("CAD_RETRY_STATE_DIR")
        os.environ["CAD_RETRY_STATE_DIR"] = os.path.join(self._tmp.name, "state")

    def tearDown(self):
        if self._old is None:
            os.environ.pop("CAD_RETRY_STATE_DIR", None)
        else:
            os.environ["CAD_RETRY_STATE_DIR"] = self._old
        self._tmp.cleanup()

    def test_state_path_is_sha12_of_conversation(self):
        p = rs.state_path("conv-1")
        self.assertEqual(os.path.basename(p), rs.sha12("conv-1") + ".json")
        self.assertEqual(len(rs.sha12("conv-1")), 12)

    def test_count_increments_only_for_identical_signature_and_hash(self):
        self.assertEqual(rs.record_failure("c", "sigA", "h1", now=100)["count"], 1)
        st = rs.record_failure("c", "sigA", "h1", now=101)
        self.assertEqual(st["count"], 2)
        self.assertTrue(rs.should_warn(st))
        self.assertEqual(set(st), {"signature", "script_hash", "count", "last_ts"})
        self.assertIsNotNone(rs.blocking_state("c", "h1", now=102))
        self.assertIsNone(rs.blocking_state("c", "h2", now=102))
        self.assertEqual(rs.record_failure("c", "sigB", "h1", now=103)["count"], 1)
        self.assertIsNone(rs.blocking_state("c", "h1", now=104))

    def test_stale_state_ignored(self):
        rs.record_failure("c", "s", "h", now=0)
        rs.record_failure("c", "s", "h", now=1)
        self.assertIsNone(rs.blocking_state("c", "h", now=1 + rs.STALE_AFTER_S + 1))

    def test_success_of_same_hash_clears_other_hash_keeps(self):
        rs.record_failure("c", "s", "h", now=None)
        rs.record_failure("c", "s", "h", now=None)
        rs.record_success("c", "other")
        self.assertIsNotNone(rs.read_state("c"))
        rs.record_success("c", "h")
        self.assertIsNone(rs.read_state("c"))

    def test_malformed_state_and_missing_ids_are_safe(self):
        os.makedirs(rs.state_dir(), exist_ok=True)
        with open(rs.state_path("c"), "w") as fh:
            fh.write("{not json")
        self.assertIsNone(rs.read_state("c"))
        self.assertEqual(rs.record_failure("", "s", "h"), {})
        self.assertIsNone(rs.blocking_state("", "h"))

    def test_conversation_id_fallbacks(self):
        self.assertEqual(rs.conversation_id({"conversation_id": "a"}), "a")
        self.assertEqual(rs.conversation_id({"session_id": "b"}), "b")
        self.assertEqual(rs.conversation_id(None), "")

    def test_fingerprint_follows_runpy_target_and_imported_helpers(self):
        jobs = os.path.join(self._tmp.name, "jobs")
        os.makedirs(os.path.join(jobs, "parts"))
        target = os.path.join(jobs, "job.py")
        helper = os.path.join(jobs, "parts", "helper_mod.py")
        with open(target, "w") as fh:
            fh.write("import helper_mod\n")
        with open(helper, "w") as fh:
            fh.write("X = 1\n")
        script = "import job\n"
        h1 = rs.script_fingerprint(script, jobs_dir=jobs, trusted_dir=self._tmp.name)
        self.assertEqual(h1, rs.script_fingerprint(script, jobs_dir=jobs, trusted_dir=self._tmp.name))
        with open(helper, "w") as fh:
            fh.write("X = 2\n")
        h2 = rs.script_fingerprint(script, jobs_dir=jobs, trusted_dir=self._tmp.name)
        self.assertNotEqual(h1, h2)
        self.assertNotEqual(h2, rs.script_fingerprint(script + "# changed\n", jobs_dir=jobs, trusted_dir=self._tmp.name))

    def test_fingerprint_hashes_literal_cad_jobs_paths(self):
        os.makedirs("/tmp/cad_jobs", exist_ok=True)
        job = f"/tmp/cad_jobs/_test_rs_literal_{os.getpid()}.py"
        loader = f'import runpy\ndef run(_c): runpy.run_path("{job}")["run"](_c)\n'
        try:
            with open(job, "w") as fh:
                fh.write("def run(_c): pass\n")
            h1 = rs.script_fingerprint(loader, trusted_dir=self._tmp.name)
            with open(job, "w") as fh:
                fh.write("def run(_c): return 1\n")
            self.assertNotEqual(h1, rs.script_fingerprint(loader, trusted_dir=self._tmp.name))
        finally:
            if os.path.exists(job):
                os.remove(job)

    def _write(self, path, text):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as fh:
            fh.write(text)

    def test_fingerprint_follows_packages_and_relative_imports(self):
        jobs = os.path.join(self._tmp.name, "jobs")
        self._write(os.path.join(jobs, "mypkg", "__init__.py"), "")
        sub = os.path.join(jobs, "mypkg", "sub.py")
        self._write(sub, "X = 1\n")
        rel = os.path.join(jobs, "mypkg", "rel.py")
        self._write(rel, "Y = 1\n")
        self._write(os.path.join(jobs, "mypkg", "entry.py"), "from . import rel\n")

        def fp(script):
            return rs.script_fingerprint(script, jobs_dir=jobs, trusted_dir=os.path.join(self._tmp.name, "none"))

        for script, edited in (("from mypkg import sub\n", sub), ("import mypkg.sub\n", sub), ("from mypkg import entry\n", rel)):
            with self.subTest(script=script):
                h1 = fp(script)
                with open(edited, "a") as fh:
                    fh.write("# edit\n")
                self.assertNotEqual(h1, fp(script))

    def test_fingerprint_ignores_files_outside_allowed_roots(self):
        jobs = os.path.join(self._tmp.name, "jobs")
        outside = os.path.join(self._tmp.name, "outside")
        self._write(os.path.join(outside, "secret_mod.py"), "A = 1\n")
        os.makedirs(jobs, exist_ok=True)
        os.symlink(os.path.join(outside, "secret_mod.py"), os.path.join(jobs, "linked_mod.py"))
        script = f"import sys\nsys.path.insert(0, {outside!r})\nimport secret_mod\nimport linked_mod\n"
        trusted = os.path.join(self._tmp.name, "none")
        h1 = rs.script_fingerprint(script, jobs_dir=jobs, trusted_dir=trusted)
        with open(os.path.join(outside, "secret_mod.py"), "a") as fh:
            fh.write("# edit\n")
        self.assertEqual(h1, rs.script_fingerprint(script, jobs_dir=jobs, trusted_dir=trusted))

    def test_bool_count_is_invalid_state(self):
        os.makedirs(rs.state_dir(), exist_ok=True)
        with open(rs.state_path("c"), "w") as fh:
            fh.write('{"signature": "s", "script_hash": "h", "count": true, "last_ts": 1e12}')
        self.assertIsNone(rs.read_state("c", now=1e12))

    def test_w1_2_per_part_compile_budget_and_fast_sdk_fingerprint(self):
        import time as _time
        cid = "conv-part-budget"
        self.assertIsNone(rs.part_compile_blocked(cid, "Bracket"))
        for i in range(1, 3):
            res = rs.record_part_compile_attempt(cid, "Bracket", ok=False)
            self.assertEqual(res["fail_count"], i)
            self.assertIsNone(rs.part_compile_blocked(cid, "Bracket"))
        res3 = rs.record_part_compile_attempt(cid, "Bracket", ok=False)
        self.assertEqual(res3["fail_count"], 3)
        blk = rs.part_compile_blocked(cid, "Bracket")
        self.assertIsNotNone(blk)
        self.assertEqual(blk["fail_count"], 3)
        # Success resets the part failure count
        rs.record_part_compile_attempt(cid, "Bracket", ok=True)
        self.assertIsNone(rs.part_compile_blocked(cid, "Bracket"))

        # SDK script_fingerprint skips recursive AST parsing of trusted_dir (must be < 50ms, not 266ms!)
        t0 = _time.perf_counter()
        h = rs.script_fingerprint("import cad_sdk as sdk, cad_parity as cp, audit_design as ad\nprint(1)\n")
        dt = _time.perf_counter() - t0
        self.assertEqual(len(h), 16)
        self.assertLess(dt, 0.08, f"Expected fast stat-based SDK fingerprint, took {dt*1000:.1f} ms")


class FusionApiIndexTests(unittest.TestCase):
    def test_index_from_minimal_stubs(self):
        with tempfile.TemporaryDirectory() as td:
            stub = os.path.join(td, "adsk")
            os.makedirs(stub)
            with open(os.path.join(stub, "core.py"), "w") as fh:
                fh.write(
                    "class Base:\n"
                    "    @property\n    def objectType(self): ...\n"
                    "class Point3D(Base):\n"
                    "    @property\n    def x(self): ...\n"
                    "    @x.setter\n    def x(self, v): ...\n"
                    "    def distanceTo(self, o): ...\n"
                )
            with open(os.path.join(stub, "fusion.py"), "w") as fh:
                fh.write(
                    "class FeatureHealthStates:\n    HealthyFeatureHealthState = 0\n"
                    "class Feature(Base):\n"
                    "    @property\n    def healthState(self): ...\n"
                    "    @property\n    def errorOrWarningMessage(self): ...\n"
                    "    @property\n    def timelineObject(self): ...\n"
                    "    @property\n    def parentComponent(self): ...\n"
                    "    @property\n    def isSuppressed(self): ...\n"
                    "    @property\n    def name(self): ...\n"
                    "    def deleteMe(self): ...\n"
                    "class ExtrudeFeature(Feature):\n"
                    "    @property\n    def extentOne(self): ...\n"
                    "class Occurrence(Base):\n"
                    "    @property\n    def isGrounded(self): ...\n"
                    "    def deleteMe(self): ...\n"
                    "class CycA(CycB):\n    def alpha(self): ...\n"
                    "class CycB(CycA):\n    def beta(self): ...\n"
                )
            idx = fai.load_index(stub_dir=stub, cache_path=os.path.join(td, "c.json"))
            self.assertEqual(idx["version"], 2)
            self.assertIn("x", idx["properties"])
            self.assertNotIn("x", idx["methods"])
            self.assertIn("isGrounded", fai.suggest_members("Occurrence", "isgrounded", idx))
            self.assertEqual(fai.owners_of_member("distanceTo", idx), ["Point3D"])
            # Dead zero-caller functions removed
            self.assertFalse(hasattr(fai, "readable_attr_names"))
            self.assertFalse(hasattr(fai, "fusion_method_owners"))
            # Transitive inheritance works (including across core -> fusion)
            ext_mems = idx["class_members"]["ExtrudeFeature"]
            for inherited in ("healthState", "errorOrWarningMessage", "timelineObject", "deleteMe", "parentComponent", "isSuppressed", "name", "objectType", "extentOne"):
                self.assertIn(inherited, ext_mems)
            self.assertIn("healthState", fai.suggest_members("ExtrudeFeature", "healthStat", idx))
            self.assertEqual(fai.owners_of_member("healthState", idx), ["Feature"])
            # Cyclic bases don't hang and merge cleanly
            self.assertEqual(idx["class_members"]["CycA"], ["alpha", "beta"])
            self.assertEqual(idx["class_members"]["CycB"], ["alpha", "beta"])
            fai._MEMO.clear()
            self.assertEqual(fai.load_index(stub_dir=stub, cache_path=os.path.join(td, "c.json"))["properties"], idx["properties"])

    def test_missing_stubs_return_empty(self):
        self.assertEqual(fai.load_index(stub_dir=""), {})


if __name__ == "__main__":
    unittest.main()

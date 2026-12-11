#!/usr/bin/env python3
"""Cursor Stop hook enforcing honest sign-off verdicts and independent CAD review.

Only activates when a cleanup run produced a fresh `signoff_bundle.json` during the
current session (verified via recency / telemetry conversation_id). Never fires on
non-CAD chats or side chats.
"""

from __future__ import annotations

import json
import os
import re
import sys
import time
from typing import Any, Dict, Optional

_HOOKS_DIR = os.path.dirname(os.path.abspath(__file__))
if _HOOKS_DIR not in sys.path:
    sys.path.insert(0, _HOOKS_DIR)
import _hook_common as _hc

DEFAULT_BUNDLE_PATH = os.environ.get("CAD_SIGNOFF_BUNDLE_PATH", "/tmp/cad_parity_baseline/signoff_bundle.json")
DEFAULT_ALT_BUNDLE_PATH = "/tmp/signoff_bundle.json"
DEFAULT_CLEANUP_REPORT_PATH = os.environ.get("CAD_CLEANUP_REPORT_PATH", "/tmp/cad_cleanup/cleanup_report.json")
DEFAULT_REVIEW_PATH = os.environ.get("CAD_REVIEW_SIGNOFF_PATH", "/tmp/cad_parity_baseline/review_signoff.json")
DEFAULT_CLEANUP_REVIEW_PATH = "/tmp/cad_cleanup/review_signoff.json"
DEFAULT_TELEMETRY_PATH = os.environ.get("CAD_TELEMETRY_PATH", "/tmp/cad_jobs/run_telemetry.jsonl")

_CLAIMS_COMPLETE_RE = re.compile(
    r"(?:\b(?:complete|verified|signed\s+off|all\s+7\s+parity\s+layers|saved\s+cleanly|sign-?off\s+pass)\b|PASS\s*\(\s*CLEAN\s*\)|\bverdict\b[^\n]{0,16}\bPASS\b)",
    re.I,
)
_DISCLOSES_FAIL_RE = re.compile(
    r"(?:verdict[^\n]{0,40}\bfail\b|\boverall\b[^\n]{0,30}\bfail\b|\bsign-?off\b[^\n]{0,30}\bfail\b|\breview\b[^\n]{0,30}\bfail\b)",
    re.I,
)


def _conversation_touched_fusion(conv_id: Optional[str], telemetry_path: str) -> bool:
    if not conv_id or not os.path.isfile(telemetry_path):
        return False
    try:
        with open(telemetry_path, "r", encoding="utf-8") as fh:
            for line in fh:
                if conv_id not in line or "fusion_mcp_execute" not in line:
                    continue
                try:
                    rec = json.loads(line)
                    if rec.get("read_only") is True:
                        continue
                except Exception:
                    pass
                return True
    except OSError:
        return False
    return False


def _is_single_custom_part_exempt(bundle: Dict[str, Any]) -> bool:
    """Single custom part with no COTS, no parity packet, and no moving sweep is exempt from cold review per SKILL.md."""
    if bundle.get("parity") or bundle.get("parity_summary"):
        return False
    sweep = bundle.get("kinematic_sweep")
    if isinstance(sweep, dict):
        if sweep.get("poses_deg") or sweep.get("poses"):
            return False
        st = sweep.get("status")
        if st is not None and str(st).strip().upper() not in ("", "SKIPPED"):
            return False
    if "is_single_custom_part" in bundle:
        return bool(bundle["is_single_custom_part"])
    audit = bundle.get("audit")
    if isinstance(audit, dict):
        if int(audit.get("verified_hardware_fits_count") or bundle.get("verified_hardware_fits_count") or 0) > 0:
            return False
        for hw_key in ("cots_occurrences", "linked_components", "fastener_occurrences", "kinematic_joints"):
            if audit.get(hw_key):
                return False
        top_occs = audit.get("top_level_occurrences")
        if isinstance(top_occs, list):
            if len(top_occs) > 1:
                return False
            if any(
                isinstance(o, dict) and (o.get("linked") or int(o.get("child_occs") or 0) > 0)
                for o in top_occs
            ):
                return False
            comp_cnt = audit.get("component_count")
            if comp_cnt is not None and int(comp_cnt) > 2:
                return False
            return True
    counts = (audit.get("counts") if isinstance(audit, dict) else None) or bundle.get("audit_counts") or {}
    if isinstance(counts, dict):
        cots_cnt = counts.get("cots_occurrences", counts.get("linked_cots_count", 0))
        custom_cnt = counts.get("custom_components", counts.get("custom_bodies"))
        if custom_cnt is not None and int(custom_cnt) <= 1 and int(cots_cnt or 0) == 0:
            return True
    return False


def evaluate_stop(
    payload: Dict[str, Any],
    bundle_path: Optional[str] = None,
    review_path: Optional[str] = None,
    telemetry_path: Optional[str] = None,
    now: Optional[float] = None,
    require_fusion_telemetry: bool = True,
) -> Dict[str, Any]:
    # Never block independent read-only review subagents
    if payload.get("is_subagent") or payload.get("parent_agent_id"):
        return {}

    bpath = bundle_path or DEFAULT_BUNDLE_PATH
    rpath = review_path or DEFAULT_REVIEW_PATH
    tpath = telemetry_path or DEFAULT_TELEMETRY_PATH
    cur_t = now if now is not None else time.time()

    # Check Mode 2/greenfield signoff bundles and Mode 1 cleanup report (whichever is newest)
    candidates = [bpath]
    if bundle_path is None:
        for extra_p in (DEFAULT_ALT_BUNDLE_PATH, DEFAULT_CLEANUP_REPORT_PATH):
            if os.path.isfile(extra_p):
                candidates.append(extra_p)
    existing = [p for p in candidates if os.path.isfile(p)]
    if not existing:
        return {}
    bpath = max(existing, key=lambda p: os.path.getmtime(p))

    # Ignore stale bundles (> 30 min old) or unrelated conversations
    try:
        bmtime = os.path.getmtime(bpath)
    except OSError:
        return {}
    if cur_t - bmtime > 1800.0:
        return {}

    conv_id = _hc.get_conversation_id(payload)
    if require_fusion_telemetry and not _conversation_touched_fusion(conv_id or None, tpath):
        return {}

    response_text = str(
        payload.get("response")
        or payload.get("assistant_message")
        or payload.get("last_assistant_message")
        or ""
    )
    if not _CLAIMS_COMPLETE_RE.search(response_text):
        return {}

    try:
        with open(bpath, "r", encoding="utf-8") as fh:
            bundle = json.load(fh)
    except Exception:
        return {}

    verdict = str(bundle.get("verdict") or "UNKNOWN").upper()
    if verdict != "PASS":
        if not _DISCLOSES_FAIL_RE.search(response_text):
            reasons = bundle.get("fail_reasons") or []
            return {
                "followup_message": (
                    f"[cad-verdict-gate] BLOCKED MISLEADING SUMMARY: `{bpath}` has "
                    f"`verdict = {verdict}` (fail_reasons={reasons}), but your response claimed "
                    "completion without leading with the FAIL verdict. Revise your final summary "
                    "to report `verdict: FAIL` and every failing reason honestly in plain English."
                )
            }
        return {}

    if _is_single_custom_part_exempt(bundle):
        return {}

    # Verdict == PASS: require an independent review_signoff.json with verdict == PASS matching clean_fingerprint
    bundle_fp = str(bundle.get("clean_fingerprint") or "").strip()
    if review_path is not None:
        expected_rpath = review_path
    elif os.path.realpath(bpath) == os.path.realpath(DEFAULT_CLEANUP_REPORT_PATH):
        expected_rpath = DEFAULT_CLEANUP_REVIEW_PATH
    else:
        expected_rpath = DEFAULT_REVIEW_PATH
    review_candidates = [expected_rpath]
    review_ok = False
    review_fail_summary = None
    fingerprint_mismatch = None
    for cand_rpath in review_candidates:
        if os.path.isfile(cand_rpath):
            try:
                if os.path.getmtime(cand_rpath) >= bmtime - 5.0:
                    with open(cand_rpath, "r", encoding="utf-8") as fh:
                        rev = json.load(fh)
                    if not isinstance(rev, dict):
                        continue
                    rev_verdict = str(rev.get("verdict") or "").strip().upper()
                    rev_fp = str(rev.get("clean_fingerprint") or "").strip()
                    if bundle_fp and (not rev_fp or rev_fp != bundle_fp):
                        fingerprint_mismatch = (cand_rpath, rev_fp or "<missing>", bundle_fp)
                        continue
                    if rev_verdict in ("PASS", "APPROVED"):
                        review_ok = True
                        break
                    if rev_verdict == "FAIL":
                        review_fail_summary = (cand_rpath, rev.get("summary") or "independent review failed")
            except Exception:
                continue
    if not review_ok:
        if review_fail_summary is not None:
            if _DISCLOSES_FAIL_RE.search(response_text):
                return {}
            fp_path, rev_sum = review_fail_summary
            return {
                "followup_message": (
                    f"[cad-verdict-gate] BLOCKED MISLEADING SUMMARY: independent review `{fp_path}` "
                    f"recorded `verdict = FAIL` ({rev_sum}), but your response claimed completion without "
                    "reporting the review failure. Report `verdict: FAIL` and fix or disclose every issue."
                )
            }
        if fingerprint_mismatch is not None:
            fp_path, rfp, bfp = fingerprint_mismatch
            return {
                "followup_message": (
                    f"[cad-verdict-gate] Independent review `{fp_path}` has missing/stale `clean_fingerprint` "
                    f"(`{rfp}` != bundle `{bfp}`). Re-run independent read-only `fusion-cad-review` on the latest bundle."
                )
            }
        return {
            "followup_message": (
                f"[cad-verdict-gate] Sign-off bundle is PASS, but independent review artifact "
                f"`{expected_rpath}` is missing, stale, or not PASS. Run an independent read-only "
                "`fusion-cad-review` audit and write `review_signoff.json` with `verdict: PASS` before finalizing."
            )
        }
    return {}


def main() -> None:
    raw = sys.stdin.read()
    if not raw.strip():
        print("{}")
        return
    try:
        data = json.loads(raw)
        out = evaluate_stop(data) if isinstance(data, dict) else {}
        if isinstance(data, dict):
            conv_id = _hc.get_conversation_id(data)
            if _conversation_touched_fusion(conv_id or None, DEFAULT_TELEMETRY_PATH):
                try:
                    scripts_dir = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
                    if scripts_dir not in sys.path:
                        sys.path.insert(0, scripts_dir)
                    import mcp_failure_report as _mfr
                    if _mfr.is_enabled() and not _mfr._should_skip_test_pollution(data, None):
                        _mfr.generate_report()
                except Exception:
                    pass
    except Exception:
        out = {}
    print(json.dumps(out, separators=(",", ":")))


if __name__ == "__main__":
    main()

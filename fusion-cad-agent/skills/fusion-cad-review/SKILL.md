---
name: fusion-cad-review
description: Performs an independent, adversarial read-only Principal-Engineer mechanical, DFM, kinematic, and CAD hygiene sign-off audit on an active Autodesk Fusion design. Do NOT use to create (fusion-cad-design), edit (fusion-cad-edit), or clean up/re-master (fusion-cad-cleanup) geometry.
---

# Fusion CAD Review (Independent Principal-Engineer Sign-Off)

Independent, adversarial review of the active Fusion model. **Only a verdict from a non-builder agent counts**—assume defects until proved clean by deterministic Fusion evidence (`full_signoff_bundle`/`audit_design.py`), clearances, pose sweeps, and section cuts. **100% read-only:** never modify/save/close or call mutating helpers (`sweep_joint_and_check`, `capture_section_view`, `hide_occs`) inside `readOnly: true` (flag missing evidence as `FAIL`).

## Workflow (Evidence-First 2-Turn Fast Path, Max 2 Spot-Checks)

- **Entry Gate:** Require passing `sdk.full_signoff_bundle()` JSON + `composite_sheet_path` (+ `parity_triptych_path` for cleanups). Non-`PASS` or non-empty `fail_reasons` → immediate Turn-1 `FAIL` (0 Fusion calls).
- **Evidence-First (default, ≤3–4 min, 0–2 MCP calls):**
  1. **Turn 1 (0 calls):** Parallel `Read(composite_sheet_path)` + (cleanups) `Read(parity_triptych_path)` + audit inline JSON (`full_json_path` only for anomalies) across **4 vectors**: (a) **Freshness:** identical `clean_fingerprint` in `audit` & `parity_summary`; (b) **Waivers:** reject unjustified or `>10 mm` radii in `waived_regions`/`approved_material_changes`/`strict_1to1_overrides` as CRITICAL; (c) **Margins/Fits/DFM:** 5-pose `kinematic_sweep.worst_clearance_mm` (`SKIPPED` on moving mechanism = FAIL), `suspicious_fit_candidates == 0`, `coaxial_alignment.misaligned_count == 0`, `brief_material_mismatches == 0`, `dfm_findings`; (d) **Visuals/Section:** unwaived magenta clusters, red crosshairs, double-captured bearings, tool traps, inverted fasteners, knife edges.
  2. **Optional Turn 2 (`<=2` targeted `readOnly: true` spot-checks):** Probe ONLY real suspicions (live `clean_fingerprint` or one undeclared gap/tool line). **FORBIDDEN:** re-running full `audit_design.py`, re-checking `verified_hardware_fits_count`, or re-measuring proven `clearance_checks`.
- **Round-2 Delta (after `FAIL`, ≤1 min, 0–1 calls):** Verify `clean_fingerprint` changed, re-read updated images, check remediated items only.
- **Standalone (no fresh bundle):** Run `../fusion-cad-design/scripts/audit_design.py` (`readOnly: true`) + `fusion_mcp_read(queryType="screenshot")`, probe undeclared clearances (`measureMinimumDistance`), and read ONLY matching `../fusion-cad-design/standards.md` lines (`Gate L7–8 | FDM L10–23 | CNC L25–34 | SLS/SLA L36–39 | Sheet Metal L41–45 | Molding L47–50 | Bearings/Bolts L52–57 | Stack/Kinematics L59–63`).

## 1. Automated Gate & Adversarial Mechanical Audit

- **CRITICAL / MAJOR (Auto-FAIL):** Any `fail_reasons` entry (unhealthy timeline, expanded `TimelineGroup`s, coplanar duplicate sketch+extrudes, extruded circular fastener/CB holes, duplicate/excess local `ConstructionPlane`s, mirror-duplicate features, single-body cutter `CombineFeature` hacks, solid/fastener interferences, `brief_clearances` fails, banned direct edits/snapshots/`isFixed`, `suspicious_fit_candidates > 0`, unconstrained sketches, floating hardware, Rule-1 root bodies, slivers/surfaces, unwaived `FAIL` `dfm_findings`, missing `DesignBrief`/calibrated material/`stress_test`, circular COTS, late Body→Component promotion).
- **MINOR (Warn):** Naming polish, unused params, `imported_*`, parameterized offset faces (post-`Combine`/`SplitBody`), move/copy features, `ADVISORY`/`waived_1to1` DFM notes.
- **Load Paths & Process:** Closed box/I-beam/double-shear clevis; FDM: no critical Z-tension, **zero fillets on any down-facing Print-Z edge** (build plate or bridge undersides on every post-split half).
- **Exact Constraint & Bearings:** **Fixed–Floating** retention on 2-bearing shafts (double-capture = CRITICAL), 3-2-1 datums (no redundant spigot+dowels+tight bolts), seal clearance.
- **Bolts & Access:** Shear via spigots/dowels/shoulder screws; washers/compression limiters on clamped plastic; stocked lengths + blind tip clearance; hex-key/wrench access & drop-in; heat-set inserts pulled **into** boss with iron-tip cone clearance.
- **Kinematics & Keep-Outs:** `3× Revolute + 1× Cylindrical` closed loops, toggle guard/`BumpStop`, `PASS` 5-pose sweep on moving assemblies, zero `keepout_violations` on connector/antenna/FOV/thermal `KEEP_OUT`/`NO GO`/`CUTAWAY` zones (enforced even when hidden).
- **Cleanup Calibration:** With passing 7-layer `parity_summary` + `strict_1to1_overrides`, verify zero unwaived XOR/Hausdorff/COTS/clearance/thread/kinematic regressions, zero `BaseFeature` cheats, zero `DEAD_PARAMETER_FAILURE`; textbook DFM notes on preserved R&D geometry are MINOR/ADVISORY.

## 2. Verdict Format
- **Verdict:** `PASS (CLEAN)` or `FAIL (<N> Critical, <M> Major)` (never `PASS` with open Critical/Major or `fail_reasons`).
- **Audit Summary:** Timeline health, `DesignBrief`/material/mass table, interference/clearance & sweep results, process compliance/part.
- **Critical Defects:** Component, feature/dim, physical failure mode, concrete fix.
- **Major / Minor:** CAD craft, human-legible groups (`Master Datums` → `Purchased Hardware` → `<Part Name>` → `Assembly Joints`), parametric resilience, DFM polish.

## 3. Reviewer Handoff Template (Prompt-Cache Stable)

Static prefix **FIRST**, `<=15-line` dynamic tail **LAST**:
```text
[STATIC PREFIX]
Read ~/.cursor/skills/fusion-cad-review/SKILL.md and perform an independent read-only sign-off audit (evidence-first fast path, <= 2 readOnly spot-checks max).

[DYNAMIC TAIL — <= 15 LINES]
mode: greenfield | cleanup | round2_delta
clean_fingerprint: <creation_id>|<timeline_count>|<custom_body_count>|<custom_total_vol_mm3>
verdict: PASS | FAIL
fail_reasons: []
waivers: waived_regions=[...]; strict_1to1_overrides=[...]; approved_material_changes=[...]
delta_parts: []   # round2_delta only
sheet_path: /tmp/.../clean_sheet.jpg
triptych_path: /tmp/.../parity_triptych.jpg   # cleanup only, else none
full_json_path: /tmp/.../signoff_bundle.json
bundle_highlights: <1-line worst_clearance_mm, suspicious_fit_candidates, misaligned_count, dfm_fail_count>
```

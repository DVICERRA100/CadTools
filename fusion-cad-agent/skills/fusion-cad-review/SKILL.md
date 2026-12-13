---
name: fusion-cad-review
description: Performs an independent, adversarial read-only Principal-Engineer mechanical, DFM, kinematic, and CAD hygiene sign-off audit on an active Autodesk Fusion design. Do NOT use to create (fusion-cad-design), edit (fusion-cad-edit), or clean up/re-master (fusion-cad-cleanup) geometry.
---

# Fusion CAD Review (Independent Principal-Engineer Sign-Off)

Independent, adversarial review of the active Fusion model. **Only a non-builder verdict counts**: assume defects until Fusion evidence (`full_signoff_bundle`/`audit_design.py`), clearances, pose sweeps, and section cuts prove clean. **100% read-only:** never modify, save, close, or call mutating helpers (`sweep_joint_and_check`, `capture_section_view`, `hide_occs`) inside `readOnly: true` (missing evidence = `FAIL`).

## Workflow (Evidence-First 2-Turn Fast Path, Max 2 Spot-Checks)

- **Entry Gate:**
  - **Greenfield / Mode 2:** Require passing `full_signoff_bundle()` (or split `verify_assembly_signoff()` + `render_signoff_sheets()`) JSON + `composite_sheet_path` (+ `parity_triptych_path` for cleanups). Non-`PASS` -> Turn-1 `FAIL` (0 calls).
  - **Mode 1 Tidy:** Require `/tmp/cad_cleanup/cleanup_report.json` (`verdict == "PASS"`, `geometry_invariance.status == "PASS"`) + `before_sheet.jpg` + `clean_sheet.jpg`; verify `0` drift/regressions, `0` stale X-Refs, clean joints.
- **Receipt:** Write `{"verdict":"PASS"|"FAIL","mode":"...","clean_fingerprint":"...","summary":"..."}` to `/tmp/cad_cleanup/review_signoff.json` (Mode 1) or `/tmp/cad_parity_baseline/review_signoff.json` (Mode 2/Greenfield).
- **Evidence-First (<=3-4 min, 0-2 calls):**
  1. **Turn 1 (0 calls):** Parallel `Read(composite_sheet_path)` + (cleanups) `Read(parity_triptych_path)` + audit JSON across **4 vectors**: (a) **Freshness:** matching `clean_fingerprint` in `audit` & `parity_summary`; (b) **Waivers:** reject unjustified waivers or `>10 mm` radii (`waived_regions`, `approved_material_changes`, `strict_1to1_overrides`, `approved_dropped_cots`, `approved_cots_replacements`, `waived_cots_collisions`, `waived_keepouts`, `custom_fastener`) as CRITICAL (except user-approved Bucket-1 fixes); (c) **Margins/Fits/DFM:** 5-pose `kinematic_sweep.worst_clearance_mm` (`SKIPPED` on moving mechanism = FAIL), `suspicious_fit_candidates == 0`, `coaxial_alignment.misaligned_count == 0`, `brief_material_mismatches == 0`, `dfm_findings`; (d) **Visuals:** magenta clusters, red crosshairs, double-captured bearings, connector/tool traps, inverted fasteners, knife edges.
  2. **Optional Turn 2 (`<=2` `readOnly: true` spot-checks):** Probe ONLY real suspicions (live `clean_fingerprint` or one undeclared gap/access line). Never re-run full `audit_design.py`.
- **Round-2 Delta (<=1 min, 0-1 calls):** Confirm `clean_fingerprint` changed, re-read updated images, verify fixes only.
- **Standalone (no bundle):** `readOnly: true`: `import os,sys; sys.path.insert(0,os.path.expanduser('~/.cursor/skills/fusion-cad-design/scripts')); import audit_design as ad,adsk.core,adsk.fusion; print(ad.audit(adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)))` + screenshot; read matching `../fusion-cad-design/standards.md` (`Gate L7-8 | FDM L10-23 | CNC L25-34 | SLS/SLA L36-39 | Sheet Metal L41-45 | Molding L47-50 | Bearings/Bolts/COTS L52-58 | Stack/Kinematics L60-64`).

## 1. Automated Gate & Adversarial Mechanical Audit

- **CRITICAL / MAJOR (Auto-FAIL):** Any `fail_reasons` entry (unhealthy timeline, `out_of_date_references > 0`, expanded groups, duplicate coplanar extrudes, extruded fastener/CB holes, `hand_modeled_fasteners`, excess planes, mirror duplicates, cutter `CombineFeature` hacks, interferences, `brief_clearances` fails, banned direct edits/snapshots/`isFixed`, `suspicious_fit_candidates > 0`, unconstrained sketches, floating hardware, Rule-1 root bodies, slivers/surfaces, unwaived `FAIL` `dfm_findings`, missing `DesignBrief`/material/`stress_test`, **`DEAD_PARAMETER_FAILURE`**, circular COTS, late promotion).
- **MINOR (Warn):** Naming polish, `imported_*`, offset faces, move/copy features, `ADVISORY`/`waived_1to1` DFM notes (never downgrade `DEAD_PARAMETER_FAILURE`).
- **Load Paths & Process:** Closed box/I-beam/double-shear clevis; FDM: no critical Z-tension, **zero fillets on down-facing Print-Z edges** per half.
- **Exact Constraint & Bearings:** **Fixed-Floating** on 2-bearing shafts (double-capture = CRITICAL), 3-2-1 datums, seal clearance.
- **Serviceability & Connector/Wiring Access (Mandatory):** Verify every PCB `J*`/`CN*`/`USB`/power plug and ZIF latch is physically reachable and unobstructed for assembly/maintenance, and check harness routing paths.
- **COTS Sub-Assembly Integrity (Mandatory):** Verify every shifted COTS assembly moved ALL recursive children uniformly (no detached gearbox/linkage) and matches its mirror pair within `0.05 mm`.
- **Fastener Head Bearing & Axial Engagement (Mandatory):** Verify flat perpendicular head bearing face (no pointed V-gables/angled seats), `>= 0.50 mm` radial ledge (or washer), `>= 1.0× D` axial engagement with zero PCB shank terminations, shear via spigots/dowels/shoulder screws, stocked lengths (no downsized diameters), tool access, and inserts pulled **into** boss.
- **Kinematics & Keep-Outs:** `3× Revolute + 1× Cylindrical` loops, toggle guard/`BumpStop`, `PASS` 5-pose sweep on moving assemblies, zero `keepout_violations` (`KEEP_OUT`/`NO GO`/`CUTAWAY`, even when hidden).
- **Cleanup Calibration:** With passing 7-layer `parity_summary` + `strict_1to1_overrides`, verify zero unwaived regressions, `BaseFeature` cheats, or `DEAD_PARAMETER_FAILURE`; preserved R&D DFM is MINOR.

## 2. Verdict Format
- **Verdict:** `PASS (CLEAN)` or `FAIL (<N> Critical, <M> Major)` (never `PASS` with open Critical/Major or `fail_reasons`).
- **Summary:** Timeline health, `DesignBrief`/material/mass, clearances/sweep, process compliance.
- **Critical Defects:** Component, feature/dim, physical failure mode, concrete fix.
- **Major / Minor:** CAD craft, groups (`Master Datums` -> `<Part Name>` -> `Purchased Hardware` -> `Assembly Joints`), parametric resilience, DFM polish.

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

**Messages:** Explain findings in plain mechanical English and embed `sheet_path`/`triptych_path` (`![caption](/abs/path.jpg)`).

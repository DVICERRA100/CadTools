---
name: fusion-cad-review
description: Performs an independent, adversarial read-only Principal-Engineer mechanical and CAD hygiene sign-off audit on an active Autodesk Fusion design. Use when reviewing a completed CAD model, verifying printability or machinability, checking interferences, clearances, kinematics, and load paths, or running a final sign-off gate before manufacturing. Do NOT use when the user asks to create (`fusion-senior-cad`), edit (`fusion-cad-edit`), or clean up/re-master (`fusion-cad-cleanup`) geometry.
---

# Fusion CAD Review (Independent Principal-Engineer Sign-Off Gate)

Conduct an independent, adversarial review of the active Autodesk Fusion model. **Only a verdict from an agent that did not build the model counts**—assume defects exist until proved clean by deterministic Fusion evidence (`full_signoff_bundle` / `audit_design.py`), minimum-clearance measurements, kinematic pose sweeps, and visual section cuts. **100% read-only:** never modify, save, or close the document (never call mutating helpers like `sweep_joint_and_check`, `capture_section_view`, or `hide_occs` inside `readOnly: true`—inspect the builder's evidence bundle or flag missing evidence in a `FAIL` item).

## Review Workflow (Evidence-First 2-Turn Fast Path, Max 2 Spot-Checks)

- **Pre-Review Entry Gate:** Builder supplies a passing **`sdk.full_signoff_bundle()`** JSON summary + `composite_sheet_path` (+ `parity_triptych_path` for cleanups). If `verdict != "PASS"` or `fail_reasons` is non-empty, issue `FAIL` immediately on Turn 1 without burning Fusion calls.
- **Evidence-First Mode (default, target ≤ 3–4 min, 0–2 MCP calls max):**
  1. **Turn 1 (Parallel Reads, 0 Fusion calls):** In parallel, `Read(composite_sheet_path)` **AND** (for cleanups) `Read(parity_triptych_path)` while auditing the inline `full_signoff_bundle` JSON (read `full_json_path` only when drilling into a specific anomaly). Attack these **4 adversarial vectors**:
     - **1. Anti-Tamper Freshness:** Confirm `clean_fingerprint` matches identically across `audit` and `parity_summary`.
     - **2. Waiver Scope Audit:** Scrutinize every `waived_regions`, `approved_material_changes`, and `strict_1to1_overrides` entry — reject unjustified or overly broad radii (`> 10 mm`) as CRITICAL.
     - **3. Worst-Pose Margins, Suspicious Fits & DFM:** Check `kinematic_sweep.worst_clearance_mm` across all 5 poses (flag `SKIPPED` on moving mechanisms), `suspicious_fit_candidates == 0`, `coaxial_alignment.misaligned_count == 0`, `brief_material_mismatches == 0`, and `dfm_findings` (separate hard air-bridged ceilings from approved print-proven overrides).
     - **4. Visual & Section Audit:** Inspect composite (`iso`/`internal`/`hatched_section`) + triptych Row 3 for unwaived magenta clusters, red crosshairs, bearing double-capture, tool-access traps, inverted fasteners, or knife edges.
  2. **Optional Turn 2 (Hard Budget: `<= 2` targeted `readOnly: true` spot-checks):** ONLY probe an actual suspicion (e.g., live `clean_fingerprint` freshness or one undeclared gap/tool-access line). **FORBIDDEN:** Do NOT re-run full `audit_design.py`, re-iterate fasteners already in `verified_hardware_fits_count`, or re-measure proven `clearance_checks`.
  3. **Issue Final Verdict (`PASS (CLEAN)` or `FAIL`).**
- **Scoped Round-2 Delta Review (after a `FAIL`):** Confirm `clean_fingerprint` updated, re-read only updated images, and verify only remediated items (**≤ 1 min, 0–1 MCP calls**).
- **Standalone Mode (no fresh evidence bundle):** Run `../fusion-senior-cad/scripts/audit_design.py` (`readOnly: true`) + `fusion_mcp_read(queryType="screenshot")` on key angles, probe critical undeclared clearances (`measureMinimumDistance`), and read ONLY the relevant process section of `../fusion-senior-cad/standards.md` (`Gate L17–21 | FDM L25–39 | CNC L43–53 | SLS/SLA L57–61 | Sheet Metal L65–70 | Molding L74–78 | Bearings/Bolts L82–91 | Stack/Kinematics L95–100`).

## 1. Automated Audit Gate (`full_signoff_bundle` / `audit_design.py`)

Rely directly on `full_signoff_bundle.fail_reasons` / `failures` (already harmonized with `fusion-senior-cad`) — **any non-empty entry blocks `PASS`**:
- **CRITICAL / MAJOR (Auto-FAIL):** Any `fail_reasons` entry (unhealthy timeline nodes, solid/fastener-crash interferences, `brief_clearances` failures, banned direct edits/snapshots/`isFixed`, `suspicious_fit_candidates > 0`, unconstrained sketches, floating/unseated hardware, Rule-1 root bodies, slivers/surfaces, unwaived `FAIL` `dfm_findings`, missing `DesignBrief`/calibrated material/parametric `stress_test`, circular COTS drivers, or late Body→Component promotion). Never manually re-verify `verified_hardware_fits_count` unless a crash or missing thread is suspected.
- **MINOR (Warn Only):** Naming polish, `offset_planes_per_comp > 3`, unused params, `imported_*`, parameterized offset faces (verify post-`Combine`/`SplitBody`), move/copy features, and `ADVISORY` / `waived_1to1` DFM notes.

## 2. Adversarial Mechanical, Kinematic & Visual Audit

Verify against the evidence bundle (probe with `readOnly: true` `measureMinimumDistance` ONLY for undeclared critical gaps; cite `standards.md` line ranges above for process-specific numbers):
- **Load Paths & Process Physics:** Closed box / I-beam / double-shear clevis along primary loads; for FDM, no critical Z-layer tension and **zero fillets on any down-facing Print-Z edge** (build plate OR internal bridge undersides across *every* post-split half).
- **Exact Constraint & Bearings:** Confirm **Fixed–Floating** bearing retention on two-bearing shafts (double-capture = CRITICAL), 3-2-1 datum hierarchy (no redundant spigot + dowels + tight bolts), and bearing seal clearance.
- **Bolted Joint Mechanics & Access:** Shear via spigots/dowels/shoulder screws (not threads); washers/compression limiters on clamped plastic; stocked lengths + blind-hole tip clearance; straight-line hex-key/wrench access & drop-in room; heat-set inserts pulled **into** the boss with iron tip cone clearance.
- **Kinematics & Packaging:** `3× Revolute + 1× Cylindrical` on closed loops (no lockup), toggle guard / `BumpStop`, `PASS` 5-pose `kinematic_sweep` on moving assemblies, plus mated connector, cable bend, and motor thermal `KEEP_OUT` volumes.
- **Visual & Section Inspection:** Inspect the attached composite (`clean_sheet.jpg`, `1×2` or `2×2` via 1 `Read` call; or read-only `fusion_mcp_read` screenshots in standalone mode) + `parity_triptych.jpg` for floating bodies, fillet/chamfer artifacts, accidental cut-throughs, misaligned bolt patterns, inverted fasteners, and knife edges.

*(Cleanup parity calibration: on `fusion-cad-cleanup` handoffs with a passing 7-layer `parity_summary` and `strict_1to1_overrides`, confirm zero unwaived XOR/Hausdorff/COTS/clearance/thread/kinematic regressions, zero custom `BaseFeature` cheats, and zero `DEAD_PARAMETER_FAILURE`; treat textbook DFM notes on preserved R&D geometry as MINOR/ADVISORY.)*

## 3. Verdict Format

- **Verdict:** `PASS (CLEAN)` or `FAIL (<N> Critical, <M> Major)`
- **Audit Summary:** Timeline health, `DesignBrief` & material/mass table, interference/clearance & kinematic sweep results, process compliance per part
- **Critical Defects (must fix before sign-off):** Component, feature/dimension, physical failure mode, concrete fix
- **Major / Minor Improvements:** CAD craft, human-legible timeline groups (`Master Datums` → `Purchased Hardware` → `<Part Name>` → `Assembly Joints`), parametric resilience, DFM polish
- **Sign-off rule:** Never issue `PASS` while any Critical/Major defect or `fail_reasons` entry remains unresolved.

## 4. Reviewer Handoff Template (Prompt-Cache Stable)

When spawning an independent `fusion-cad-review` subagent, keep static review instructions **strictly FIRST** and append ONLY this `< 15-line` dynamic tail **strictly LAST** so the prompt prefix stays cache-hot across rounds:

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

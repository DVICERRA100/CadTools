---
name: fusion-cad-review
description: Performs an independent, adversarial Principal-Engineer mechanical and CAD hygiene sign-off audit on an active Autodesk Fusion design. Use when reviewing a completed CAD model, verifying printability or machinability, checking interferences, clearances, kinematics, and load paths, or running a final sign-off gate before manufacturing.
---

# Fusion CAD Review (Independent Principal-Engineer Sign-Off Gate)

Conduct an independent, adversarial review of the active Autodesk Fusion model. **Only a verdict from an agent that did not build the model counts**—assume defects exist until proved clean by deterministic Fusion evidence (`verify_and_capture` / `audit_design.py`), minimum-clearance measurements, kinematic pose sweeps, and visual section cuts. **100% read-only:** never modify, save, or close the document (and never call mutating helpers like `sweep_joint_and_check`, `capture_section_view`, or `hide_occs` inside `readOnly: true`—Fusion throws on mutations in read-only mode; inspect the builder's tool-generated evidence bundle or request a missing capture in a `FAIL` item).

## Review Workflow (Evidence-First Fast Path)

- **Evidence-First Mode (default when caller provides a `sdk.verify_and_capture()` JSON bundle + 2×2 composite JPEG):**
  1. **Turn 1:** `Read(sheet_path)` (contains `iso`, `iso_rear_bottom`, `internal_hidden/top`, and `hatched_section`) while auditing the tool-generated JSON bundle (`audit`, `clearance_checks`, `dfm_findings`, `stress_test`, `kinematic_sweep`, `intended_fit_candidates`).
  2. **Turn 2:** Issue `PASS (CLEAN)` or `FAIL` immediately — **0 redundant Fusion re-runs** unless a suspicious anomaly, missing `brief["clearances"]`, or unverified `intended_fit_candidate` requires a targeted `readOnly: true` probe (`measureMinimumDistance` / face-normal read / `fusion_mcp_read(queryType="screenshot")`).
- **Standalone Mode (when invoked directly without a fresh evidence bundle):**
  1. Run `../fusion-senior-cad/scripts/audit_design.py` (`readOnly: true`) + `fusion_mcp_read(queryType="screenshot")` on key angles.
  2. Probe any undeclared critical clearances with a short `readOnly: true` `measureMinimumDistance` script.
  3. Issue explicit `PASS (CLEAN)` or `FAIL` verdict with severity-ranked findings.

## 1. Automated Audit Gate (`audit_design.py` / `verify_and_capture`)

Severities are strictly harmonized with `fusion-senior-cad`—**any `fail_reasons` entry blocks `PASS`**:

- **CRITICAL (Auto-FAIL):**
  - Unhealthy custom timeline items (`unhealthy_features`, including inside collapsed timeline groups)
  - Cross-component solid `interferences` (`> 0.01 mm³`, exact zero-intra-COTS B-Rep check)
  - `fastener_crash_interferences` (buried screws `> 25%` fastener volume or `> 25 mm³` on small fasteners—never wave off as "thread overlap")
  - `brief_clearances` violations (`clearance_checks` measured `< min_mm` or `> max_mm`, or `UNRESOLVED`/`ERROR` pairs) or zero-clearance welds on moving/slip/CB/hex-pocket interfaces
  - Banned direct edits (`DeleteFaceFeature` on custom geometry, unparameterized or `> 1.0 mm` `OffsetFacesFeature`), `snapshots` (`Capture Position`), or `isFixed = True` sketch cheats
  - Unverified `intended_fit_candidates`: confirm every entry (using `overlap_frac` & `hw_bbox_mm`) is a genuine thread/heat-set/press fit (not a clearance-hole crash or buried head)
  - Circular COTS/custom driver dependencies or late `Body → Component` promotion breaking fastener/joint refs
- **MAJOR (Blocks `PASS`):**
  - `unconstrained_sketches` (non-spline/non-text), `floating_occurrences`, `hidden_occurrences` / `hidden_custom_bodies`, `rule1_root_bodies` on finished multi-part assemblies, `sliver_or_surface_bodies` (`< 10 mm³` or open surfaces)
  - Missing `DesignBrief` / uncalibrated default `Steel` material on plastic or aluminum parts when mass/CG matters; missing `stress_test` (`status: "SKIPPED"`) on parametric designs with dimensional `fx` knobs when signing off for manufacturing
  - Fits sized from generic tables instead of measured COTS geometry
- **MINOR (Warn / Polish — Does Not Block `PASS` Alone):**
  - `default_named` custom items, `offset_planes_per_comp > 3`, `unused_user_parameters`, `imported_history_groups` / `imported_unhealthy_features`, `parameterized_offset_faces` (verify each follows `Combine Cut` / `SplitBody`), `move_or_copy_features` (prefer Component instancing), static `dfm_findings` (distinguish real defects from user-approved print-proven geometry).

## 2. Mechanical Physics, Kinematics & DFM Audit

Verify against the evidence bundle (and run a targeted `readOnly: true` `measureMinimumDistance` probe ONLY if a critical gap wasn't already measured in `clearance_checks`):

- **Load Paths & Anisotropy:** Closed box / I-beam / double-shear clevis geometry along primary loads; for FDM, no critical tension/bending across Z-layer lines, **zero fillets on any down-facing Print-Z horizontal edge** (build plate OR internal bridge undersides across *every* post-split half; check `dfm_findings`), teardrop horizontal bores `> Ø4 mm`, `0.2 mm` sacrificial bridges on down-facing counterbores.
- **Exact Constraint & Bearings:** Confirm **Fixed–Floating** bearing retention on two-bearing shafts (flag double-captured bearings as CRITICAL), 3-2-1 datum hierarchy (no redundant spigot + dowels + tight bolts), and `>= 0.15 mm` radial seal clearance.
- **Bolted Joint Mechanics & Access:** Shear carried by spigots/dowels/shoulder screws (not threads); washers/compression limiters on structural clamped plastic; stocked screw lengths with `>= 1.5 mm` blind-hole tip clearance; straight-line hex-key/wrench access & `1.2×` drop-in room; heat-set inserts pulled **into** the boss with soldering-iron tip cone clearance; FDM CB `>= head_OD + 0.30 mm` and hex pocket `>= nut_AF + 0.25 mm`.
- **Quantitative Clearances & 5-Pose Kinematic Sweep:** Confirm `clearance_checks` covers every moving/mating seam. For assemblies with non-rigid joints, verify `3× Revolute + 1× Cylindrical` in `kinematic_joints` (no closed-loop lockup), transmission angle `μ >= 25°` (or compliant `BumpStop`), and a `PASS` 5-pose `kinematic_sweep` log (`0/25/50/75/100%`) in the evidence bundle—including mated connector + `5× OD` cable `KEEP_OUT` volumes and motor thermal keep-outs. (Do NOT call `sweep_joint_and_check` yourself under `readOnly: true`; flag as missing evidence if omitted on a moving mechanism.)
- **Other Processes (`standards.md`):** CNC (`R_vert >= tool_R + 0.25 mm`, no ball-milled external bottom fillets, setup-grouped deburr chamfers last); Sheet Metal (`>= 2t + R` hole-to-bend, valid Flat Pattern); Injection Mold (`>= 1–2°` draft before fillets/shell, ribs `<= 0.5–0.6× t`, sharp parting line).

## 3. Visual Verification Gate

Inspect the caller's 2×2 composite JPEG (`sdk.capture_composite_sheet()` / `sdk.verify_and_capture()` — 1 `Read` call) covering:
1. Front/top isometric (`iso`) and rear/bottom isometric (`iso_rear_bottom`)
2. Internal view with occluding shells hidden (or `top` on open single parts)
3. Hatched **section cut** through bearing stacks, fastener bores, alignment lips, or clevis stacks

If no sheet was attached (standalone mode), use read-only `fusion_mcp_read(queryType="screenshot", direction=..., width=640, height=640)`—never mutate visibility or add/delete `SectionAnalysis` under `readOnly: true`. Inspect for floating bodies, chamfer/fillet artifacts, accidental cut-throughs, misaligned bolt patterns, and knife edges.

*(Calibration note: If the user is recreating or cleaning up a physically print-proven / R&D part — e.g. via `fusion-cad-cleanup` with a `verify_cad_parity()` `PASS` receipt and `brief["strict_1to1_overrides"]` — confirm that the 7-layer parity receipt passed (zero unwaived XOR/Hausdorff/COTS/clearance/thread/kinematic regressions, zero custom `BaseFeature` cheats, zero `DEAD_PARAMETER_FAILURE`) and treat textbook DFM notes on explicitly preserved R&D geometry as **MINOR/ADVISORY** rather than sign-off blockers.)*

## 4. Verdict Format

- **Verdict:** `PASS (CLEAN)` or `FAIL (<N> Critical, <M> Major)`
- **Audit Summary:** Timeline health, `DesignBrief` & material/mass table, 3-Bucket interference & clearance results, kinematic sweep result, process compliance per part
- **Critical Defects (must fix before sign-off):** Component, feature/dimension, physical failure mode, concrete fix
- **Major / Minor Improvements:** CAD craft, Gold-Standard human-legible timeline groups (`Master Datums` → `Purchased Hardware` → `<Part Name>` → `Assembly Joints`), parametric resilience, DFM polish
- **Sign-off rule:** Never issue `PASS` while any Critical or Major defect, or any `audit_design.py` `fail_reasons` entry, remains unresolved.

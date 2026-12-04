---
name: fusion-cad-review
description: Performs an independent, adversarial Principal-Engineer mechanical and CAD hygiene sign-off audit on an active Autodesk Fusion design. Use when reviewing a completed CAD model, verifying printability or machinability, checking interferences, clearances, kinematics, and load paths, or running a final sign-off gate before manufacturing.
---

# Fusion CAD Review (Independent Principal-Engineer Sign-Off Gate)

Conduct an independent, adversarial review of the active Autodesk Fusion model. **Only a verdict from an agent that did not build the model counts**—assume defects exist until proved clean by deterministic audit output, minimum-clearance measurements, kinematic pose sweeps, and visual section cuts. **100% read-only:** never modify, save, or close the document.

## Review Workflow

```text
Review Progress:
- [ ] 1. Run `../fusion-senior-cad/scripts/audit_design.py` (read-only) — verify creationId & DesignBrief
- [ ] 2. Audit mechanical physics: load paths, Fixed–Floating bearings, 3-2-1 constraint, bolted joints, stack-ups
- [ ] 3. Verify quantitative clearances (`measureMinimumDistance`), 5-pose kinematic sweeps, & process DFM (`standards.md`)
- [ ] 4. Inspect multi-view + internal + cross-section viewport captures
- [ ] 5. Issue explicit `PASS (CLEAN)` or `FAIL` verdict with severity-ranked findings
```

## 1. Automated Audit Gate (`audit_design.py`)

Run `../fusion-senior-cad/scripts/audit_design.py` read-only. Severities are strictly harmonized with `fusion-senior-cad`—**any `fail_reasons` entry blocks `PASS`**:

- **CRITICAL (Auto-FAIL):**
  - Unhealthy custom timeline items (`unhealthy_features`, including inside `GRP_` groups)
  - Cross-component solid `interferences` (`> 0.01 mm³`, BBox-prefiltered across *all* PCB/dense bodies)
  - `fastener_crash_interferences` (buried screws `> 25%` fastener volume or `> 25 mm³` on small fasteners—never wave off as "thread overlap")
  - Banned direct edits (`DeleteFaceFeature` on custom geometry, unparameterized or `> 1.0 mm` `OffsetFacesFeature`), `snapshots` (`Capture Position`), or `isFixed = True` sketch cheats
  - Unverified `intended_fit_candidates`: manually confirm every entry is a genuine thread/heat-set/press fit (not a clearance-hole crash or buried head)
  - Zero-clearance welds (`measureMinimumDistance < min_clr` on moving/slip/CB/hex-pocket interfaces) or upside-down/unengaged fasteners
  - Circular COTS/custom driver dependencies or late `Body → Component` promotion breaking fastener/joint refs
- **MAJOR (Blocks `PASS`):**
  - `unconstrained_sketches` (non-spline/non-text), `floating_occurrences`, `hidden_occurrences` / `hidden_custom_bodies`, `rule1_root_bodies` on finished multi-part assemblies, `sliver_or_surface_bodies` (`< 10 mm³` or open surfaces)
  - Missing `DesignBrief` / uncalibrated default `Steel` material on plastic or aluminum parts when mass/CG matters
  - Fits sized from generic tables instead of measured COTS geometry
- **MINOR (Warn / Polish — Does Not Block `PASS` Alone):**
  - `default_named` custom items, `offset_planes_per_comp > 3`, `unused_user_parameters`, `imported_history_groups` / `imported_unhealthy_features`, `parameterized_offset_faces` (verify each follows `Combine Cut` / `SplitBody`), `move_or_copy_features` (prefer Component instancing).

## 2. Mechanical Physics, Kinematics & DFM Audit

Measure directly with short read-only scripts (verify `up_axis` first):

- **Load Paths & Anisotropy:** Closed box / I-beam / double-shear clevis geometry along primary loads; for FDM, no critical tension/bending across Z-layer lines, **zero fillets on any down-facing Print-Z horizontal edge** (build plate OR internal bridge undersides across *every* post-split half), teardrop horizontal bores `> Ø4 mm`, `0.2 mm` sacrificial bridges on down-facing counterbores.
- **Exact Constraint & Bearings:** Confirm **Fixed–Floating** bearing retention on two-bearing shafts (flag double-captured bearings as CRITICAL), 3-2-1 datum hierarchy (no redundant spigot + dowels + tight bolts), and `>= 0.15 mm` radial seal clearance.
- **Bolted Joint Mechanics & Access:** Shear carried by spigots/dowels/shoulder screws (not threads); washers/compression limiters on structural clamped plastic; stocked screw lengths with `>= 1.5 mm` blind-hole tip clearance; straight-line hex-key/wrench access & `1.2×` drop-in room; heat-set inserts pulled **into** the boss with soldering-iron tip cone clearance; FDM CB `>= head_OD + 0.30 mm` and hex pocket `>= nut_AF + 0.25 mm`.
- **Quantitative Clearances & 5-Pose Kinematic Sweep:** Measure `measureMinimumDistance` on every moving/mating seam. For assemblies with non-rigid joints, verify `3× Revolute + 1× Cylindrical` (no closed-loop lockup), transmission angle `μ >= 25°` (or compliant `BumpStop` engagement before toggle), and zero collisions across **`0% / 25% / 50% / 75% / 100%`** poses—including mated connector + `5× OD` cable `KEEP_OUT` volumes and motor thermal keep-outs.
- **Other Processes (`standards.md`):** CNC (`R_vert >= tool_R + 0.25 mm`, no ball-milled external bottom fillets, setup-grouped deburr chamfers last); Sheet Metal (`>= 2t + R` hole-to-bend, valid Flat Pattern); Injection Mold (`>= 1–2°` draft before fillets/shell, ribs `<= 0.5–0.6× t`, sharp parting line).

## 3. Visual Verification Gate

Prefer **1 compact 2×2 JPEG contact sheet** (`sdk.capture_contact_sheet()`, `480×480` tiles → `960×960` JPEG in ~110 ms = 1 `Read` call) instead of 4–5 separate `1600×1000` PNGs. If fresh contact sheets and `audit_design.py` output were already attached by the caller, inspect them directly and only capture additional angles (e.g., hidden-shell internal view or section cut) if a specific detail is unclear:
1. Front/top isometric and rear/bottom isometric
2. Internal view with occluding shells hidden
3. At least one **section cut** through bearing stacks, fastener bores, alignment lips, or clevis stacks

Inspect for floating bodies, chamfer/fillet artifacts, accidental cut-throughs, misaligned bolt patterns, and knife edges.

*(Calibration note: If the user is recreating a physically print-proven part, distinguish genuine assembly/crash defects from textbook FDM conservatism so the user can choose which DFM tweaks to take.)*

## 4. Verdict Format

- **Verdict:** `PASS (CLEAN)` or `FAIL (<N> Critical, <M> Major)`
- **Audit Summary:** Timeline health, `DesignBrief` & material/mass table, 3-Bucket interference & clearance results, kinematic sweep result, process compliance per part
- **Critical Defects (must fix before sign-off):** Component, feature/dimension, physical failure mode, concrete fix
- **Major / Minor Improvements:** CAD craft, Gold-Standard timeline order (`GRP_01 → GRP_N`), parametric resilience, DFM polish
- **Sign-off rule:** Never issue `PASS` while any Critical or Major defect, or any `audit_design.py` `fail_reasons` entry, remains unresolved.

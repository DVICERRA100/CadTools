---
name: fusion-cad-cleanup
description: Cleans up, refactors, or re-masters a messy/prototype Autodesk Fusion CAD file and its design history into a clean, fully parametric, properly grouped assembly with mathematically and visually proven final CAD parity (7-layer ASM B-Rep XOR + Hausdorff + COTS/clearance/thread/kinematic verification + pixel-locked difference triptych). Use when the user asks to clean up a dirty Fusion file, fix CAD history/timeline hygiene, convert a prototype into a clean parametric assembly, or re-master a Fusion design while preserving exact geometry.
---

# Fusion CAD Cleanup & Re-Mastering (R&D Parity Engine)

Turn a messy prototype Autodesk Fusion file into a clean, fully parametric, collapsed-timeline, Principal-Engineer assembly with **mathematically and visually proven final CAD parity** — without breaking fast R&D iteration and without ever mutating the user's original Dirty file.

**Shared Engine (Single Source of Truth):** This skill shares `~/.cursor/skills/fusion-senior-cad/scripts/` (`cad_sdk.py`, `cad_parity.py`, `audit_design.py`, `shape2d.py`) and the `fusion-cad-guard.py` hook. **NEVER** duplicate engine code, **NEVER** copy-paste raw B-Reps (`baseFeatures.add` / `TemporaryBRepManager` / STEP re-import) into a clean rebuild, and **NEVER** mutate, save, or close the original Dirty document.

## Hard Isolation & Anti-Cheat Invariants

1. **Dirty File Is Strictly Read-Only:** Always build inside a brand-new Clean sibling document (or explicit copy for `SURGICAL_REWRITE`), wrapped in `with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):`. `cleanup_stage` verifies `CLEAN_CID != DIRTY_CID`, snapshots Dirty's `(isModified, timeline.count, body_count, occ_count)` before/after every script, and rolls back Clean on exception.
2. **Zero Tab-Switch Rebuild Loop:** Extract 100% of Dirty's geometry, `.smt` B-Rep baseline, locked orthographic baseline PNGs, COTS URNs/transforms, clearances, threads, and joints in **ONE read-only Phase-0 call**, then build Clean exclusively from `spec_packet.json` without flipping back to Dirty.
3. **No B-Rep Copy-Paste Cheats:** `fusion-cad-guard.py` blocks `baseFeatures.add`, `TemporaryBRepManager.get`, and `importToTarget*` in mutating scripts (`readOnly: false`), and `audit_design.py` FAILs any custom `BaseFeature` (only exempting explicit user-approved `# ALLOW_LOCAL_COTS_IMPORT` or `# ALLOW_BASE_FEATURE_FALLBACK` for organic/T-Spline seeds).
4. **No Self-Comparison & No Parametric Theater:** `sdk.verify_cad_parity()` refuses `clean.creationId == dirty.creationId`, and `sdk.stress_test_params_batch(..., require_sensitivity=True)` FAILs (`DEAD_PARAMETER_FAILURE`) if bumping dimensional `fx` parameters produces zero geometric change.

---

## Phase 0 — Single-Call Forensic Triage & Baseline Snapshot (`readOnly: true`)

Run **ONE** `fusion_mcp_execute(..., readOnly=True)` script on the open Dirty document:

```python
import sys, os, json
import adsk.core, adsk.fusion
p = os.path.expanduser("~/.cursor/skills/fusion-senior-cad/scripts")
if p not in sys.path:
    sys.path.insert(0, p)
import cad_parity as cp

def run(_context: str):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    summary = cp.extract_forensic_packet(
        des,
        out_dir="/tmp/cad_parity_baseline",
        include_locked_pngs=True,
    )
    return json.dumps(summary, indent=2)
```

What Phase 0 produces automatically in `< 3 s`:
- `triage.verdict`: **`CLEAN`** | **`SURGICAL_REWRITE`** | **`CLEAN_SHEET_REMASTER`**
  - If **`CLEAN`**: stop immediately and tell the user the file already passes every structural & parametric gate (offer optional polish only if requested).
- `/tmp/cad_parity_baseline/baseline.smt`: bit-exact native ASM B-Rep snapshot of every custom visible + `REF_`/`KEEP_OUT_` solid (world-baked proxies, volume-verified).
- `/tmp/cad_parity_baseline/spec_packet.json`: full Tier 0/1 feature inventory (BBox, volume, area, CoM, density-free radius of gyration, surface-type area histogram, canonical cylinder holes/bosses, major planar faces), linked/local COTS manifest (URN + 4×4 `transform2`), Thread/Tapped-Hole metadata, neighbor clearance graph (`<= 5 mm`), coaxial bolt stacks, kinematic joints & limits, hidden orphan bodies, `special_features`, and Bucket 1/2 advisories.
- `/tmp/cad_parity_baseline/dirty_*.png`: 4 pixel-locked orthographic PNGs (`isFitView = False`, shared `shared_bbox_cm`) for the Phase-3 30 ms Visual Diff Triptych.

**Special-Feature Escalation Check:** If `special_features` flags `is_configured`, `has_derives`, `sheet_metal_components`, `mesh_bodies > 0`, or `form_features > 0`, surface them explicitly in Phase 1 before writing a single feature (preserve organic seeds with `sdk.tag_component(comp, "organic_seed_fallback")` only if user approves).

---

## Phase 1 — One-Click R&D Confirmation (Stop & Confirm Before Building)

Present one concise confirmation (use `AskQuestion` when discrete choices apply) covering:
1. **Strategy:** Recommended **`Clean-Sheet Re-Master`** vs **`Surgical Rewrite`** (citing `triage.hard_triggers` / `triage.surgical_targets`).
2. **Exact-Parity vs Fix Policy (3 Buckets):**
   - **Bucket 1 — Hard Bugs (default `[x]` fix & waive region):** real solid interferences, fastener crashes, broken/red timeline features, micro-slivers.
   - **Bucket 2 — Textbook DFM Advisories (default `[ ]` preserve 1:1):** print-proven/R&D geometry that differs from textbook DFM (e.g., thin walls, fillets on print-bed edges). Keep 1:1 unless checked; log every kept R&D override in `brief["strict_1to1_overrides"]`.
   - **Bucket 3 — CAD Hygiene (always `[x]` on, zero geometry change):** Rule #1 components, Identity placement + Joints, fully constrained `fx`-driven sketches, collapsed human-legible timeline groups (`Purchased Hardware`, `Master Datums`, `<Part Name>`, `Assembly Joints`), calibrated materials.
3. **Promoted `fx` Knobs & Orphan Hidden Bodies:** Confirm the top `5–12` R&D iteration parameters to expose in `fx` (`wall_t`, bore/clearance gaps, stack-up heights) and confirm whether non-`REF_` `hidden_orphans` should be dropped or retained as `REF_*`.
4. **Initial Clean-File Save Permission (Clean-Sheet with linked COTS):** Fusion requires a new document to be saved once to a project folder before `insert_cots(..., linked=True)` works. Request 1-time permission to call `sdk.save_new_clean_document(clean_doc, "<Name> Clean", target_folder, DIRTY_CID)` (mark the script with `# USER_APPROVED_SAVE` once approved; the helper hard-refuses to touch Dirty or overwrite any existing file).

---

## Phase 2 — Zero-Tab-Switch Parametric Rebuild (`cad_sdk.py`)

Work **only** in the Clean document inside `with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):` (follow `fusion-senior-cad` modeling discipline and Gold-Standard timeline order):
1. **Stage 0:** Record `CLEAN_CID`, call `sdk.declare_brief(design, brief)` including `"strict_1to1_overrides"` for any preserved Bucket-2 R&D geometry, and `sdk.ensure_user_params(design, {...})` for all confirmed `fx` knobs.
2. **Hardware & Datums (`Purchased Hardware`, `Master Datums`):** Insert linked COTS via `sdk.insert_cots(..., linked=True)` at exact `transform2` from `spec_packet.json` (or isolated component tagged with `sdk.tag_component(comp, "local_cots_fallback")` if vendor COTS exists only locally without a cloud `dataFile` — requires user approval + `# ALLOW_LOCAL_COTS_IMPORT`). Create Level-0/1 datums (`PL_DAT_*`, `AX_*`) and `SK_MASTER_*`.
3. **Custom Parts (`<Part Name>`, e.g. `Motor Mount`, `Heat Spreader`):** Rebuild each custom component parametrically from `spec_packet.json` dimensions, profiles, holes, pockets, threads (`ThreadFeature` / tapped holes matching Layer 4!), fillets (parts listed in `brief["strict_1to1_overrides"]` automatically bypass print-bed fillet DFM blocks, or pass `allow_override=True`), and chamfers. Group and collapse every component stage with plain Title Case names via `sdk.safe_group_timeline(design, start_idx, end_idx, "<Part Name>", collapse=True)` (no robotic `GRP_01B_` / `_V5_2p4mm` suffixes; fold any single trailing node into its adjacent group since Fusion forbids 1-item groups).
4. **Assembly Joints & Materials (`Assembly Joints`, `Assembly Fasteners`):** Ground base chassis, wire Rigid/Revolute/Slider joints matching `spec_packet.json["kinematic_joints"]`, assign calibrated materials matching Layer 4, collapse `Assembly Joints`.

---

## Phase 3 — 7-Layer Parity Gate + 30 ms Visual Diff Triptych + Audit Sign-Off

Run **TWO** fast verification steps before presenting the cleaned design:

### Step 3A — 7-Layer Parity + Locked Visual Diff Triptych (`readOnly: true`)
```python
import sys, os, json
import adsk.core, adsk.fusion
p = os.path.expanduser("~/.cursor/skills/fusion-senior-cad/scripts")
if p not in sys.path:
    sys.path.insert(0, p)
import cad_parity as cp

def run(_context: str):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    res = cp.verify_cad_parity(
        des,
        "/tmp/cad_parity_baseline/spec_packet.json",
        waived_regions=[...],              # ONLY user-approved Bucket 1/2 edits
        approved_dropped_orphans=[...],    # ONLY user-approved orphan drops
        build_triptych_path="/tmp/cad_parity_baseline/parity_triptych.jpg",
    )
    return json.dumps(res, indent=2)
```

Every parity gate must be **PASS**:
1. **Layer 1 (Exact B-Rep XOR + Hausdorff):** Bidirectional ASM Boolean XOR (`Old \ New` + `New \ Old`) with Dual-Metric Hydraulic-Thickness Sliver Filter (`t_eff = 2·V/A` catches `0.5 mm` chamfers / `R0.5` fillets while ignoring `0.5 µm` kernel dust) is the topology/seam-invariant hard gate under `xor_exact`, with dense edge-sampled Bidirectional Hausdorff (`<= 0.05 mm`) reported as telemetry and enforced as the hard gate under `hausdorff_fallback`. Any unwaived `FAIL` lump prints exact `(x, y, z)` centroid, category (`missing_hole_or_cutout`, `missing_or_wrong_chamfer`, `missing_or_wrong_fillet`, paired `shifted_feature` with exact `delta_mm`), and plots a **red crosshair** on Row 3 of the triptych!
2. **Layer 2 (COTS Linkage & Pose):** Every COTS matches `dataFile` URN + `transform2` within `<= 0.01 mm` & `<= 0.01°` and retains live cloud linkage.
3. **Layer 3 (Conservation of Bodies):** Every baseline body is accounted for (`visible + retained REF_ + approved_dropped_orphans`), zero silent drops or new hidden orphans.
4. **Layer 4 (Materials, Mass/CoM & Thread Metadata):** Calibrated materials & every `ThreadFeature` / tapped hole designation preserved.
5. **Layer 5 (Cross-Part Neighbor Clearances):** Every `FLUSH_CONTACT` stays `0.00 mm` and every `CONTROLLED_GAP` stays within `±0.05 mm`.
6. **Layer 6 (Coaxial Stacks):** Bolt/insert/bearing coaxial alignments preserved.
7. **Layer 7 (Kinematic Joints):** Non-rigid motion types, pivots, axes, and limits preserved.

### Step 3B — Visual Inspection + `verify_and_capture()` + Independent Sign-Off
1. **`Read("/tmp/cad_parity_baseline/parity_triptych.jpg")`** and visually inspect Row 1 (Dirty) vs Row 2 (Clean) vs Row 3 (Amplified Difference Heatmap) — verify zero unwaived magenta clusters or red crosshairs.
2. Run **`sdk.verify_and_capture(design, "/tmp/clean_sheet.jpg", stress_deltas={...})`** (whose internal `stress_test_params_batch` enforces `require_sensitivity=True` by default, proving every promoted `fx` knob has downstream dependents and genuinely moves geometry without breaking timeline or body counts!) and `Read("/tmp/clean_sheet.jpg")`.
3. Hand the `verify_cad_parity` receipt + `verify_and_capture` bundle + triptych path to an independent **`fusion-cad-review`** subagent for final **`PASS (CLEAN)`** sign-off, and embed the parity triptych in your final response to the user.

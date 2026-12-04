---
name: fusion-cad-cleanup
description: Cleans up, refactors, or re-masters a messy/prototype Autodesk Fusion CAD file and its entire design history into a clean, fully parametric, properly grouped assembly with mathematically and visually proven final CAD parity (7-layer ASM B-Rep XOR + Hausdorff + COTS/clearance/thread/kinematic verification + pixel-locked difference triptych). Use when the user asks to clean up a dirty Fusion file, fix CAD history/timeline hygiene, convert a prototype or STEP/Direct model into a clean parametric assembly, or re-master a Fusion design while preserving exact geometry. Do NOT use for targeted edits to an already-clean parametric feature (`fusion-cad-edit`), greenfield builds (`fusion-senior-cad`), or read-only reviews (`fusion-cad-review`).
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

## Phase 0 — Turn-1 Parallel Forensic Extraction + Build-Ready Blueprints (`readOnly: true`)

On Turn 1, run **ONE** `fusion_mcp_execute(..., readOnly=True)` script on the open Dirty document **in parallel** with `Read(../fusion-senior-cad/reference.md)` + `Read(../fusion-senior-cad/reference-cleanup.md)` (do **not** `Read` `cad_sdk.py`, `cad_parity.py`, or `audit_design.py` during builds — `reference.md` + `reference-cleanup.md` are the authoritative API contract!):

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
        include_part_blueprints=False,  # lazy default; batch-extract via cp.inspect_part_blueprints() in Phase 2 (or pass True)
    )
    print(json.dumps(summary, separators=(",", ":")))
```

What Phase 0 produces automatically in `< 3 s` (eliminating ~100 follow-up exploratory B-Rep queries):
- `triage.verdict`: **`CLEAN`** | **`SURGICAL_REWRITE`** | **`CLEAN_SHEET_REMASTER`**
  - If **`CLEAN`**: stop immediately and tell the user the file already passes every structural & parametric gate (offer optional polish only if requested).
- `/tmp/cad_parity_baseline/baseline.smt`: bit-exact native ASM B-Rep snapshot of every custom visible + `REF_`/`KEEP_OUT_` solid (world-baked proxies, volume-verified).
- `/tmp/cad_parity_baseline/part_blueprints/<idx>_<slug>.digest.json` (generated on demand via `cp.inspect_part_blueprints(packet_path)` or when `include_part_blueprints=True`): minified 2D `(u, v)` chained loops (`["L", ...]` / `["A", ...]` / `["C", ...]` ready for `sdk.Loop2D`), grouped coaxial `hole_stacks` (with joined ISO threads & mating COTS), `sloped_planes`, `material_density_g_cm3`, and pre-sliced `interfaces` (`neighbor_clearances`, `kinematic_joints`, `threads`, `bucket1_hard_bugs`). Always `Read()` `part_blueprints/*.digest.json` (or call `cp.inspect_part_blueprints(...)` for batch extraction) instead of raw 25–90 KB `part_blueprints/*.json` (only fall back to raw `.json` for splines/freeform).
- `/tmp/cad_parity_baseline/spec_packet.json`: full Tier 0/1 feature inventory, linked/local COTS manifest (full-precision 4×4 `transform2_cm` + URN), Thread/Tapped-Hole metadata, neighbor clearance graph (`<= 5 mm`), coaxial stacks, kinematic joints & limits, hidden orphans, and `special_features`.
- `/tmp/cad_parity_baseline/dirty_*.png`: 4 pixel-locked orthographic PNGs (`tile_size=320`, `isFitView = False`, shared `shared_bbox_cm`) for the Phase-3 Visual Diff Triptych.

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

## Phase 2 — Fast 1-Call-Per-Part Rebuild (`cad_sdk.py` + `cad_compiler.py`)

Work **only** in the Clean document inside `with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):`. **Do NOT read `fusion-senior-cad/SKILL.md` or `standards.md` during cleanup unless fixing a user-approved Bucket-2 DFM item.** For mutating scripts `> ~40 lines`, `Write` to `/tmp/cad_jobs/<name>.py`, patch via `StrReplace` on retries, and invoke via the fail-closed 3-line loader (`import runpy` / `def run(_context: str):` / `    runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](_context)`). Persist compact state after milestones via `sdk.save_session_state(CLEAN_CID, ...)` and re-hydrate in 1 line (`st = sdk.load_session_state(CLEAN_CID) or {}`).
1. **Stage 0 + Base Hardware & Datums (1–2 calls):** Record `CLEAN_CID`, call `sdk.declare_brief(design, brief)` (including `"strict_1to1_overrides"` for preserved Bucket-2 R&D geometry), `sdk.ensure_user_params(design, {...})`, replay base linked COTS via **`sdk.rehydrate_cots_manifest(root, packet["cots_manifest"], ...)`** (NEVER raw `occurrences.addExistingComponent`!), and create `Master Datums`.
2. **1-Call Atomic Part-by-Part Loop (`<Part Name>`):** `Read()` each part's minified 2D `(u, v)` digest (`part_blueprints/<idx>_<slug>.digest.json`) — or call **`cp.inspect_part_blueprints(spec_packet_path)`** once for batch extraction — instead of reading raw 25–90 KB `part_blueprints/*.json` (only fall back to raw `.json` for splines/freeform). Compile **1 part per MCP call** using **`sdk.compile_part(root, spec, packet_path=spec_packet_path, verify=True, waived_regions=[...])`** (or batch multiple parts with `sdk.compile_parts(...)` / `with sdk.checkpoint(design, op_name):` + inline `sdk.verify_part_gate()` at the tail of the SAME build script — zero separate `readOnly` parity round-trips!):
   - Use **`sdk.Loop2D` / `sdk.RoundedRect` / `sdk.RoundedPoly`**, **`sdk.add_tapped_holes()` / `sdk.add_thread()`**, and **`sdk.assign_material(..., fallback_base=..., density_g_cm3=..., strict=True)`** inside every part — never defer materials or threads!
   - Nested `sdk.checkpoint()` commits completed ops `#1..#(k-1)` if op `#k` fails so you only fix `#k` in 1 tiny follow-up call.
   - **Shift-Left `< 500 ms` Inline Gate (`sdk.verify_part_gate()`):** Immediately checks exact ASM XOR (with blueprint-attributed `blueprint_hint` centroids!), material parity, baseline thread parity, `< 30 ms` scoped neighbor interferences, FDM air-bridged cavities/overhangs, local coaxial alignment, and sketch/feature health. **DO NOT start the next part until `verdict == "PASS"`!**
3. **1-Call Fastener Anchoring & 1-Call Joint Rigging (`Assembly Fasteners`, `Assembly Joints`):**
   - Rehydrate remaining linked fasteners via `sdk.rehydrate_cots_manifest(..., pose_overrides={...})` and anchor them in **1 call** via **`sdk.anchor_rehydrated_cots(root, inserted_occs, packet=packet, group_name="Assembly Fasteners")`** (zero circular-edge hunting or flips!).
   - Ground the base chassis and wire kinematic joints in **1 call** via **`sdk.rig_joints_from_packet(root, spec_packet_path, group_name="Assembly Joints")`** (or `sdk.rig_planar_loop`).

---

## Phase 3 — 1-Call Unified Sign-Off Bundle + Fast 1-Round Independent Review

Run **ONE** `fusion_mcp_execute(..., readOnly=False)` call executing **`sdk.full_signoff_bundle(...)`**:

```python
import sys, os, json
import adsk.core, adsk.fusion
p = os.path.expanduser("~/.cursor/skills/fusion-senior-cad/scripts")
if p not in sys.path:
    sys.path.insert(0, p)
import cad_sdk as sdk

def run(_context: str):
    with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID) as (doc, design, root):
        res = sdk.full_signoff_bundle(
            design,
            sheet_path="/tmp/cad_parity_baseline/clean_sheet.jpg",
            json_path="/tmp/cad_parity_baseline/signoff_bundle.json",
            parity_packet_path="/tmp/cad_parity_baseline/spec_packet.json",
            triptych_path="/tmp/cad_parity_baseline/parity_triptych.jpg",
            stress_deltas={...},                  # enforces require_sensitivity=True
            auto_sweep=True,                      # moving-only 5-pose kinematic sweep
            waived_regions=[...],                 # ONLY user-approved Bucket 1/2 edits
            approved_dropped_orphans=[...],       # ONLY user-approved orphan drops
        )
        print(json.dumps(res, separators=(",", ":")))
```

What `sdk.full_signoff_bundle()` proves in **1 call**:
1. Glyph-free viewport (`set_clean_viewport_state`), batch parametric stress test (`require_sensitivity=True`), and non-aborting moving-only 5-pose kinematic sweep (`run_kinematic_sweep`, pruning static↔static pairs).
2. Single-pass `audit_design.audit()` (3-bucket interference, coaxial alignment matrix, FDM air-bridged cavity/overhang scan, brief material enforcement, verified vs suspicious hardware fits) + **all 7 `cad_parity` layers** (`1_brep_xor_hausdorff` through `7_kinematic_joints`) stamped with ONE byte-identical `clean_fingerprint`.
3. Non-duplicate `1×2` `clean_sheet.jpg` (`768×384`, internal/top + hatched mid-plane section; `2×2` when no parity packet) + 3×4 pixel-locked CoreGraphics `parity_triptych.jpg` (`tile_size=320`).

**Final 2-Step Sign-Off:**
1. In parallel, **`Read(composite_sheet_path)`** AND **`Read(parity_triptych_path)`** — confirm zero unwaived magenta clusters or red crosshairs and `verdict == "PASS"`.
2. Hand the `full_signoff_bundle` summary JSON + image paths to an independent **`fusion-cad-review`** subagent (fast-track 1-round review, 0–2 spot-check cap) for final **`PASS (CLEAN)`**, and embed the parity triptych in your final response to the user.

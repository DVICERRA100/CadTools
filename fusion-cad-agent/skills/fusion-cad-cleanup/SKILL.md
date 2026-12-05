---
name: fusion-cad-cleanup
description: Cleans up or re-masters a messy/prototype Autodesk Fusion file into a parametric, grouped assembly with 7-layer ASM B-Rep/Hausdorff parity and visual diff verification. Do NOT use for targeted feature edits (fusion-cad-edit), greenfield builds (fusion-cad-design), or read-only audits (fusion-cad-review).
---

# Fusion CAD Cleanup & Re-Mastering (R&D Parity Engine)

Turn a messy prototype Fusion file into a clean, parametric, collapsed-timeline assembly with **proven 7-layer CAD parity**—never mutating, saving, or closing the original Dirty doc. Shares `~/.cursor/skills/fusion-cad-design/scripts/` and `fusion-cad-guard.py`.

## Hard Isolation & Anti-Cheat Invariants

1. **Dirty Read-Only:** Build in a new Clean doc inside `with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):` (proves `CLEAN_CID != DIRTY_CID` and Dirty untouched; auto-rolls back Clean on error).
2. **Zero Tab-Switch Loop:** Extract 100% of Dirty (`.smt`, locked ortho PNGs, COTS URNs/transforms, clearances, threads, joints) in **1 Phase-0 read-only call**, then build Clean strictly from `spec_packet.json`.
3. **No B-Rep Cheats:** Guard blocks `baseFeatures.add`, `TemporaryBRepManager.get`, `importToTarget*`; `audit_design.py` FAILs custom `BaseFeature` (only exempting approved `# ALLOW_LOCAL_COTS_IMPORT` / `# ALLOW_BASE_FEATURE_FALLBACK`).
4. **No Self-Compare / Dead Params:** `verify_cad_parity()` refuses `clean == dirty`; `stress_test_params_batch(..., require_sensitivity=True)` FAILs (`DEAD_PARAMETER_FAILURE`) on zero-effect `fx` bumps.

## Phase 0 — Turn-1 Parallel Forensic Extraction (`readOnly: true`)

Run **1** read-only extraction **in parallel** with `Read(../fusion-cad-design/reference.md)` + `Read(../fusion-cad-design/reference-cleanup.md)` (never `Read` `.py` scripts):

```python
import os, sys; sys.path.insert(0, os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
import cad_sdk as sdk, cad_parity as cp
def run(_c): sdk.emit(cp.extract_forensic_packet(sdk.ctx()[2], out_dir="/tmp/cad_parity_baseline", include_locked_pngs=True, include_part_blueprints=False))
```

Outputs (`<3s` in `/tmp/cad_parity_baseline/`):
- `triage.verdict`: `CLEAN` (stop—already passes) | `SURGICAL_REWRITE` | `CLEAN_SHEET_REMASTER`.
- `baseline.smt`: exact ASM B-Rep baseline of visible + `REF_`/`KEEP_OUT_` solids.
- `part_blueprints/*.digest.json` (lazy via `cp.inspect_part_blueprints()`): minified 2D `(u,v)` loops (`Loop2D`), `hole_stacks`, `sloped_planes`, density, `interfaces` (read `*.digest.json`, raw `.json` only for splines/freeform).
- `spec_packet.json` (features, COTS 4×4 `transform2_cm` + URN, threads, clearances `<=5mm`, coaxial stacks, joints, orphans, `special_features`) + `dirty_*.png` (`tile_size=320`).
- **Special-Feature Escalation:** Surface `is_configured`, `has_derives`, `sheet_metal_components`, `mesh_bodies > 0`, or `form_features > 0` in Phase 1 (`tag_component(..., "organic_seed_fallback")` only if approved).

## Phase 1 — One-Click R&D Confirmation (Before Building)

Confirm concisely (`AskQuestion` for discrete choices):
1. **Strategy:** `Clean-Sheet Re-Master` vs `Surgical Rewrite` (cite `triage.hard_triggers`/`surgical_targets`).
2. **3-Bucket Policy:** **Bucket 1 — Hard Bugs (`[x]` fix & waive):** interferences, broken timeline, slivers. **Bucket 2 — Textbook DFM (`[ ]` preserve 1:1):** print-proven R&D geometry logged in `brief["strict_1to1_overrides"]`. **Bucket 3 — CAD Hygiene (`[x]` always on, zero geometry change):** Rule #1 components, Identity + Joints, constrained `fx` sketches, collapsed Title Case groups (`Purchased Hardware`, `Master Datums`, `<Part Name>`, `Assembly Joints`), calibrated materials.
3. **Promoted `fx` Knobs & Orphans:** Confirm `5–12` `fx` params and drop vs keep-as-`REF_*` for non-`REF_` `hidden_orphans`.
4. **1-Time Clean Save (linked COTS):** Request 1-time permission for `sdk.save_new_clean_document(clean_doc, "<Name> Clean", folder, DIRTY_CID)` (`# USER_APPROVED_SAVE`; never touches Dirty or overwrites).

## Phase 2 — Fast 1-Call-Per-Part Rebuild

Work only in Clean inside `with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):`. Do **not** read `fusion-cad-design/SKILL.md` or `standards.md` unless fixing an approved Bucket-2 DFM item. `>65-line` mutations → `/tmp/cad_jobs/<name>.py` via 2-line `runpy` loader; emit with `sdk.emit(res)`; save/reload via `sdk.save_session_state`/`load_session_state` ([reference.md](../fusion-cad-design/reference.md) §1).

1. **Base COTS & Datums (1–2 calls):** Record `CLEAN_CID`, `declare_brief` (with `strict_1to1_overrides`), `ensure_user_params`, `sdk.rehydrate_cots_manifest(...)` (never raw `addExistingComponent`), create `Master Datums`.
2. **1-Call Part Loop (`<Part Name>`):** Batch-extract via `cp.inspect_part_blueprints(spec_packet_path)` and `Read` `*.digest.json` (or bootstrap directly via `sdk.spec_from_digest(digest_path)` + pre-clustered `extrude_clusters` & `hole_ops`). Build **strictly 1 part/call** via `sdk.compile_part(root, spec, packet_path=spec_packet_path, verify=True, replace=True, waived_regions=[...])` (`replace=True` purges cleanly with zero orphans; auto-isolates viewport for greenfield speed; auto-merges coplanar extrude ops; supports `extrude`/`holes`/`mirror`/`revolve`/`shell`/`draft`/`pocket`/`loft`/`fillet`/`chamfer`; always collapses group). **Never trade timeline hygiene for parity:** `verify_part_gate()` fails immediately on expanded groups, global orphans, coplanar duplicate cuts, extruded circular fastener/CB holes, local `ConstructionPlane` spam, mirror duplicates, cutter `CombineFeature` hacks, or exceeding Dirty's feature count—**do NOT start next part until `verdict == "PASS"`.**
3. **Fasteners & Joints (1 call each):** Replay remaining fasteners via `rehydrate_cots_manifest` + `sdk.anchor_rehydrated_cots(..., group_name="Assembly Fasteners")`; ground chassis + `sdk.rig_joints_from_packet(..., group_name="Assembly Joints")` (or `rig_planar_loop`).

## Phase 3 — 1-Call Sign-Off + Independent Review

```python
with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID) as (doc, design, root):
    sdk.emit(sdk.full_signoff_bundle(design, sheet_path="/tmp/cad_parity_baseline/clean_sheet.jpg", json_path="/tmp/cad_parity_baseline/signoff_bundle.json", parity_packet_path="/tmp/cad_parity_baseline/spec_packet.json", triptych_path="/tmp/cad_parity_baseline/parity_triptych.jpg", stress_deltas={...}, auto_sweep=True, waived_regions=[...], approved_dropped_orphans=[...]))
```

Proves in 1 call: clean viewport, `stress_test` (`require_sensitivity=True`), moving-only 5-pose sweep, `audit_design.audit()` + all 7 `cad_parity` layers under ONE `clean_fingerprint`, `1×2` `clean_sheet.jpg` (`768×384`), and 3×4 `parity_triptych.jpg` (`tile_size=320`).

**Final Sign-Off:** Parallel `Read(composite_sheet_path)` + `Read(parity_triptych_path)` (zero unwaived magenta clusters/red crosshairs, `verdict == "PASS"`) → hand summary JSON + image paths to independent `fusion-cad-review` subagent (1-round, 0–2 spot-checks) → embed parity triptych in final response.

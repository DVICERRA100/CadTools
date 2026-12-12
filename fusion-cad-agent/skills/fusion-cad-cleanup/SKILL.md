---
name: fusion-cad-cleanup
description: "Cleans up a messy/prototype Autodesk Fusion file in two explicit modes — Mode 1: fast (<5 min) in-place native tidy on a Save As copy (preserves 100% of native B-Rep/timeline), or Mode 2: full clean-sheet parametric re-master (direct 1-part-per-call compile_part rebuild with 7-layer parity verification). Do NOT use for targeted edits (fusion-cad-edit), greenfield builds (fusion-cad-design), or read-only audits (fusion-cad-review)."
---

# Autodesk Fusion — CAD Cleanup & Re-Mastering (2-Mode Engine)

Clean up a messy or prototype Fusion file using the right mode — **never mutating, saving, or closing the original Dirty document**.

- **Shared engine:** `~/.cursor/skills/fusion-cad-design/scripts/` (`cad_cleanup.py`, `cad_parity.py`, `cad_blueprint.py`, `cad_sdk.py`, `cad_compiler.py`, `audit_design.py`)
- **API reference:** `Read(../fusion-cad-design/reference-cleanup.md)` (+ `reference.md` for Mode 2)

---

## Choose Mode First (Stage 1 Confirmation via `AskQuestion`)

| Mode | Best For | Time | Output |
|---|---|---:|---|
| **Mode 1 — Quick In-Place Tidy (`cad_cleanup.py`)** | Sheet metal, lofts/organic/meshes, fast release prep, or files with a mostly sound native timeline | **`< 5 min`** | `Save As` copy, 100% native B-Rep (`ΔV ≈ 0`), up-to-date X-Refs (incl. `RemoveInstance`-hidden), grounded + rigid `AsBuiltJoint`s, unhidden fasteners, semantic renaming, collapsed timeline groups, optional literal `fx` promotion |
| **Mode 2 — Full Clean-Sheet Re-Master** | Messy prismatic/3D-printed/CNC prototypes (root-body soup, `SplitBody`/`DeleteFace`/`OffsetFaces`/`Position` hacks) needing a clean parametric master | **`20–60 min`** | New Clean doc, isolated components, 100%-constrained plane/`ProfileOffset` sketches, real `fx` UserParameters, clean COTS + `AsBuiltJoint`s, 7-layer parity + triptych |

---

## Mode 1 — Quick In-Place Tidy (`< 5 min`, `cad_cleanup.py`)

1. **Read-Only Audit (`1 call`, `< 30 s`, `readOnly: true`):**
   Use `def run(_context: str): app, doc, design, root = cad_sdk.ctx(); res = cad_cleanup.inspect_for_cleanup(design); cad_sdk.emit(res)` → writes `/tmp/cad_cleanup/audit_before.json` + `before_sheet.jpg` (inventory, `creation_id`, `is_parametric`, timeline health, direct + nested `isOutOfDate` X-Refs incl. `RemoveInstance`-hidden ones, floating occs, hidden COTS/`KEEP_OUT`/orphans, literal `fx` candidates, Bucket-1 defects, scalar fingerprint).
2. **Confirm (`AskQuestion`):** Copy name (`"<Name> Clean"`), passes to run (including updating out-of-date X-Refs; if any **nested** child X-Ref docs are stale, explicitly ask 1-time permission to update & save those child docs), 1-time `Save As` permission (`# USER_APPROVED_SAVE`), and any Bucket-1 repairs via `fusion-cad-edit`.
3. **Clone & Apply (`1–2 calls`, `1–3 min`):**
   - Clone (`# STAGE_0_SETUP` + `# USER_APPROVED_SAVE`): `res = cad_cleanup.clone_document_for_cleanup(app, target_name=...)` — use returned `res["creation_id"]` for staging.
   - Apply (reload via `# ALLOW_SDK_RELOAD` + `reference-cleanup.md` if stale): `with cad_sdk.stage(CLEAN_CID): cad_cleanup.apply_in_place_cleanup(design, plan)` (Direct-Modeling: `cad_sdk.assert_active_document(CLEAN_CID)`). Set `"update_nested_xref_docs": True, "save_nested_xref_docs": True` inside `plan` ONLY when approved in Step 2 (`# USER_APPROVED_SAVE`); fix `new_unhealthy_items` before Stage 4.
4. **Verify (`readOnly: true`, `< 1 min`):**
   `cad_cleanup.verify_cleanup_delta(design, "/tmp/cad_cleanup/audit_before.json")` → Before/After delta + scalar invariance (`ΔV <= 0.10%`, `Δbbox/ΔCoM <= 0.05 mm`) + `clean_sheet.jpg` + independent `fusion-cad-review` (Mode 1 path, writing `/tmp/cad_cleanup/review_signoff.json`).

---

## Mode 2 — Full Clean-Sheet Parametric Re-Master (Direct 1-Part-Per-Call Loop)

**Hard Anti-Bloat Rules:** Work directly in the parent agent — **1 part per `compile_part()` call**, NO wave-orchestrator manifest loops, NO `run_state.json`. Never mutate Dirty (`with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):`).

1. **Phase 0 — Forensic Extraction (`readOnly: true`):**
   Run `cp.extract_forensic_packet(design, out_dir="/tmp/cad_parity_baseline", include_locked_pngs=True)` alongside `Read(../fusion-cad-design/reference.md)` + `reference-cleanup.md` → writes `spec_packet.json` (deduplicated `parts`) + `parts/<part_id>/intent.json`. Escalate `is_configured`, `has_derives`, `sheet_metal_components`, `mesh_bodies > 0`, or `form_features > 0` (recommend Mode 1).
2. **Phase 1 — Confirmation (`AskQuestion`):**
   Confirm Mode 2 vs Mode 1, Bucket-1 fixes vs Bucket-2 1:1 (`strict_1to1_overrides`), `fx` params & hidden orphans, and 1-time Clean save (`# USER_APPROVED_SAVE`).
3. **Phase 2 — Direct 1-Part-Per-Call Rebuild:**
   - **Setup (1 call):** Create Clean doc (`# STAGE_0_SETUP` + `# USER_APPROVED_SAVE` for `save_new_clean_document(...)`), `declare_brief`, `ensure_user_params`, `Master Datums`.
   - **Part Loop (1 part/call):** Run `cp.inspect_part_blueprints(spec_packet_path)` once → `Read` `parts/<part_id>/intent.json` + `blueprint.digest.json` (or `sdk.spec_from_digest`). Call `cp.render_part_reference(design, spec_packet_path, part_id)` on demand in Clean doc (`parts/<part_id>/baseline_sheet.jpg`; skips trivial axisymmetric, cached). Build via `sdk.compile_part(root, spec, packet_path=spec_packet_path, verify=True, check_global=False, replace=True, waived_regions=[...])`.
     - `check_global=False` keeps gates `<15 s`; use `corner_type="chamfer"`. ASM XOR errors auto-refine Hausdorff on exact B-Rep; geometric FAIL auto-renders `gate["xor_overlay_path"]` (`parts/<part_id>/xor_overlay.jpg`: gray rebuilt, red missing, cyan extra).
     - **Hard Anti-Chase Cap (Max 3 Attempts / Part):** Max **3 attempts**/part (1 initial + <=2 fixes from `problem_faces` + `xor_overlay_path`). **Stop and `AskQuestion`** (waive vs +2 tries vs native) if:
       1. Attempt #3 fails, OR
       2. `(gate.get("convergence_hint") or {}).get("status") == "COSMETIC_RESIDUAL_ONLY"` (`vol_err <= 0.05%`, `CoM <= 0.05 mm`, `hausdorff <= 0.15 mm`), OR
       3. Two consecutive attempts improve `< 20%` (stall).
   - **COTS, Fasteners & Joints (after custom parts):** `sdk.rehydrate_cots_manifest(...)` (`Purchased Hardware`, batched via `subassembly_filter`/`max_insertions`/`resume=True` on large manifests); upgrade Phase 0 `suspected_local_fasteners` via `sdk.insert_standard_fastener(...)` + `approved_cots_replacements`; `sdk.anchor_rehydrated_cots(..., group_name="Assembly Fasteners")`; ground base + `sdk.rig_joints_from_packet(..., group_name="Assembly Joints")`.
4. **Phase 3 — Sign-Off + Independent Review:**
   Run `sdk.full_signoff_bundle(design, sheet_path="/tmp/cad_parity_baseline/clean_sheet.jpg", json_path="/tmp/cad_parity_baseline/signoff_bundle.json", parity_packet_path="/tmp/cad_parity_baseline/spec_packet.json", triptych_path="/tmp/cad_parity_baseline/parity_triptych.jpg", stress_deltas={...}, auto_sweep=True, ...)` → inspect `clean_sheet.jpg` + `parity_triptych.jpg` → run independent `fusion-cad-review` (`review_signoff.json`) → save if approved (`# USER_APPROVED_SAVE`).

---

## User-Facing Messages & Required Reference Images

1. **Plain English:** Translate every finding into mechanical meaning — **part & feature**, **where**, **fit/print impact**, and **what each option changes** (never dump raw keys like `hausdorff_mm`, `COSMETIC_RESIDUAL_ONLY`, `ASM_INCONS_FACE`, `Bucket-1`).
2. **Required inline images (`![caption](/abs/path.jpg)`):**
   - **Confirmation:** embed `/tmp/cad_cleanup/before_sheet.jpg` (Mode 1) or `/tmp/cad_parity_baseline/dirty_iso.png` (Mode 2).
   - **Escalation (3-attempt cap / cosmetic / stall):** embed `gate["xor_overlay_path"]` (or `baseline_sheet.jpg`) above `AskQuestion` with plain-English `problem_faces`.
   - **Final sign-off:** embed `clean_sheet.jpg` (both modes) + `parity_triptych.jpg` (Mode 2) with a plain-English Before → After summary.

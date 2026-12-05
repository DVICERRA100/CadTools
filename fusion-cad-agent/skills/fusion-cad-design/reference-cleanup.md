# Fusion CAD Cleanup & 7-Layer Parity Addendum

Read with [reference.md](reference.md) on Turn 1 of `fusion-cad-cleanup` (never `Read` `.py` scripts).

## Typed Signature Card (Cleanup & Parity)

```python
sdk.cleanup_stage(clean_creation_id, dirty_creation_id) # verifies Dirty untouched; auto-rollback Clean
sdk.save_new_clean_document(clean_doc, name, folder, dirty_creation_id) # # USER_APPROVED_SAVE
sdk.tag_component(comp, tag_name, value="1") # local_cots_fallback | organic_seed_fallback
sdk.inspect_part_blueprint(packet_or_path, part_selector, max_slices=8, emit_svg_path=None, force_recompute=False, compact=True) -> dict
cad_parity.inspect_part_blueprints(packet_or_path, selectors=None, compact=True, max_json_bytes=7800) -> dict
sdk.summarize_part_blueprint(bp_or_path, max_json_bytes=7800) -> dict
sdk.spec_from_digest(digest_or_path, name=None, material=None, include_holes=True) -> dict
sdk.verify_part_parity(clean_design, part_names, packet_or_path, baseline_keys=None, smt_indices=None, waived_regions=None, t_global=None, hausdorff_tol_mm=0.05, allow_same_document=False, require_fully_constrained_sketches=True, check_material=True, check_threads=True, check_neighbors=True, check_dfm=True, check_coaxial=True, check_hygiene=True, approved_material_changes=None) -> dict
cad_parity.extract_forensic_packet(design, out_dir="/tmp/cad_parity_baseline", include_locked_pngs=True, include_part_blueprints=False, up_axis=None, tile_size=320) -> dict
cad_parity.verify_cad_parity(clean_design, packet_or_path, t_global=None, waived_regions=None, approved_dropped_orphans=None, approved_material_changes=None, allow_same_document=False, hausdorff_tol_mm=0.05, build_triptych_path=None, tile_size=320, precollected=None) -> dict
cad_parity.capture_locked_ortho_views(design, out_prefix, shared_bbox_cm, up_axis=(0,1,0), views=("iso","front","top","iso_rear_bottom"), tile_size=320, hide_ui_glyphs=True, glyph_report=None) -> list
cad_parity.compose_parity_triptych(dirty_tiles, clean_tiles, out_path, xor_defects_mm=None, shared_bbox_cm=None, up_axis=(0,1,0), views=("iso","front","top","iso_rear_bottom"), diff_threshold=24, gain=8.0) -> dict
audit_design.forensic_triage(design, report=None) -> dict # CLEAN | SURGICAL_REWRITE | CLEAN_SHEET_REMASTER
```

## Worked `digest.json` → `compile_part()` Pattern

```python
# fusion_mcp_execute: {"featureType":"script","object":{"script":"..."}}
with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID) as (doc, design, root):
    spec = {"name": "Door", "material": {"name": ["PA6-CF"], "density_g_cm3": 0.649, "strict": True}, "ops": [
        {"op": "extrude", "name": "EXT_Base", "plane": "xy", "start_offset_expr": "z0", "distance": "t", "operation": "new", "shape": sdk.Loop2D(segs)},
        {"op": "mirror", "name": "MIR_R", "features": ["EXT_Rib"], "plane": "yz"},
    ]}
    sdk.emit(sdk.compile_part(root, spec, packet_path=PKT, verify=True, replace=True, waived_regions=[]))
```

## Return Contracts

- **Blueprints:** `extract_forensic_packet(..., include_part_blueprints=False)` is lazy; batch-extract via `inspect_part_blueprints()`, `Read` `*.digest.json`, or bootstrap via `sdk.spec_from_digest(digest_path)`.
- **Visuals:** `tile_size=320` for ortho/triptych; `full_signoff_bundle(..., parity_packet_path=...)` outputs `1×2` `clean_sheet.jpg` (`768×384`).
- **`verify_part_gate()` (cleanup):** `{verdict, elapsed_s, part_names, missing_vol_mm3, extra_vol_mm3, hausdorff_mm, material_mismatches, missing_threads, neighbor_interferences, dfm_findings, coaxial_misalignments, timeline_hygiene, unconstrained_sketches, unhealthy_features, reasons, defects}`.
- **`full_signoff_bundle()`:** returns `parity_summary:{verdict, clean_fingerprint, failed_layers, layer_statuses, waived_regions_count, visual_diff}` + `artifacts:{composite_sheet_path, triptych_path, full_json_path}`.
- **Jobs/Emit:** See [reference.md](reference.md) §1 (`>65-line` → `/tmp/cad_jobs/<name>.py`; `sdk.emit(res)`).

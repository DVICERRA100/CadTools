# Fusion CAD Cleanup & 7-Layer Parity Reference Addendum

Cleanup-only contracts split out of [reference.md](reference.md). Read alongside `reference.md` on Turn 1 of `fusion-cad-cleanup` workflows (do **not** `Read` `cad_parity.py` or `cad_sdk.py` during builds).

## Typed Signature Card (Cleanup & Parity)

```python
# Cleanup Isolation, Initial Clean Save & Component Tags
sdk.cleanup_stage(clean_creation_id, dirty_creation_id)     # contextmanager -> proves Dirty untouched; auto-rollback Clean
sdk.save_new_clean_document(clean_doc, name, folder, dirty_creation_id)  # initial saveAs for brand-new Clean doc only (# USER_APPROVED_SAVE)
sdk.tag_component(comp, tag_name, value="1")                # tag local_cots_fallback / organic_seed_fallback

# Part Blueprints & 7-Layer Parity Engine (`cad_parity.py`, lazily re-exported on `sdk`)
sdk.inspect_part_blueprint(packet_or_path, part_selector, max_slices=8, emit_svg_path=None, force_recompute=False, compact=True) -> dict  # compact 2D loops + hole_stacks + interfaces
cad_parity.inspect_part_blueprints(packet_or_path, selectors=None, compact=True, max_json_bytes=7800) -> dict  # batch 2D (u,v) blueprint extraction + *.digest.json
sdk.summarize_part_blueprint(bp_or_path, max_json_bytes=7800) -> dict  # strictly <= max_json_bytes; sets truncated=True & blueprint_path when trimmed
sdk.verify_part_parity(clean_design, part_names, packet_or_path, baseline_keys=None, smt_indices=None, waived_regions=None, t_global=None, hausdorff_tol_mm=0.05, allow_same_document=False, require_fully_constrained_sketches=True, check_material=True, check_threads=True, check_neighbors=True, check_dfm=True, check_coaxial=True, approved_material_changes=None) -> dict
cad_parity.extract_forensic_packet(design, out_dir="/tmp/cad_parity_baseline", include_locked_pngs=True, include_part_blueprints=False, up_axis=None, tile_size=320) -> dict  # lazy blueprints (False); emits *.digest.json
cad_parity.verify_cad_parity(clean_design, packet_or_path, t_global=None, waived_regions=None, approved_dropped_orphans=None, approved_material_changes=None, allow_same_document=False, hausdorff_tol_mm=0.05, build_triptych_path=None, tile_size=320, precollected=None) -> dict
cad_parity.capture_locked_ortho_views(design, out_prefix, shared_bbox_cm, up_axis=(0,1,0), views=("iso","front","top","iso_rear_bottom"), tile_size=320, hide_ui_glyphs=True, glyph_report=None) -> list
cad_parity.compose_parity_triptych(dirty_tiles, clean_tiles, out_path, xor_defects_mm=None, shared_bbox_cm=None, up_axis=(0,1,0), views=("iso","front","top","iso_rear_bottom"), diff_threshold=24, gain=8.0) -> dict
audit_design.forensic_triage(design, report=None) -> dict   # CLEAN | SURGICAL_REWRITE | CLEAN_SHEET_REMASTER
```

## Return Contracts & Hygiene

- **Lazy Blueprints & `*.digest.json`:** `extract_forensic_packet(..., include_part_blueprints=False)` skips eager blueprint generation by default. Batch-extract all parts in 1 call via `cad_parity.inspect_part_blueprints(packet_or_path, ...)` (or pass `include_part_blueprints=True`), then `Read()` the minified 2D `(u, v)` `part_blueprints/<idx>_<slug>.digest.json` instead of raw 25–90 KB `.json` (raw `.json` only for splines/freeform).
- **Compact Visual Artifacts (`tile_size=320` & `1×2` `clean_sheet.jpg`):** Locked ortho tiles and `parity_triptych.jpg` default to `tile_size=320`. When `parity_packet_path` is passed to `full_signoff_bundle()`, `clean_sheet.jpg` renders a non-duplicate `1×2` strip (`768×384`: internal/top + hatched mid-plane section) instead of repeating views already on the triptych.
- **`verify_part_gate()` (cleanup mode, `packet_or_path` supplied, delegates to `verify_part_parity()`):** `{verdict, elapsed_s, part_names, missing_vol_mm3, extra_vol_mm3, hausdorff_mm, material_mismatches, missing_threads, neighbor_interferences, dfm_findings, coaxial_misalignments, unconstrained_sketches, unhealthy_features, reasons, warnings, defects: [{..., blueprint_hint}]}`
- **`full_signoff_bundle(..., parity_packet_path=...)`:** collects solids once (`precollected`) and shares them across `audit_design.audit()` and `cad_parity.verify_cad_parity()`; writes exhaustive JSON to `json_path` and returns a concise capped summary with `parity_summary: {verdict, clean_fingerprint, failed_layers, layer_statuses, waived_regions_count, visual_diff}` and `artifacts: {composite_sheet_path, triptych_path, full_json_path}`.
- **File-Backed Jobs & Compact Output:** Write Phase-2 part build scripts > ~40 lines to `/tmp/cad_jobs/<part>.py` (edit via `StrReplace` on retry), run via the 3-line `runpy.run_path` loader in [reference.md](reference.md), persist progress with `sdk.save_session_state(CLEAN_CID, ...)` / re-hydrate with `st = sdk.load_session_state(CLEAN_CID) or {}`, and always return tool output via `print(json.dumps(res, separators=(",", ":")))`.

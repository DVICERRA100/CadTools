# Cleanup & Re-Mastering (`cad_cleanup.py` + `cad_parity.py`)

Reload (`# ALLOW_SDK_RELOAD` + `# STAGE_0_SETUP`, split helpers before facades):
```python
# ALLOW_SDK_RELOAD
# STAGE_0_SETUP
import importlib, os, sys
sys.path.insert(0, os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
import _geom_math, _shape2d_geom, shape2d, _cg_render, _part_visuals, _parity_math, _parity_triptych, cad_parity, _audit_hygiene, _audit_report, audit_design, _sdk_blends, _sdk_signoff, cad_sdk, cad_blueprint, cad_compiler, cad_edit, cad_cleanup
for _m in (_geom_math, _shape2d_geom, shape2d, _cg_render, _part_visuals, _parity_math, _parity_triptych, cad_parity, _audit_hygiene, _audit_report, audit_design, _sdk_blends, _sdk_signoff, cad_sdk, cad_blueprint, cad_compiler, cad_edit, cad_cleanup): importlib.reload(_m)
```

Read-only (`readOnly: true`):
```python
import os, sys; sys.path.insert(0, os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
import cad_sdk, cad_cleanup
def run(_c): app, doc, design, root = cad_sdk.ctx(); cad_sdk.emit(cad_cleanup.inspect_for_cleanup(design))
```

## Typed Signature Card

```python
# Mode 1: In-Place Tidy
cad_cleanup.inspect_for_cleanup(design, *, out_dir, output_filename, screenshot_path, up_axis, include_screenshot)
cad_cleanup.scan_out_of_date_references(design)
cad_cleanup.update_out_of_date_references(design, *, allow_suppress_remove_features, update_nested_docs, save_nested_docs, app)
cad_cleanup.clone_document_for_cleanup(app, *, target_name, suffix, allow_in_place_overwrite) # USER_APPROVED_SAVE+STAGE_0_SETUP
cad_cleanup.apply_in_place_cleanup(design, plan)
cad_cleanup.verify_cleanup_delta(design, before_or_path, *, edited_components, deleted_orphans, cleanup_receipt, sheet_path, report_path, up_axis, include_sheet)
cad_cleanup.format_delta_markdown(report)

# Mode 2: Clean-Sheet Re-Master
cad_parity.extract_forensic_packet(design, out_dir, include_locked_pngs, up_axis, tile_size)
cad_parity.inspect_part_blueprints(packet_or_path, selectors, *, max_slices, force_recompute, compact, max_json_bytes)
cad_parity.render_part_reference(clean_design, packet_or_path, selector, *, tile_size, force, allow_same_document)
cad_parity.verify_part_parity(clean_design, part_names, packet_or_path, *, baseline_keys, smt_indices, waived_regions, t_global, hausdorff_tol_mm, allow_same_document, require_fully_constrained_sketches, check_material, check_threads, check_neighbors, check_dfm, check_coaxial, check_hygiene, check_global, approved_material_changes, render_overlay_on_fail)
cad_parity.verify_cad_parity(clean_design, packet_or_path, t_global, waived_regions, approved_dropped_orphans, approved_material_changes, approved_dropped_cots, approved_cots_replacements, allow_same_document, hausdorff_tol_mm, build_triptych_path, tile_size, hide_ui_glyphs, precollected)
sdk.spec_from_digest(digest_or_path, *, name, material, include_holes)
sdk.cleanup_stage(clean_creation_id, dirty_creation_id)
sdk.save_new_clean_document(clean_doc, name, folder, dirty_creation_id) # USER_APPROVED_SAVE+STAGE_0_SETUP
```

## Notes

- **Mode 1 `plan`:** Idempotent (`pass_deltas`). `True`: `update_out_of_date_refs`, `allow_suppress_remove_features`, `unhide_cots_fasteners`, `fix_grounding_and_joints`, `rename_default_features`, `group_timeline`; `False`: `update_nested_xref_docs`, `save_nested_xref_docs`, `promote_parameters`; empty: `unhide_custom_names`, `delete_orphan_names`, `skip_joint_names`, `assign_materials`, `ground_base`.
- **X-Refs:** Handles `RemoveInstance` & `new_unhealthy_items`; nested wait (`plan={"save_nested_xref_docs": True}` or `save_nested_docs=True` + `# USER_APPROVED_SAVE`).
- **Mode 2:** `check_global=False` in loop; `parts/<id>/`: `intent.json`, `blueprint.digest.json`, `baseline_sheet.jpg`, `xor_overlay.jpg`.

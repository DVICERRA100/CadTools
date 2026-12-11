# Fusion CAD Surgical Timeline-Edit Addendum

Read ONLY for Tier-2/3 edits (`fusion-cad-edit/SKILL.md` covers Tier-1; read [reference.md](reference.md) only for Tier-2/3 geometry creation).

## Typed Signature Card (Surgical Timeline Edit)

```python
sdk.inspect_edit_target(design, target, *, axis=None, contact_pad_mm=2.0, max_items=20) -> dict
sdk.edit_at_timeline_node(design, tl_obj_or_index, *, roll_before=False) # safe Tier-2/3 rollback inside collapsed groups (accepts TimelineObject, int index, or entityToken str)
sdk.edit_timeline_nodes(design, edits, *, refresh_ui=False) -> dict
sdk.apply_timeline_edit(design, *, param_updates=None, edit_fn=None, target_components=None, affected_tops=None, expected_delta_timeline=0, atomic=True, check_interferences=True, check_unseated_hardware=True, check_brief_clearances=True, refresh_ui=False, include_before_after=False, capture_sheet_path=None, section_plane=None, up_axis=None) -> dict
sdk.plan_parameter_edit(param_info, *, new_value_mm=None, delta_mm=None, new_expr=None, target_components=(), decouple_shared=False) -> dict
sdk.detect_fixed_depth_hole_risks(holes, old_thickness_mm, new_thickness_mm) -> list
```

## Return Contracts

- **`inspect_edit_target()`:** `{document, creation_id, design_type, recommended_tier, blockers, warnings, truncated, matched_components, features, fixed_depth_holes, face_hosted_dependents, root_datum_planes, stack_analysis}` (lists capped at `max_items=20`, neighbors `min(8,max_items)`, with `*_total_count`; features include `entity_token` and `group_slot` for collapsed-group rollback).
- **`apply_timeline_edit()`:** `{verdict, elapsed_s, rolled_back, delta_timeline_count, param_changes, bbox_deltas_mm, unchanged_occurrences_count, new_unhealthy_features, interferences, pre_existing_interferences_count, newly_unseated_hardware, clearance_violations, timeline_hygiene, edit_fn_result, reasons, warnings}` (`refresh_ui=False`; optional `capture_sheet_path`; `bbox_deltas_mm` delta-only `>1e-3 mm` unless `include_before_after=True`).
- **Jobs/Emit:** See [reference.md](reference.md) §1 (`>200` non-blank lines → `/tmp/cad_jobs/<name>.py` + 2-line `runpy`; `sdk.emit(res)`).

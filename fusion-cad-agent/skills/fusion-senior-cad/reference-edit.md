# Fusion CAD Surgical Timeline-Edit Reference Addendum

Edit-only contracts split out of [reference.md](reference.md). Read ONLY for Tier-2/3 edits (`fusion-cad-edit/SKILL.md` already contains the complete Tier-1 API; also read [reference.md](reference.md) only if doing Tier-2/3 geometry creation).

## Typed Signature Card (Surgical Timeline Edit)

```python
sdk.inspect_edit_target(design, target, axis=None, contact_pad_mm=2.0, max_items=20) -> dict  # 1-call causal feature-param & stack-up graph
sdk.edit_at_timeline_node(design, tl_obj_or_index)  # context manager: safe Tier-2/3 rollback inside collapsed groups
sdk.edit_timeline_nodes(design, edits, refresh_ui=False) -> dict  # batch multi-node Tier-2 timeline edits
sdk.apply_timeline_edit(design, param_updates=None, edit_fn=None, target_components=None, affected_tops=None, expected_delta_timeline=0, atomic=True, check_interferences=True, check_unseated_hardware=True, check_brief_clearances=True, refresh_ui=False, include_before_after=False, capture_sheet_path=None, section_plane=None, up_axis=None) -> dict  # 1-call atomic edit + inline verify (+ optional sheet capture)
sdk.plan_parameter_edit(param_info, new_value_mm=None, delta_mm=None, new_expr=None, target_components=(), decouple_shared=False) -> dict
sdk.detect_fixed_depth_hole_risks(holes, old_thickness_mm, new_thickness_mm) -> list
```

## Return Contracts & Hygiene

- **`inspect_edit_target()` returns:** `{document, creation_id, design_type, recommended_tier, blockers, warnings, truncated, matched_components, matched_components_total_count, features, features_total_count, fixed_depth_holes, fixed_depth_holes_total_count, face_hosted_dependents, face_hosted_dependents_total_count, root_datum_planes, root_datum_planes_total_count, stack_analysis, stack_analysis_total_count}`. All verbose lists are capped at `max_items` (default `20`; directional neighbor lists at `min(8, max_items)` with `*_total_count`).
- **`apply_timeline_edit()` returns:** `{verdict, elapsed_s, rolled_back, delta_timeline_count, param_changes, bbox_deltas_mm, unchanged_occurrences_count, new_unhealthy_features, interferences, pre_existing_interferences_count, newly_unseated_hardware, clearance_violations, edit_fn_result, reasons, warnings}`.
  - Defaults `refresh_ui=False` for speed; pass optional `capture_sheet_path` (with optional `section_plane`, `up_axis`) to bundle post-edit visual confirmation in the same Call 2 without an extra MCP round-trip.
  - `bbox_deltas_mm` includes **only occurrences whose bbox changed `> 1e-3 mm`** (`{min_delta_mm, max_delta_mm, size_delta_mm}`); pass `include_before_after=True` only when absolute `before_mm` / `after_mm` bounds are needed. Unchanged occurrences are summarized in `unchanged_occurrences_count`.
- **File-Backed Jobs & Compact Output:** For Tier-2/3 `edit_fn` scripts > ~40 lines, write to `/tmp/cad_jobs/<name>.py`, edit via `StrReplace` on retry, and invoke with the 3-line `runpy.run_path` loader in [reference.md](reference.md). Always emit JSON to stdout via `print(json.dumps(res, separators=(",", ":")))` (`fusion_mcp_execute` captures `print()`, not `return`).

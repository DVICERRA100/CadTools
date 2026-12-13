# Fusion Python API Reference & `cad_sdk` Idioms

Import `cad_sdk` from disk. Never paste copies or `Read` `cad_sdk.py`/`cad_compiler.py`/`_sdk_signoff.py`/`cad_parity.py`/`audit_design.py`.

**Offset Index (`Read(..., offset, limit)`):**
- **Quick Signature & Op Schema Card:** `L8-41` | **Exact `cad_sdk` Signatures & Contracts:** `L43-168` | **Gotchas & Guards:** `L170-181`

## 1. Quick Signature & Op Schema Card

- **2-statement `runpy` loader** (`>200`-line mutations; `/tmp/cad_jobs/<name>.py`, `300`-line cap unless `# ALLOW_LARGE_JOB`):
  ```python
  import runpy
  def run(c): runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](c)
  ```
- **Stage, Emit & `readOnly`:** Wrap mutations in `with sdk.stage("<cid>") as (doc, design, root):`; emit via `sdk.emit(res)`. Under `readOnly: true`, write ONLY under `/tmp/cad_readonly/` (or `/tmp/cad_cleanup/`, `/tmp/cad_parity_baseline/`) and skip helper imports. API=`cm`/`rad`; `cad_sdk`=`mm`/`fx`; model at Identity.
- **Verified Entry Signatures:**
  - `sdk.compile_part(root, spec, *, packet_path=None, check_global=True, ...)` — `spec={name, group_name?, existing_occ?, material: str|dict, assert_bbox?, ops:[...]}` (renames `Body1`->`name`; blocks `_F\d+`, `<0.05 mm` fillets, `>3` local planes, `0`-`fx` parts, `blend`+`tangent_chain=True`).
  - `sdk.verify_part_gate(design, part_names, ..., check_hygiene=True, check_global=True)` — accepts `str`, `Sequence[str]`, `Component`, or `Occurrence`.
  - `sdk.shift_cots_assembly(root_comp, occ, offset_xyz_mm, *, rigid_lock=True, mirror_pair=None, mirror_axis="x", tol_mm=0.05)` — shifts occ, verifies all recursive children moved (`±tol_mm`), checks mirror pair.
  - `sdk.list_cached_fasteners(*, size=None, kind=None, standard=None, refresh=False)` — inspect `Standard Components` cache first (never downsize diameter; uncached -> `brief["bom_hardware"]`).
  - `sdk.verify_assembly_signoff(design, ...)` & `sdk.render_signoff_sheets(design, ...)` — split Stage-5 sign-off on heavy assemblies to avoid 30s timeouts (or `sdk.full_signoff_bundle`).

| `compile_part` Op | Key Fields | Valid Values & Pitfalls |
|---|---|---|
| `extrude` (not `sketch_extrude`) | `plane` (`'xy'\|'xz'\|'yz'` or `face_normal`+`near_pt_mm`), `shape`, `distance` | `operation`: `new_body` (`new`), `join`, `cut`, `intersect`. **Midplane sketches require explicit `direction="pos"\|"neg"`**. Opt: `start_offset_expr`, `taper_angle_expr`, `symmetric`. |
| `extrude_through_all` / `extrude_to_face` | `plane`, `shape`, (`target_face` or `target_face_normal`) | Pass explicit `direction="pos"\|"neg"` on midplanes. |
| `holes` / `counterbored_holes` / `tapped_holes` | `face`\|`plane`, `points`\|`points_3d_mm`, `dia` (`cb_dia`,`cb_depth`/`designation`), `depth` | Use instead of circular cut extrudes. Opt: `near_pt_mm`, `tip_angle`, `flat_bottom`. |
| `fillet` | `radius`, `edges`\|`edges_fn(body, params_mm)`\|`edge_predicate(edge, params_mm)` | Zero down-facing FDM fillets; `tangent_chain=True` default. |
| `chamfer` | `dist` (`dist2`/`angle`), `edges`\|`edge_sets`, `corner_type` (`'chamfer'\|'miter'`) | `tangent_chain=False` default; opt `is_flipped`, `ref_face_normal`. |
| `mirror`/`revolve`/`shell`/`draft`/`pocket`/`loft`/`circular_pattern`/`split_body` | Standard fields (`plane`, `axis`, `open_faces`, `sections`, `splitting_tool`) | `Loop2D`: `[["L",x0,y0,x1,y1],["A",sx,sy,mx,my,ex,ey,cx,cy,r]]` or `[["C",cx,cy,r]]`. **`TangentHull`=arc CENTERS; `RoundedPoly`=sharp VERTICES** (`+\|-\|&\|^`). |
| `escape` | `{name, fn}` (omit `op`) | `fn(comp, ctx)` runs inside per-op `checkpoint` (`ctx["features"]`, `ctx["offset_planes"]`). |

- **Bootstrap:**
  ```python
  import os, sys; sys.path.insert(0, os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
  import cad_sdk as sdk
  def run(_c):
      with sdk.stage(CID) as (doc, design, root):
          sdk.declare_brief(design, {"up_axis":[0,1,0],"architecture":"hybrid","enclosure_role":"spine","parts":{"Frame":{"process":"fdm","material":"PA6-CF","primary_axis":[0,1,0]}},"clearances":[]})
          sdk.emit({"ok": True})
  ```

## 2. Exact `cad_sdk` & `shape2d` Typed Signature & Return-Contract Card

```python
# Session, State, Brief, Params, Lookups, Components & Materials
sdk.ctx()
sdk.emit(obj)
sdk.inspect_open_docs()
sdk.stage(expected_creation_id)
sdk.assert_active_document(expected_creation_id)
sdk.save_session_state(creation_id, *, up_axis, params, completed_parts, last_clean_fingerprint, extra)
sdk.load_session_state(creation_id, *, validate_id)
sdk.checkpoint(design, label, rollback_on_error, reraise)
sdk.edit_sketch(sketch, require_constrained, allow_spline_or_text)
sdk.declare_brief(design, brief)
sdk.param_mm(param, default)
sdk.ensure_user_param(design, name, expr, units, comment)
sdk.ensure_user_params(design, specs)
sdk.create_component(parent_comp, name, grounded)
sdk.tag_component(comp, tag_name, value)
sdk.instance_component(parent_comp, existing_comp, transform)
sdk.find_occ(root, name)
sdk.find_body(root, name)
sdk.assign_material(comp, material_names, *, fallback_base, density_g_cm3, strict, appearance_name)
sdk.apply_appearance(targets, appearance_names)
sdk.insert_cots(parent_comp, data_file, transform, linked)
sdk.list_cached_fasteners(*, size, kind, standard, refresh)
sdk.find_standard_fasteners(query, *, standard, size, length_mm, kind, refresh)
sdk.insert_standard_fastener(parent_comp, spec_or_query, transform, *, standard, size, length_mm, kind, data_file_id)
sdk.shift_cots_assembly(root_comp, occ, offset_xyz_mm, *, rigid_lock, mirror_pair, mirror_axis, tol_mm)
sdk.rehydrate_cots_manifest(parent_comp, cots_manifest, ...)
sdk.anchor_rehydrated_cots(root, cots_occs, host_map, packet, mode, group_name, include_hosts, rigid_group_name)
sdk.add_rigid_group(root, occurrences, *, name, include_children)
sdk.cleanup_transient_pin_items(design, *, keep_active_pins)
sdk.rig_joints_from_packet(root, packet_or_path, occ_name_map, group_name)
sdk.compile_part(root, spec, *, packet_path, verify, strict_hygiene, waived_regions, replace, isolate_viewport, atomic_part, check_global)
sdk.spec_from_digest(digest_or_path, *, name, material, include_holes)
sdk.offset_plane(comp, base_plane, offset_expr, name)
sdk.purge_part(design, part_name, *, group_name, parent_comp)
sdk.promote_body_to_component(body, name)
sdk.safe_group_timeline(design_or_tl, start_idx, end_idx, name, collapse, merge_existing)

# Measurement & Semantic B-Rep Selection
sdk.measure_cylinder_diameters(occ, min_mm, max_mm)
sdk.measure_min_distance(design, ent1, ent2, *, solid_only)
sdk.measure_angle_deg(design, geom1, geom2, geom3)
sdk.assert_bbox(entity, expected_min_mm, expected_max_mm, tol_mm)
sdk.assert_clearance(design, ent1, ent2, min_mm, max_mm, label)
sdk.find_planar_face(body, normal, mode, target_coord_mm, near_pt_mm, tol_dot, coord_tol_mm)
sdk.find_edges(body, axis_parallel, convex_only, concave_only, min_len_mm, max_len_mm, circle_radius_mm, near_pt_mm, max_dist_mm, tol_dot)
sdk.find_nearest_edge(body, pt_mm, max_dist_mm)
sdk.find_tangent_chain(seed_edge_or_body, near_pt_mm)
sdk.find_face_loop_edges(face, loop, convex_only, concave_only)
sdk.find_brep_near_point(comp, pt_mm, entity_type, tol_mm)
sdk.find_brep_by_ray(comp, origin_mm, dir_xyz, entity_type, tol_mm)

# Sketches & 2D Boolean Composer (shape2d: +, |, -, &, ^)
sdk.Circle(cx, cy, r) | sdk.Rect(cx, cy, w, h) | sdk.Slot(x1, y1, x2, y2, r)
sdk.RoundedRect(cx, cy, w, h, r) | sdk.RoundedPoly(vertices) | sdk.Loop2D(segments, anchor_params)
sdk.TangentHull([(cx, cy, r), ...], closed=False) | sdk.Polygon([(x, y), ...])
sdk.compose_sketch_profiles(sk, shape, design, constrain_check)
sdk.sketch_on_face(comp, face, name, project_edges, occurrence)
sdk.project_and_offset(sketch, source_entity, offset_expr, direction_pt_model_mm, make_source_construction)
sdk.add_hole_points(sketch, points_xy, design)
sdk.add_hole_points_3d(sketch, points_3d_mm, design)
sdk.add_center_rect(sk, cx_expr, cy_expr, w_expr, h_expr, *, construction, design)
sdk.add_concentric_circles(sk, cx_expr, cy_expr, dia_exprs, *, construction, design)
sdk.add_hole_pattern(sk, cx_expr, cy_expr, pitch_x_expr, pitch_y_expr, dia_expr, *, design)
sdk.add_camber_arc(sk, cx_expr, cy_expr, d_in_expr, d_out_expr, theta_in_deg, theta_out_deg, r_sweep_mm, *, ccw_scoop, design)
sdk.finish_sketch(sketch, require_constrained, allow_spline_or_text)
sdk.select_profile_by_centroid(sketch, target_model_mm, max_dist_mm) | sdk.find_largest_profile(sk)

# Solids, Blends, Lips, Holes & Threads
sdk.extrude_distance(comp, profile, expr, operation, name, participant_bodies, direction, start_offset_expr, sketch_occ, taper_angle_expr, symmetric, full_length)
sdk.extrude_to_face(comp, profile, target_face, operation, name, participant_bodies, direction, sketch_occ, is_chained)
sdk.extrude_through_all(comp, profile, operation, direction, name, participant_bodies, sketch_occ)
sdk.revolve_profile(comp, profile, axis, angle_expr, operation, name, participant_bodies)
sdk.cut_constant_wall_pocket(comp, body, host_face, wall_t_expr, depth_expr, name, floor_fillet_expr, taper_angle_expr)
sdk.loft_profiles(comp, profiles, operation, is_solid, guide_rails, centerline, name)
sdk.sweep_profile(comp, profile, path_curves, is_chained, operation, name)
sdk.shell_body(comp, open_faces, thickness_expr, direction, name)
sdk.thicken_surface(comp, bodies_or_faces, thickness_expr, *, is_symmetric, operation, is_chain, name)
sdk.combine_bodies(comp, target_body, tool_bodies, operation, keep_tools, name)
sdk.remove_bodies(comp, bodies, name)
sdk.apply_draft(comp, plane_or_axis, faces, angle_expr, is_tangent_chain, name)
sdk.add_web(comp, curves, thickness_expr, target_body, depth_expr, is_symmetric, extend_curves, name)
sdk.add_rib(comp, curves, thickness_expr, target_body, depth_expr, is_symmetric, name)
sdk.circular_pattern_features(comp, entities, axis, qty_expr, angle_expr, name)
sdk.mirror_features(comp, entities, mirror_plane, name, combine_bodies)
sdk.split_body(comp, body, splitting_tool, name, extend_tool)
sdk.apply_fillet(comp, edges, radius_expr, name, tangent_chain, allow_override, diagnose)
sdk.apply_rule_fillet(comp, targets, radius_expr, between_targets, topology, name)
sdk.apply_chamfer(comp, edges, dist_expr, name, tangent_chain, dist2_expr, angle_expr, is_flipped, edge_sets, corner_type, ref_face_normal, diagnose)
sdk.offset_faces_param(comp, faces, clr_param_name, sign, name)
sdk.add_interlocking_lip(comp, male_body, female_body, clr_param_name, name_prefix)
sdk.add_simple_holes(comp, sketch_points, hole_dia_expr, depth_expr, name, participant_bodies, drill_dir_xyz, tip_angle_expr, flat_bottom, to_face, match_shape)
sdk.add_counterbored_holes(comp, sketch_points, hole_dia_expr, cb_dia_expr, cb_depth_expr, depth_expr, name, participant_bodies, drill_dir_xyz, screw_head_od_mm, tip_angle_expr, flat_bottom, to_face, match_shape)
sdk.add_thread(comp, cyl_faces, designation, *, thread_class, is_internal, is_modeled, name)
sdk.add_tapped_holes(comp, sketch_points, designation, depth_expr, *, thread_class, is_modeled, participant_bodies, drill_dir_xyz, name, tip_angle_expr, flat_bottom, to_face, match_shape)

# Kinematics, Stress Tests, Gate, Blueprints & Sign-Off
sdk.mate_coaxial_rigid(parent_comp, moving_occ, moving_circle_edge, target_circle_edge, name, axis_vec, expect_centroid_sign, anchor_pt_mm, *, target_occ)
sdk.add_as_built_joint(root, occ1, occ2, motion, name, pivot_edge, min_deg, max_deg)
sdk.rig_planar_loop(root, frame_occ, pivot_specs)
sdk.sweep_joint_and_check(design, joint, deltas_deg, check_fn, refresh_ui)
sdk.run_kinematic_sweep(design, joint, deltas_deg, *, check_fn, refresh_ui)
sdk.stress_test_params_batch(design, deltas_by_name, checks, refresh_ui, require_sensitivity)
sdk.set_clean_viewport_state(design)
sdk.auto_section_plane(design, up_axis)
sdk.capture_contact_sheet(out_path, *pos_args, up_axis, views, tile_size, hide_occs)
sdk.capture_composite_sheet(design, out_path, up_axis, tile_size, hide_occs, section_plane, section_offset_mm, section_flip, anti_aliased, jpeg_quality, keep_tiles, hide_ui_glyphs)
sdk.verify_part_gate(design, part_names, packet_or_path, *, waived_regions, require_fully_constrained_sketches, check_material, check_threads, check_neighbors, check_dfm, check_coaxial, check_hygiene, check_global)
sdk.verify_part_parity(clean_design, part_names, packet_or_path, ...)
audit_design.audit_timeline_hygiene(design, part_names, packet, check_global)
sdk.verify_assembly_signoff(design, *, json_path, parity_packet_path, up_axis, stress_deltas, sweep_spec, auto_sweep, waived_regions, waived_cots_collisions, waived_keepouts)
sdk.render_signoff_sheets(design, *, sheet_path, triptych_path, parity_packet_path, up_axis, section_plane, section_offset_mm, section_flip, hide_occs, tile_size)
sdk.full_signoff_bundle(design, *, sheet_path, json_path, parity_packet_path, triptych_path, up_axis, stress_deltas, sweep_spec, auto_sweep, section_plane, hide_occs, waived_regions, waived_cots_collisions, waived_keepouts)
sdk.verify_and_capture(design, out_path, up_axis, stress_deltas, sweep_spec, section_plane, section_offset_mm, section_flip, hide_occs, tile_size, detailed)
# Preflight (cad_blueprint as cb): cb.validate_part_spec(spec, *, user_params=None, strict_hygiene=True, expected_material=None, param_values=None)
```

### Addenda & Return Contracts
- **Addenda:** [reference-cleanup.md](reference-cleanup.md) (7-layer parity/waivers) | [reference-edit.md](reference-edit.md) (surgical edits).
- **`compile_part()`:** `{verdict, part, elapsed_s, material, grouped, ops_completed, ops_total, failed_op, bbox_error, gate, dead_user_params?}`
- **`verify_part_gate()`:** `{verdict, mode, elapsed_s, part_names, unconstrained_sketches, unhealthy_features, material_mismatches, neighbor_interferences, dfm_findings, coaxial_misalignments, timeline_hygiene, reasons}`
- **`full_signoff_bundle()`:** `{verdict, elapsed_s, clean_fingerprint, fail_reasons, stress_test, kinematic_sweep, audit_counts, clearance_checks, dfm_findings, suspicious_fit_candidates, coaxial_alignment, parity_summary, artifacts}`
- **Waivers:** `waived_cots_collisions=[{body1,body2,reason}]`; `waived_keepouts=[{keepout,intruder,reason}]`; Layer 4 checks `mass/volume` (`FloatProperty.units`).

## 3. Verified Kernel Gotchas, Coordinate Tables & Guard Directives

1. **`find_planar_face(..., mode="target")`:** Signed `dot(pt, normal)` (`normal=(0,-1,0)`, `mode='max'` = lowest Y, `target_coord_mm == -y_mm`).
2. **Y-up origin `(u, v, normal)`:** `xy=(+X,+Y,+Z)` | `xz=(+X,-Z,+Y)` | `yz=(-Z,+Y,+X)`.
3. **Sketches:** Lock 4 rect sides H/V before `finish_sketch()`; place 3-pt arc dim inside wedge; use `project_and_offset()` (never `sketch.offset()`).
4. **B-Rep & rollback:** `Sketch.referencePlane` throws on face sketches; `splittingTool`/`participantBodies` throw at timeline end; guard `edge.geometry`; identify docs by `creationId` in-session, lineage/name across restarts.
5. **Silent fails & groups:** Check `assert_healthy`; `tl.item(i)` flattens expanded groups; never call `canReorder`; collapse before `deleteMe(False)`; use `iter_timeline_leaves` + `safe_group_timeline(..., collapse=True)`.
6. **Kinematics & COTS:** 4-bar loops -> `rig_planar_loop` (`3× Revolute + 1× Cylindrical`); check `has_internal_joints(occ)` before `RigidGroup`; static COTS/fasteners only in `mode="rigid_group"` (custom parts: `AsBuiltJoint`s + **1 grounded base**); mirror COTS via `mirror_cots_occurrence()`; `mate_coaxial_rigid(expect_centroid_sign=None)` for symmetric bearings.
7. **Fusion quirks:** Linked `addByInsert(..., True)` supports same-project saved `DataFile`s and `Standard Components` (`addFromConfiguration` for configs); flat-bottom holes fall back `"180 deg"`->`"179.9 deg"`; `isComputeDeferred=True` only on new/rolled-back sketches.
8. **Stale `sys.modules` & Timeouts:** Pop `cad_*`/`_sdk_*`/`_audit_*`/`_parity_*`/`_shape2d_*`/`shape2d`/`audit_design`/`_geom_math`/`_cg_render`/`_part_visuals` if stale. After `-32001`, wait for Fusion CPU idle.

**Guards (`#`):** `# USER_APPROVED_SAVE`, `# CHECKPOINT_SAVE_MID_BUILD`, `# ALLOW_BLEND_CHAMFER`, `# ALLOW_RAW_REAL`, `# ALLOW_COTS_DEFEATURE`, `# ALLOW_SDK_RELOAD`, `# ALLOW_COMBINE_BOOLEAN`, `# ALLOW_RAW_SKETCH`, `# ALLOW_LARGE_JOB`, `# STAGE_0_SETUP`, `# ALLOW_BASE_FEATURE_FALLBACK`, `# ALLOW_LOCAL_COTS_IMPORT`. Bans `verify=False`, `strict_hygiene=False`, `auto_sweep=False`, `>200`-line inline scripts.

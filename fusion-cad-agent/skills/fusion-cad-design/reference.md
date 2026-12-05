# Fusion Python API Reference & `cad_sdk` Idioms

Import `cad_sdk` from disk—never paste copies or `Read` `cad_sdk.py`/`cad_parity.py`/`audit_design.py` during builds.

**Section Offset Index (`Read(..., offset=..., limit=...)`):**
- **Setup, Jobs, Core Modeling & `shape2d`:** `L8–114` | **Kinematics, `compile_part`, Sign-Off & Return Contracts:** `L116–142` | **Gotchas & Guards:** `L144–162`

## 1. Setup, File-Backed Jobs, Emit & Session State

```python
import os, sys; sys.path.insert(0, os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
import cad_sdk as sdk
def run(_c):
    with sdk.stage(CID) as (doc, design, root):
        sdk.declare_brief(design, {"up_axis":[0,1,0], "architecture":"hybrid", "parts":{"Housing":{"process":"fdm","material":"PA6-CF","primary_axis":[0,1,0]}}, "clearances":[{"a":"Housing","b":"Rotor","min_mm":0.5,"reason":"air gap"}]})
        sdk.emit({"ok": True})
```

- **Jobs & Output (Canonical):** Write `>65-line` mutations to `/tmp/cad_jobs/<name>.py` (patch via `StrReplace` on retry), run via `fusion_mcp_execute` with `{"featureType": "script", "object": {"script": "..."}}` using the 2-line loader below (AST-validated by `fusion-cad-guard.py`), and emit JSON via `sdk.emit(res)`:
  ```python
  import runpy
  def run(c): runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](c)
  ```
- **Session State:** Save with `sdk.save_session_state(CID, up_axis=..., params=..., completed_parts=..., last_clean_fingerprint=...)`; reload with `st = sdk.load_session_state(CID) or {}`.
- **Units/Frames/Ops:** API uses `cm`/`rad` (`cad_sdk` converts `mm`; pass exprs like `"wall_t"`, `"3 mm"`); keep custom components at Identity so native==world frames; check `up_axis` (`Y-up`/`Z-up`) first; ops accept `"new"|"join"|"cut"|"intersect"` or enums.

## 2. Exact `cad_sdk` & `shape2d` Typed Signature & Return-Contract Card

```python
# Session, State, Brief, Params, Lookups, Components & Materials
sdk.ctx() -> tuple # (app, doc, design, root)
sdk.emit(obj) -> str # compact single-line JSON print + return
sdk.inspect_open_docs() -> list
sdk.stage(expected_creation_id) # ctxmgr -> (doc, design, root); auto-rollback
sdk.save_session_state(creation_id, up_axis=None, params=None, completed_parts=None, last_clean_fingerprint=None, extra=None) -> str
sdk.load_session_state(creation_id, validate_id=True) -> Optional[dict]
sdk.checkpoint(design, label, rollback_on_error=True, reraise=False) # partial-commit ctxmgr
sdk.edit_sketch(sketch, require_constrained=False, allow_spline_or_text=True) # pauses 2D solver
sdk.declare_brief(design, brief) -> dict
sdk.ensure_user_param(design, name, expr, units=None, comment="")
sdk.ensure_user_params(design, specs) -> dict # {name: expr|(expr, comment)}
sdk.create_component(parent_comp, name, grounded=False) -> Occurrence
sdk.instance_component(parent_comp, existing_comp, transform=None) -> Occurrence
sdk.find_occ(root, name) -> Optional[Occurrence]
sdk.find_body(root, name) -> Optional[BRepBody]
sdk.assign_material(comp, material_names, fallback_base=None, density_g_cm3=None, strict=False) -> Optional[str]
sdk.apply_appearance(targets, appearance_names) -> Optional[str]
sdk.insert_cots(parent_comp, data_file, transform=None, linked=True) -> Occurrence
sdk.rehydrate_cots_manifest(parent_comp, cots_manifest, filter_fn=None, pose_overrides=None, skip_occurrences=None, resolve_data_file=None, pose_tol_mm=0.01, pose_tol_deg=0.01) -> dict
sdk.anchor_rehydrated_cots(root, cots_occs, host_map=None, packet=None, mode="as_built_rigid", group_name="Assembly Fasteners") -> dict
sdk.rig_joints_from_packet(root, packet_or_path, occ_name_map=None, group_name="Assembly Joints") -> dict
sdk.assemble_from_packet(root, packet_or_path, rehydrate=True, anchor=True, rig_joints=True, sweep=True, sweep_deltas_deg=None) -> dict
sdk.compile_part(root, spec, packet_path=None, verify=True, waived_regions=None, replace=False, isolate_viewport=True, atomic_part=None) -> dict # auto-isolates viewport + merges coplanar ops
sdk.compile_parts(root, part_specs, packet_path=None, verify_each=True, stop_on_fail=False) -> dict
sdk.spec_from_digest(digest_or_path, name=None, material=None, include_holes=True) -> dict
sdk.offset_plane(comp, base_plane, offset_expr, name=None) -> ConstructionPlane
sdk.purge_part(design, part_name, group_name=None) -> dict # atomic idempotent part delete
sdk.promote_body_to_component(body, name) -> Occurrence
sdk.safe_group_timeline(design_or_tl, start_idx, end_idx, name, collapse=True, merge_existing=False)

# Measurement & Gates
sdk.measure_cylinder_diameters(occ, min_mm=0.5, max_mm=200.0) -> list
sdk.measure_min_distance(design, ent1, ent2) -> float # mm
sdk.measure_angle_deg(design, geom1, geom2, geom3=None) -> float
sdk.assert_bbox(entity, expected_min_mm, expected_max_mm, tol_mm=0.25)
sdk.assert_clearance(design, ent1, ent2, min_mm, max_mm=None, label="") -> float

# Semantic Face & Edge Selection
sdk.find_planar_face(body, normal=(0,0,1), mode="max", target_coord_mm=None, near_pt_mm=None, tol_dot=0.995, coord_tol_mm=0.25)
sdk.find_edges(body, axis_parallel=None, convex_only=False, concave_only=False, min_len_mm=0.0, max_len_mm=1e9, circle_radius_mm=None, near_pt_mm=None, max_dist_mm=None, tol_dot=0.98)
sdk.find_nearest_edge(body, pt_mm, max_dist_mm=1e9)
sdk.find_tangent_chain(seed_edge_or_body, near_pt_mm=None)
sdk.find_face_loop_edges(face, loop="outer", convex_only=False, concave_only=False)
sdk.find_brep_near_point(comp, pt_mm, entity_type="face", tol_mm=0.5)
sdk.find_brep_by_ray(comp, origin_mm, dir_xyz, entity_type="face", tol_mm=-1.0)

# Sketches & 2D Boolean Composer (shape2d: +, |, -, &, ^)
sdk.Circle(cx, cy, r) | sdk.Rect(cx, cy, w, h) | sdk.Slot(x1, y1, x2, y2, r)
sdk.RoundedRect(cx, cy, w, h, r) | sdk.RoundedPoly(vertices) | sdk.Loop2D(segments, anchor_params=None)
sdk.TangentHull([(cx, cy, r), ...], closed=False) | sdk.Polygon([(x, y), ...])
sdk.compose_sketch_profiles(sk, shape, design=None, constrain_check=True) -> ObjectCollection
sdk.sketch_on_face(comp, face, name, project_edges=False, occurrence=None) -> Sketch
sdk.project_and_offset(sketch, source_entity, offset_expr, direction_pt_model_mm, make_source_construction=True)
sdk.add_hole_points(sketch, points_xy, design=None) -> list[SketchPoint]
sdk.add_center_rect(sk, cx_expr, cy_expr, w_expr, h_expr, construction=False, design=None) -> list[SketchLine]
sdk.add_concentric_circles(sk, cx_expr, cy_expr, dia_exprs, construction=False, design=None) -> list[SketchCircle]
sdk.add_hole_pattern(sk, cx_expr, cy_expr, pitch_x_expr, pitch_y_expr, dia_expr=None, design=None) -> (pts, circles)
sdk.add_camber_arc(sk, cx_expr, cy_expr, d_in_expr, d_out_expr, theta_in_deg, theta_out_deg, r_sweep_mm, ccw_scoop=True, design=None) -> SketchArc
sdk.finish_sketch(sketch, require_constrained=True, allow_spline_or_text=True)
sdk.select_profile_by_centroid(sketch, target_model_mm, max_dist_mm=None) | sdk.find_largest_profile(sk)

# Solids, Blends, Lips, Holes & Threads
sdk.extrude_distance(comp, profile, expr, operation=None, name=None, participant_bodies=None, direction=None, start_offset_expr=None, sketch_occ=None, taper_angle_expr=None, symmetric=False, full_length=False) # direction: 'positive'|'negative'|'symmetric'|enum
sdk.extrude_to_face(comp, profile, target_face, operation=None, name=None, participant_bodies=None, direction=None, sketch_occ=None, is_chained=False)
sdk.extrude_through_all(comp, profile, operation=None, direction=None, name=None, participant_bodies=None, sketch_occ=None)
sdk.revolve_profile(comp, profile, axis, angle_expr="360 deg", operation=None, name=None, participant_bodies=None)
sdk.cut_constant_wall_pocket(comp, body, host_face, wall_t_expr, depth_expr, name="POCKET_WeightRelief", floor_fillet_expr=None, taper_angle_expr=None)
sdk.loft_profiles(comp, profiles, operation=None, is_solid=True, guide_rails=None, centerline=None, name=None)
sdk.sweep_profile(comp, profile, path_curves, is_chained=True, operation=None, name=None)
sdk.shell_body(comp, open_faces, thickness_expr, direction="inside", name=None)
sdk.thicken_surface(comp, bodies_or_faces, thickness_expr, is_symmetric=True, operation="new", is_chain=True, name=None)
sdk.combine_bodies(comp, target_body, tool_bodies, operation="join", keep_tools=False, name=None)
sdk.remove_bodies(comp, bodies, name=None) -> list[RemoveFeature]
sdk.apply_draft(comp, plane_or_axis, faces, angle_expr, is_tangent_chain=True, name=None)
sdk.add_web(comp, curves, thickness_expr, target_body=None, depth_expr=None, is_symmetric=True, extend_curves=True, name=None)
sdk.add_rib(comp, curves, thickness_expr, target_body=None, depth_expr=None, is_symmetric=True, name=None)
sdk.circular_pattern_features(comp, entities, axis, qty_expr, angle_expr="360 deg", name=None)
sdk.mirror_features(comp, entities, mirror_plane, name=None, combine_bodies=True)
sdk.split_body(comp, body, splitting_tool, name=None, extend_tool=True)
sdk.apply_fillet(comp, edges, radius_expr, name=None, tangent_chain=True, allow_override=False)
sdk.apply_rule_fillet(comp, targets, radius_expr, between_targets=None, topology="all", name=None)
sdk.apply_chamfer(comp, edges, dist_expr, name=None, tangent_chain=False, dist2_expr=None, angle_expr=None, is_flipped=False)
sdk.add_interlocking_lip(comp, male_body, female_body, clr_param_name, name_prefix="Lip") -> (cb, of)
sdk.add_simple_holes(comp, sketch_points, hole_dia_expr, depth_expr=None, name=None, participant_bodies=None, drill_dir_xyz=None)
sdk.add_counterbored_holes(comp, sketch_points, hole_dia_expr, cb_dia_expr, cb_depth_expr, depth_expr=None, name=None, participant_bodies=None, drill_dir_xyz=None, screw_head_od_mm=None)
sdk.add_thread(comp, cyl_faces, designation, thread_class="6H", is_internal=True, is_modeled=False, name=None)
sdk.add_tapped_holes(comp, sketch_points, designation, depth_expr=None, thread_class="6H", is_modeled=False, participant_bodies=None, drill_dir_xyz=None, name=None)

# Kinematics, Stress Tests, Gate & Sign-Off
sdk.mate_coaxial_rigid(parent_comp, moving_occ, moving_circle_edge, target_circle_edge, name, axis_vec, expect_centroid_sign=None, anchor_pt_mm=None)
sdk.add_as_built_joint(root, occ1, occ2, motion, name, pivot_edge=None, min_deg=None, max_deg=None) # rigid|revolute|cylindrical|slider
sdk.rig_planar_loop(root, frame_occ, pivot_specs) # [(occ1, occ2, bore_edge, name, min_deg, max_deg), ...]
sdk.sweep_joint_and_check(design, joint, deltas_deg, check_fn, refresh_ui=False)
sdk.run_kinematic_sweep(design, joint=None, deltas_deg=None, check_fn=None, refresh_ui=False) -> dict # 5-pose matrix
sdk.stress_test_params_batch(design, deltas_by_name, checks=None, refresh_ui=False, require_sensitivity=True)
sdk.set_clean_viewport_state(design) -> dict
sdk.auto_section_plane(design, up_axis=None)
sdk.capture_contact_sheet(out_path, up_axis=(0,1,0), views=("iso","front","top","iso_rear_bottom"), tile_size=480, hide_occs=None)
sdk.capture_composite_sheet(design, out_path, up_axis=(0,1,0), tile_size=480, hide_occs=None, section_plane=None, section_offset_mm=0.0, section_flip=False, anti_aliased=True, jpeg_quality=82, keep_tiles=False, hide_ui_glyphs=True)
sdk.verify_part_gate(design, part_names, packet_or_path=None, baseline_keys=None, smt_indices=None, waived_regions=None, t_global=None, hausdorff_tol_mm=0.05, allow_same_document=False, require_fully_constrained_sketches=True, check_material=True, check_threads=True, check_neighbors=True, check_dfm=True, check_coaxial=True, check_hygiene=True, approved_material_changes=None) -> dict
audit_design.audit_timeline_hygiene(design, part_names=None, packet=None, check_global=True) -> dict
sdk.full_signoff_bundle(design, sheet_path="/tmp/clean_sheet.jpg", json_path="/tmp/signoff_bundle.json", parity_packet_path=None, triptych_path=None, up_axis=None, stress_deltas=None, sweep_spec=None, auto_sweep=True, section_plane=None, section_offset_mm=0.0, section_flip=False, hide_occs=None, waived_regions=None, approved_dropped_orphans=None, approved_material_changes=None, allow_same_document=False, tile_size=480) -> dict
sdk.verify_and_capture(design, out_path, up_axis=None, stress_deltas=None, sweep_spec=None, section_plane=None, section_offset_mm=0.0, section_flip=False, hide_occs=None, tile_size=480, detailed=False) -> dict
```

### `compile_part()` & `Loop2D` Schema
- `spec`: `{name, group_name?, existing_occ?, material: str|{name, fallback_base?, density_g_cm3?, strict?}, assert_bbox?: (min_mm, max_mm[, tol]), ops: [...]}` (renames single `Body1` → `name`).
- `ops`: `extrude`/`extrude_through_all`/`extrude_to_face` (`plane`: `'xy'|'xz'|'yz'` or obj, `shape`, `distance`, `start_offset_expr?`); `holes`/`counterbored_holes`/`tapped_holes`; `mirror` (`features`, `plane`); `revolve` (`shape`, `plane`, `axis`, `angle`); `shell`/`draft`/`pocket`/`loft`/`circular_pattern`/`split_body`/`fillet`/`chamfer`; escape `{name, fn: (comp, ctx) -> feat}`.
- `Loop2D`: `[["L",x0,y0,x1,y1], ["A",sx,sy,mx,my,ex,ey,cx,cy,r], ...]` or `[["C",cx,cy,r]]`; `RoundedPoly([(x,y,r),...])` (vals accept float or `fx` expr; compose via `+|-|&|^`).

### Addenda & Return Contracts
- **Addenda:** [reference-cleanup.md](reference-cleanup.md) (7-layer parity/blueprints) | [reference-edit.md](reference-edit.md) (surgical timeline edits).
- **`compile_part()`:** `{verdict, part, elapsed_s, material, grouped, group_error, ops_completed, ops_total, failed_op, bbox_error, gate, dead_user_params?}`
- **`verify_part_gate()` (greenfield):** `{verdict, mode, elapsed_s, part_names, unconstrained_sketches, unhealthy_features, material_mismatches, neighbor_interferences, dfm_findings, coaxial_misalignments, timeline_hygiene, reasons}`
- **`full_signoff_bundle()`:** `{verdict, elapsed_s, clean_fingerprint, truncated, timeline_hygiene_verdict, fail_reasons, failures, stress_test, kinematic_sweep, audit_counts, clearance_checks, dfm_findings, verified_hardware_fits_count, suspicious_fit_candidates, brief_material_mismatches, coaxial_alignment, custom_materials_mass, parity_summary, artifacts:{composite_sheet_path, triptych_path, full_json_path}}`

## 3. Verified Kernel Gotchas & Guard Directives

1. **Rectangles lack H/V constraints:** Lock all 4 sides H/V before `sdk.finish_sketch()`.
2. **`find_planar_face` polarity:** `mode='max'` maximizes dot-product with `normal` (`normal=(0,-1,0), mode='max'` = lowest Y face).
3. **3-pt arcs + angular dims can flip (`360° - θ`):** Place dim text inside wedge (`modelToSketchSpace`) and assert arc length.
4. **Raw `sketch.offset()` creates literals:** Use `sdk.project_and_offset()` to bind `fx` expressions.
5. **`Sketch.referencePlane` throws on face-hosted sketches** (`referencePlane is a BRefFace`): catch as `BRepFace`.
6. **Rollback-gated props:** `splittingTool` / `participantBodies` throw at end-of-timeline; skip in read-only audits.
7. **Silent compute fails:** `.add()` returns normally with Warning (`1`)/Error (`2`); `AsBuiltJoint`/`RigidGroup` use `.timelineObject.healthState` (`sdk.assert_healthy` checks both).
8. **Timeline groups:** `tl.item(i)` flattens expanded groups while children keep `parentGroup != None`; never call `canReorder`; collapse before `deleteMe(False)`; always use `iter_timeline_leaves` + `safe_group_timeline(..., collapse=True)`.
9. **Closed 4-bar loops:** 4× `Revolute` over-constrains in 3D (DOF `-2`); use `sdk.rig_planar_loop` (`3× Revolute + 1× Cylindrical`).
10. **Linked vs local inserts:** `addByInsert(..., True)` needs a saved doc (`doc.dataFile`); `False` pulls source history into your timeline.
11. **`RigidGroup` on jointed sub-assemblies** throws over-constrained; check `sdk.has_internal_joints(occ)` and use a Rigid `Joint`.
12. **STEP coaxial normals have arbitrary sign:** Use `sdk.mate_coaxial_rigid` (`expect_centroid_sign=None` for symmetric bearings/washers).
13. **Doc IDs, degenerate edges & direct mode:** Identify docs by `creationId` (never `.name`), guard `edge.geometry`, check `design.designType` first.
14. **Stale `sys.modules` path:** Only if Fusion cached a stale skill path, pop `cad_sdk`/`shape2d`/`audit_design`/`cad_compiler`/`cad_parity`/`cad_edit`/`_geom_math`/`_cg_render` before re-importing (never `importlib.reload(sdk)` normally).

**Guard Directives (`#` comments only):** `# ALLOW_RAW_REAL`, `# ALLOW_COTS_DEFEATURE`, `# ALLOW_SDK_RELOAD`, `# ALLOW_COMBINE_BOOLEAN`, `# ALLOW_RAW_SKETCH`, `# ALLOW_LARGE_JOB`, `# USER_APPROVED_SAVE`; rare: `# STAGE_0_SETUP`, `# ALLOW_BASE_FEATURE_FALLBACK`, `# ALLOW_LOCAL_COTS_IMPORT`.

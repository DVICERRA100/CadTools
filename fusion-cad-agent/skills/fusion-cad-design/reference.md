# Fusion Python API Reference & `cad_sdk` Idioms

Concrete `adsk.fusion` patterns, `cad_sdk.py` quick reference, and verified Fusion kernel gotchas. Always import `cad_sdk` from disk—never paste drifting copies.

**Section Offset Index (use `Read(..., offset=..., limit=...)` when only one block is needed):**
- **Setup, Jobs, Core Modeling & `shape2d` Signatures:** `L9–129`
- **Kinematics, Sweeps, Captures, Sign-Off & Return Contracts:** `L131–152` | **Fusion Kernel Gotchas & Guard Directives:** `L154–172`

## 1. Importing `cad_sdk`, File-Backed Jobs, Compact JSON & Session State

```python
import sys, os, json
import adsk.core, adsk.fusion

p = os.path.realpath(os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
if p not in sys.path:
    sys.path.insert(0, p)
if "cad_sdk" in sys.modules and not os.path.realpath(getattr(sys.modules["cad_sdk"], "__file__", "")).startswith(p):
    for _m in ("cad_sdk", "shape2d", "audit_design", "cad_compiler", "cad_parity", "cad_edit", "_geom_math", "_cg_render"):
        sys.modules.pop(_m, None)
import cad_sdk as sdk  # warm caches preserved; auto-evicts only if Fusion cached a stale skill path

SESSION_CREATION_ID = "<recorded-at-stage-0>"

def run(_context: str):
    with sdk.stage(SESSION_CREATION_ID) as (doc, design, root):
        sdk.declare_brief(design, {
            "up_axis": [0, 1, 0],                   # or [0, 0, 1]
            "architecture": "hybrid",               # pattern_a_master_split | pattern_b_skeleton | pattern_c_sheet_metal | hybrid
            "parts": {
                "Housing": {"process": "fdm", "material": "PA6-CF", "primary_axis": [0, 1, 0]},
                "Plate":   {"process": "cnc", "material": "Aluminum 6061", "primary_axis": [0, 0, 1], "tool_radius_mm": 1.5875},
            },
            "clearances": [{"a": "Housing", "b": "Rotor", "min_mm": 0.5, "reason": "radial air gap"}],
        })
        ...  # auto-rolls back via rollback_stage() on any exception
        print(json.dumps({"ok": True}, separators=(",", ":")))
```

- **File-Backed Job Scripts (`> ~40 lines`):** Write long mutating scripts to `/tmp/cad_jobs/<name>.py`, patch via `StrReplace` on retries (never resend the whole script), and execute through this exact 3-line loader (AST-validated & fail-closed linted by `fusion-cad-guard.py`):
  ```python
  import runpy
  def run(_context: str):
      runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](_context)
  ```
- **Tool Output:** Always emit tool-returned JSON with `print(json.dumps(res, separators=(",", ":")))` (compact, single-line; `fusion_mcp_execute` captures `print()`, NOT `return`).
- **Compaction-Resilient Session State:** Persist compact state (~300–600 B) to `/tmp/cad_session_<cid>.json` via `sdk.save_session_state(CID, up_axis=..., params=..., completed_parts=..., last_clean_fingerprint=...)` and re-hydrate in 1 line: `st = sdk.load_session_state(CID) or {}`.
- **Internal API units are always `cm` and `radians`**, regardless of display units (`mm`). `cad_sdk` accepts `mm` and converts internally; always pass expression strings (`"wall_t"`, `"3 mm"`) to Fusion feature inputs.
- **Frames:** Native bodies, `Sketch.transform`, and sketch geometry are in parent-component space; proxies (`createForAssemblyContext`) and occurrence bboxes are in world space. Keep custom components at Identity (`sdk.create_component`) in Stages 1–3 so both frames coincide.
- **Check up-axis first** (`Y-up` vs `Z-up`) and persist it in `sdk.declare_brief(design, brief)`.
- **Operation strings:** `extrude_*`, `revolve_profile`, `loft_profiles`, and `sweep_profile` accept clean strings (`"new"`, `"join"`, `"cut"`, `"intersect"`) alongside `adsk.fusion.FeatureOperations.*` enums.

## 2. Exact `cad_sdk` & `shape2d` Typed Signature & Return-Contract Card

*(Auto-verified against `cad_sdk.py` in `tests/test_contracts.py` — **do NOT `Read` `cad_sdk.py`, `cad_parity.py`, or `audit_design.py` during builds**; this card + addenda are the authoritative API contract.)*

```python
# Session, State, Checkpoints, Brief, Parameters, Lookups, Components & Materials
sdk.ctx() -> tuple                                          # (app, doc, design, root) for read-only/setup scripts
sdk.inspect_open_docs() -> list                             # safe open-doc summary (skips non-parametric direct tabs)
sdk.stage(expected_creation_id)                             # contextmanager -> (doc, design, root); auto-rollback
sdk.save_session_state(creation_id, up_axis=None, params=None, completed_parts=None, last_clean_fingerprint=None, extra=None) -> str
sdk.load_session_state(creation_id, validate_id=True) -> Optional[dict]
sdk.checkpoint(design, label, rollback_on_error=True, reraise=False)  # nested partial-commit checkpoint -> CheckpointResult
sdk.edit_sketch(sketch, require_constrained=False, allow_spline_or_text=True)  # pauses 2D solver until exit
sdk.declare_brief(design, brief) -> dict                    # validates + persists in design.attributes
sdk.ensure_user_param(design, name, expr, units=None, comment="")
sdk.ensure_user_params(design, specs) -> dict               # specs={name: expr | (expr, comment)}; 1 modifyParameters call
sdk.create_component(parent_comp, name, grounded=False) -> Occurrence
sdk.instance_component(parent_comp, existing_comp, transform=None) -> Occurrence
sdk.find_occ(root, name) -> Optional[Occurrence]            # O(1) lookup by occurrence/component name
sdk.find_body(root, name) -> Optional[BRepBody]             # O(1) visible solid lookup by body/component name
sdk.assign_material(comp, material_names, fallback_base=None, density_g_cm3=None, strict=False) -> Optional[str]  # aliases + custom density addByCopy
sdk.apply_appearance(targets, appearance_names) -> Optional[str]  # apply first matching Fusion library appearance
sdk.insert_cots(parent_comp, data_file, transform=None, linked=True) -> Occurrence
sdk.rehydrate_cots_manifest(parent_comp, cots_manifest, filter_fn=None, pose_overrides=None, skip_occurrences=None, resolve_data_file=None, pose_tol_mm=0.01, pose_tol_deg=0.01) -> dict  # keys: inserted, occurrences, unlinked_local_cots, skipped
sdk.anchor_rehydrated_cots(root, cots_occs, host_map=None, packet=None, mode="as_built_rigid", group_name="Assembly Fasteners") -> dict  # 1-call rigid AsBuiltJoint anchoring
sdk.rig_joints_from_packet(root, packet_or_path, occ_name_map=None, group_name="Assembly Joints") -> dict  # 1-call packet-driven joint rigging
sdk.assemble_from_packet(root, packet_or_path, rehydrate=True, anchor=True, rig_joints=True, sweep=True, sweep_deltas_deg=None) -> dict  # 1-call COTS+anchor+joints+sweep
sdk.compile_part(root, spec, packet_path=None, verify=True, waived_regions=None) -> dict  # 1-call batch part builder + checkpoints + inline verify_part_gate
sdk.compile_parts(root, part_specs, packet_path=None, verify_each=True, stop_on_fail=False) -> dict  # batch multi-part compiler + optional inline gate
sdk.promote_body_to_component(body, name) -> Occurrence
sdk.safe_group_timeline(design_or_tl, start_idx, end_idx, name, collapse=True)

# Measurement & Deterministic Gates
sdk.measure_cylinder_diameters(occ, min_mm=0.5, max_mm=200.0) -> list
sdk.measure_min_distance(design, ent1, ent2) -> float       # mm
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

# Sketches & Declarative 2D Boolean Composer (shape2d: +, |, -, &, ^)
sdk.Circle(cx, cy, r) | sdk.Rect(cx, cy, w, h) | sdk.Slot(x1, y1, x2, y2, r)
sdk.RoundedRect(cx, cy, w, h, r) | sdk.RoundedPoly(vertices) | sdk.Loop2D(segments, anchor_params=None)
sdk.TangentHull([(cx, cy, r), ...], closed=False) | sdk.Polygon([(x, y), ...])
sdk.compose_sketch_profiles(sk, shape, design=None, constrain_check=True) -> ObjectCollection
sdk.sketch_on_face(comp, face, name, project_edges=False, occurrence=None) -> Sketch
sdk.project_and_offset(sketch, source_entity, offset_expr, direction_pt_model_mm, make_source_construction=True)
sdk.add_hole_points(sketch, points_xy, design=None) -> list[SketchPoint]  # [(x, y), ...] mm or fx exprs
sdk.add_center_rect(sk, cx_expr, cy_expr, w_expr, h_expr, construction=False, design=None) -> list[SketchLine]
sdk.add_concentric_circles(sk, cx_expr, cy_expr, dia_exprs, construction=False, design=None) -> list[SketchCircle]
sdk.add_hole_pattern(sk, cx_expr, cy_expr, pitch_x_expr, pitch_y_expr, dia_expr=None, design=None) -> (pts, circles)
sdk.add_camber_arc(sk, cx_expr, cy_expr, d_in_expr, d_out_expr, theta_in_deg, theta_out_deg, r_sweep_mm, ccw_scoop=True, design=None) -> SketchArc
sdk.finish_sketch(sketch, require_constrained=True, allow_spline_or_text=True)  # pinpoints free entities on fail
sdk.select_profile_by_centroid(sketch, target_model_mm, max_dist_mm=None) | sdk.find_largest_profile(sk)

# Solids, Blends, Lips, Holes & Threads (operation accepts "new"|"join"|"cut"|"intersect" or enum)
sdk.extrude_distance(comp, profile, expr, operation=None, name=None, participant_bodies=None, direction=None, start_offset_expr=None, sketch_occ=None, taper_angle_expr=None)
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

# Kinematics, Stress Tests, Shift-Left Micro-Gate & 1-Call Unified Sign-Off
sdk.mate_coaxial_rigid(parent_comp, moving_occ, moving_circle_edge, target_circle_edge, name, axis_vec, expect_centroid_sign=None, anchor_pt_mm=None)
sdk.add_as_built_joint(root, occ1, occ2, motion, name, pivot_edge=None, min_deg=None, max_deg=None)  # motion: rigid|revolute|cylindrical|slider
sdk.rig_planar_loop(root, frame_occ, pivot_specs)           # [(occ1, occ2, bore_edge, name, min_deg, max_deg), ...]
sdk.sweep_joint_and_check(design, joint, deltas_deg, check_fn, refresh_ui=False)
sdk.run_kinematic_sweep(design, joint=None, deltas_deg=None, check_fn=None, refresh_ui=False) -> dict  # moving-only 5-pose matrix
sdk.stress_test_params_batch(design, deltas_by_name, checks=None, refresh_ui=False, require_sensitivity=True)
sdk.set_clean_viewport_state(design) -> dict
sdk.auto_section_plane(design, up_axis=None)
sdk.capture_contact_sheet(out_path, up_axis=(0,1,0), views=("iso","front","top","iso_rear_bottom"), tile_size=480, hide_occs=None)
sdk.capture_composite_sheet(design, out_path, up_axis=(0,1,0), tile_size=480, hide_occs=None, section_plane=None, section_offset_mm=0.0, section_flip=False, anti_aliased=True, jpeg_quality=82, keep_tiles=False, hide_ui_glyphs=True)
sdk.verify_part_gate(design, part_names, packet_or_path=None, baseline_keys=None, smt_indices=None, waived_regions=None, t_global=None, hausdorff_tol_mm=0.05, allow_same_document=False, require_fully_constrained_sketches=True, check_material=True, check_threads=True, check_neighbors=True, check_dfm=True, check_coaxial=True, approved_material_changes=None) -> dict  # <500ms shift-left gate
sdk.full_signoff_bundle(design, sheet_path="/tmp/clean_sheet.jpg", json_path="/tmp/signoff_bundle.json", parity_packet_path=None, triptych_path=None, up_axis=None, stress_deltas=None, sweep_spec=None, auto_sweep=True, section_plane=None, section_offset_mm=0.0, section_flip=False, hide_occs=None, waived_regions=None, approved_dropped_orphans=None, approved_material_changes=None, allow_same_document=False, tile_size=480) -> dict  # 1-call audit+parity+sweep+stress+renders
sdk.verify_and_capture(design, out_path, up_axis=None, stress_deltas=None, sweep_spec=None, section_plane=None, section_offset_mm=0.0, section_flip=False, hide_occs=None, tile_size=480, detailed=False) -> dict
```

### Addenda & Return Contracts
- **Cleanup / 7-Layer Parity contracts:** [reference-cleanup.md](reference-cleanup.md) (`cleanup_stage`, `save_new_clean_document`, `inspect_part_blueprint`, `summarize_part_blueprint`, `verify_part_parity`, `cad_parity.*`, `audit_design.forensic_triage`).
- **Surgical Timeline-Edit contracts:** [reference-edit.md](reference-edit.md) (`inspect_edit_target`, `edit_at_timeline_node`, `apply_timeline_edit`, `plan_parameter_edit`, `detect_fixed_depth_hole_risks`).
- **`compile_part()` returns:** `{verdict, part, elapsed_s, material, grouped, group_error, ops_completed, ops_total, failed_op: {name, error, rolled_back_count}|None, bbox_error, gate}`
- **`verify_part_gate()` (greenfield, `packet_or_path=None`) returns:** `{verdict, mode: "greenfield", elapsed_s, part_names, unconstrained_sketches, unhealthy_features, material_mismatches, neighbor_interferences, dfm_findings, coaxial_misalignments, reasons}`
- **`full_signoff_bundle()` returns:** `{verdict, elapsed_s, clean_fingerprint, truncated, fail_reasons, failures, failures_total_count, stress_test, kinematic_sweep, audit_counts, clearance_checks, clearance_checks_total_count, dfm_findings, dfm_findings_total_count, verified_hardware_fits_count, suspicious_fit_candidates, brief_material_mismatches, coaxial_alignment, custom_materials_mass, parity_summary, artifacts: {composite_sheet_path, triptych_path, full_json_path}}` (exhaustive audit written to `full_json_path`).

## 3. Verified Fusion Kernel & API Gotchas

1. **`addTwoPointRectangle` & `addCenterPointRectangle` create ZERO H/V constraints:** Always lock all 4 sides Horizontal/Vertical explicitly before calling `sdk.finish_sketch()`.
2. **`find_planar_face` polarity on `-Y` / `-Z` faces:** `mode='max'` selects maximum dot-product with `normal` (so `normal=(0,-1,0), mode='max'` gets the *lowest* Y bottom face; `mode='min'` would mistakenly grab a pocket ceiling!).
3. **3-point arcs + angular dimensions can flip to the `360° - θ` complement:** Always place angular dimension text points strictly inside the intended wedge (mapped via `modelToSketchSpace`) and assert arc length afterward.
4. **Raw `sketch.offset()` creates literal floats:** Never call `sketch.offset()` directly—`sdk.project_and_offset()` diffs `sketch.sketchDimensions` before/after and binds `.parameter.expression` to your `fx` expression.
5. **`Sketch.referencePlane` raises on face-hosted sketches:** Throws `RuntimeError: 3 : referencePlane is a BRefFace` (Fusion's typo). Catch it and classify as `BRepFace`.
6. **Rollback-gated properties:** Reading `SplitBodyFeature.splittingTool` or `ExtrudeFeature.participantBodies` at end-of-timeline raises `Didn't roll editing feature back.` Avoid in read-only audits.
7. **Silent compute failures:** `.add()` on extrudes, holes, fillets, dimensions, and joints returns normally while leaving Warning (`1`) or Error (`2`) nodes (`No target body!`, `Failed to solve`). `AsBuiltJoint` and `RigidGroup` expose health on `.timelineObject.healthState` (`sdk.assert_healthy` handles both).
8. **Timeline group traversal & expanded-group flattening:** `Timeline.item(i)` collapses collapsed groups into 1 slot, **but flattens expanded groups directly into `tl.item(i)`** while their children still report `item.parentGroup != None`. Never call `TimelineGroup.canReorder` (throws `Associated feature is invalid`), and always set `grp.isCollapsed = True` before calling `grp.deleteMe(False)` (ungrouping an expanded group throws `InternalValidationError`). Check `item.parentGroup` and always use `sdk.iter_timeline_leaves` and `sdk.safe_group_timeline(..., collapse=True)` (which rejects overlaps with both collapsed and expanded groups).
9. **Closed planar 4-bar loops over-constrain in 3D:** 4× `Revolute` has Grübler 3D DOF = `-2` and can lock up from `1e-5 mm` drift. Use `sdk.rig_planar_loop` (`3× Revolute + 1× Cylindrical` on bore `BRepEdge`s).
10. **Linked inserts vs. local inserts:** `addByInsert(..., True)` keeps timelines clean but requires the destination doc to be saved (`doc.dataFile is not None`). Local inserts (`False`) pull the entire source history and user parameters into your timeline.
11. **`RigidGroup` on sub-assemblies with internal joints** throws `System will be over constrained`. Check `sdk.has_internal_joints(occ)` first and use a Rigid `Joint` to its grounded frame instead.
12. **Coaxial joint normals have arbitrary sign on STEP circles:** Use `sdk.mate_coaxial_rigid` (verifies centroid side and flips once; pass `expect_centroid_sign=None` for symmetric bearings/washers).
13. **Duplicate document names & degenerate edges:** Always identify the active document by `Document.creationId` (never `.name`), and guard `edge.geometry is not None` before casting.
14. **Direct-modeling designs** throw on `design.userParameters` / `design.timeline`; check `design.designType` first.

**Guard Directives (`fusion-cad-guard.py`, honored ONLY in `# ...` Python comments):** `# ALLOW_RAW_REAL` (unitless ratios in `createByReal`), `# ALLOW_COTS_DEFEATURE` (`deleteFaceFeatures` on imported STEP), `# ALLOW_SDK_RELOAD` (`importlib.reload(sdk)`), `# USER_APPROVED_SAVE` (1-time user-approved save/close/`save_new_clean_document`).
Rare fallback directives: `# STAGE_0_SETUP` (blank-doc Stage 0 before `sdk.stage`), `# ALLOW_BASE_FEATURE_FALLBACK` (approved organic/T-Spline seeds), `# ALLOW_LOCAL_COTS_IMPORT` (local-only `importToTarget*`).

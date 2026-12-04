# Fusion Python API Reference & `cad_sdk` Idioms

Concrete `adsk.fusion` patterns, `cad_sdk.py` quick reference, and verified Fusion kernel gotchas. Always import `cad_sdk` from disk—never paste drifting copies.

## 1. Importing `cad_sdk` & Session Safety

```python
import sys, os, importlib
import adsk.core, adsk.fusion

p = os.path.expanduser("~/.cursor/skills/fusion-senior-cad/scripts")
if p not in sys.path:
    sys.path.insert(0, p)
import cad_sdk as sdk
importlib.reload(sdk)

SESSION_CREATION_ID = "<recorded-at-stage-0>"

def run(_context: str):
    doc = sdk.assert_active_document(SESSION_CREATION_ID)
    design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    marker = sdk.begin_stage(design)
    try:
        ...  # one logical stage/component; call sdk.* guarded verbs
    except Exception:
        sdk.rollback_stage(design, marker)  # deleteAllAfterMarker — never close/rebuild doc
        raise
```

- **Internal API units are always `cm` and `radians`**, regardless of display units (`mm`). `cad_sdk` accepts `mm` and converts internally; always pass expression strings (`"wall_t"`, `"3 mm"`) to Fusion feature inputs.
- **Frames:** Native bodies, `Sketch.transform`, and sketch geometry are in parent-component space; proxies (`createForAssemblyContext`) and occurrence bboxes are in world space. Keep custom components at Identity (`sdk.create_component`) in Stages 1–3 so both frames coincide.
- **Check up-axis first** (`Y-up` vs `Z-up`) and persist it in `sdk.declare_brief(design, brief)`.

## 2. `cad_sdk` Verb Quick Reference

| Need | Guarded `cad_sdk` Verb | What It Enforces Automatically |
|---|---|---|
| Persist Pre-CAD Brief | `sdk.declare_brief(design, brief)` | Validates processes, axes, architecture; saves to `design.attributes` |
| Parameters & Materials | `sdk.ensure_user_param(...)`, `sdk.assign_material(comp, [...])` | Unit inference (`mm`/`deg`/unitless); truthful mass/CG |
| Components & Repeats | `sdk.create_component(root, name)`, `sdk.instance_component(parent, comp)` | Identity transform; real BOM instancing (no `CopyPasteBodies`) |
| Linked COTS | `sdk.insert_cots(parent, df, tr, linked=True)` | Verifies doc is saved before linked insert |
| Measure COTS / Gaps | `sdk.measure_cylinder_diameters(occ)`, `sdk.assert_clearance(design, a, b, min_mm)` | Real OD measurement; kills `0.00 mm` zero-clearance welds |
| Face & Edge Selection | `sdk.find_planar_face(body, normal, mode='max')`, `sdk.find_edges(...)`, `sdk.find_tangent_chain(...)`, `sdk.find_face_loop_edges(face, loop='outer')`, `sdk.find_brep_by_ray/near_point` | Axis-agnostic; native `concaveEdges`/`convexEdges`, Tangent Select, outer/inner face loops, & ray/point pick |
| 2D Boolean Shape Composer | `sdk.Circle`, `Rect`, `Slot`, `TangentHull`, `Polygon` + `+` (Union), `-` (Subtract), `&` (Intersect) → `sdk.compose_sketch_profiles(sk, shape)` + `sdk.render_svg(shape)` | Compiles declarative SVG-style CSG to 100% native constrained Fusion geometry + picks exact Boolean profiles automatically (`+`/`-` evaluate left-to-right) |
| Sketches & Offsets | `sdk.sketch_on_face(comp, face, name)`, `sdk.project_and_offset(sk, ent, 'fx_expr', pt)`, `sdk.finish_sketch(sk)` | `addWithoutEdges`; **binds offset to `fx` param**; bans `isFixed=True` + checks constrained |
| Solids & Complex Forms | `sdk.extrude_*`, `revolve_profile`, `cut_constant_wall_pocket`, `loft_profiles`, `sweep_profile`, `shell_body`, `apply_draft`, `add_web`, `add_rib`, `circular_pattern_features`, `mirror_features`, `split_body` | Auto inward cut dir; constant-wall pockets; Loft/Sweep/Shell/Draft/Web/Rib/Pattern with `assert_healthy` |
| Process-Aware Blends | `sdk.apply_fillet(...)`, `sdk.apply_rule_fillet(...)`, `sdk.apply_chamfer(..., angle_expr=...)` | Blocks FDM down-facing Print-Z fillets & CNC tool-R violations; topology-resilient Rule Fillets; distance+angle chamfers |
| Alignment Lip Idiom | `sdk.add_interlocking_lip(comp, male, female, 'clr_seam')` | Atomic `Combine Cut (Keep Tools)` → `fx`-bound `OffsetFaces (<= 1.0 mm)` |
| Native Holes | `sdk.add_simple_holes`, `sdk.add_counterbored_holes(..., screw_head_od_mm=...)` | Verifies body volume strictly dropped; blocks zero-clearance FDM CBs |
| Pattern-A Promotion | `sdk.promote_body_to_component(body, name)` | Refuses promotion if root joints already reference Root geometry |
| Hardware & Kinematics | `sdk.mate_coaxial_rigid(...)`, `sdk.add_as_built_joint(...)`, `sdk.rig_planar_loop(...)` | Symmetric-part safe; `3× Revolute + 1× Cylindrical` closed loops; zero Snapshots |
| Verification & Sectioning | `sdk.sweep_joint_and_check`, `sdk.stress_test_param`, `sdk.stress_test_params_batch`, `sdk.measure_angle_deg`, `sdk.capture_contact_sheet`, `sdk.capture_views`, `sdk.capture_section_view` | 5-pose sweep; atomic `modifyParameters` batch stack-up stress tests; transmission angle `μ`; fast square JPEG contact sheets (~110 ms, 1 Read call) & hatched cross-sections with auto-cleanup |

## 3. Native Fusion MCP Tools (Call Directly — Don't Script in Python!)

- **Fast multi-angle verification (default):** Call `sdk.capture_contact_sheet("/tmp/stage_sheet.jpg", up_axis=..., views=("iso", "front", "top", "iso_rear_bottom"))` (or `views=("iso", "top")` mid-stage) to stitch tightly framed `480×480` JPEG tiles into **one single JPEG** in ~110 ms (1 `Read` call instead of 4, ~4× fewer vision tokens). Use `sdk.capture_section_view()` for hatched cross-sections, or `fusion_mcp_read(queryType="screenshot", direction="iso-top-right"|"iso-bottom-left"|"front"|"top"|"right", width=640, height=640)` for a single quick angle with zero temp files.
- **Exact Fusion SDK docs:** Call `fusion_mcp_read(queryType="apiDocumentation", filter="adsk.fusion.<Class>", searchPattern="...")` before calling any unfamiliar API—local, instant, and version-exact.
- **Open-dialog diagnostics & COTS search:** Call `fusion_mcp_read(queryType="activeCommand")` if a mutating script fails due to an open dialog, and `fusion_mcp_read(queryType="document", operation="open"|"search")` for tab/COTS discovery.
- **Electronics PCBs:** When an Electronics document is active, call `fusion_mcp_electronics_read` for exact board outlines, mounting holes, and 3D package keep-outs.
- **Emergency rollback:** Call `fusion_mcp_update(featureType="undo")` if a script fails outside `begin_stage`/`rollback_stage`.

## 4. Verified Fusion Kernel & API Gotchas

1. **`addTwoPointRectangle` & `addCenterPointRectangle` create ZERO H/V constraints:** Always lock all 4 sides Horizontal/Vertical explicitly before calling `sdk.finish_sketch()`.
2. **`find_planar_face` polarity on `-Y` / `-Z` faces:** `mode='max'` selects maximum dot-product with `normal` (so `normal=(0,-1,0), mode='max'` gets the *lowest* Y bottom face; `mode='min'` would mistakenly grab a pocket ceiling!).
3. **3-point arcs + angular dimensions can flip to the `360° - θ` complement:** Always place angular dimension text points strictly inside the intended wedge (mapped via `modelToSketchSpace`) and assert arc length afterward.
4. **Raw `sketch.offset()` creates literal floats:** Never call `sketch.offset()` directly—`sdk.project_and_offset()` diffs `sketch.sketchDimensions` before/after and binds `.parameter.expression` to your `fx` expression.
5. **`Sketch.referencePlane` raises on face-hosted sketches:** Throws `RuntimeError: 3 : referencePlane is a BRefFace` (Fusion's typo). Catch it and classify as `BRepFace`.
6. **Rollback-gated properties:** Reading `SplitBodyFeature.splittingTool` or `ExtrudeFeature.participantBodies` at end-of-timeline raises `Didn't roll editing feature back.` Avoid in read-only audits.
7. **Silent compute failures:** `.add()` on extrudes, holes, fillets, dimensions, and joints returns normally while leaving Warning (`1`) or Error (`2`) nodes (`No target body!`, `Failed to solve`). `AsBuiltJoint` and `RigidGroup` expose health on `.timelineObject.healthState` (`sdk.assert_healthy` handles both).
8. **Timeline group traversal:** `Timeline.item(i)` does not flatten groups; `TimelineObject.index` throws inside groups; `TimelineGroups.add` throws `InternalValidationError : dcFeature` if a range contains an existing group. Always use `sdk.iter_timeline_leaves` and `sdk.safe_group_timeline`.
9. **Closed planar 4-bar loops over-constrain in 3D:** 4× `Revolute` has Grübler 3D DOF = `-2` and can lock up from `1e-5 mm` drift. Use `sdk.rig_planar_loop` (`3× Revolute + 1× Cylindrical` on bore `BRepEdge`s).
10. **Linked inserts vs. local inserts:** `addByInsert(..., True)` keeps timelines clean but requires the destination doc to be saved (`doc.dataFile is not None`). Local inserts (`False`) pull the entire source history and user parameters into your timeline.
11. **`RigidGroup` on sub-assemblies with internal joints** throws `System will be over constrained`. Check `sdk.has_internal_joints(occ)` first and use a Rigid `Joint` to its grounded frame instead.
12. **Coaxial joint normals have arbitrary sign on STEP circles:** Use `sdk.mate_coaxial_rigid` (verifies centroid side and flips once; pass `expect_centroid_sign=None` for symmetric bearings/washers).
13. **Duplicate document names & degenerate edges:** Always identify the active document by `Document.creationId` (never `.name`), and guard `edge.geometry is not None` before casting.
14. **Direct-modeling designs** throw on `design.userParameters` / `design.timeline`; check `design.designType` first.

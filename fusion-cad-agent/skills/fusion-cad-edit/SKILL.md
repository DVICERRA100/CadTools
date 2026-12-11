---
name: fusion-cad-edit
description: Performs surgical, zero-bloat edits to specific features, dimensions, sketches, or parameters in an existing parametric Autodesk Fusion design while propagating mating stack-up. Do NOT use for greenfield builds (fusion-cad-design), whole-file re-mastering (fusion-cad-cleanup), or read-only audits (fusion-cad-review).
---

# Fusion CAD Surgical Timeline Edit

Edit an existing parametric Fusion design **at its upstream source feature or parameter** in **2 MCP calls** (`inspect_edit_target` → `apply_timeline_edit`) with **zero timeline bloat**, preserved `fx` intent, and explicit mating stack-up accounting.

**Do NOT read `reference.md`, `reference-edit.md`, or `standards.md` for Tier-1 edits — this file has the complete Tier-1 API.** Read [reference-edit.md](../fusion-cad-design/reference-edit.md) for Tier-2/3 (and [reference.md](../fusion-cad-design/reference.md) only for new geometry). `>200-line` Tier-2/3 mutations → `/tmp/cad_jobs/<name>.py` via `runpy` loader; tag `# ALLOW_RAW_SKETCH` if editing raw sketch curves in Tier 2; emit with `sdk.emit(res)`; reload via `sdk.load_session_state(CID)`.

## 1. 3-Tier Edit Ladder (Use Lowest Tier)

| Tier | Mechanism | Rollback | `expected_delta_timeline` | Use for |
|---|---|---|---|---|
| **Tier 1 (~90%)** | `sdk.apply_timeline_edit(design, param_updates={...})` | None | `0` | Thickness, length, offset, dia, fillet R, co-shifting `PL_DAT_*` via `UserParameter`/`ModelParameter`. |
| **Tier 2 (Node)** | `with sdk.edit_at_timeline_node(design, tl_obj):` inside `edit_fn` | 1 node | `0` | `OneSide`→`TwoSides`, hole `Distance`→`ThroughAll`, sketch loops/constraints, fillet edge sets. |
| **Tier 3 (In-Group)** | `with sdk.edit_at_timeline_node(design, last_in_group):` | In-group | `> 0` (explicit) | Net-new pocket/relief/hole inserted inside `<Part Name>`'s timeline group (never ungrouped at tail). |

**Anti-Patch & Timeline Hygiene Rule:** NEVER append `Extrude`, `MoveFace`, or `OffsetFaces` at the timeline tail to change an upstream dimension. Tier-2/3 edits must preserve collapsed groups, consolidated coplanar sketches, native `HoleFeature`s, `MirrorFeature`s, and `<=3` local planes (`apply_timeline_edit` fails on `audit_timeline_hygiene` regressions).

## 2. Standard 2-Call Workflow

### Call 1 (`readOnly: true`): Causal & Stack-Up Inspection
```python
import os, sys; sys.path.insert(0, os.path.expanduser("~/.cursor/skills/fusion-cad-design/scripts"))
import cad_sdk as sdk
def run(_c): sdk.emit(sdk.inspect_edit_target(sdk.ctx()[2], "<target>"))
```

Audit the graph before mutating:
1. **Blockers & Routing:** `DIRECT_MODELING_ONLY` / `BASE_FEATURE_NO_HISTORY` → hand off to **`fusion-cad-cleanup`**; `CANNOT_EDIT_LINKED` → edit source doc (never break link); net-new subsystem → **`fusion-cad-design`**.
2. **Ownership (`plan_parameter_edit`):** `occurrence_count > 1` edits *all* instances (confirm before decoupling); edit exclusively-owned `UserParameter` to preserve `fx` formulas (never overwrite with literal; ask/decouple if `other_dependents` exist).
3. **Mating Stack-Up (`stack_analysis` along `±axis`):**
   - **Open air on one side:** Grow into open air (seated face `Δ = 0.00 mm`); if `extentOne` faces mated side, adjust `start_offset_param` + `distance` (Tier 1) or flip extent (Tier 2).
   - **`driven_by_same_param` / `face_to_face_joint`:** Auto-propagates.
   - **`driven_by_datum_plane`:** Co-update neighbor's `PL_DAT_*` offset in the **same `param_updates` dict**.
   - **`as_built_joint_or_origin` / `grounded_frame`:** `AsBuiltJoint` locks origins, not face contact—thickening crashes (`interferences > 0`), thinning opens a gap (`newly_unseated_hardware`).
   - **`sandwiched_both_sides == True`:** Ask 1 crisp `AskQuestion` on anchor vs shift side before mutating.
4. **Holes & Hosted Sketches:** Check `fixed_depth_holes` (`detect_fixed_depth_hole_risks`) so thickening doesn't blind through-holes (update depth or Tier-2 `ThroughAll`); check `face_hosted_dependents`.

### Call 2 (Mutating): Atomic Edit + Scoped Verify
```python
with sdk.stage(CID) as (doc, design, root):
    sdk.emit(sdk.apply_timeline_edit(design, param_updates={"<param>": "<expr>"}, target_components=["<Comp>"], affected_tops=["<Neighbor:1>"], expected_delta_timeline=0, atomic=True))
```

- **Receipt checks:** `verdict == "PASS"`, `delta_timeline_count == 0` (Tier 1/2), `new_unhealthy_features == []`, `bbox_deltas_mm` (exact `Δthickness`, `0.00 mm` on anchored faces, exact `Δ` on co-shifted stack), `interferences == []`, `newly_unseated_hardware == []`, `clearance_violations == []`.
- **Optional visual check** (topology/stack shifted): pass `capture_sheet_path` in Call 2 or 1 `fusion_mcp_read(queryType="screenshot")`. Skip `full_signoff_bundle()` unless full release sign-off is requested. Never save/close without `# USER_APPROVED_SAVE`.
- **User-Facing Messages & Reference Images (Required):** Explain in plain mechanical English what dimension/feature changed, which mating faces stayed anchored vs. shifted, and what each `AskQuestion` choice does; embed the captured reference sheet/screenshot inline (`![caption](/abs/path.jpg)`) whenever confirming directional edits or reporting finished geometry changes.

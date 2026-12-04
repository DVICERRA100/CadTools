---
name: fusion-cad-edit
description: Performs surgical, zero-bloat edits to specific timeline features, dimensions, extrusions, holes, fillets, sketches, or parameters in an existing parametric Autodesk Fusion model while auditing and propagating mating-component stack-up. Use when the user asks to modify, thicken, resize, move, or update an existing feature or dimension (e.g. "change heatspreader thickness", "make fillet R5", "move M3 holes by 2 mm", "update parameter") on an already-modeled Fusion design. Do NOT use for greenfield creation of new parts/assemblies (`fusion-senior-cad`), whole-file re-mastering (`fusion-cad-cleanup`), or read-only audits (`fusion-cad-review`).
---

# Fusion CAD Surgical Timeline Edit

Edit an existing parametric Autodesk Fusion design **at its upstream source feature or parameter** in **2 MCP calls** (`inspect_edit_target` → `apply_timeline_edit`) — with **zero timeline bloat**, preserved `fx` parametric intent, and explicit accounting of mating-component stack-up, hole depth, and fastener engagement.

**Do NOT read `reference.md`, `reference-edit.md`, or `standards.md` for Tier-1 parameter edits — this file contains the complete Tier-1 API.**

**Shared Engine (Single Source of Truth):** Import `cad_sdk as sdk` from `~/.cursor/skills/fusion-senior-cad/scripts` (never paste engine code; for Tier-2/3 edits, read [../fusion-senior-cad/reference-edit.md](../fusion-senior-cad/reference-edit.md), and core geometry verbs in [../fusion-senior-cad/reference.md](../fusion-senior-cad/reference.md)). All mutating edits run inside `with sdk.stage(SESSION_CREATION_ID):` so tab-safety and `fusion-cad-guard.py` AST invariants stay active. For Tier-2/3 scripts `> ~40 lines`, `Write` to `/tmp/cad_jobs/<name>.py`, patch via `StrReplace` on retries, and execute via the 3-line `runpy.run_path` loader (`import runpy` / `def run(_context: str):` / `    runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](_context)`). Re-hydrate session state after compaction with `st = sdk.load_session_state(CID) or {}`.

---

## 1. The 3-Tier Edit Ladder (Always Use the Lowest Tier)

| Tier | Mechanism | Rollback? | `expected_delta_timeline` | When to use |
|---|---|---|---|---|
| **Tier 1 (Default — ~90%)** | `sdk.apply_timeline_edit(design, param_updates={...})` | **None** | `0` | Changing thickness, length, offset, diameter, fillet radius, or co-shifting `PL_DAT_*` datum planes via `UserParameter` / `ModelParameter`. |
| **Tier 2 (Feature/Sketch Def)** | `with sdk.edit_at_timeline_node(design, tl_obj): ...` inside `apply_timeline_edit(..., edit_fn=...)` | **Single node** | `0` | Switching `OneSide` → `TwoSides`, changing hole `Distance` → `ThroughAll`, editing sketch constraints/loops, or changing fillet edge sets. |
| **Tier 3 (In-Group Insert)** | `with sdk.edit_at_timeline_node(design, last_node_in_group): ...` | **In-group** | `> 0` (explicit) | Adding a net-new pocket/relief/hole to an existing part (inserted inside `<Part Name>`'s timeline group, never dumped ungrouped at the tail). |

**Anti-Patch Rule (Non-Negotiable):** NEVER append a new `Extrude`, `MoveFace`, or `OffsetFaces` feature at the end of the timeline to change a dimension already owned by an upstream extrusion, sketch, or datum plane.

---

## 2. Standard 2-Call Surgical Workflow

### Call 1 (`readOnly: true`): Causal & Stack-Up Inspection
Run **1 read-only script** calling `sdk.inspect_edit_target(design, target, axis=None)`:

```python
import json, os, sys
p = os.path.expanduser("~/.cursor/skills/fusion-senior-cad/scripts")
if p not in sys.path:
    sys.path.insert(0, p)
import cad_sdk as sdk

def run(_context: str):
    _, _, design, _ = sdk.ctx()
    print(json.dumps(sdk.inspect_edit_target(design, "<target>"), separators=(",", ":")))
```

Read the returned graph carefully before mutating:
1. **Blockers & Escalation:**
   - `DIRECT_MODELING_ONLY` or `BASE_FEATURE_NO_HISTORY` → there is no parametric extrusion to edit; tell the user and hand off to **`fusion-cad-cleanup`** if they want it re-mastered cleanly.
   - `CANNOT_EDIT_LINKED` → target is an externally linked COTS/subassembly (`isReferencedComponent`); edit its source document instead of breaking the link silently.
   - If the user asks to design a whole new subsystem/mechanism → hand off to **`fusion-senior-cad`**.
2. **Ownership & Shared Parameters (`plan_parameter_edit`):**
   - **Shared `Component` instances (`occurrence_count > 1`):** Editing 1 feature updates *all* instances automatically. Confirm if the user meant only one instance (which requires decoupling).
   - **Preserve `fx` formulas:** If the feature is driven by a `UserParameter` exclusively owned by the target(s), edit that `UserParameter` — NEVER overwrite the model parameter with a hardcoded literal! If a `UserParameter` has `other_dependents` outside the target(s), ask or decouple deliberately.
3. **Mating Component Stack-Up & Anchor Direction (CRITICAL):**
   - Check `stack_analysis` along `+axis` and `-axis`:
     - **One side open air:** Grow strictly into open air (keep the seated face anchored at `Δ = 0.00 mm`). If `extentOne` points toward the mated side, either adjust `start_offset_param` + `distance` (Tier 1) or switch extent side/direction (Tier 2).
     - **Mated neighbor is `driven_by_same_param` or `face_to_face_joint`:** Auto-propagates!
     - **Mated neighbor is `driven_by_datum_plane`:** Co-update the neighbor's `PL_DAT_*` offset parameter in the **exact same `param_updates` dict** so the entire stack shifts atomically in 1 compute!
     - **Mated neighbor is `as_built_joint_or_origin` or `grounded_frame`:** Remember `AsBuiltJoint`s lock component origins, NOT face contact — thickening into them will crash (`interferences > 0`) and thinning away from them will create an air gap (`newly_unseated_hardware` / open seam).
     - **Sandwiched on BOTH sides (`sandwiched_both_sides == True`):** If the user did not specify which side stays anchored vs shifts (or absorbs into a pocket), **ask 1 crisp clarifying question** via `AskQuestion` before mutating!
4. **Hole-Depth & Fastener Cascade:**
   - Run/check `fixed_depth_holes` (`sdk.detect_fixed_depth_hole_risks`): if thickening turns a fixed-distance through-hole blind, include its depth parameter (or Tier-2 `ThroughAll` switch) in the same edit!
   - Check `face_hosted_dependents` so downstream sketches hosted on the moving face behave as intended.

### Call 2 (Mutating): Atomic Edit + Inline Scoped Verification
Execute inside `with sdk.stage(SESSION_CREATION_ID):` using **`sdk.apply_timeline_edit(...)`**:

```python
with sdk.stage(SESSION_CREATION_ID) as (doc, design, root):
    res = sdk.apply_timeline_edit(
        design,
        param_updates={"<param_or_user_param>": "<new_expr>"},  # + any coupled PL_DAT_* params!
        target_components=["<Component Name>"],
        affected_tops=["<Neighbor Occ:1>"],
        expected_delta_timeline=0,   # enforces zero timeline bloat!
        atomic=True,                 # auto-restores if downstream timeline breaks!
    )
    print(json.dumps(res, separators=(",", ":")))
```

- **Verify the receipt:**
  - `verdict == "PASS"`
  - `delta_timeline_count == 0` (for Tier 1/2)
  - `new_unhealthy_features == []`
  - `bbox_deltas_mm`: delta-only map of occurrences whose bbox changed `> 1e-3 mm` (plus `unchanged_occurrences_count`); confirm exact `Δthickness` along the target axis **and** `0.00 mm` drift on anchored faces (plus exact `Δ` shift on any intentionally co-propagated mating stack)
  - `interferences == []`, `newly_unseated_hardware == []`, `clearance_violations == []`
- **Visual confirmation (optional / when topology or mating stack shifted):** Capture 1 quick zoomed/section image (`sdk.capture_contact_sheet` or `fusion_mcp_read(queryType="screenshot", ...)`) and inspect it. Do NOT run full Stage-5 `full_signoff_bundle()` unless the user asks for full release sign-off.
- **Never save or close the document** without explicit user approval (`# USER_APPROVED_SAVE`).

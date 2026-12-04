# Fusion CAD Agent

A Cursor + Autodesk Fusion MCP toolkit for designing, editing, and auditing parametric mechanical
parts and assemblies without letting AI agents trash your timeline or silently build unprintable
geometry.

## Why this exists

Asking an AI agent to drive Autodesk Fusion directly via raw Python API scripts usually breaks in
predictable ways:
- It mutates the wrong open Fusion tab after you switch documents.
- It leaves unconstrained sketches, broken projections, or `isFixed = True` shortcuts that explode
  the moment you change a parameter.
- It uses raw `filletFeatures.add` / `DeleteFace` / `Capture Position` snapshots instead of clean
  parametric features.
- It reports "0 interferences" while missing zero-clearance welds, un-recessed bolt heads, or
  accidental cuts through a mating part.

This toolkit moves those rules out of long prompt text and into **executable code**: a guarded
Python SDK, a pre-execution AST hook that blocks unsafe scripts before Fusion sees them, a
read-only B-Rep auditor, and a separate review skill for independent sign-off.

## What's inside (the 6 pieces)

1. **Build skill + modeling SDK (`skills/fusion-senior-cad/`)**
   - `SKILL.md`, indexed `standards.md`, and split `reference.md` (+ lean `reference-cleanup.md` /
     `reference-edit.md` addenda) guide the agent through a staged workflow: inspect existing
     hardware first → set parameters & datums → build primary geometry → add pockets/holes/clearances
     → assign materials & organize timeline groups → verify.
   - `scripts/cad_sdk.py` provides safe modeling, material, thread, kinematic, session-state, and
     sign-off verbs (`ctx`, `stage`, `cleanup_stage`, `checkpoint`, `compile_part`, `compile_parts`,
     `assemble_from_packet`, `save_new_clean_document`, `save_session_state`, `load_session_state`,
     `tag_component`, `edit_sketch`, `ensure_user_params`, `find_occ`, `find_body`,
     `assign_material` with R&D aliases + custom-density cloning, `extrude_distance`, `apply_fillet`,
     `apply_chamfer`, `add_simple_holes`, `add_counterbored_holes`, `add_thread`, `add_tapped_holes`,
     `anchor_rehydrated_cots`, `rig_joints_from_packet`, `run_kinematic_sweep`, `verify_part_gate`,
     `full_signoff_bundle`, etc.) that verify every step actually worked (checking that holes removed
     material instead of drilling into air, confirming every sketch is 100% constrained, checking
     geometric sensitivity so dead `fx` knobs fail loudly, and caching a unified `clean_fingerprint`).
   - `scripts/cad_compiler.py` provides the **Declarative Batch Part Compiler & Per-Feature
     Checkpointing** (`checkpoint`, `compile_part`, `compile_parts`, `assemble_from_packet`,
     `anchor_rehydrated_cots`, `rig_joints_from_packet`, `match_cots_to_hosts`,
     `partition_moving_occurrences`): compiles single or batched multi-feature parts in one MCP call
     with partial-rollback checkpoints and inline shift-left verification, anchors rehydrated COTS
     fasteners in 1 call, and prunes static↔static pairs during kinematic sweeps.
   - `scripts/cad_blueprint.py` generates build-ready 2D chained loops (with minified `.digest.json`
     sidecars and hard byte-budget enforcement), coaxial hole stacks (joined with baseline threads &
     COTS fasteners), mating part interfaces, and blueprint-attributed XOR defect hints.
   - `scripts/shape2d.py` is a pure-Python 2D profile composer (`Circle`, `Rect`, `RoundedRect`,
     `Slot`, `TangentHull`, `Polygon`, `RoundedPoly`, `Loop2D`, boolean unions/cuts, circle
     bitangents, SVG preview) compiling directly into fully constrained Fusion sketches.
   - `scripts/_geom_math.py` and `scripts/_cg_render.py` provide shared rigid-transform, top-down
     COTS-pruned occurrence traversal (`walk_custom_occs`), timeline-leaf, unified `clean_fingerprint`,
     and C-speed zero-copy 16px-chunk-skipping macOS CoreGraphics contact-sheet & difference-heatmap
     rendering (zero pip dependencies).
   - `scripts/cad_parity.py` is the shared read-only **7-Layer CAD Parity & Visual Diff Engine**
     (`extract_forensic_packet`, `inspect_part_blueprint`, `inspect_part_blueprints`,
     `verify_part_parity`, `verify_cad_parity`, `capture_locked_ortho_views`,
     `compose_parity_triptych`): snapshots baseline custom solids to lossless native ASM `.smt` (with
     bounded immutable LRU caching), runs bidirectional `TemporaryBRepManager` Boolean XOR with a
     scale-independent hydraulic-thickness sliver filter (`t_eff = 2·V/A`), checks COTS
     linkage/URNs/4×4 poses, conservation of bodies, world-space thread metadata, neighbor clearances,
     coaxial bolt stacks, and kinematic joint axes/limits, and renders a 3×4 macOS CoreGraphics
     difference heatmap triptych with projected red XOR crosshairs.

2. **Surgical parametric edit skill (`skills/fusion-cad-edit/` + `scripts/cad_edit.py`)**
   - Performs zero-bloat surgical edits to existing timeline features, parameters, holes, fillets,
     and sketches while auditing and propagating mating-component stack-up (`inspect_edit_target`,
     `apply_timeline_edit`, `edit_at_timeline_node`, `edit_timeline_nodes`).
   - Enforces delta-only bbox reporting, scoped AABB interference & hardware seating checks,
     zero-timeline-bloat guards, and automatic rollback on failure.

3. **Cleanup & re-mastering skill (`skills/fusion-cad-cleanup/`)**
   - Takes a messy prototype Fusion file and cleans up or re-masters its design history into a clean,
     fully parametric, collapsed-timeline assembly **without ever touching the original Dirty file**
     (`with sdk.cleanup_stage(CLEAN_CID, DIRTY_CID):`).
   - Runs 1-call Phase-0 forensic triage (`CLEAN` | `SURGICAL_REWRITE` | `CLEAN_SHEET_REMASTER`),
     confirms exact-parity vs fix buckets + promoted `fx` knobs in one step, rebuilds parametrically
     from compact `*.digest.json` blueprints with zero tab-switching, and proves final CAD parity
     across all 7 layers plus the pixel-locked visual diff triptych.

4. **Pre-execution AST guard (`hooks/fusion-cad-guard.py` + `hooks.json`)**
   - Runs automatically as a Cursor `preToolUse` hook whenever the agent calls `fusion_mcp_execute`.
   - Parses the Python script with `ast.parse()` (so comments/strings don't cause false positives),
     including AST-validated `realpath`-confined `/tmp/cad_jobs/<name>.py` file-backed job loaders.
   - **Always allows `readOnly: true` scripts** immediately for inspection & parity diffing.
   - **Blocks mutating scripts** that forget `with sdk.stage(...)` / `with sdk.cleanup_stage(...)` /
     `sdk.assert_active_document(...)`, try to save/close a document without asking (including aliased
     or unpacked doc variables), attempt B-Rep copy-paste cheats (`baseFeatures`, `TemporaryBRepManager`,
     `importToTarget*`), or call banned raw APIs (`filletFeatures.add`, `deleteFaceFeatures`,
     `snapshots.add`, `ValueInput.createByReal`, `sketch.offset`, `isFixed = True`, etc.)—and returns
     a concise fix message pointing the agent to the right `cad_sdk` function.

5. **Automated read-only auditor & triage engine (`skills/fusion-senior-cad/scripts/audit_design.py`)**
   - Runs inside Fusion (read-only or in-process via `audit_design.audit(design)` / `forensic_triage(design)`)
     and outputs a structured `PASS` / `FAIL` JSON report plus deterministic cleanup triage covering:
     - Timeline health across every feature (including inside collapsed & expanded timeline groups),
       ungrouped custom items, duplicate/overlapping timeline groups, and non-parametric custom `BaseFeature`s.
     - Zero-intra-COTS cross-component B-Rep interference checking (occurrence-AABB gate +
       X-axis sweep-and-prune + Jordan–Brouwer hollow-cavity pruning + zero-intra-top batching,
       separating real crashes from intended thread/press fits).
     - Automatic `brief["clearances"]` measurement, nested-component material verification,
       cross-part coaxial hole/fastener alignment checks, ISO tap-drill missing-thread detection,
       and deterministic post-build B-Rep DFM scanning (FDM elevated air-bridged cavities & steep
       overhangs, downward-overhang fillets, and CNC internal corner radii).
     - Sketch constraint health, unused user parameters, stray root bodies, floating/hidden
       occurrences, micro-slivers, and assigned materials/mass.

6. **Independent review skill (`skills/fusion-cad-review/`)**
   - Designed to be run by a **fresh subagent** that did not build the model in **Zero-Rework
     Evidence-First mode** consuming the cached `sdk.full_signoff_bundle()` JSON + contact sheet +
     parity triptych (proving freshness via the unified `clean_fingerprint`), with targeted read-only
     Fusion queries only for flagged anomalies or unverified designs.
   - Verifies `audit_design.py` output, declared clearances, FDM/CNC DFM, coaxial alignment, threads,
     materials, actual B-Rep wall thicknesses, and multi-view / section contact sheets, returning a
     severity-ranked sign-off report (`BLOCKER` / `MAJOR` / `MINOR`).

## Prerequisites

- **Autodesk Fusion** with the **Autodesk Fusion MCP** add-in installed and connected.
- **Cursor** with the Fusion MCP server configured (`user-autodesk-fusion`).
- **Python 3** (used by the local guard hook and unit tests).

## Setup

1. Clone this repository and `cd fusion-cad-agent`:

   ```bash
   git clone https://github.com/DVICERRA100/CadTools.git
   cd CadTools/fusion-cad-agent
   ```

2. Symlink the four skills and the guard hook into `~/.cursor/` (symlinks mean a `git pull` updates
   everything automatically):

   ```bash
   mkdir -p ~/.cursor/skills ~/.cursor/hooks
   ln -s "$(pwd)/skills/fusion-senior-cad" ~/.cursor/skills/fusion-senior-cad
   ln -s "$(pwd)/skills/fusion-cad-edit" ~/.cursor/skills/fusion-cad-edit
   ln -s "$(pwd)/skills/fusion-cad-cleanup" ~/.cursor/skills/fusion-cad-cleanup
   ln -s "$(pwd)/skills/fusion-cad-review" ~/.cursor/skills/fusion-cad-review
   ln -s "$(pwd)/hooks/fusion-cad-guard.py" ~/.cursor/hooks/fusion-cad-guard.py
   ```

3. Register the hook in `~/.cursor/hooks.json`. If you don't have one yet, copy the included file:

   ```bash
   cp hooks.json ~/.cursor/hooks.json
   ```

   If you already have a `~/.cursor/hooks.json`, merge the `preToolUse` entry for
   `./hooks/fusion-cad-guard.py` (matcher: `fusion_mcp_execute`) into it.

4. Restart or reload Cursor so it picks up the new skills and hook.

## How to use it

1. Open your target design in Autodesk Fusion and make sure the MCP connection is active.
2. In Cursor, ask normally—the skills trigger automatically on Fusion CAD tasks, or you can name
   them explicitly:
   - **Designing from scratch:** *"Design a motor mount for the MJ5208 in the open Fusion document
     using `fusion-senior-cad`."*
   - **Surgical parametric editing:** *"Thicken the heatspreader to 2.4 mm and propagate mating
     bolt/pocket stack-up using `fusion-cad-edit`."*
   - **Cleaning up / re-mastering a dirty prototype:** *"Clean up the open Fusion design history
     using `fusion-cad-cleanup` and prove final CAD parity."*
   - **Auditing an existing model:** *"Run `fusion-cad-review` on the open Fusion assembly and check
     clearances, wall thicknesses, and printability."*
3. During a build, the agent will inspect the open document first, build in small visual stages
   (capturing and inspecting viewport screenshots as it goes), stress-test key parameters, and run
   `audit_design.py` at the end.

If you ever want to temporarily disable the guard hook without uninstalling, remove or comment out
the `fusion-cad-guard.py` entry in `~/.cursor/hooks.json`.

## Running the tests

The pure-Python unit tests run without Fusion open and verify the AST guard hook, `DesignBrief`
validation, 3-bucket interference classification, audit report compaction, and `shape2d.py`:

```bash
python3 -m unittest discover -s skills/fusion-senior-cad/tests -v
```

## Notes & limits

- **Strict DFM review by default:** `fusion-cad-review` enforces conservative textbook DFM rules
  (minimum FDM wall thicknesses, bridge spans, blind-hole margins, fastener clearances). If you are
  recreating or modifying a part you have already physically printed and proven, treat review
  blockers as engineering trade-offs rather than hard laws—tell the agent which ones to keep or
  skip.
- **No automatic saves:** By design, the guard hook requires explicit confirmation before saving or
  closing your Fusion document, so you can always inspect or undo changes first.
- **Live Fusion coverage:** The unit tests validate the hook, auditor logic, and 2D math offline,
  not Fusion's live B-Rep kernel itself.

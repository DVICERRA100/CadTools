---
name: fusion-cad-design
description: Designs NEW parametric parts and assemblies from scratch in Autodesk Fusion with code-enforced modeling verbs (cad_sdk.py), process-aware DFM, and automated verification. Do NOT use for targeted edits (fusion-cad-edit), whole-file cleanup/re-mastering (fusion-cad-cleanup), or read-only audits (fusion-cad-review).
---

# Fusion Senior CAD

Design from **physical causality, resilient parametric architecture, and code-enforced verification** ([cad_sdk.py](scripts/cad_sdk.py), [audit_design.py](scripts/audit_design.py), fail-closed `fusion-cad-guard`).

## 1. Mandatory Pre-CAD Brief (Before Feature #1)

Resolve and persist via `sdk.declare_brief(design, brief)`:

1. **Load Path & Envelope:** Primary loads/torques, reaction ground, efficient section (closed box, I-beam/C-channel, double-shear clevis, truss—no un-ribbed flat bricks). Wrap COTS tightly with consistent `wall_t`.
2. **Process, Material & Orientation (Per Post-Split Part):** Process (`fdm`/`cnc`/`sls`/`sla`/`sheet_metal`/`injection_mold`), calibrated material (never default `Steel` for plastic/Al), primary axis (**Print-Z bed faces for EVERY post-split half**, CNC Setup 1–2, Mold Pull, or Sheet Metal Rule).
   - **`standards.md` index (read ONLY matching process via `offset`/`limit`):** Gate `L7–8` | FDM `L10–23` | CNC `L25–34` | SLS/SLA `L36–39` | Sheet Metal `L41–45` | Molding `L47–50` | Bearings/Bolts `L52–57` | Stack/Kinematics/Cables `L59–63`.
3. **Architecture Pattern (One Per Sub-Assembly):**
   - **`pattern_a_master_split`:** Split enclosures/clamshells → unified envelope → split/shell/lip/stacked holes → **promote bodies to Components BEFORE fasteners/joints**.
   - **`pattern_b_skeleton`:** Linkages, drivetrains, repeated parts → `SK_MASTER_*` on motion plane (`pose_*`) + Component-First at Identity (`sdk.instance_component`, never `CopyPasteBody + Move`).
   - **`pattern_c_sheet_metal`:** Sheet Metal component + Rule from Feature #1 → verify Flat Pattern.
   - **`hybrid` (default mechatronics):** Pattern B for drivetrain/electronics + Pattern A for split covers.
   - *Linked-part Variant Ladder:* `1. Bolt-On Adapter` → `2. Configuration` → `3. Insert Derive + Remove` (never `CopyPasteBody + DeleteFace + Hide`).
4. **3-2-1 Datums & Stack-Up:** One driver/interface (no circular COTS); **Fixed–Floating** bearing retention; parametric stack-up equations; shear via spigots/dowels/shoulder screws vs bolt preload; stocked fasteners + tool access; toggle guard; electrical/thermal `KEEP_OUT` (`standards.md` `L52–63`).
5. **Minimal `fx` Params (5–15 max):** Calibration knobs (`wall_t`, `clr_slip`, `clr_seam`), multi-site stack couplers, top-level poses (`pose_*`)—never COTS dims or coordinate tables.

## 2. Gold-Standard Timeline Anatomy

Forward-only, wide & shallow—zero zig-zagging, zero `Position Snapshot`s. Name groups in **Title Case** (`Master Datums`, `Purchased Hardware`, `Motor Mount`, `Assembly Joints`—no cryptic suffixes):

```text
[Master Datums]      ──► fx knobs, origin datums, SK_MASTER_* (locked at pose_*)
[Master Shell] (opt) ──► Pattern A: envelope → blends → Split/Shell/Lip → holes → PROMOTE
[<Part Name>]        ──► One group/part + embedded hardware + calibrated material
[Purchased Hardware] ──► Linked COTS inserted/grouped after custom parts
[Assembly Joints]    ──► Grounding, AsBuiltJoints (3× Revolute + 1× Cylindrical closed loops), limits
[Assembly Fasteners] ──► Cross-part bolts, shoulder screws, nuts, washers (leaf consumers)
```

- **Parent Stability:** Anchor functional datums/bores/bolts to **Level 0/1 parents** (Origin, `SK_MASTER_*`, grounded COTS faces, un-blended primary faces). Projecting a Tier-1 macro silhouette (`R10–20`/`45°` ramp) and offsetting `-wall_t` is allowed ONLY for leaf constant-wall relief pockets; never host functional sketches on blended/shelled faces.
- **Hardware Ownership:** Permanent hardware (inserts, PEMs, pressed bushings/bearings, dowels) lives **inside host component**; removable cross-part fasteners live at **assembly root** (`Assembly Fasteners`).
- **Mandatory Grouping & Timeline Hygiene (Fail-Closed on Every Part):** Collapse all groups via `sdk.safe_group_timeline(..., collapse=True)`. `verify_part_gate()` & `audit_design.audit()` both run `audit_timeline_hygiene()` and FAIL on expanded groups, global orphans, coplanar duplicate sketch+extrudes, extruded circular fastener/CB holes (use `HoleFeature`), duplicate/excess local `ConstructionPlane`s (`>3`, prefer `Master Datums`/`BRepFace`/`start_offset_expr`), asymmetric mirror duplicates (use `MirrorFeature`), and single-body cutter `CombineFeature` hacks; keep `Assembly Joints`/`Assembly Fasteners` last.

## 3. Process-Indexed Feature & Blend Order

| Process | Exact Feature & Blend Sequence *(numbers in `standards.md`)* |
|---|---|
| **FDM / SLA / SLS** *(`L10–23`, `L36–39`)* | Massing + **primary cavities/windows** → **Tier 1** tapers, ramps & macro fillets → **leaf constant-wall pockets** → **Tier 2** structural fillets (largest→smallest R) + pocket blends (`Fillet→Chamfer→Mirror`) → **Tier 3** perimeter chamfers (**45° ONLY on ALL down-facing Print-Z edges** across every post-split half; zero bottom fillets; before `SplitBody`) → `SplitBody`/`Shell` → `add_interlocking_lip` → secondary notches & stacked holes (teardrop horiz. bores; sacrificial CB bridges) → **Promote (Pattern A)** → **Tier 4** bore/lip lead-ins → embedded hardware & material. |
| **3-Axis CNC** *(`L25–34`)* | Massing & pockets (endmill corner R, sharp floor, zero external bottom fillets) → secondary setups & precision bores → structural fillets → **deburr & bore lead-in chamfers LAST** (by setup). |
| **Molding / Cast** *(`L47–50`)* | **Draft FIRST** → Tier 1/2 structural fillets → `Shell` → internal ribs/bosses → **zero parting-line chamfer**. |
| **Sheet Metal** *(`L41–45`)* | Sheet Metal Rule → Base/Edge Flanges → bend-safe holes/reliefs → corner deburr → **Flat Pattern**. |

## 4. Transactional Build-and-Verify Loop

Import `cad_sdk as sdk` from `~/.cursor/skills/fusion-cad-design/scripts` (`fusion-cad-guard` blocks raw blends/direct edits/snapshots/`copyPasteBodies`/`sketch.offset`/`createByReal`/`isFixed=True`/unsanctioned saves/missing `sdk.stage`).

- **Turn-1 Bootstrap:** Run Stage 0 read-only inspect **in parallel** with `Read(reference.md)` and `Read(standards.md, offset=..., limit=...)` for ONLY declared process(es) (+ `L52–63` for assemblies). Never `Read` full `standards.md` or `.py` scripts.
- **Jobs, State & Emit:** `>200-line` mutations → `/tmp/cad_jobs/<name>.py` via `runpy` loader; emit with `sdk.emit(res)` (self-heals Fusion's stacked stdout wrapper; a raw `print` can return `message: ""` late in a session); save/reload state via `sdk.save_session_state`/`load_session_state` ([reference.md](reference.md) §1).
- **First-Shot Verbs:** Use `shape2d` (`RoundedRect`, `RoundedPoly`, `Loop2D`, `compose_sketch_profiles`), `add_hole_points`/`add_tapped_holes`, `with sdk.edit_sketch(sk)`, `ensure_user_params`, nested `sdk.checkpoint`, and `sdk.compile_part()` (with `<500ms` inline `verify_part_gate`).
- **Failures & Retries:** Fillet/chamfer errors name failing edges + largest working size (fix those; don't retry). Assemblies: `sdk.ensure_proxy(ent, occ)`, `sdk.set_grounded(occ)` (nested → `isGroundToParent`); joint/rigid-group helpers reuse matching joints. Hooks hint on empty output/`AttributeError`, warn after 2 identical failures, block the 3rd: change the code (`# RETRY_REASON: <what changed>` only if doc state changed). `readOnly` allows plain reads (lambdas, `getattr(o, "name", None)`, local dict writes, `open(.., "w")` under `/tmp/cad_readonly`), not helper imports. Non-`parts/` helpers may delete; never `Application` (pass `design`/`root`).
- **Single Custom Part (no COTS/kinematics):** Merge Stages 0–4 (`declare_brief` → `Master Datums`, `<Part Name>` + `assert_bbox` + `assert_clearance` + material + `safe_group_timeline`) into **1 `with sdk.stage(CID)` call**; run `sdk.full_signoff_bundle()` + **1 `Read(sheet)`** at Stage 5 (skip `TodoWrite` and cold `fusion-cad-review` once clean and visually verified).
- **Multi-Part Assembly / Mechanism:**
  - **Stage 0:** Read-only inspect, record `creationId` & `up_axis`, ask ONCE to save for linked inserts, measure COTS ODs (`measure_cylinder_diameters`).
  - **Stages 1–3:** `declare_brief` (incl. `clearances`), `Master Datums`, 1 call/part via `compile_part()` + inline `verify_part_gate()` (pause for `capture_contact_sheet` only on complex lofts/splits), then `Purchased Hardware`.
  - **Stage 4:** 1 call `anchor_rehydrated_cots()` + 1 call `rig_joints_from_packet()`/`rig_planar_loop` + `safe_group_timeline`.
  - **Stage 5:** 1 `sdk.full_signoff_bundle(...)` (runs `analyzeInterference` + `stress_test_params_batch` + 5-pose sweep ONCE, never mid-build) → `Read(sheet)` → hand JSON + JPEG to independent `fusion-cad-review` subagent.
- **User-Facing Messages & Reference Images (Required):** Explain dimensions, clearances, and trade-offs in plain mechanical English (no unexplained internal error codes or jargon), explain what each `AskQuestion` option changes in Fusion, and always embed the rendered visual reference (`![caption](/abs/path/to/sheet.jpg)`) inline at sign-off and on any mid-build escalation.

**Resources:** [standards.md](standards.md) | [reference.md](reference.md) | [cad_sdk.py](scripts/cad_sdk.py) | [audit_design.py](scripts/audit_design.py)

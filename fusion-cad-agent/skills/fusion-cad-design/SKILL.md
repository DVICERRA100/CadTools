---
name: fusion-cad-design
description: Designs NEW parametric parts and assemblies from scratch in Autodesk Fusion with code-enforced modeling verbs (cad_sdk.py), process-aware DFM, and automated verification. Do NOT use for targeted edits (fusion-cad-edit), whole-file cleanup/re-mastering (fusion-cad-cleanup), or read-only audits (fusion-cad-review).
---

# Fusion Senior CAD

Design from **physical causality, resilient parametric architecture, and code-enforced verification** ([cad_sdk.py](scripts/cad_sdk.py), [audit_design.py](scripts/audit_design.py), fail-closed `fusion-cad-guard`).

## 1. Mandatory Pre-CAD Brief (Before Feature #1)

Resolve and persist via `sdk.declare_brief(design, brief)`:

1. **Load Path & Envelope:** Primary loads, reaction ground, efficient section (closed box, I-beam/C-channel, double-shear clevis, truss; no un-ribbed bricks). Wrap COTS tightly with uniform `wall_t`.
2. **Process, Material & Orientation (Per Half):** Process (`fdm`/`cnc`/`sls`/`sla`/`sheet_metal`/`injection_mold`), calibrated material (never `Steel` for plastic/Al), primary axis (**Print-Z bed faces for EVERY post-split half**, CNC Setup 1-2, Mold Pull, or Sheet Metal Rule).
   - **`standards.md` index (read ONLY matching process):** Gate `L7-8` | FDM `L10-23` | CNC `L25-34` | SLS/SLA `L36-39` | Sheet Metal `L41-45` | Molding `L47-50` | Bearings/Bolts/COTS `L52-58` | Stack/Kinematics `L60-64`.
3. **Architecture & Enclosure Role:**
   - **Mechatronics Default (`enclosure_role: "spine"`):** Structural frames default to an open `"spine"` with per-part optimal Print-Z orientation (not `Pattern A` enclosed split box) unless the user asks for an outer `"cover"` or `"integrated"` shell.
   - **`pattern_a_master_split`:** Outer split covers/clamshells -> envelope -> split/shell/lip/holes -> **promote bodies to Components BEFORE fasteners/joints**.
   - **`pattern_b_skeleton`:** Spines, linkages, drivetrains, repeated parts -> `SK_MASTER_*` (`pose_*`) + Component-First at Identity (`sdk.instance_component`, never `CopyPasteBody + Move`).
   - **`pattern_c_sheet_metal`:** Sheet Metal component + Rule from Feature #1 -> verify Flat Pattern.
   - **`hybrid` (default mechatronics):** Pattern B open `"spine"` + Pattern A only for requested outer covers.
   - *Variant Ladder:* `1. Bolt-On Adapter` -> `2. Configuration` -> `3. Insert Derive + Remove`.
4. **3-2-1 Datums, Fasteners & Stack-Up:** Single driver/interface (no circular COTS); **Fixed-Floating** bearing retention; parametric stack-ups; shear via spigots/dowels/shoulder screws; call `sdk.list_cached_fasteners()` before selecting hardware and **NEVER silently downsize screw diameter** (e.g. M1.6 into M2 hole) to fit Fusion's cache — declare uncached hardware in `brief["bom_hardware"]`; toggle guard; `KEEP_OUT` (`standards.md` `L52-64`).
5. **Minimal `fx` Params (5-15 max):** Calibration knobs (`wall_t`, `clr_slip`, `clr_seam`), multi-site stack couplers, top-level poses (`pose_*`); never COTS dims or coordinate tables.

## 2. Gold-Standard Timeline Anatomy

Forward-only, wide and shallow, zero `Position Snapshot`s. Title Case groups (`Master Datums`, `Purchased Hardware`, `Motor Mount`, `Assembly Joints`):

```text
[Master Datums]      ──► fx knobs, origin datums, SK_MASTER_* (locked at pose_*)
[Master Shell] (opt) ──► Pattern A: envelope → blends → Split/Shell/Lip → holes → PROMOTE
[<Part Name>]        ──► One group/part + embedded hardware + calibrated material
[Purchased Hardware] ──► Linked COTS inserted/grouped after custom parts
[Assembly Joints]    ──► Grounding, AsBuiltJoints (3× Revolute + 1× Cylindrical loops), limits
[Assembly Fasteners] ──► Cross-part bolts, shoulder screws, nuts, washers (leaf consumers)
```

- **Parent Stability:** Anchor datums/bores/bolts to **Level 0/1 parents** (Origin, `SK_MASTER_*`, grounded COTS faces, un-blended primary faces). Offsetting a Tier-1 silhouette by `-wall_t` is allowed ONLY for leaf constant-wall pockets; never sketch functional features on blended/shelled faces.
- **Hardware Ownership:** Permanent hardware (inserts, PEMs, pressed bearings, dowels) lives **inside host component**; removable cross-part fasteners live at **assembly root** (`Assembly Fasteners`).
- **Grouping & Hygiene (Fail-Closed):** Collapse groups via `sdk.safe_group_timeline(..., collapse=True)`. `verify_part_gate()` and `audit_design.audit()` fail on expanded groups, orphans, duplicate coplanar extrudes, extruded circular fastener/CB holes (use `HoleFeature`), `>3` local planes, asymmetric mirror duplicates, and cutter `CombineFeature` hacks; keep `Assembly Joints`/`Assembly Fasteners` last.

## 3. Process-Indexed Feature & Blend Order

| Process | Exact Feature & Blend Sequence *(numbers in `standards.md`)* |
|---|---|
| **FDM / SLA / SLS** *(`L10-23`, `L36-39`)* | Massing + **cavities/windows** -> **Tier 1** tapers/ramps/macro fillets -> **leaf constant-wall pockets** -> **Tier 2** structural fillets (large->small) + pocket blends (`Fillet->Chamfer->Mirror`) -> **Tier 3** perimeter chamfers (**45° ONLY on ALL down-facing Print-Z edges** per half; zero bottom fillets; before `SplitBody`) -> `SplitBody`/`Shell` -> `add_interlocking_lip` -> notches & stacked holes (teardrop horiz. bores; flat perpendicular bolt seats + 1-layer bridge steps) -> **Promote (Pattern A)** -> **Tier 4** bore/lip lead-ins -> embedded hardware & material. |
| **3-Axis CNC** *(`L25-34`)* | Massing & pockets (endmill corner R, sharp floor, zero external bottom fillets) -> secondary setups & bores -> structural fillets -> **deburr & bore lead-ins LAST** (by setup). |
| **Molding / Cast** *(`L47-50`)* | **Draft FIRST** -> Tier 1/2 fillets -> `Shell` -> ribs/bosses -> **zero parting-line chamfer**. |
| **Sheet Metal** *(`L41-45`)* | Sheet Metal Rule -> Base/Edge Flanges -> bend-safe holes/reliefs -> deburr -> **Flat Pattern**. |

## 4. Transactional Build-and-Verify Loop

Import `cad_sdk as sdk` from `~/.cursor/skills/fusion-cad-design/scripts` (`fusion-cad-guard` blocks raw blends/direct edits/snapshots/`copyPasteBodies`/`sketch.offset`/`createByReal`/`isFixed=True`/unsanctioned saves/missing `sdk.stage`).

- **Turn-1 Bootstrap:** Run Stage 0 read-only inspect **in parallel** with `Read(reference.md)` and `Read(standards.md, offset=..., limit=...)` for ONLY declared process(es) (+ `L52-64` for assemblies). Never `Read` full `standards.md` or `.py` scripts.
- **Jobs, State & Emit:** `>200-line` mutations -> `/tmp/cad_jobs/<name>.py` via 2-statement `runpy` loader; emit via `sdk.emit(res)`; persist via `sdk.save_session_state`/`load_session_state` ([reference.md](reference.md) §1).
- **First-Shot Verbs:** `shape2d` (`RoundedRect`, `RoundedPoly`, `Loop2D`, `compose_sketch_profiles`), `add_hole_points`/`add_tapped_holes`, `with sdk.edit_sketch(sk)`, `ensure_user_params`, `sdk.checkpoint`, `sdk.compile_part()`.
- **Failures & Retries:** Blend errors name failing edges + max size. Assemblies: `ensure_proxy`, `set_grounded` (nested -> `isGroundToParent`). Hooks warn after 2 identical failures, block the 3rd (`# RETRY_REASON:` only if doc state changed). `readOnly` allows writes under `/tmp/cad_readonly/`, not helper imports; never reference `Application` in helpers.
- **Single Custom Part:** Merge Stages 0-4 into **1 `with sdk.stage(CID)` call**; run `sdk.full_signoff_bundle()` + **1 `Read(sheet)`** at Stage 5 (skip `TodoWrite` and cold `fusion-cad-review` once clean and visually verified).
- **Multi-Part Assembly / Mechanism:**
  - **Stage 0 (Mechatronics Topology Map):** Read-only inspect (`creationId`, `up_axis`, COTS ODs, ask ONCE to save for linked inserts). Whenever any COTS PCB exists, enumerate every PCB's `J*`/`CN*`/`USB`/`MT*` child bboxes, declare each connector/ZIF latch access vector, list inter-board harness corridors, declare `enclosure_role` (`"spine"|"cover"|"integrated"`), and record `baseline_tl_end` + `baseline_occurrences` in `declare_brief()` for brownfield assemblies.
  - **Stage 1 (Massing Checkpoint):** Persist `declare_brief`, build Unit 0 `Master Datums`, and apply COTS shifts via `sdk.shift_cots_assembly()`. Render ONE fast translucent/skeleton massing shot showing structural envelope, flat battery/component support floors, and connector/wiring exit paths before compiling detailed parts.
  - **Stages 2-3 (Subagent Build):** Freeze `contract.json` and run **1 part per subagent** via `compile_part()` + inline `verify_part_gate()` with a `<35-line` receipt per part; then insert cached `Purchased Hardware` (`sdk.list_cached_fasteners()` first; uncached -> `brief["bom_hardware"]`).
  - **Stage 4:** 1 call `anchor_rehydrated_cots()` + 1 call `rig_joints_from_packet()`/`rig_planar_loop` + `safe_group_timeline`.
  - **Stage 5:** Run `sdk.full_signoff_bundle(...)`, or split `sdk.verify_assembly_signoff()` then `sdk.render_signoff_sheets()` on heavy assemblies to avoid 30s MCP timeouts -> `Read(sheet)` -> hand JSON + JPEG to independent `fusion-cad-review`.
- **User Messages & Visuals:** Explain dimensions/trade-offs in plain mechanical English, explain `AskQuestion` effects in Fusion, and embed rendered sheets (`![caption](/abs/path.jpg)`) at sign-off and escalations.

**Resources:** [standards.md](standards.md) | [reference.md](reference.md) | [cad_sdk.py](scripts/cad_sdk.py) | [audit_design.py](scripts/audit_design.py)

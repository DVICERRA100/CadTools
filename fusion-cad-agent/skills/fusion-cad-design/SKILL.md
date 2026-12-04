---
name: fusion-cad-design
description: Designs NEW parametric mechanical parts and functional assemblies from scratch in Autodesk Fusion using Principal-Engineer CAD architecture, code-enforced modeling verbs (`cad_sdk.py`), process-aware DFM guards, and automated verification. Use when creating a new CAD model, actuator, linkage, mechanism, enclosure, gear, bracket, or subsystem in Autodesk Fusion. Do NOT use for targeted edits to existing features/dimensions (`fusion-cad-edit`), whole-file cleanup/re-mastering (`fusion-cad-cleanup`), or read-only audits (`fusion-cad-review`).
---

# Fusion Senior CAD

Design in Autodesk Fusion from first principles of **physical causality, resilient parametric architecture, and code-enforced verification**. Mechanical invariants live in executable code—[scripts/cad_sdk.py](scripts/cad_sdk.py), [scripts/audit_design.py](scripts/audit_design.py), and the fail-closed `fusion-cad-guard` hook—leaving this document focused strictly on engineering judgment and workflow order.

## 1. Mandatory Pre-CAD Engineering Brief (Before Feature #1)

Before sketching a single curve, resolve these five engineering decisions and persist them on the Fusion document via `sdk.declare_brief(design, brief)` (reads back across every verb, checkpoint, and review):

1. **Functional Spec & Load Path Map:** Primary loads/torques, reaction ground, and load-carrying cross-section (closed box, I-beam/C-channel, double-shear clevis, triangulated truss—reject un-ribbed flat bricks). Wrap COTS silhouettes tightly with consistent `wall_t`.
2. **Process, Calibrated Material & Orientation (Per Post-Split Part):** Confirm manufacturing process (`fdm` / `cnc` / `sls` / `sla` / `sheet_metal` / `injection_mold`), realistic physical material (never leave plastic/Al as default `Steel`), and primary axis (**Print-Z bed faces for EVERY post-split half**, CNC Setup 1–2, Mold Pull Axis, or Sheet Metal Rule).
   - **`standards.md` line-range index (read ONLY matching process via `offset`/`limit`, never the full file):** Gate `L17–21` | FDM `L25–39` | CNC `L43–53` | SLS/SLA `L57–61` | Sheet Metal `L65–70` | Molding `L74–78` | Bearings/Bolts `L82–91` | Stack/Kinematics/Cables `L95–100`.
3. **Architecture Pattern (Choose One Per Sub-Assembly):**
   - **Pattern A (`pattern_a_master_split`):** Split enclosures/clamshells sharing a continuous outer silhouette or 3D alignment lip → build unified envelope → split/shell/lip/stacked holes → **promote bodies to Components BEFORE fasteners or joints**.
   - **Pattern B (`pattern_b_skeleton`):** Moving linkages/mechanisms, gear trains, repeated/instanced parts (bushings, gears, brackets) → `SK_MASTER_*` on motion plane (locked with `pose_*` param) + Component-First at Identity (`sdk.instance_component` for repeats, never `CopyPasteBody + Move`).
   - **Pattern C (`pattern_c_sheet_metal`):** Sheet Metal component + Rule from Feature #1 → verify Flat Pattern.
   - **Hybrid (`hybrid` — default for mechatronics):** Pattern B for drivetrain/kinematics/electronics + Pattern A scoped strictly to split covers.
   - *Customizing a linked sub-assembly part:* Follow the Variant Ladder: `1. Bolt-On Adapter` → `2. Fusion Configuration` → `3. Associative Insert Derive + Remove` (never `CopyPasteBody + DeleteFace + Hide`).
4. **3-2-1 Datums, Exact Constraint & 1D Stack-Up Budget:** One driver per interface (no circular COTS references); **Fixed–Floating** bearing retention (never double-capture both bearings axially); parametric stack-up equations; shear via spigots/dowels/shoulder screws vs. bolt preload; stocked fasteners + tool access; kinematic toggle guard; electrical/thermal `KEEP_OUT` volumes (numerical rules: `standards.md` `L82–100`).
5. **Minimal High-Leverage `fx` Parameters (5–15 max):** Create parameters ONLY for calibration knobs (`wall_t`, `clr_slip`, `clr_seam`), multi-site stack-up couplers, or top-level envelopes (`pose_*` build poses)—never COTS-owned dimensions or coordinate tables.

## 2. Gold-Standard Timeline Anatomy (Human-Legible Groups)

Information flows strictly forward, wide and shallow—zero zig-zagging, zero `Position Snapshot`s. Name every timeline group in plain, human-legible **Title Case** (e.g. `Master Datums`, `Purchased Hardware`, `Motor Mount`, `Assembly Joints`—never cryptic `GRP_01B_Comp_*` or `_V5_2p4mm` suffixes):

```text
[Master Datums]         ──► fx knobs, origin-anchored datum planes/axes, SK_MASTER_* (locked at pose_*)
[Purchased Hardware]    ──► Linked off-the-shelf (COTS) hardware grounded/jointed to datums
[Master Shell] (opt)    ──► Pattern A ONLY: envelope → blends → Split/Shell/Lip → stacked holes → PROMOTE
[<Part Name>]           ──► One group per custom component (e.g. Motor Mount, Heat Spreader) + embedded hardware + material
[Assembly Joints]       ──► Grounding, AsBuiltJoints (3× Revolute + 1× Cylindrical for closed loops), limits
[Assembly Fasteners]    ──► Cross-part bolts, shoulder screws, nuts, washers (pure leaf consumers)
```

- **Parent Stability Hierarchy:** Anchor ALL functional datums, bores, and bolt patterns to **Level 0/1 parents** (Origin, `SK_MASTER_*`, grounded COTS faces, un-blended primary faces—wide & shallow). Projecting a **Tier-1 macro-blended outer silhouette** (`R10–20` dogleg / `45°` ramp) and offsetting `-wall_t` is allowed strictly for **leaf constant-wall weight-relief pockets** (zero downstream functional datums). Never host functional sketches on blended/shelled faces.
- **Hardware Ownership:** Permanently installed hardware (heat-set inserts, PEMs, pressed bushings/bearings, dowels) belongs **INSIDE its host component** (in `<Part Name>`). Removable cross-part fasteners belong at the **parent assembly root** (`Assembly Fasteners`).
- **Mandatory Timeline Grouping (Builds & Post-Edit Modifications):** Every completed build **and** every targeted edit/modification must group all newly created or modified features/joints into collapsed, human-legible timeline groups (`sdk.safe_group_timeline(..., collapse=True)`) before Stage 5 sign-off—never leave loose ungrouped features or joints dangling at the end of the timeline (`audit_design.py` fails `ungrouped_timeline` on designs with `>= 6` timeline leaves). Keep `Assembly Joints` / `Assembly Fasteners` grouped at the end after part features.

## 3. Process-Indexed Feature & Blend Order (Inside Every Part)

Never lump all fillets and chamfers into one blind "last" bucket—distinguish primary cavities/windows from secondary local notches and follow the process order:

| Process | Exact Feature & Blend Sequence *(numerical rules in `standards.md`)* |
|---|---|
| **FDM / SLA / SLS** *(`L25–39`, `L57–61`)* | Primary massing + **primary cavities/windows** → **Tier 1** tapers, overhang ramps, & macro silhouette fillets → **leaf constant-wall pockets** → **Tier 2** structural/corner fillets (largest R → smallest R per chain) + pocket blends (`Fillet → Chamfer → Mirror` atomically) → **Tier 3** perimeter chamfers (**45° chamfers ONLY on ALL down-facing Print-Z edges** across every post-split half; never bottom fillets; before `SplitBody`) → `SplitBody`/`Shell` → `sdk.add_interlocking_lip` → secondary notches & stacked holes (teardrop horiz. bores; sacrificial down-facing CB bridges) → **Promote (Pattern A)** → **Tier 4** bore/lip lead-ins → embedded hardware & material. |
| **3-Axis CNC** *(`L43–53`)* | Primary massing & pockets (endmill corner R, flat floor, no external bottom fillets) → secondary setups & precision bores → structural fillets → **deburr & bore lead-in chamfers LAST** (grouped per setup). |
| **Injection Mold / Cast** *(`L74–78`)* | **Draft FIRST** → Tier 1/2 structural fillets → `Shell` → internal ribs & bosses → **zero chamfer across parting line**. |
| **Sheet Metal** *(`L65–70`)* | Sheet Metal Rule → Base/Edge Flanges → bend-safe holes & reliefs → corner deburr → verify **Flat Pattern**. |

## 4. Transactional Build-and-Verify Loop (Code-Enforced)

Import `cad_sdk as sdk` from disk (`~/.cursor/skills/fusion-cad-design/scripts`, plain `import cad_sdk as sdk` — skip `importlib.reload(sdk)` unless editing `cad_sdk.py` itself so in-process `CoreGraphics` & `DesignBrief` caches stay warm). Never bypass `sdk.*` verbs—the `fusion-cad-guard` hook blocks raw `filletFeatures.add`, `chamferFeatures.add`, `offsetFacesFeatures`, `deleteFaceFeatures`, `snapshots.add`, `copyPasteBodies`, `sketch.offset`, `ValueInput.createByReal`, `isFixed = True`, unsanctioned saves, and missing `assert_active_document` / `sdk.stage`.

- **Turn-1 Parallel Bootstrap:** On Turn 1, run Stage 0 read-only inspect **in parallel** with `Read(reference.md)` and `Read(standards.md, offset=..., limit=...)` for **ONLY** the declared manufacturing process(es) (+ `L82–100` for assemblies; never read full `standards.md`, `cad_sdk.py`, `cad_parity.py`, or `audit_design.py` during builds — `reference.md` is the authoritative API contract).
- **File-Backed Job Scripts, Compact JSON & Session State:** For mutating scripts `> ~40 lines`, `Write` to `/tmp/cad_jobs/<name>.py`, patch via `StrReplace` on retries (never re-send the full script), and execute via the fail-closed 3-line loader (`import runpy` / `def run(_context: str):` / `    runpy.run_path("/tmp/cad_jobs/<name>.py")["run"](_context)`). Always emit tool output via `print(json.dumps(res, separators=(",", ":")))`. Persist milestones with `sdk.save_session_state(CID, up_axis=..., params=..., completed_parts=..., last_clean_fingerprint=...)` and re-hydrate after compaction in 1 line: `st = sdk.load_session_state(CID) or {}`.
- **First-Shot Sketch & Part Discipline:** Default to declarative `shape2d` (`sdk.RoundedRect`, `sdk.RoundedPoly`, `sdk.Loop2D`, `sdk.compose_sketch_profiles`), `sdk.add_hole_points()`, `sdk.add_tapped_holes()`, `with sdk.edit_sketch(sk)`, `sdk.ensure_user_params()`, nested `with sdk.checkpoint(design, label):`, and `sdk.compile_part()` (with inline `< 500 ms` `sdk.verify_part_gate()` catching material, thread, coaxial, neighbor-interference, and FDM air-bridge defects immediately!).
- **Complexity-Tiered Transactional Batching (Same Clean Timeline Anatomy, 3× Fewer Turns):**
  - **Single custom part (no COTS / no kinematics):** After Stage 0 inspect (or `# STAGE_0_SETUP` on a blank doc), merge Stages 0–4 (`declare_brief` → `Master Datums`, `<Part Name>` + `assert_bbox` + `assert_clearance` + calibrated material + `safe_group_timeline`) into **1 transactional `with sdk.stage(CID)` script**. Run `sdk.full_signoff_bundle()` at Stage 5 + **1 `Read(sheet)`**. Skip `TodoWrite` ceremony and cold `fusion-cad-review` subagent once `full_signoff_bundle()` passes cleanly and you visually verify the 2×2+section sheet.
  - **Multi-part assembly / mechanism:** Track the compact checklist below; compile each custom part in **1 call** (`compile_part` + inline `verify_part_gate`), anchor fasteners in **1 call** (`anchor_rehydrated_cots`), rig joints in **1 call** (`rig_joints_from_packet` / `rig_planar_loop`), and run **1** `sdk.full_signoff_bundle()` at Stage 5. Only pause for a mid-build `sdk.capture_contact_sheet(..., views=("iso", "top"))` when modeling complex curved lofts/sweeps or multi-shell splits where bounding boxes can't catch surface artifacts.

```text
Assembly Stage Checklist (multi-part / mechanism builds):
- [ ] Stage 0 — Hardware Truth: read-only inspect (in parallel with `reference.md`), record creationId & up_axis, ask ONCE to save for linked inserts, measure COTS ODs (`measure_cylinder_diameters`).
- [ ] Stages 1–3 — Skeleton, Massing, Interfaces & Promotion: `with sdk.stage(CID)` -> `declare_brief` (incl. `clearances`), `Master Datums`, `Purchased Hardware`, `<Part Name>` via `compile_part()` + inline `verify_part_gate()` (catches neighbor clashes, threads, coaxial offsets, materials & FDM air-bridges in <500ms!).
- [ ] Stage 4 — Kinematics & Fasteners (`Assembly Joints` & `Assembly Fasteners`): `anchor_rehydrated_cots()` + `rig_joints_from_packet()` / `rig_planar_loop` + `safe_group_timeline`.
- [ ] Stage 5 — 1-Call Unified Sign-Off: run **1** `sdk.full_signoff_bundle(...)` call (clean viewport + `stress_test_params_batch` + moving-only 5-pose `run_kinematic_sweep` + single-pass `audit_design.audit()` + optional 7-layer `cad_parity` + 2×2 composite JPEG with auto mid-plane section) -> `Read(sheet)` -> hand the JSON bundle + JPEG to `fusion-cad-review` in a fresh subagent (fast 1-round, 0–2 spot-check cap).
```

**Speed Hygiene:** `sdk.capture_contact_sheet()` and `sdk.capture_composite_sheet()` stitch `480×480` tiles in-process (~75 ms = 1 `Read` call). Never run full-assembly `analyzeInterference` or `stress_test_params_batch` mid-build—run them **once** inside `sdk.full_signoff_bundle()` at Stage 5 (use fast targeted `sdk.measure_min_distance` or `sdk.verify_part_gate()` mid-build).

## Additional Resources

- **Multi-process DFM, Fixed–Floating bearings, bolted joint mechanics, & packaging:** [standards.md](standards.md)
- **Fusion Python API idioms, `cad_sdk` quick reference, & verified kernel gotchas:** [reference.md](reference.md)
- **Guarded Python SDK (import from disk, do not paste):** [scripts/cad_sdk.py](scripts/cad_sdk.py)
- **Read-only Principal-Engineer CAD auditor (execute read-only):** [scripts/audit_design.py](scripts/audit_design.py)

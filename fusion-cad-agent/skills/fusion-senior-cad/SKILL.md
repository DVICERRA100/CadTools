---
name: fusion-senior-cad
description: Designs parametric mechanical parts and functional assemblies in Autodesk Fusion using Principal-Engineer CAD architecture, code-enforced modeling verbs (`cad_sdk.py`), process-aware DFM guards, and automated verification. Use when creating, modifying, or refactoring CAD models, actuators, linkages, mechanisms, enclosures, gears, brackets, or assemblies in Autodesk Fusion via MCP or the Fusion Python API.
---

# Fusion Senior CAD

Design in Autodesk Fusion from first principles of **physical causality, resilient parametric architecture, and code-enforced verification**. Mechanical invariants live in executable code—[scripts/cad_sdk.py](scripts/cad_sdk.py), [scripts/audit_design.py](scripts/audit_design.py), and the fail-closed `fusion-cad-guard` hook—leaving this document focused strictly on engineering judgment and workflow order.

## 1. Mandatory Pre-CAD Engineering Brief (Before Feature #1)

Before sketching a single curve, resolve these five engineering decisions and persist them on the Fusion document via `sdk.declare_brief(design, brief)` (reads back across every verb, checkpoint, and review):

1. **Functional Spec & Load Path Map:** Primary loads/torques, reaction ground, and load-carrying cross-section (closed box, I-beam/C-channel, double-shear clevis, triangulated truss—reject un-ribbed flat bricks). Wrap COTS silhouettes tightly with consistent `wall_t`.
2. **Process, Calibrated Material & Orientation (Per Post-Split Part):** Confirm manufacturing process (`fdm` / `cnc` / `sls` / `sla` / `sheet_metal` / `injection_mold`), realistic physical material (never leave plastic/Al as default `Steel`), and primary axis (**Print-Z bed faces for EVERY post-split half**, CNC Setup 1–2, Mold Pull Axis, or Sheet Metal Rule). Apply [standards.md](standards.md).
3. **Architecture Pattern (Choose One Per Sub-Assembly):**
   - **Pattern A (`pattern_a_master_split`):** Split enclosures/clamshells sharing a continuous outer silhouette or 3D alignment lip → build unified envelope → split/shell/lip/stacked holes → **promote bodies to Components BEFORE fasteners or joints**.
   - **Pattern B (`pattern_b_skeleton`):** Moving linkages/mechanisms, gear trains, repeated/instanced parts (bushings, gears, brackets) → `SK_MASTER_*` on motion plane (locked with `pose_*` param) + Component-First at Identity (`sdk.instance_component` for repeats, never `CopyPasteBody + Move`).
   - **Pattern C (`pattern_c_sheet_metal`):** Sheet Metal component + Rule from Feature #1 → verify Flat Pattern.
   - **Hybrid (`hybrid` — default for mechatronics):** Pattern B for drivetrain/kinematics/electronics + Pattern A scoped strictly to split covers.
   - *Customizing a linked sub-assembly part:* Follow the Variant Ladder: `1. Bolt-On Adapter` → `2. Fusion Configuration` → `3. Associative Insert Derive + Remove` (never `CopyPasteBody + DeleteFace + Hide`).
4. **3-2-1 Datums, Exact Constraint & 1D Stack-Up Budget:** One driver per interface (no circular COTS references); **Fixed–Floating** bearing retention (never double-capture both bearings axially); explicit stack-up equations (`clevis_gap = t_center + 2*t_flange + clr_axial`); shear via spigots/dowels/shoulder screws vs. bolt preload; stocked screw lengths + blind-hole tip clearance; heat-set insert pull-out *into* boss + iron cone; kinematic toggle guard (`μ_min >= 25°` or elastomeric `BumpStop`); cable `5× OD` bend + connector pull `KEEP_OUT` volumes.
5. **Minimal High-Leverage `fx` Parameters (5–15 max):** Create parameters ONLY for calibration knobs (`wall_t`, `clr_slip`, `clr_seam`), multi-site stack-up couplers, or top-level envelopes (`pose_*` build poses)—never COTS-owned dimensions or coordinate tables.

## 2. Gold-Standard Timeline Anatomy (`GRP_01 → GRP_N`)

Information flows strictly forward, wide and shallow—zero zig-zagging, zero `Position Snapshot`s:

```text
[GRP_01_Datums_Skeleton]     ──► fx knobs, origin-anchored datum planes/axes, SK_MASTER_* (locked at pose_*)
[GRP_02_Core_COTS]           ──► Linked envelope-driving COTS grounded/jointed to GRP_01 datums
[GRP_03_Master_Shell] (opt)  ──► Pattern A ONLY: envelope → blends → Split/Shell/Lip → stacked holes → PROMOTE
[GRP_04..K_Comp_<Part>]      ──► Self-contained component geometry + embedded hardware + calibrated material
[GRP_N-1_Kinematics_Joints]  ──► Grounding, AsBuiltJoints (3× Revolute + 1× Cylindrical for closed loops), limits
[GRP_N_Assembly_Fasteners]   ──► Cross-part bolts, shoulder screws, nuts, washers (pure leaf consumers)
```

- **Parent Stability Hierarchy:** Anchor ALL functional datums, bores, and bolt patterns to **Level 0/1 parents** (Origin, `SK_MASTER_*`, grounded COTS faces, un-blended primary faces—wide & shallow). Projecting a **Tier-1 macro-blended outer silhouette** (`R10–20` dogleg / `45°` ramp) and offsetting `-wall_t` is allowed strictly for **leaf constant-wall weight-relief pockets** (zero downstream functional datums). Never host functional sketches on blended/shelled faces.
- **Hardware Ownership:** Permanently installed hardware (heat-set inserts, PEMs, pressed bushings/bearings, dowels) belongs **INSIDE its host component** (in `GRP_04..K`). Removable cross-part fasteners belong at the **parent assembly root** (`GRP_N`).

## 3. Process-Indexed Feature & Blend Order (Inside Every Part)

Never lump all fillets and chamfers into one blind "last" bucket—distinguish primary cavities/windows from secondary local notches and follow the process order:

| Process | Exact Feature & Blend Sequence |
|---|---|
| **FDM / SLA / SLS** | Primary additive massing + **primary cavities/cooling windows** → **Tier 1** structural tapers, 45° overhang ramps, & macro silhouette fillets (`R10–20`) → **leaf constant-wall pockets** → **Tier 2** structural/corner fillets (largest R → smallest R *within intersecting chains on the same body*) + pocket blends (`Fillet → Chamfer → Mirror` atomically) → **Tier 3** continuous perimeter chamfers (*45° chamfers ONLY on ALL down-facing Print-Z edges—build plate AND internal bridges—across every post-split half; never bottom fillets!*; before `SplitBody`) → `SplitBody`/`Shell` → `sdk.add_interlocking_lip` → secondary local notches & stacked holes (teardrop horiz. bores `> Ø4 mm`; `0.2 mm` sacrificial down-facing CB bridges) → **Promote (Pattern A)** → **Tier 4** bore/lip lead-ins → embedded hardware & material. |
| **3-Axis CNC** | Primary massing & pockets (`R_vert >= tool_R + 0.25 mm`, no external ball-milled bottom fillets) → secondary setups & precision bores → structural fillets → **deburr & bore lead-in chamfers LAST** (grouped per setup). |
| **Injection Mold / Cast** | **Draft (`>= 1–2°`) FIRST** → Tier 1/2 structural fillets → `Shell` → internal ribs (`<= 0.5–0.6× t`) & bosses → **zero chamfer across parting line**. |
| **Sheet Metal** | Sheet Metal Rule → Base/Edge Flanges → bend-safe holes (`>= 2t + R`) & reliefs → corner deburr → verify **Flat Pattern**. |

## 4. Micro-Stage Build-and-See Loop (Code-Enforced)

Import `cad_sdk as sdk` from disk (`~/.cursor/skills/fusion-senior-cad/scripts`, `importlib.reload(sdk)`) in every script. Never bypass `sdk.*` verbs—the `fusion-cad-guard` hook blocks raw `filletFeatures.add`, `chamferFeatures.add`, `offsetFacesFeatures`, `deleteFaceFeatures`, `snapshots.add`, `copyPasteBodies`, `sketch.offset`, `ValueInput.createByReal`, `isFixed = True`, unsanctioned saves, and missing `assert_active_document`.

**Verbatim Todo Contract:** Copy the 6 stages below verbatim into your task todo list at the start of a build; any stage not applicable to the task must remain on the list marked `skip: <reason>` (never drop stages silently).

```text
Stage Progress:
- [ ] Stage 0 — Hardware Truth: read-only inspect, record creationId & up_axis, ask ONCE to save for linked inserts, measure COTS ODs (`measure_cylinder_diameters`), call `sdk.declare_brief(design, brief)`.
- [ ] Stage 1 — GRP_01 & GRP_02: fx knobs, datums, `SK_MASTER_*` (sweep `pose_*` in 2D to verify stroke & μ >= 25°, then lock build pose), linked COTS placed onto GRP_01.
- [ ] Stage 2 — Primary Massing & Form: additive solids + Tier 1–2 blends (`begin_stage` / `rollback_stage` per component). **GATE: `assert_bbox` + `sdk.capture_contact_sheet(..., views=("iso", "top"))` (1 single `Read` call)** before detailing.
- [ ] Stage 3 — Split / Interfaces / Pockets / Holes: Pattern-A split/lip/stacked holes → `promote_body_to_component` BEFORE fasteners/joints; all custom components stay at Identity until Stage 4. **GATE: `sdk.assert_clearance()` (`measureMinimumDistance`) on key gaps + 1 contact sheet (or section)**.
- [ ] Stage 4 — GRP_N-1 & GRP_N: embedded component hardware + calibrated materials; live kinematic joints (`sdk.rig_planar_loop` for closed loops); assembly fasteners (`mate_coaxial_rigid`). **GATE: `sdk.sweep_joint_and_check` across 5 poses (`0/25/50/75/100%`)** (skip for rigid housings).
- [ ] Stage 5 — Final Verification & Sign-Off: run `scripts/audit_design.py` once (read-only; concise by default, require `verdict == "PASS"`); run `sdk.stress_test_params_batch` once on key dimensional knobs (never `pose_*`); capture 1 final 2×2 JPEG contact sheet + section; hand off to `fusion-cad-review` in a fresh subagent for manufacturing sign-off (pass the contact sheet & audit JSON so the reviewer doesn't repeat redundant renders; skip subagent on minor iterative tweaks unless requested).
```

**Speed Hygiene:** Prefer `sdk.capture_contact_sheet()` (square `480×480` JPEG tiles stitched into 1 image in ~110 ms = 1 `Read` call, ~4× fewer vision tokens than separate `1600×1000` PNGs). Run full-assembly `analyzeInterference` and `stress_test_params_batch` **once** at Stage 5 rather than after every intermediate tweak—use fast targeted `sdk.measure_min_distance` mid-build.

## Additional Resources

- **Multi-process DFM, Fixed–Floating bearings, bolted joint mechanics, & packaging:** [standards.md](standards.md)
- **Fusion Python API idioms, `cad_sdk` quick reference, & verified kernel gotchas:** [reference.md](reference.md)
- **Guarded Python SDK (import from disk, do not paste):** [scripts/cad_sdk.py](scripts/cad_sdk.py)
- **Read-only Principal-Engineer CAD auditor (execute read-only):** [scripts/audit_design.py](scripts/audit_design.py)

# Fusion CAD Agent

An AI CAD workflow for **Cursor + Autodesk Fusion** that lets you design new parts, make surgical edits, clean up messy prototypes, and run independent engineering reviews without trashing your Fusion timeline or silently producing unprintable geometry.

## Why this exists

Asking a general AI assistant to drive Autodesk Fusion directly usually fails in four predictable ways:

- It edits the wrong open Fusion tab after you switch documents.
- It leaves unconstrained sketches, broken projections, or pinned components that blow up the first time you change a dimension.
- It patches mistakes by stacking raw fillets, face deletes, or position snapshots at the end of the timeline instead of fixing the real feature.
- It reports "zero interferences" while missing zero-clearance welds, un-recessed bolt heads, or holes drilled through a mating part.

This toolkit moves those rules out of prompt text and into **executable safety checks**: a pre-execution gate that blocks unsafe scripts before Fusion sees them, a shared modeling engine that checks every feature as it builds, an automated geometry auditor, and a separate independent reviewer.

---

## How the system is organized

Every CAD request routes into one of **four dedicated modes** depending on what you are trying to do. All four share one underlying Python engine and one safety gate, so rules stay consistent everywhere while each mode loads only the instructions it needs.

```mermaid
flowchart LR
    U["Your request in Cursor"] --> S1["Design from scratch<br/>fusion-cad-design"]
    U --> S2["Surgical edit<br/>fusion-cad-edit"]
    U --> S3["Clean up or remaster<br/>fusion-cad-cleanup"]
    U --> S4["Independent audit<br/>fusion-cad-review"]

    S1 --> G["Safety gate<br/>fusion-cad-guard.py"]
    S2 --> G
    S3 --> G
    S4 --> G

    G --> E["Shared CAD engine<br/>Modeling, auditing, parity, renders"]
    E --> F["Autodesk Fusion"]
```

### Picking the right mode

Cursor picks the right mode automatically from your prompt, or you can name it directly:

| Mode | Use it when you want to... | Example prompt |
|---|---|---|
| **`fusion-cad-design`** | Design a new parametric part, bracket, enclosure, or mechanism from scratch. | *"Design a motor mount for the MJ5208 in the open Fusion document."* |
| **`fusion-cad-edit`** | Change an existing dimension, thickness, fillet, hole, or feature in a clean model without adding timeline clutter. | *"Thicken the heatspreader to 2.4 mm and update the mating pocket and bolt seating."* |
| **`fusion-cad-cleanup`** | Turn a messy prototype, STEP import, or Direct-modeled file into a clean parametric assembly while proving exact geometry parity. | *"Clean up the open Fusion design history and prove final CAD parity."* |
| **`fusion-cad-review`** | Run a read-only second opinion on printability, machinability, clearances, wall thicknesses, and assembly health. | *"Run an independent review on the open Fusion assembly before I print it."* |

---

## The safety gate before every change

Before any command reaches Autodesk Fusion, a local pre-execution hook (`fusion-cad-guard.py`) inspects the script automatically:

```mermaid
flowchart LR
    A["Agent prepares Fusion script<br/>(or patches file in /tmp/cad_jobs/)"] --> G{"Safety gate<br/>fusion-cad-guard.py"}
    G -- "Read-only inspection" --> F["Runs in Fusion immediately"]
    G -- "Document save or close" --> P["Pauses and asks you first"]
    G -- "Mutating script passes checks" --> F
    G -- "Shortcut or missing tab lock" --> B["Blocked before Fusion sees it<br/>Returns exact fix to agent"]
    B --> A
```

What the safety gate guarantees:

- **Tab lock:** Every edit must lock onto the exact open Fusion document ID so switching tabs never modifies the wrong assembly.
- **No silent saves or closes:** The agent cannot save over or close your Fusion document unless you explicitly say to save (including nested X-ref saves via `save_nested_xref_docs=True` / `save_nested_docs=True`).
- **Parametric, read-only & timeline discipline:** Raw shortcuts (copy-pasting B-Rep solids, deleting faces to patch geometry, pinning moving parts, raw feature/plane/combine/timeline-group mutations, raw imperative sketch sprawl, `check_hygiene=False` bypasses, wrong SDK argument counts across split modules, `readOnly` document-taint mutations, and hardcoding raw unitless floats instead of named parameters) are blocked before execution.
- **Concise file-backed job scripts & retry circuit breakers:** Mutating scripts longer than 200 non-blank lines are blocked inline and must live in `/tmp/cad_jobs/` (capped at 300 code lines per job so parts stay declarative via `compile_part()` and retries patch only the changed line). Repeated identical failures or 3 consecutive genuine part compile failures halt automatically (untouched-baseline timeline noise is excluded), and the ASM-busy timeout guard blocks both mutating and `readOnly` calls while Fusion CPU remains pegged.
- **Fail-closed:** Works across direct `fusion_mcp_execute` and `CallDynamicTool` envelopes. If a script is malformed or tries to hide behind a file loader outside `/tmp/cad_jobs/`, it is rejected automatically.

---

## Intended workflows

### 1. Designing from scratch (`fusion-cad-design`)

New parts and assemblies are built in six checkpoints rather than one blind script. Every stage is visually verified before moving on.

```mermaid
flowchart TD
    S0["Stage 0: Inspect open hardware<br/>Measure existing parts, lock up-axis and brief"] --> S1["Stage 1: Parameters and datums<br/>Define named fx dimensions and reference planes"]
    S1 --> S2["Stage 2: Primary body<br/>Build core shape, check bounding box and renders"]
    S2 --> S3["Stage 3: Interfaces and holes<br/>Add pockets, clearances, fasteners, edge breaks"]
    S3 --> S4["Stage 4: Materials and timeline<br/>Assign materials, collapse clean timeline groups"]
    S4 --> S5["Stage 5: Unified sign-off<br/>Stress-test parameters, motion sweep, audit, renders"]
    S5 --> RV["Independent review<br/>Fresh agent verifies evidence"]
    RV --> SV["You inspect in Fusion and say 'save'"]
```

- **Manufacturing-aware checks:** While building, the engine checks process rules for your declared method (for example, blocking unsupported downward fillets on FDM prints or too-small internal corners for CNC endmills).
- **Live parameter proof:** Before sign-off, key parameters are bumped and reverted to prove the geometry actually responds instead of being dead knobs.

---

### 2. Making a surgical edit (`fusion-cad-edit`)

When an assembly is already clean and you only want to change a dimension, hole, or feature, the edit workflow keeps your timeline clean and checks every neighbor that touches the changed part.

```mermaid
flowchart LR
    I["Step 1: Inspect target<br/>Find owning parameter, timeline node,<br/>and mating stack-up neighbors"] --> E["Step 2: Apply edit in place<br/>Update existing parameter or node<br/>(zero patch features added at tail)"]
    E --> V{"Scoped verification<br/>Interferences, bolt seating,<br/>timeline count unchanged?"}
    V -- "Pass" --> R["Report only parts that moved<br/>+ optional render sheet"]
    V -- "Fail" --> RB["Automatic rollback<br/>Model left untouched"]
    R --> SV["You inspect in Fusion and say 'save'"]
```

- **No patch clutter:** Never appends extra extrudes or face moves to the end of the timeline to cover up an earlier feature.
- **Stack-up awareness:** Flags fixed-depth blind holes, pocket depths, and fastener seating on mating parts whenever a thickness or offset changes.
- **Delta-only reporting:** On a 300-part assembly, it shows only the parts whose bounding boxes actually moved.

---

### 3. Cleaning up or re-mastering a messy file (`fusion-cad-cleanup`)

Cleanup never modifies your original prototype and runs in **two explicit modes** depending on how much timeline debt the file has:

- **Mode 1 — Fast In-Place Tidy (`< 5 min`, `cad_cleanup.py`):** Works on a `Save As` copy (`"<Name> Clean"`) while preserving 100% of native B-Rep geometry and timeline features (sheet metal, lofts, sweeps, T-splines, STEP imports). Runs 7 idempotent passes (orphan deletion, COTS unhiding, single base grounding + deduplicated rigid anchoring, semantic renaming, collapsed timeline grouping, opt-in role-scoped `fx` parameter promotion) followed by fail-closed uncapped delta verification (`verify_cleanup_delta`) and `clean_fingerprint` stamping.
- **Mode 2 — Full Clean-Sheet Parametric Re-Master (`20–60 min`, `cad_parity.py` + `cad_blueprint.py` + `cad_compiler.py`):** Extracts a complete blueprint from the original ("Dirty") file in one read-only pass, rebuilds every custom part cleanly 1-part-per-call in a separate ("Clean") document, and mathematically proves both match across 7 parity layers.

```mermaid
flowchart TD
    D["Original 'Dirty' document<br/>Read-only forever (never edited)"] --> P0["Phase 0: One-pass forensic scan<br/>Export .smt solids, COTS poses, threads,<br/>joints, clearances, and locked views"]
    P0 --> P1["Phase 1: Confirm plan with you<br/>Approve exact-match vs fix list<br/>and key named parameters"]
    P1 --> P2["Phase 2: Rebuild in new 'Clean' document<br/>Build each part parametrically from compact<br/>2D digests + verify per-part parity"]
    P2 --> P3["Phase 3: 7-layer parity + visual diff<br/>B-Rep XOR diff, COTS poses, threads, clearances,<br/>joints, and Dirty vs Clean heatmap triptych"]
    P3 --> RV["Independent review<br/>Fresh agent verifies fingerprint and triptych"]
    RV --> SV["You inspect in Fusion and say 'save'"]
```

The **7-layer parity check** verifies:

1. **Exact 3D solid match:** Bidirectional Boolean XOR against the original `.smt` solids, ignoring sub-micron kernel slivers while catching real missing fillets, holes, or chamfers.
2. **Off-the-shelf hardware (COTS):** Same linked components in the exact same 3D poses.
3. **Body count:** Every solid body accounted for with no accidental merges or hidden scraps.
4. **Materials and threads:** Same material assignments and ISO thread specifications.
5. **Neighbor clearances:** Gaps between mating parts preserved.
6. **Coaxial bolt stacks:** Screws and holes remain concentric across parts.
7. **Joints and motion:** Same joint types, axes, and travel limits.

---

### 4. Independent sign-off review (`fusion-cad-review`)

The agent that built or cleaned up a model never approves its own work. Sign-off hands a self-contained evidence package to a **fresh read-only reviewer**.

```mermaid
flowchart LR
    B["Builder finishes model"] --> SB["One-call sign-off bundle<br/>Full audit JSON, stress test,<br/>motion sweep, renders + section cut"]
    SB --> FP["Stamps anti-tamper<br/>clean_fingerprint"]
    FP --> R["Fresh review agent (read-only)<br/>Checks fingerprint, flagged metrics,<br/>and visual/section sheets"]
    R -- "0 to 2 targeted<br/>read-only spot checks" --> F["Autodesk Fusion"]
    R --> OUT["Final verdict:<br/>PASS or ranked BLOCKER / MAJOR / MINOR list"]
```

- **Anti-tamper fingerprint:** One canonical fingerprint (document ID, timeline count, custom body count, and total custom solid volume) is stamped across the audit, parity report, and sign-off bundle so the reviewer knows the report matches the live model.
- **Fast and focused:** Because the builder pre-computes the evidence bundle and contact sheets once, the reviewer inspects the visuals and flagged items directly instead of slowly re-measuring every bolt from scratch.

---

## What is inside the repository

| Folder or file | Role in plain English |
|---|---|
| `skills/fusion-cad-design/` | The greenfield design workflow, engineering guide (`README.md`), manufacturing standards (`standards.md`), API reference cards (`reference.md`, `reference-cleanup.md`, `reference-edit.md`), shared Python engine (`scripts/`), and offline test suite (`tests/`). |
| `skills/fusion-cad-edit/` | The two-step surgical editing workflow and guide for changing existing clean models without timeline bloat. |
| `skills/fusion-cad-cleanup/` | The 2-mode cleanup and clean-sheet re-mastering workflow (Mode 1 in-place tidy + Mode 2 7-layer parity rebuild). |
| `skills/fusion-cad-review/` | The independent, read-only sign-off review workflow for fresh subagents. |
| `hooks/` + `hooks.json` | All 6 automatic Cursor lifecycle hooks (`fusion-cad-guard.py`, `cad-telemetry.py`, `cad-timeout-guard.py`, `cad-after-edit-test.py`, `cad-round-budget.py`, `cad-verdict-gate.py`) plus shared `_hook_common.py`. |

Inside `skills/fusion-cad-design/scripts/`, the Python engine is organized behind clean public facades and focused internal helpers:

- **`cad_sdk.py` (`_sdk_signoff.py`, `_sdk_blends.py`)** — Main guarded modeling commands: tab locks, safe multi-tab inspection, typed `DesignBrief` mechatronics topology (`enclosure_role`, `mechatronics_topology`, `bom_hardware`, `baseline_tl_end`, `baseline_occurrences`), fail-closed `shift_cots_assembly()` with recursive descendant bbox and mirror-symmetry checks, materials and appearances, 0-DOF deferred sketch primitives, surface thicken/combine/remove, native holes and ISO threads (blocking unwaived external `≤ M12` threads), linked `Standard Components` inventory and insertion (`list_cached_fasteners()` / `find_standard_fasteners()` / `insert_standard_fastener()`, with `tag_component()` for explicit `custom_fastener` waivers), `purge_part()` idempotent cleanup, 360° continuous-rotor motion sweeps, `verify_part_gate()` input normalization, split `verify_assembly_signoff()` + `render_signoff_sheets()` (preventing 30 s MCP timeouts on heavy assemblies), and backward-compatible `full_signoff_bundle()` with anti-tamper fingerprinting.
- **`shape2d.py` (`_shape2d_geom.py`)** — Builds 2D sketch profiles (circles, slots, rounded rectangles with full arc/endpoint constraint tracking and deferred radial repair across boolean subtractions, polygons, `Loop2D` line/arc chains, boolean cuts/unions) with strict segment validation and Union-Find minimal H/V constraints that compile into fully constrained Fusion sketches on any plane (`XY`, `XZ`, `YZ`, or offset planes).
- **`cad_compiler.py`** — Declarative part compiler (`extrude`, `holes`, `mirror`, `revolve`, `shell`, `draft`, `pocket`, `loft`, `fillet`, `chamfer` with `'xy'|'xz'|'yz'` plane shorthands), automatic coplanar extrude coalescing, viewport isolation (`isolate_viewport=True`), fail-closed `purge_part()` and packet checks on `replace=True` rebuilds with per-op rollback checkpoints, hardware anchoring, and joint rigging.
- **`cad_edit.py`** — Inspects deep mating stack-up across ancestor sub-assemblies, applies in-place parameter or timeline-node edits with timeline leaf-count delta checks inside collapsed groups, and runs scoped post-edit checks with safe mid-timeline rollback that never truncates unrelated tail features.
- **`cad_cleanup.py`** — Mode 1 fast in-place tidy (7 idempotent passes, role-scoped `fx` promotion, deduplicated anchoring) plus fail-closed `verify_cleanup_delta()` comparing uncapped defect totals, `check_errors`, receipt verdict, scalar geometry invariance, and `clean_fingerprint`.
- **`audit_design.py` (`_audit_hygiene.py`, `_audit_report.py`)** — Read-only auditor and fail-closed `audit_timeline_hygiene()` gate with brownfield `baseline_tl_end`/`baseline_occurrences` scoping (`new_design_fail_reasons` vs. `baseline_cots_findings`), Fusion native component-insert label exemption, `audit_fastener_stackup()` (planar head bearing seat, `>= 0.50 mm` radial bearing ledge or washer, `>= 1.0× D` engagement, zero PCB shank termination), 3D AABB keep-out/interference pre-filtering with intra-baseline COTS pair skipping, explicit `check_errors` propagation, sub-assembly joint discovery, hidden `KEEP_OUT`/`NO GO`/`CUTAWAY`/`FOV` intrusion checks, `hand_modeled_fasteners` detection, clearances, coaxial bolt alignment, and process-specific DFM checks.
- **`cad_parity.py` (`_parity_math.py`, `_parity_triptych.py`) + `cad_blueprint.py`** — Forensic snapshot extraction (including Phase 0 `suspected_local_fasteners` triage), compact 2D part digests with pre-clustered `extrude_clusters`/`hole_ops`, `spec_from_digest()` direct `compile_part()` spec bootstrapping, offline `validate_part_spec()` checks (`HYGIENE_HAND_MODELED_FASTENER`, escape `fn(comp, ctx)` arity, `operation` enum typo hints, `holes` schema, midplane direction), 7-layer parity verification with spatial custom-to-linked fastener upgrade matching, freshness-checked packet caching, self-healing per-group `.parity_xor_cache.json`, and locked-camera visual diff triptychs.
- **`_geom_math.py` + `_cg_render.py` + `_part_visuals.py`** — Shared 3D math, timeline leaf iteration, anti-tamper fingerprinting, and native macOS CoreGraphics contact-sheet and difference-heatmap rendering (no external Python packages required).
- **`mcp_failure_report.py` + `retry_state.py` + `fusion_api_index.py`** — Post-tool telemetry classification, per-part compile circuit-breaker state, and inheritance-aware Fusion API stub indexing for typo hints.

---

## Prerequisites

- **Autodesk Fusion** with the **Autodesk Fusion MCP** add-in installed and connected.
- **Cursor** with the Fusion MCP server configured (`user-autodesk-fusion`).
- **Python 3** (used by the local guard hook and offline unit tests).

## Setup

1. Clone the repository and enter `fusion-cad-agent`:

   ```bash
   git clone https://github.com/DVICERRA100/CadTools.git
   cd CadTools/fusion-cad-agent
   ```

2. Symlink the four skills and all hook scripts into `~/.cursor/` (using symlinks means `git pull` updates everything automatically):

   ```bash
   mkdir -p ~/.cursor/skills ~/.cursor/hooks
   ln -s "$(pwd)/skills/fusion-cad-design" ~/.cursor/skills/fusion-cad-design
   ln -s "$(pwd)/skills/fusion-cad-edit" ~/.cursor/skills/fusion-cad-edit
   ln -s "$(pwd)/skills/fusion-cad-cleanup" ~/.cursor/skills/fusion-cad-cleanup
   ln -s "$(pwd)/skills/fusion-cad-review" ~/.cursor/skills/fusion-cad-review
   for f in "$(pwd)"/hooks/*.py; do
     ln -s "$f" ~/.cursor/hooks/"$(basename "$f")"
   done
   ```

3. Register the lifecycle hooks in `~/.cursor/hooks.json`. If you do not have one yet, copy the included file:

   ```bash
   cp hooks.json ~/.cursor/hooks.json
   ```

   If you already have a `~/.cursor/hooks.json`, merge the `preToolUse`, `postToolUse`, `postToolUseFailure`, `afterFileEdit`, `subagentStart`, and `stop` entries from `hooks.json` into it.

4. Restart or reload Cursor so it loads the skills and hooks.

If you ever want to disable the safety hook temporarily without uninstalling it, remove or comment out the `fusion-cad-guard.py` entry in `~/.cursor/hooks.json`.

---

## Running the offline tests

All **373** pure-Python unit tests run in ~9.5 seconds without Autodesk Fusion open and verify all 6 lifecycle hooks (including read-only ASM-busy timeout gating and baseline-aware compile budgets), cross-module split-registry lockstep, engineering brief mechatronics/baseline validation, fail-closed `shift_cots_assembly()`, timeline hygiene rules, fastener stack-up mechanics (bearing face, radial ledge, PCB termination, thread engagement), AABB interference pre-filtering, standard-fastener linked insertion and hand-modeled fastener gates, fail-closed `check_errors`, Mode 1 in-place cleanup idempotency and delta verification, surgical editing and rollback, declarative compilation and offline blueprint schema checks, split signoff verification and sheet rendering, 7-layer parity logic and XOR caching, parallel Hausdorff & CoreGraphics heatmap rendering, 2D profile math (including `RoundedRect` boolean subtraction constraints), YAML frontmatter, prompt token budgets, and doc-to-code signature contracts:

```bash
python3 -W error -m unittest discover -s skills/fusion-cad-design/tests -p "test_*.py" -v
```

## Notes and limits

- **Strict manufacturing review by default:** `fusion-cad-review` enforces conservative textbook DFM rules (minimum FDM wall thicknesses, bridge spans, blind-hole margins, fastener clearances). If you are recreating or editing a part you have already printed and proven, treat review flags as engineering trade-offs and tell the agent which ones to keep or waive.
- **No automatic saves:** By design, the safety gate asks for explicit confirmation before saving or closing your Fusion document so you can inspect or undo changes first.
- **Offline test scope:** The unit tests verify the safety gate, auditor rules, edit engine, parity logic, and 2D math offline using Fusion fakes, not Fusion's live B-Rep kernel itself.

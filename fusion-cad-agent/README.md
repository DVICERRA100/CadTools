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
- **No silent saves or closes:** The agent cannot save over or close your Fusion document unless you explicitly say to save.
- **Parametric & timeline discipline:** Raw shortcuts (copy-pasting B-Rep solids, deleting faces to patch geometry, pinning moving parts, raw feature/plane/combine/timeline-group mutations, raw imperative sketch sprawl, `check_hygiene=False` bypasses, and hardcoding raw unitless floats instead of named parameters) are blocked before execution.
- **Concise file-backed job scripts:** Mutating scripts longer than 65 non-blank lines are blocked inline and must live in `/tmp/cad_jobs/` (capped at 300 code lines per job so parts stay declarative via `compile_part()` and retries patch only the changed line).
- **Fail-closed:** If a script is malformed or tries to hide behind a file loader outside `/tmp/cad_jobs/`, it is rejected automatically.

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

Cleanup never modifies your original prototype. It extracts a complete blueprint from the original ("Dirty") file in one read-only pass, rebuilds every custom part cleanly in a separate ("Clean") document, and mathematically proves both match.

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
| `skills/fusion-cad-design/` | The greenfield design workflow, manufacturing standards (`standards.md`), API reference cards (`reference.md`, `reference-cleanup.md`, `reference-edit.md`), shared Python engine (`scripts/`), and offline test suite (`tests/`). |
| `skills/fusion-cad-edit/` | The two-step surgical editing workflow for changing existing clean models without timeline bloat. |
| `skills/fusion-cad-cleanup/` | The dual-document cleanup and re-mastering workflow with 7-layer parity proof. |
| `skills/fusion-cad-review/` | The independent, read-only sign-off review workflow for fresh subagents. |
| `hooks/fusion-cad-guard.py` + `hooks.json` | The fail-closed pre-execution safety gate that blocks unsafe Fusion scripts and unauthorized saves. |

Inside `skills/fusion-cad-design/scripts/`, the Python engine is split into focused modules:

- **`cad_sdk.py`** — Main guarded modeling commands: tab locks, safe multi-tab inspection, materials and appearances, 0-DOF deferred sketch primitives, surface thicken/combine/remove for swept blades and curved shells, native holes and ISO threads, `purge_part()` idempotent part/orphan/joint cleanup, automatic 360° continuous-rotor motion sweeps, opaque root-activated contact sheets, and sign-off bundles.
- **`shape2d.py`** — Builds 2D sketch profiles (circles, slots, rounded rectangles, polygons, `Loop2D` line/arc chains, boolean cuts/unions) with strict segment validation and Union-Find minimal H/V constraints that compile into fully constrained Fusion sketches on any plane (`XY`, `XZ`, `YZ`, or offset planes).
- **`cad_compiler.py`** — Declarative part and batch compiler (`extrude`, `holes`, `mirror`, `revolve`, `shell`, `draft`, `pocket`, `loft`, `fillet`, `chamfer` with `'xy'|'xz'|'yz'` plane shorthands), automatic coplanar extrude coalescing, viewport isolation (`isolate_viewport=True`), idempotent `replace=True` rebuilds with per-op rollback checkpoints, hardware anchoring, and joint rigging.
- **`cad_edit.py`** — Inspects mating stack-up, applies in-place parameter or timeline-node edits with delta timeline-hygiene checks, and runs scoped post-edit checks with atomic rollback.
- **`audit_design.py`** — Read-only auditor and fail-closed `audit_timeline_hygiene()` gate (blocking expanded groups, stranded orphans, coplanar duplicate sketch+extrudes, extruded circular fastener/CB holes, duplicate/excess local `ConstructionPlane`s, mirror-duplicate features, single-body cutter `CombineFeature` hacks, and Dirty feature-budget regressions), plus assembly interferences, hidden `KEEP_OUT`/`NO GO`/`CUTAWAY`/`FOV` intrusion checks, clearances, coaxial bolt alignment, and manufacturing DFM checks.
- **`cad_parity.py` + `cad_blueprint.py`** — Forensic snapshot extraction, compact 2D part digests with pre-clustered `extrude_clusters`/`hole_ops`, `spec_from_digest()` direct `compile_part()` spec bootstrapping, 7-layer parity verification with mtime packet caching, and locked-camera visual diff triptychs.
- **`_geom_math.py` + `_cg_render.py`** — Shared 3D math, anti-tamper fingerprinting, and native macOS CoreGraphics contact-sheet and difference-heatmap rendering (no external Python packages required).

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

2. Symlink the four skills and the safety hook into `~/.cursor/` (using symlinks means `git pull` updates everything automatically):

   ```bash
   mkdir -p ~/.cursor/skills ~/.cursor/hooks
   ln -s "$(pwd)/skills/fusion-cad-design" ~/.cursor/skills/fusion-cad-design
   ln -s "$(pwd)/skills/fusion-cad-edit" ~/.cursor/skills/fusion-cad-edit
   ln -s "$(pwd)/skills/fusion-cad-cleanup" ~/.cursor/skills/fusion-cad-cleanup
   ln -s "$(pwd)/skills/fusion-cad-review" ~/.cursor/skills/fusion-cad-review
   ln -s "$(pwd)/hooks/fusion-cad-guard.py" ~/.cursor/hooks/fusion-cad-guard.py
   ```

3. Register the safety hook in `~/.cursor/hooks.json`. If you do not have one yet, copy the included file:

   ```bash
   cp hooks.json ~/.cursor/hooks.json
   ```

   If you already have a `~/.cursor/hooks.json`, merge the `preToolUse` entry for `./hooks/fusion-cad-guard.py` (matcher: `fusion_mcp_execute`) into it.

4. Restart or reload Cursor so it loads the skills and hook.

If you ever want to disable the safety hook temporarily without uninstalling it, remove or comment out the `fusion-cad-guard.py` entry in `~/.cursor/hooks.json`.

---

## Running the offline tests

All **141** pure-Python unit tests run without Autodesk Fusion open and verify the safety hook, engineering brief validation, timeline hygiene rules, interference and keep-out classification, surgical editing, declarative compilation, 7-layer parity logic, parallel Hausdorff & CoreGraphics heatmap rendering, 2D profile math, prompt token budgets, and doc-to-code signature contracts:

```bash
python3 -m unittest discover -s skills/fusion-cad-design/tests -v
```

## Notes and limits

- **Strict manufacturing review by default:** `fusion-cad-review` enforces conservative textbook DFM rules (minimum FDM wall thicknesses, bridge spans, blind-hole margins, fastener clearances). If you are recreating or editing a part you have already printed and proven, treat review flags as engineering trade-offs and tell the agent which ones to keep or waive.
- **No automatic saves:** By design, the safety gate asks for explicit confirmation before saving or closing your Fusion document so you can inspect or undo changes first.
- **Offline test scope:** The unit tests verify the safety gate, auditor rules, edit engine, parity logic, and 2D math offline using Fusion fakes, not Fusion's live B-Rep kernel itself.

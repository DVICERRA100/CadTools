# Autodesk Fusion CAD Suite — Engineering Guide

> **Plain-English reference for Mechanical Engineers.**  
> Explains how these 4 Autodesk Fusion workflows automatically enforce **clean CAD hygiene**, **7-layer geometric parity**, **true parametric intent**, and **fast turnaround** — without relying on memory or trust.

---

## 1. The 4 CAD Workflows

```mermaid
flowchart LR
    N["New Concept"] --> D["fusion-cad-design<br/>Build from Scratch"]
    M["Messy Prototype"] --> C["fusion-cad-cleanup<br/>Re-Master & Match 1:1"]
    T["Existing Clean CAD"] --> E["fusion-cad-edit<br/>Surgical Edit"]
    A["Finished Model"] --> R["fusion-cad-review<br/>Independent Sign-Off"]
```

| Workflow | When to Use It | Guide |
|---|---|---|
| **`fusion-cad-design`** | Design a new parametric part or assembly from scratch | *(this page)* |
| **`fusion-cad-cleanup`** | Rebuild a messy prototype into a clean parametric assembly that matches the original | [Cleanup Guide →](../fusion-cad-cleanup/README.md) |
| **`fusion-cad-edit`** | Change a dimension, hole, or feature cleanly at its source with zero timeline bloat | [Edit Guide →](../fusion-cad-edit/README.md) |
| **`fusion-cad-review`** | Run an independent, read-only Principal Engineer audit before saving or release | [Review Guide →](../fusion-cad-review/README.md) |

---

## 2. How Quality Is Enforced (4 Automatic Gates)

Rules written only as advice eventually get skipped under time pressure. Every core engineering standard is enforced at **four automatic gates**:

```mermaid
flowchart LR
    G1["Gate 1<br/>Pre-Flight Check"] --> G2["Gate 2<br/>Build Guardrails"]
    G2 --> G3["Gate 3<br/>Live CAD Audit"]
    G3 --> G4["Gate 4<br/>Independent Sign-Off"]
```

| Gate | When It Runs | What It Stops Automatically |
|---|---|---|
| **1. Pre-Flight Check** | Before touching Fusion | Direct-modeling shortcuts (`BaseFeature`, `Delete Face`, `Offset Faces`, `Move` snapshots), hand-modeled standard fasteners (`HYGIENE_HAND_MODELED_FASTENER`), raw face-ID names (`_F71`), micro-fillet hacks (`< 0.05 mm`), and unsafe chamfers that hang Fusion. |
| **2. Build Guardrails** | During modeling | Endless retry loops (hard cap: **3 refinement rounds/part**), double-queued commands after a Fusion timeout, and any accidental edit to the original "Dirty" file. |
| **3. Live CAD Audit** | After assembly build | Collisions inside sub-assemblies, dead or mis-wired parameters, wrong material densities, missing joints, and geometry drift across **7 parity layers**. |
| **4. Independent Sign-Off** | Before saving / finishing | Saving a failing design or claiming `PASS` without a fresh, independent read-only review. |

---

## 3. CAD Hygiene Enforcement

A finished file should look like a senior mechanical engineer built it by hand — structured, editable, and predictable.

### 3.1 Clean Assembly Tree (Rule #1)

```mermaid
flowchart TD
    ROOT["Root Assembly<br/>(0 loose bodies, 0 sketches)"]
    ROOT --> BASE["Chassis<br/>(Sole Grounded Base)"]
    ROOT --> SUB["Functional Sub-Assemblies<br/>(e.g., Handle, Battery Bay)"]
    ROOT --> HW["Purchased Hardware<br/>(Linked Cloud COTS)"]
    SUB --> INST["Identical Parts Instanced<br/>(Part:1, Part:2)"]
```

### 3.2 Clean Chronological Timeline

```mermaid
flowchart LR
    T1["1. Master<br/>Datums"] --> T2["2. Sub-<br/>Assemblies"] --> T3["3. Custom<br/>Parts"] --> T4["4. Purchased<br/>Hardware"] --> T5["5. Static<br/>Fasteners"] --> T6["6. Named<br/>Joints"]
```

- **All custom parts come before Purchased Hardware and Joints** — never tacked onto the end of the timeline.
- **Every timeline group is collapsed**, Title Case, and free of red/yellow feature errors.
- **Exactly 1 grounded base** in the assembly; custom parts use explicit named `AsBuiltJoint`s, while `RigidGroup` is reserved strictly for static fasteners/hardware.

### 3.3 Parametric & Mechanical Hygiene Checks

```mermaid
flowchart LR
    SK["Sketches & Planes<br/>• 0 non-origin Fix locks<br/>• ≤ 3 local planes / part<br/>• Shared Master Datums"]
    FX["True Parametrics<br/>• Every custom part uses fx<br/>• Role-matched params<br/>• Live ±5% bump test"]
    ME["Physical Realism<br/>• Calibrated density (±2%)<br/>• No default Steel<br/>• Full sub-assembly clash check"]
    SK --- FX --- ME
```

- **Live ±5% Parameter Stress Test:** Every user parameter is varied **one at a time** to verify clean rebuilds and real geometric movement. Dead knobs or parameters cutting open air fail automatically.
- **Semantic Role Check:** A fillet parameter cannot silently drive a plate thickness, and a wall-thickness parameter cannot drive a chamfer.
- **No Hidden Sub-Assembly Crashes & Fast AABB Filtering:** Interference detection unwraps organizational sub-assemblies so custom↔custom, custom↔hardware, and hardware↔hardware collisions are caught, while 3D AABB pre-filtering and intra-baseline COTS pair skipping keep dense PCB assemblies fast.
- **Mechatronics Topology, Open-Spine Default & Fail-Closed COTS Shifts:** Multi-board builds map PCB connectors (`J*`/`CN*`/`USB`/`MT*`), plug access vectors, harness corridors, and `enclosure_role` (`"spine" | "cover" | "integrated"`) up front, validate a Stage 1 massing shot before full compile, and reposition COTS sub-assemblies via `shift_cots_assembly()` with recursive descendant drift (`±0.05 mm`) and mirror-symmetry checks.
- **Native Linked Fasteners & Stack-Up Mechanics:** Available hub `Standard Components` are inspected first via `list_cached_fasteners()` / `find_standard_fasteners()` and inserted via `insert_standard_fastener()` (uncached sizes go into `brief["bom_hardware"]` instead of silently downsizing). Hand-modeled catalog fasteners and unwaived external `≤ M12` threads fail automatically, and `audit_fastener_stackup()` verifies perpendicular planar head bearing seats (`|dot(n, axis)| >= 0.99`), `>= 0.50 mm` radial bearing ledges (or washers), `>= 1.0× D` thread engagement, and zero PCB shank terminations.
- **Brownfield Baseline Scoping:** Declaring `baseline_tl_end` and `baseline_occurrences` in `DesignBrief` partitions `new_design_fail_reasons` from pre-existing `baseline_cots_findings` so untouched legacy items do not poison new-part compile gates.

---

## 4. 7-Layer Geometric Parity (For Cleanups)

When re-mastering an existing prototype, the clean assembly is measured against the untouched original across **7 independent layers** plus a locked-camera visual comparison:

```mermaid
flowchart TD
    subgraph Geo["Geometry & Mass"]
        L1["1. Solid Volume & Surface<br/>≤ 0.01% XOR error"]
        L3["3. Body Conservation<br/>Exact 1:1 body count"]
        L4["4. Density & Threads<br/>Mass density within ±2%"]
    end

    subgraph Fit["Hardware, Fit & Motion"]
        L2["2. Hardware Pose<br/>≤ 0.1 mm / 0.1°<br/>(≤ 0.15 mm child drift)"]
        L5["5. Clearances & Clashes<br/>0 new collisions"]
        L6["6. Coaxial Stacks<br/>0 misaligned bores"]
        L7["7. Joints & Kinematics<br/>5-pose sweep + rigid pairs"]
    end

    V["Visual Diff Triptych<br/>4 locked views:<br/>Original | Clean | Magenta Diff"]

    Geo --> V
    Fit --> V
```

| Guardrail | What It Prevents |
|---|---|
| **Volume-Conservation Math Check (Layer 1)** | Prevents silent Fusion Boolean kernel drops from faking `0.00%` error when volume actually changed. |
| **Deep Hardware Sub-Part Check (Layer 2)** | Catches shifted internal parts inside linked hardware assemblies (e.g., a moved switch or plunger) up to `0.15 mm`. |
| **Interference Growth Limit (Layer 5)** | Blocks any brand-new solid collision and rejects any pre-existing overlap that grew by `> 10% + 0.02 mm³`. |
| **Joint-Preservation Check (Layer 7)** | Blocks collapsing an entire assembly's named joints into a single monolithic `RigidGroup`. |

---

## 5. Speed & Anti-Stall Architecture

Fast turnaround comes from **stopping dead-end paths immediately** instead of grinding on broken geometry or hanging Fusion:

### 5.1 Fast-Path & Early Bailout Flow

```mermaid
flowchart TD
    IN["1-Shot Read of Original (~30 s)"] --> DRAFT["Setup Sub-Assemblies +<br/>Auto-Draft Parts"]
    DRAFT --> GATE{"Check Each Part"}
    GATE -->|"≤ 0.01% error"| PASS["Done Immediately<br/>(0 extra rounds)"]
    GATE -->|"Close<br/>(≤ 10% err, ≤ 25 faces)"| TUNE["Targeted Refinement<br/>(Hard Cap: 3 Rounds)"]
    GATE -->|"Poor Draft<br/>(> 10% err or > 25 faces)"| BAIL["Bail Out Immediately:<br/>Model Cleanly from Scratch"]
    TUNE --> GATE
    BAIL --> GATE
    PASS --> END["1-Shot Hardware, Joints<br/>& Full Sign-Off (~14 s)"]
```

### 5.2 Fusion Stability Protections

```mermaid
flowchart LR
    S1["Unsafe Blend Chamfers<br/>Blocked before Fusion<br/>(prevents 100% CPU hang)"]
    S2["Timeout Lockout<br/>Blocks stacked calls<br/>until Fusion CPU is idle"]
    S3["15 s Comparison Cap<br/>Slow Booleans fall back<br/>to surface sampling"]
    S4["Mirrored Hardware Tag<br/>Auto-tagged at creation<br/>(prevents 22 GB RAM stalls)"]
```

---

<details>
<summary><strong>Under the Hood (Maintainer Reference & Offline Test Suite)</strong></summary>

- **6 Automatic Lifecycle Hooks (`~/.cursor/hooks/` + shared `_hook_common.py`):**
  - `fusion-cad-guard.py` (`preToolUse`, fail-closed, supports `CallDynamicTool`) — blocks banned APIs, unsafe blend chamfers, wrong SDK argument counts across split modules, `verify=False`, `strict_hygiene=False`, `>200`-line inline scripts, `readOnly` document-taint mutations, saving failing models, per-part compile retry loops (excluding untouched-baseline timeline noise), and stacked mutating or `readOnly` calls while Fusion CPU is pegged after a timeout.
  - `cad-round-budget.py` (`subagentStart`) — enforces the 3-round refinement cap per part with per-conversation file-locked counters.
  - `cad-timeout-guard.py` (`postToolUseFailure`) — writes the timeout lock (with `read_only` metadata) when Fusion fails to respond.
  - `cad-telemetry.py` (`postToolUse`) — records parent and worker tool calls, `read_only` status, and per-part compile attempts for failure diagnostics.
  - `cad-after-edit-test.py` (`afterFileEdit`) — auto-runs targeted unit tests after any edit to toolchain scripts or hooks.
  - `cad-verdict-gate.py` (`stop`) — blocks false `PASS` claims and enforces fail-closed `clean_fingerprint` matching against independent Mode 1 or Mode 2 `review_signoff.json` (with automatic single custom part exemption).
- **Shared Engine (`fusion-cad-design/scripts/`):**
  - Core facades and helpers: `cad_sdk.py` (`_sdk_signoff.py`, `_sdk_blends.py` — including `shift_cots_assembly()`, `list_cached_fasteners()`, `verify_assembly_signoff()`, and `render_signoff_sheets()`), `audit_design.py` (`_audit_hygiene.py`, `_audit_report.py` — including `audit_fastener_stackup()`, baseline scoping, and AABB interference pre-filtering), `cad_parity.py` (`_parity_math.py`, `_parity_triptych.py`), `shape2d.py` (`_shape2d_geom.py`), `cad_compiler.py`, `cad_blueprint.py` (offline escape-fn arity, `operation`, `holes`, and midplane validation), `cad_edit.py`, `cad_cleanup.py`, `_geom_math.py`, `_cg_render.py`, `_part_visuals.py`.
  - Telemetry & guard tooling: `mcp_failure_report.py`, `retry_state.py`, `fusion_api_index.py`.
- **Run full offline self-test (373 unit tests, ~9.5 seconds, zero warnings, no Fusion needed):**
  ```bash
  python3 -W error -m unittest discover -s ~/.cursor/skills/fusion-cad-design/tests -p "test_*.py" -v
  ```

</details>

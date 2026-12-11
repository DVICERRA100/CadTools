# `fusion-cad-edit` — Surgical CAD Edit Guide

> Makes targeted changes to an existing parametric Fusion design **at the original upstream feature or parameter** — zero tail patches, zero timeline bloat, and full mating stack-up awareness.  
> For shared hygiene and stability guardrails, see the **[Main Engineering Guide](../fusion-cad-design/README.md)**.

---

## 1. The 3-Tier Surgical Edit Ladder

Always change a model at the **lowest tier possible** — never tack an extra `Extrude`, `Move Face`, or `Offset Faces` onto the end of the timeline to cover up an upstream dimension.

```mermaid
flowchart TD
    I["Step 1: Read-Only Inspection<br/>Locate driving parameter, feature & mating neighbors"] --> B{"Clean Parametric<br/>Source?"}
    B -->|"Messy / Direct Model"| H1["Hand off to fusion-cad-cleanup"]
    B -->|"Linked Cloud COTS"| H2["Edit source COTS file<br/>(never break link)"]
    B -->|"Yes"| T1{"Dimension / Offset /<br/>Diameter Change?"}

    T1 -->|"Yes (~90% of edits)"| E1["Tier 1: Update User Parameter<br/>0 rollback · 0 new timeline features"]
    T1 -->|"No"| T2{"Sketch, Extent, or<br/>Edge-Set Change?"}
    T2 -->|"Yes"| E2["Tier 2: Edit Feature at Its Node<br/>Roll back to feature · 0 new timeline features"]
    T2 -->|"No"| E3["Tier 3: Add Feature Inside Part Group<br/>Explicit, scoped timeline addition"]

    E1 & E2 & E3 --> V["Step 2: Inline Verification<br/>Timeline health · Collisions · Clearances · Visual check"]
```

---

## 2. Mating Stack-Up Protection

Before thickening a wall, shifting a boss, or changing a hole depth, the edit workflow checks every mating neighbor along the affected axis:

```mermaid
flowchart LR
    S1["Open Air on One Side<br/>Grow into air<br/>(keep mating face fixed)"]
    S2["Shared Parameter /<br/>Datum Plane<br/>Auto-propagate together"]
    S3["Sandwiched or<br/>Grounded Frame<br/>Ask Engineer before mutating"]
    S4["Fixed-Depth Holes<br/>Ensure thicker wall never<br/>blinds a through-hole"]
```

---

## 3. Enforced Edit Hygiene

- **Zero-Bloat Check:** Every edit verifies the exact timeline **leaf** delta (`0` new features for Tier 1 and Tier 2, even inside collapsed `TimelineGroup`s), preserves pre-edit tail features on mid-timeline rollback, and keeps all timeline groups collapsed and warning-free.
- **Deep Stack-Up Discovery:** Walks ancestor assembly contexts up to root so mating neighbors at nesting depth >= 2 are checked alongside direct siblings.
- **Preserves `fx` Expressions:** Never overwrites a parametric formula with a hardcoded number.
- **Same Safety Locks:** Protected by the same pre-flight guard (no `Move` snapshots, no unsafe blend chamfers, no stacked timeout calls) as the full CAD suite.

---

<details>
<summary><strong>Under the Hood (Self-Test Command)</strong></summary>

```bash
python3 -m unittest discover -s ~/.cursor/skills/fusion-cad-design/tests -p "test_cad_edit.py" -v
```

</details>

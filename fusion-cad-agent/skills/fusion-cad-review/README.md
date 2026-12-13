# `fusion-cad-review` — Independent Design Sign-Off Guide

> An **independent, adversarial, 100% read-only** Principal Engineer audit of an Autodesk Fusion assembly.  
> The agent that built the CAD cannot grade its own homework — a clean build cannot finalize `PASS` without this independent sign-off.  
> For shared standards, see the **[Main Engineering Guide](../fusion-cad-design/README.md)**.

---

## 1. Evidence-First Review Flow

```mermaid
flowchart TD
    IN["Inputs: Audit Report + Views<br/>(+ 3x4 Visual Diff for Cleanups)"] --> G{"Automated Audit<br/>Already FAIL?"}
    G -->|"Yes"| FF["Immediate FAIL<br/>(0 Fusion calls wasted)"]
    G -->|"PASS"| A["Turn 1: Full Evidence Audit<br/>• Check data freshness<br/>• Challenge every waiver<br/>• Verify margins, params & motion<br/>• Inspect diff renders visually"]
    A --> Q{"Unproven Suspicion<br/>Remaining?"}
    Q -->|"No"| OUT["Write Independent Sign-Off<br/>PASS (CLEAN) or FAIL"]
    Q -->|"Yes"| SC["Turn 2: ≤ 2 Targeted<br/>Read-Only Spot-Checks"]
    SC --> OUT
    OUT --> GATE["Final Stop Gate<br/>Confirms honest verdict & fresh review"]
```

---

## 2. Four Audit Vectors Checked Every Time

```mermaid
flowchart LR
    V1["1. Parity & Honesty<br/>Fresh data · ≤ 0.01% XOR<br/>No unjustified waivers"]
    V2["2. Mechanical & DFM<br/>0 collisions · Clear motion<br/>Bearing fits · Keep-outs"]
    V3["3. Parametric Depth<br/>0 dead knobs · Valid roles<br/>Fully constrained sketches"]
    V4["4. Tree & Timeline<br/>Rule #1 · 1 grounded base<br/>Custom parts before COTS"]
```

### Automatic `FAIL` Triggers

| Category | Any Single Item Below Forces `FAIL` |
|---|---|
| **Parity & Honesty** | Any failing parity layer; stale or mismatched audit vs. parity data; unwaived volume error `> 0.01%`; shifted hardware sub-part (`> 0.15 mm`); brand-new or grown collision; unjustified waiver. |
| **Mechanical, Serviceability & DFM** | Any solid or fastener collision; blocked PCB connectors (`J*`/`CN*`/`USB`/ZIF latches, power plugs, CAN) or obstructed harness corridors on an open spine; COTS sub-assembly child drift (`> 0.05 mm`) or mirror asymmetry after repositioning; non-planar bolt bearing seats (e.g., pointed V-gables), `< 0.50 mm` radial head bearing ledge without a washer, `< 1.0× D` thread engagement, or screw shanks terminating inside a PCB; unwaived hand-modeled standard fasteners (`hand_modeled_fasteners` or unwaived external `≤ M12` threads instead of linked `Standard Components`); unwaived DFM failure; down-facing FDM fillets; over-constrained double-captured 2-bearing shafts; intrusion into `KEEP_OUT` / `NO GO` / `FOV` envelopes (even if hidden); skipped motion sweep on a moving mechanism; default `Steel` or wrong material density. |
| **Parametric Depth** | Any dead or air-cutting user parameter; mis-wired parameter role (e.g., fillet param driving plate thickness); custom part with zero `fx` links; unconstrained sketches or non-origin `Fix` locks. |
| **Tree & Timeline** | Loose bodies at root; expanded or unhealthy timeline groups; custom parts placed after Purchased Hardware or Joints; `> 1` grounded base; `> 3` local construction planes per part; raw `_F##` face-ID names; banned direct-edit features or `Position Snapshot`s. |

---

## 3. Enforced Handoff Gate

```mermaid
flowchart LR
    B["Automated Sign-Off<br/>Verdict"] -->|"FAIL"| H1["Save Blocked ·<br/>Summary Must State FAIL"]
    B -->|"PASS"| H2{"Fresh Independent<br/>Review Exists?"}
    H2 -->|"No"| H3["Finalize Blocked<br/>(Must Run Review First)"]
    H2 -->|"Yes"| H4["Approved for Delivery"]
```

---

<details>
<summary><strong>Under the Hood (Hook Coupling)</strong></summary>

- Enforced by `~/.cursor/hooks/cad-verdict-gate.py` (`stop` hook) and `~/.cursor/hooks/fusion-cad-guard.py` (`preToolUse` save gate). Mode 2/greenfield bundles (`/tmp/cad_parity_baseline/signoff_bundle.json`) bind strictly to `/tmp/cad_parity_baseline/review_signoff.json`, and Mode 1 cleanup reports (`/tmp/cad_cleanup/cleanup_report.json`) bind strictly to `/tmp/cad_cleanup/review_signoff.json`, requiring an exact non-empty `clean_fingerprint` match (single custom part builds with no COTS, parity packet, or moving joints are automatically exempt).

</details>

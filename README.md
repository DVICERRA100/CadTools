# CadTools

Standalone tools for mechanical design, reverse engineering, 3D printing prep, and AI-assisted modeling in **Autodesk Fusion**.

Each directory is an independent project with its own setup, documentation, and test suite — install only the ones you need.

```mermaid
flowchart LR
    M["STL / OBJ / 3MF Mesh"] --> MS["mesh-to-solid/<br/>Convert prismatic meshes<br/>to exact parametric B-Rep"]
    C["Design, edit, clean up,<br/>or audit in Cursor"] --> FA["fusion-cad-agent/<br/>Guarded AI CAD workflows<br/>+ 7-layer parity + review"]
    MS --> F["Autodesk Fusion<br/>Parametric Assembly"]
    FA --> F
    F --> PP["print-prep-tools/<br/>Mirror check, isolate, paint,<br/>batch 3MF export to slicer"]
```

---

## Tools

### 1. [fusion-cad-agent/](fusion-cad-agent/) — AI CAD Modeling, Cleanup & Review Toolkit for Cursor + Fusion MCP

Turns brittle ad-hoc AI CAD scripting into executable engineering guardrails for **Cursor + Autodesk Fusion MCP**:

- **Four dedicated Cursor workflows** — `fusion-cad-design` (greenfield parametric parts & assemblies), `fusion-cad-edit` (surgical in-place edits with mating stack-up checks and zero timeline bloat), `fusion-cad-cleanup` (dual-document re-mastering with 7-layer B-Rep XOR parity proof), and `fusion-cad-review` (independent, read-only sign-off review).
- **Fail-closed pre-execution safety gate (`fusion-cad-guard.py`)** — blocks unsafe shortcuts (`DeleteFace`, pinned moving parts, raw feature/plane/combine/timeline-group mutations, raw sketch sprawl, `check_hygiene=False` bypasses, raw unitless floats, missing document tab locks, unauthorized saves/closes, >65-line inline scripts, and >300-line job scripts) *before* Fusion executes them.
- **Declarative CAD engine (`cad_sdk.py` + `cad_compiler.py` + `shape2d.py`)** — 0-DOF minimal-constraint sketch profiles on any plane, declarative `compile_part()` specs (`extrude`, `holes`, `mirror`, `revolve`, `shell`, `draft`, `pocket`, `loft`, `fillet`, `chamfer`) with auto-coalescing, viewport isolation, and idempotent `replace=True` rebuilds, `spec_from_digest()` blueprint bootstrapping, surface thicken/combine/remove, ISO threads, 360° motion sweeps, live parameter stress tests, and native macOS CoreGraphics contact sheets and visual diff heatmaps.
- **Read-only auditor & timeline hygiene gate (`audit_design.py`)** — fails closed on expanded groups, stranded orphans, coplanar duplicate cuts, extruded circular fastener holes, local `ConstructionPlane` spam, asymmetric mirror duplicates, single-body cutter `CombineFeature` hacks, hidden `KEEP_OUT`/`NO GO`/`FOV` intrusions, interferences, clearances, coaxial bolt alignment, and process-specific DFM rules, backed by **141** offline unit tests.

- **Needs:** Autodesk Fusion, Cursor, Autodesk Fusion MCP server, and Python 3.
- **Start here:** [fusion-cad-agent/README.md](fusion-cad-agent/README.md)

---

### 2. [print-prep-tools/](print-prep-tools/) — Safe-by-Default Fusion Add-In for 3D Printing Workflows

Built for multi-level robot and mechanism assemblies where you frequently switch between reviewing the full assembly and exporting only the 3D-printed parts to a slicer. No command ever auto-saves your design, linked source documents stay untouched unless explicitly confirmed, and visibility changes keep exact per-document rollback snapshots.

Adds a **Print Prep Tools** panel inside Fusion's **Design → SOLID** toolbar:

- **Isolate Prints** — toggle visibility down to printed bodies only, then restore your exact prior view state.
- **Show Placeholders** — toggle massless reference, FOV cone, Air, and keep-out bodies on or off.
- **Paint Prints White** — preview and apply a uniform flat appearance to printed bodies for clean inspection renders.
- **Export Prints (3MF)** — batch-export one `.3mf` per unique printed body with optional single-launch hand-off to Bambu Studio (or another slicer).
- **Mirror Check** — read-only comparison of an assembly against its mirrored copy (body counts, materials, appearances, per-component mass, and mirrored placement/orientation).

- **Needs:** Autodesk Fusion (macOS or Windows).
- **Start here:** [print-prep-tools/README.md](print-prep-tools/README.md)

---

### 3. [mesh-to-solid/](mesh-to-solid/) — Prismatic Mesh to Exact Solid Fusion Add-In

Converts triangle, quad, or n-gon meshes of prismatic CAD parts (`STL`, `OBJ`, `3MF`) back into editable B-Rep solid bodies composed of analytic planes, cylinders, cones, spheres, tori, ruled chamfer strips, and NURBS faces — instead of faceted mesh conversions:

- **Dual coarse/fine segmentation pipelines** with axis regularization and surface cleanup.
- **Parametric blend recovery** that detects fillets and chamfers and rebuilds them as editable Fusion features driven by shared user parameters (in Parametric designs), with automatic retry and fallback.
- **Built-in accuracy reporting** measuring volume error and bidirectional surface deviation (`Mesh → Body` and `Body → Mesh`) on every run.

- **Needs:** Autodesk Fusion and Python 3 (for one-time NumPy vendoring and tests).
- **Start here:** [mesh-to-solid/README.md](mesh-to-solid/README.md) (see [Limits & Troubleshooting](mesh-to-solid/README.md#limits--troubleshooting) for current scope).

---

## Quick Comparison

| Project | Type | Runs in | Setup | Tests |
| --- | --- | --- | --- | --- |
| [fusion-cad-agent/](fusion-cad-agent/) | Cursor skills, Python SDK, AST guard hook | Cursor + Fusion MCP | [Setup](fusion-cad-agent/README.md#setup) | `python3 -m unittest discover -s skills/fusion-cad-design/tests -v` |
| [print-prep-tools/](print-prep-tools/) | Fusion add-in | Autodesk Fusion | [Setup](print-prep-tools/README.md#setup) | `python3 -m unittest discover -s tests -v` |
| [mesh-to-solid/](mesh-to-solid/) | Fusion add-in + Python fitting core | Autodesk Fusion | [Setup](mesh-to-solid/README.md#setup) | `.venv/bin/pytest` (from `core/`) |

Run each project's setup and test commands from inside its own folder.

## License

`mesh-to-solid` is MIT licensed ([mesh-to-solid/LICENSE](mesh-to-solid/LICENSE)). `print-prep-tools` and `fusion-cad-agent` do not have a license file yet.

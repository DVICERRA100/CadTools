# CadTools

Standalone tools for mechanical design, 3D printing prep, and AI-assisted modeling in Autodesk Fusion.

Each folder is an independent project with its own setup, docs, and tests—you only need to install
the one(s) you want.

## Tools

### 1. [fusion-cad-agent/](fusion-cad-agent/) — AI CAD Modeling & Review Toolkit for Cursor + Fusion MCP
If you use Cursor with the Autodesk Fusion MCP server to build or modify CAD models, raw AI-written
Fusion scripts tend to leave unconstrained sketches, broken timelines, accidental overlaps, or edits
applied to the wrong open tab.

`fusion-cad-agent` turns those failure modes into code-enforced checks:
- **Guarded Python SDK (`cad_sdk.py`)** that replaces brittle raw Fusion API calls with verified
  modeling helpers (sketches, extrudes, holes, fillets/chamfers, joints, clearances, multi-view
  screenshots, and automatic parameter stress tests).
- **Pre-execution AST guard hook (`fusion-cad-guard.py`)** that catches banned shortcuts (like
  `DeleteFace`, `isFixed = True`, unsanctioned saves, or missing active-document checks) *before* a
  script runs in Fusion.
- **Read-only design auditor (`audit_design.py`)** that checks timeline health, solid interferences
  across the assembly, sketch constraints, unused parameters, and grounding in one shot.
- **Four dedicated skills (`fusion-cad-design`, `fusion-cad-edit`, `fusion-cad-cleanup`, and
  `fusion-cad-review`)** so one agent can design, edit, or clean up cleanly while a separate
  read-only agent audits clearances, wall thicknesses, and DFM before you print or machine.

- **Needs:** Autodesk Fusion, Cursor, and the Autodesk Fusion MCP server.
- **Start here:** [fusion-cad-agent/README.md](fusion-cad-agent/README.md)

---

### 2. [print-prep-tools/](print-prep-tools/) — Fusion Add-In for 3D Printing Workflows
Built for multi-part robot and mechanism assemblies where you constantly switch between inspecting
the full assembly and exporting just the printed parts to a slicer.

Adds a **Print Prep Tools** panel directly inside Fusion's Design workspace:
- **Isolate Prints** — toggle visibility down to only printed bodies, then restore your exact
  previous view state.
- **Show Placeholders** — toggle reference/keep-out/FOV placeholder bodies on or off.
- **Paint Prints White** — preview and apply a clean uniform appearance to printed bodies.
- **Export Prints (3MF)** — batch-export one 3MF per unique printed body and optionally hand them
  straight to Bambu Studio (or another slicer).
- **Mirror Check** — read-only comparison between a left/right assembly and its mirror (body counts,
  materials, mass, and placement).

- **Needs:** Autodesk Fusion (macOS or Windows).
- **Start here:** [print-prep-tools/README.md](print-prep-tools/README.md)

---

### 3. [mesh-to-solid/](mesh-to-solid/) — Prismatic Mesh to Exact Solid Fusion Add-In
Converts triangle meshes exported from CAD (STL/OBJ/3MF) back into real editable B-Rep solids with
exact planes, cylinders, cones, spheres, tori, fillets, and chamfers—without turning every curved
surface into faceted triangles.

- **Needs:** Autodesk Fusion + Python 3 (for one-time setup).
- **Start here:** [mesh-to-solid/README.md](mesh-to-solid/README.md) (see [Limits](mesh-to-solid/README.md#limits) for current scope).

---

## Quick Comparison

| Project | Type | Runs in | Tests |
| --- | --- | --- | --- |
| [fusion-cad-agent/](fusion-cad-agent/) | Cursor skills, Python SDK, AST hook | Cursor + Fusion MCP | `python3 -m unittest discover -s skills/fusion-cad-design/tests -v` |
| [print-prep-tools/](print-prep-tools/) | Fusion add-in | Autodesk Fusion | `python3 -m unittest discover -s tests -v` |
| [mesh-to-solid/](mesh-to-solid/) | Fusion add-in + Python core | Autodesk Fusion | `.venv/bin/pytest` (from `core/`) |

Run each project's setup and test commands from inside its own folder.

## License

`mesh-to-solid` is MIT licensed ([mesh-to-solid/LICENSE](mesh-to-solid/LICENSE)). `print-prep-tools`
and `fusion-cad-agent` do not have a license file yet.

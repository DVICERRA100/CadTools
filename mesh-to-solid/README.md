# Mesh to Solid (Prismatic)

An open-source Autodesk Fusion add-in that converts meshes of prismatic CAD parts (STL, OBJ, 3MF —
triangles, quads, or n-gons) into exact B-rep solid bodies made of analytic planes, cylinders,
cones, spheres, tori, ruled chamfer strips, and NURBS faces — with editable fillet and chamfer
features driven by Fusion user parameters.

## Setup

Create the core test environment (Python 3 + NumPy + pytest):

```bash
cd mesh-to-solid/core && python3 -m venv .venv && .venv/bin/pip install -e '.[test]'
```

From `mesh-to-solid/`, vendor NumPy into the add-in once (Fusion's bundled Python does not include
NumPy):

```bash
core/.venv/bin/python tools/vendor_numpy.py
```

In Autodesk Fusion:
1. Open **Utilities → Add-Ins → Scripts and Add-Ins**.
2. Switch to the **Add-Ins** tab, click **+**, and select `addin/PrismaticMeshToSolid`.
3. Click **Run** (optionally check **Run on Startup**).

## Use

A **Mesh to Solid (Prismatic)** button appears under **Utilities → Add-Ins**.

1. Select a single mesh body belonging to the active design and click **OK**.
2. A cancellable progress dialog steps through the 7 conversion stages. Clicking **Cancel** rolls
   back any timeline features and deletes any unused user parameters created during the run.
3. On completion, the original mesh is hidden (lightbulb off), the solid is placed in the mesh's
   own component (grouped as a single **Mesh to Solid** timeline group in Parametric designs), and
   a summary dialog reports faces, edges, blends, volume error, and bidirectional surface accuracy.

## Pipeline Overview

```mermaid
flowchart TD
    A["1. Read Mesh<br/>Triangulate quads/n-gons,<br/>convert cm to mm, weld vertices"] --> B{"2. Fine Mesh?<br/>Curved facets fold <= 5 deg"}
    B -- "Fine export" --> C1["Strip Segmentation<br/>Read faces from strip spacing"]
    B -- "Coarse export" --> C2["Patch Segmentation<br/>Coplanar patches + curved growth"]
    C1 --> D["3. Regularize<br/>Snap parallel/coaxial axes,<br/>clean radii and cone angles"]
    C2 --> D
    D --> E{"4. Surface Cleanup"}
    E -- "Fine branch" --> F1["Patch Unbounded Faces<br/>Fit freeform patches where needed"]
    E -- "Coarse branch" --> F2["Coarse Refinement<br/>Ruled chamfers, freeform splits,<br/>sections, tiny-face absorb, symmetry, refit"]
    F1 --> G{"5. Design Mode?"}
    F2 --> G
    G -- "Parametric Design" --> H1["Detect Blends<br/>Measure fillets and chamfers,<br/>create shared user parameters"]
    G -- "Direct Design" --> H2["Keep Blends as Faces<br/>No timeline features"]
    H1 --> I["6. Build Sharp B-Rep + Blends<br/>Up to 3 retry rounds:<br/>BRepBodyDefinition -> Base Feature -> Blend Features"]
    H2 --> I
    I --> J{"Any blends refused<br/>by Fusion?"}
    J -- "Yes, rounds < 3" --> K["Undo round, keep refused<br/>blends as B-rep faces"]
    K --> I
    J -- "No, or round 3" --> L["7. Accuracy Check<br/>Bidirectional surface deviation<br/>Mesh -> Body and Body -> Mesh"]
```

## Quick Engineer's Guide

```mermaid
flowchart TD
    Q1{"What is your input mesh?"}
    Q1 -- "CAD export<br/>(STL / OBJ / 3MF)" --> Q2{"Active Fusion Design Mode?"}
    Q1 -- "Raw 3D scan<br/>(noisy / organic)" --> S1["Not recommended yet<br/>Expect excess faces or<br/>open surfaces"]
    Q2 -- "Parametric<br/>(Capture Design History)" --> P1["Base feature + editable<br/>Fillet/Chamfer features<br/>+ user parameters"]
    Q2 -- "Direct Modeling<br/>(No Design History)" --> P2["Single B-rep solid with<br/>blends built directly<br/>as B-rep faces"]
    P1 --> R1["Inspect Accuracy Report<br/>median / p95 / p99 / max"]
    P2 --> R1
    R1 --> R2{"Max deviation <= 0.05 mm<br/>and result is solid?"}
    R2 -- "Yes" --> OK["Ready for CAD edits,<br/>drawings, and CAM"]
    R2 -- "No" --> FIX["Check 'Faces above 0.050 mm'<br/>worst-faces list and<br/>'Rounds left sharp' notes"]
```

### Reading the Accuracy Report

- **Mesh → body surface (`median / p95 / p99 / max`)**: exact Euclidean distance from sampled input
  mesh vertices to the tessellated boundary faces of the resulting solid (never measuring to the
  solid interior, so capped blind holes or missing pockets are never masked as `0.0000 mm`).
- **Body → mesh (`median / p95 / p99 / max`)**: exact distance from sampled points on every built
  B-rep face back to the input mesh triangles. Catches untrimmed or runaway faces extending past the
  original part.
- **Faces above 0.050 mm**: ranked list of `#<face_index> (<surface_kind>, <max_mm>)` pinpointing
  exact faces that deviate more than `0.05 mm` from the mesh.
- **Rounds left sharp to re-add by hand**: on very fine meshes, tiny rounds under `0.25 mm` are
  intentionally left sharp and listed by radius so you can re-apply them cleanly in Fusion.

## How Each Stage Works

1. **Read & weld** (`_read_mesh`) — reads Fusion's `PolygonMesh` (triangles, quads split along the
   non-inverted / shorter diagonal, and general polygons via 2D ear clipping), converts centimetres to
   millimetres, and welds coincident vertices safely across spatial-cell boundaries.
2. **Segment** (`segment` / `segment_strips`) — CAD exporters place vertices directly on the true
   surfaces. Coarse exports group coplanar triangles into flat patches and grow curved faces
   (cylinders, cones, spheres) within tolerance; fine exports (curved facets folding `<= 5°`) read
   faces directly from strip spacing.
3. **Regularize** (`regularize`) — snaps nearly parallel normals/axes, coaxial cylinders/cones, and
   coplanar planes, and rounds radii to clean increments (`0.1 / 0.05 / 0.01 mm`) and cone angles to
   whole or half degrees only when every vertex still fits within tolerance.
4. **Surface cleanup** — coarse exports replace slivered chamfer strips with single ruled NURBS
   faces (`rule_strips`), split kinked regions into exact primitives or bicubic NURBS
   (`merge_freeform`), recover revolved/extruded profiles from cross-sections (`from_sections`),
   absorb micro-step slivers (`absorb_tiny_faces`), enforce mirror symmetry (`apply_intent`), patch
   unbounded faces (`patch_unbounded`), and refit every face to its final vertices (`refit`). Fine
   exports only run `patch_unbounded`.
5. **Blend detection** (`detect_blends`, Parametric designs only) — identifies constant-radius
   fillets and equal/two-distance chamfers, measures their sizes, groups matching sizes into shared
   Fusion user parameters (`fillet_r1`, `chamfer_d1`, ...), and records stacking order (`after`).
6. **Sharp B-rep & blend retry loop** (`sharp_topology`, `_definition`, `_blends`) — builds the
   sharp topology (lines, arcs, cubic NURBS intersections, analytic faces, and rational quadratic
   NURBS patches for tori) in a single `BRepBodyDefinition`, inserts it via a Base Feature
   (Parametric) or direct body (Direct), and replays fillet/chamfer features on the sharp edges. If
   Fusion refuses any blend, that round is undone and retried (up to `ROUNDS = 3`) with the refused
   blends baked directly into the B-rep as faces instead.
7. **Accuracy check** (`bidirectional_deviation`) — tessellates each built B-rep face and computes
   exact bidirectional point-to-triangle distances (accelerated by a 2-level Morton-ordered AABB
   hierarchy with exact Ericson 5.1.5 evaluation) against the original mesh, falling back to
   AABB-pruned per-face `measureMinimumDistance` if face tessellation is unavailable.

### Fixture Reference Results

| Part | Faces (original) | Edges: lines / arcs / splines | Volume vs mesh |
| --- | --- | --- | --- |
| Insert | 20 (18) | 9 / 21 / 0 | +0.07% |
| Upper Link | 115 (115) | 200 / 96 / 0 | +0.02% |
| Lower Link | 103 (103) | 160 / 78 / 10 | +0.04% |
| Motor Mount | 196 (292: 88 freeform pieces of 8 chamfers) | 240 / 171 / 97 | +0.10% |

All 8 of the Motor Mount's freeform chamfers convert into one ruled NURBS face each.

## Limits & Troubleshooting

| Symptom / Limitation | Cause | What to do |
| --- | --- | --- |
| **3D scans / noisy sculpted meshes** produce fragmented faces or open surfaces | Core assumes CAD-exported vertices lie close to true analytic surfaces | Use CAD exports (STL/OBJ/3MF); decimate/clean noisy scans externally before attempting conversion |
| **"External or inactive design" error** | Selected mesh lives in a linked/external component or background document tab | Open the source document directly or **Break Link** before running the add-in |
| **Blends built as faces instead of timeline features** | Design is in Direct Modeling mode, or Fusion's kernel refused the blend on the sharp edge | Enable **Capture Design History** for parametric features; check the summary for `kept as faces` or `refused by Fusion (left sharp)` |
| **Tiny rounds (`< 0.25 mm`) left sharp on fine meshes** | Strip segmentation intentionally leaves sub-`0.25 mm` rounds sharp for stability | Re-add those fillets manually in Fusion using the radii listed in the summary |
| **Result is `OPEN SURFACE (not a solid)`** | One or more trimmed loops failed to stitch cleanly in Fusion's B-rep builder | Inspect the `Fusion reported:` warnings and `Faces above 0.050 mm` list; use Fusion's **Surface → Stitch** or **Patch** on the reported faces |
| **`NumPy could not be imported` on add-in start** | NumPy has not been vendored for Fusion's exact Python minor version | Run `python3 tools/vendor_numpy.py --python-version <major.minor>` from `mesh-to-solid/` and restart the add-in |
| **Large meshes (100k–500k+ triangles) take minutes** | Segmentation and Fusion's own B-rep stitching scale with face/triangle count | Watch the progress dialog (you can click **Cancel** at any time with automatic rollback); prefer medium-refinement CAD exports when available |

## Exporting Test Fixtures

Source parts live in `fixtures/` as STEP files. To rebuild fixtures in Fusion:

1. Open **Utilities → Add-Ins → Scripts and Add-Ins**, click **+** next to *My Scripts*, and pick
   `tools/fixture_exporter`.
2. Select `fixture_exporter` and click **Run**.

For each solid in each `fixtures/*.step`, it writes `fixtures/<name>/` containing `part.json`
(ground-truth B-rep), `mesh_<refinement>.stl`, and `mesh_<refinement>.json` (`low`, `medium`,
`high`) inside throwaway documents that are closed without saving.

## Tests

Run the offline test suite (no Fusion required) from `mesh-to-solid/`:

```bash
cd core && .venv/bin/pytest
```

## Layout

| Path | What |
| --- | --- |
| `core/` | Pure Python + NumPy fitting core. Zero Fusion (`adsk`) imports; tested with pytest. All lengths in **millimetres**. |
| `addin/PrismaticMeshToSolid/` | Autodesk Fusion add-in. Converts Fusion centimetres to mm at the API boundary. |
| `tools/vendor_numpy.py` | Unpacks NumPy for Fusion's Python version into `addin/PrismaticMeshToSolid/lib/`. |
| `tools/fixture_exporter/` | Fusion script that builds ground-truth B-rep and multi-refinement mesh fixtures from `fixtures/*.step`. |
| `fixtures/` | Source STEP parts and exported test fixtures. |
| `docs/roadmap.md` | Planned follow-up work. |

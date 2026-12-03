# Mesh to Solid

An open-source Autodesk Fusion add-in that converts meshes of prismatic parts (STL/OBJ/3MF exports
of CAD models) into clean solid bodies: exact planes, cylinders, cones, spheres and tori, with real
fillets and chamfers.

Status: works on the STEP-derived test parts below. Very fine exports are newer: they build and look
right, but aren't exact yet. See [Limits](#limits).

## Setup

```bash
cd mesh-to-solid/core && python3 -m venv .venv && .venv/bin/pip install -e '.[test]'
```

From `mesh-to-solid/`: Fusion's Python has no numpy, so unpack it into the add-in once (any Python
with pip; `core/.venv` works):

```bash
core/.venv/bin/python tools/vendor_numpy.py
```

In Fusion: **Utilities → Add-Ins → Scripts and Add-Ins**, open the **Add-Ins** tab, click **+**,
pick `addin/PrismaticMeshToSolid`, then **Run**.

## Use

A **Mesh to Solid (Prismatic)** button appears under **Utilities → Add-Ins**. Pick a mesh body and
click OK; the solid is built in the mesh's component and a summary compares its volume with the
mesh's.

## Limits

Triangle meshes of CAD exports (not 3D scans yet). Large meshes work but take minutes: a
507k-triangle part takes about 2.5 minutes in the core plus Fusion's own build time.

Very fine exports (curved facets folding 5° or less) take a separate path that reads faces from the
spacing of the mesh's strips. On the one such part tested so far, a 507k-triangle frame, the solid's
bounding box matches the mesh to 0.01 mm, but about 8 mm of edges are still open. Fusion reads its
volume as +1.45% against the mesh, and measuring its facets along each axis gives -0.32% to +0.53%,
so neither figure is reliable yet. The build takes about 28 minutes. Rounds under 0.25 mm are left
sharp to re-add by hand, and the summary lists how many and their radii.

## How it works

1. **Segment** — the core splits the mesh into faces. CAD exporters put every vertex exactly on the
   true surface, so exactly coplanar triangles form flat patches, and neighbouring patches (under
   30° apart) join into one curved face while all their vertices fit one cylinder, cone or sphere.
   On the test parts this beats Fusion's *Generate Face Groups* (Accurate): 97.8–99.9% of triangles
   on the right face vs. 57.5–99.3%.
2. **Fit** — each face gets its exact surface from that fit, polished by least squares on all its
   vertices.
3. **Snap** — nearly parallel faces and axes share one exact direction (an axis or diagonal when
   that close), coaxial and coplanar faces share one axis or plane, radii round to 0.1/0.05/0.01 mm
   and cone angles to whole or half degrees. A snap is kept only if the face's vertices still fit it
   within 0.001% of the part size, so nothing is forced that the mesh doesn't support.
4. **Chamfer strips** — a chamfer along an edge on a slanted or curved wall isn't a cone, so CAD
   stores it as one freeform ruled strip, which segmentation cuts into slivers. Narrow smooth bands
   meeting their neighbours at chamfer-like angles are found; those whose pieces meet with small
   kinks (exact chamfer pieces join smoothly) are replaced by one ruled NURBS face spanning the
   strip's two long sides, kept only if it fits every vertex within 0.04% of the part size.
5. **Freeform areas** — smooth areas no plane, cylinder, cone or sphere fits (variable fillets,
   blends) come out of segmentation as many small slices that meet with slight kinks. Groups of such
   slices become one bicubic NURBS face each, parametrised over the base shape the area faces most
   squarely; a group that won't fit as one surface is halved. Faces too small to be design features
   (coordinate-rounding micro-steps) are absorbed into the neighbour they lie on.
6. **Topology** — the mesh already says which face touches which. Corners are where the neighbouring
   face changes along a boundary, snapped onto every surface that meets there; each edge is the
   exact intersection of its two surfaces, recognised as a line or circular arc or interpolated as a
   cubic NURBS. Straightness is judged on the mesh's own boundary vertices, which lie exactly on the
   true edge. Tangent faces (fillets, chamfers running round curves) need no special handling: their
   shared edge is just another curve.
7. **Build** — every face is first built on its own in Fusion's kernel; one it rejects is rebuilt
   another way (a fitted face falls back to its exact slices, an exact face to a NURBS patch over
   its own surface). Then Fusion assembles the vertices, edges and faces into a solid with
   `BRepBodyDefinition`, and the summary reports face and edge counts, volume against the mesh, the
   distance from mesh vertices to the result, and anything Fusion flagged.

| Part | Faces (original) | Edges: lines / arcs / splines | Volume vs mesh | Time |
| --- | --- | --- | --- | --- |
| Insert | 20 (18) | 9 / 21 / 0 | +0.07% | 26 s |
| Upper Link | 115 (115) | 200 / 96 / 0 | +0.02% | 8 s |
| Lower Link | 103 (103) | 160 / 78 / 10 | +0.04% | 4 s |
| Motor Mount | 196 (292: 88 freeform pieces of 8 chamfers) | 240 / 171 / 97 | +0.10% | 69 s |

All 8 of the Motor Mount's freeform chamfers come out as one ruled face each.

## Exporting fixtures

Source parts live in `fixtures/` as STEP files. To add one, export it from Fusion (or any CAD tool)
as STEP into that folder.

To rebuild the fixtures, in Fusion: **Utilities → Add-Ins → Scripts and Add-Ins**, click **+** next
to *My Scripts*, choose *Script or add-in from device*, and pick `tools/fixture_exporter` (one time
only). Then select it and click **Run**.

For each solid in each STEP file it writes `fixtures/<name>/` with the ground-truth B-rep
(`part.json`) and, for each STL refinement (low/medium/high), the STL plus a
`mesh_<refinement>.json` with vertices, triangles and face-group labels. Open designs are not
modified; the work happens in throwaway documents.

## Tests

From `mesh-to-solid/`:

```bash
cd core && .venv/bin/pytest
```

With Fusion's local MCP server on (**Preferences → General → API → Fusion MCP Server**), Claude Code
picks it up from `.mcp.json` at the repo root and can import fixture meshes, run the conversion and
inspect the result in Fusion directly.

## Layout

| Path | What |
| --- | --- |
| `core/` | Pure Python + numpy fitting core. No Fusion imports; tested with pytest. All lengths in **millimetres**. |
| `addin/PrismaticMeshToSolid/` | The Fusion add-in. Converts Fusion's centimetres to mm at the boundary. |
| `tools/vendor_numpy.py` | Unpacks numpy for Fusion's Python into the add-in's `lib/`. |
| `tools/fixture_exporter/` | Fusion script: builds test fixtures (mesh + face groups + ground-truth B-rep) from the STEP files in `fixtures/`. |
| `fixtures/` | Source parts (`*.step`) and the fixtures built from them. |
| `docs/roadmap.md` | Work planned after the fillet and chamfer features. |

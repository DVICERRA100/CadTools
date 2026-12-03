# Roadmap after fillet and chamfer features

Work to do once fillets and chamfers are rebuilt as Fusion features and pass
on the fixtures and the Frame. The items come from a review of ten open-source
mesh-to-CAD projects (October 2026). None of their code is copied: each item
is the technique only, written again in our own style.

Every item is done the same way:
- **Check:** the fixtures still have 0 face-group mistakes and build in Fusion
  with full parity; the Frame builds in Fusion as one sound solid with no
  worse volume, bounding box or deviation than before.
- **Commit:** one commit per item.

## 1. Check error in both directions

Today `convert._deviation` only measures from the mesh to the body. That
misses geometry the body adds, such as a torus or cone Fusion fails to trim
and so leaves whole (the cause of the Frame's +604% volume), or a spline that
bulges.

- Tessellate each face of the built body with Fusion's mesh calculator.
- Measure the distance from those points to the input triangles, in chunks.
- Report max, p95 and p99 in both directions, and name the worst faces.
- Point-to-triangle distance: write a vectorised closest-point-on-triangle
  (Ericson, *Real-Time Collision Detection* 5.1.5).
- Files: `addin/PrismaticMeshToSolid/convert.py` (`_deviation`, `_report`).
- Done when: the report names the face behind any body-to-mesh distance over
  the tolerance. Leaving one torus untrimmed in a test is enough to show this.

## 2. Clean up face boundaries

The first row of a fillet's triangles often sticks to the flat face beside it,
which blurs both the blend detector's input and the sharp edges the fillets are
built on.

- After segmentation, a triangle on a face boundary moves to the neighbouring
  face when that face's surface fits its three vertices at least 4× better.
- Undo a move that would split a face in two (`regions.connected_labels`).
- Three rounds, then the existing `_unpinched`.
- Files: `core/src/prismatic/segment.py` (new pass, about 30 lines).
- Done when: motor_mount_1 drops the 30–36 flat patches that span two true
  faces, and nothing else gets worse. Expect little effect on noisy exports,
  where both fits sit at noise level.

## 3. Faster segmentation

The Frame takes about 80 s: `_grow` 33 s, `_merge_regions` 30 s,
`_merge_neighbours` 11 s, and about 58 s of the fitting inside `refine()`.

- While a region grows, first test a candidate patch's vertices against the
  region's current surface. Refit only when that fails, when the region has
  grown by about 1.2×, or when growth stalls.
- Fit on every Nth vertex while growing; keep the final polish on all
  vertices and the strict tolerance check.
- Reject hopeless candidates with a cheap direct fit before `refine()`.
- Files: `core/src/prismatic/segment.py` (`_grow`, `_fit`),
  `core/src/prismatic/primitives.py` (`refine`).
- Done when: the Frame segments at least twice as fast with the same face
  counts by kind (small shifts accepted only if item 1 shows no worse error).

## 4. Small design-intent fixes

- **Snap parallel faces as a group.** `regularize._snap_directions` decides
  for each surface alone, so a small face can snap to an axis while its large
  parallel partner can't. Try the NICE direction for the whole group, then the
  group's mean direction; if both fail, leave every member as fitted.
- **Round sphere and torus radii.** `regularize._round_values` never rounds
  them. Tori don't exist when `regularize` runs, so round them where they are
  created. Consider adding inch steps to `RADIUS_STEPS`.
- **Clean up a failed build.** In `convert._add_body`, delete the base feature
  if `bRepBodies.add` throws. In the fillet stage, check `healthState` rather
  than relying on exceptions.

## 5. Exact tangency for leftover fillet faces

Only for blends the Fusion fillet step refuses or doesn't recognise, which
stay as ordinary faces. Wait until the Frame shows how many there are; there
may be none.

- A cylinder or sphere sits exactly r from each tangent plane; a torus's ring
  radius is the matching cylinder's radius ± r; a cone's tip sits on its
  tangent plane.
- Keep a snap only if `regularize.accept()` passes. Run it after
  `merge_freeform` and `apply_intent`, once tori and blend faces exist.
- Test in Fusion that exact tangency really helps: some kernels reject exact
  tangent contact.

## 6. One-unknown fillet radius (fallback)

For a fillet between two planes, the planes fix the axis direction, and the
radius fixes its position, so the radius is the only unknown. Pick the radius
with the smallest median error. Use it in `blends.py` instead of the free
refit when fewer than three cross-sections fit. Only for two planes meeting at
an angle; keep a residual check.

## Later, when a real part needs it

- **Polygonal prisms.** Tell a 12–18-sided prism from a cylinder by how far
  each facet bows from the fitted curve (builds on `topology._sag`).
- **Trapezoid profiles.** A flat face with two shallow chamfers can fit a
  cylinder exactly; reject it by how far facet centres sit from the surface.
- **OBJ quads and polygons.** Split them into triangles in
  `convert._read_mesh` instead of raising an error.
- **Faces with no edges.** Test whether Fusion accepts a whole sphere or an
  O-ring torus as a face with no boundary.
- **More test parts.** The Prusa i3 parts come with matching STEP files.
  Their license is GPL-2.0, so keep them local and never commit them.

## Considered and rejected

- Tighter tolerance for flat patches: breaks noisy faces into single
  triangles; item 2 fixes the same problem more safely.
- Flipping edges to remove slivers: we work on vertices and already absorb
  slivers.
- Holding back cylinder bands so tori can claim them: we recover those tori
  later, and keeping tori out of growth was deliberate.
- A general formula for tilted torus axes: badly conditioned on narrow strips;
  aligned tori must keep winning.
- A per-face fallback to triangles: tried and removed (commit 382f030).
- Sketch-and-extrude output: if an editable timeline is ever wanted, build it
  from our own B-rep loops.

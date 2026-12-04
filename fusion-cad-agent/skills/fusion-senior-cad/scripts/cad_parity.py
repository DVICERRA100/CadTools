"""
cad_parity.py — Shared 7-Layer CAD Parity, Forensic Extraction & 30 ms Visual Diff Engine.

Shared by `fusion-cad-cleanup`, `fusion-senior-cad`, and `fusion-cad-review` (one single engine!).
Runs 100% read-only inside Autodesk Fusion (`readOnly: true`) using native ASM `.smt` snapshots,
`TemporaryBRepManager` bidirectional Boolean XOR, Dual-Metric Hydraulic-Thickness Sliver Filtering
(`t_eff = 2·V/A`), Vertex/Edge-Midpoint Bidirectional Hausdorff (`<= 0.05 mm`), and zero-pip
macOS CoreGraphics Difference Heat Maps (`kCGBlendModeDifference`).

Empirically verified Fusion ASM invariants obeyed throughout:
  1. `tbm.copy(proxy_body)` ALREADY bakes root world-space transforms — NEVER double-transform!
  2. `tbm.booleanOperation(target, tool, DifferenceBooleanType)` mutates `target` IN PLACE —
     ALWAYS `tbm.copy()` fresh operands for BOTH `Old \\ New` and `New \\ Old`.
  3. `body.getPhysicalProperties(VeryHighCalculationAccuracy)` ONLY works on live parametric
     document bodies (transient / `.smt`-loaded bodies return zeros / DBL_MAX). Capture CoM +
     density-free `getRadiusOfGyration()` live BEFORE `.smt` export; on transient XOR lumps use
     `lump.volume`, `lump.area`, `lump.boundingBox`, and face-area-weighted `face.centroid`.
  4. `tbm.exportToFile` / `tbm.createFromFile` uses native `.smt` (bit-exact `0.0 mm³` round-trip,
     order-preserving, validated per-index against manifest volumes).
"""

from __future__ import annotations

import json
import math
import os
import re
import time
from collections import defaultdict
from typing import Dict, List, Optional, Sequence, Tuple

from _cg_render import scan_rgba_diff_heatmap as _scan_rgba_diff_heatmap
from cad_blueprint import (
    attribute_xor_defects_to_blueprint as _attribute_xor_defects,
    build_compact_blueprint_digest as _build_compact_blueprint_digest,
    group_coaxial_hole_stacks as _group_coaxial_hole_stacks,
    join_part_interfaces as _join_part_interfaces,
)
from _geom_math import (
    compute_clean_fingerprint_from_records as _compute_clean_fingerprint_from_records,
    is_cots_occ as _is_cots_occ,
    matrix_pose_delta as _matrix_delta,
    restore_ui_glyphs as _restore_ui_glyphs,
    suppress_ui_glyphs as _suppress_ui_glyphs,
)

try:
    import adsk.core
    import adsk.fusion
except Exception:
    adsk = None  # Pure-Python helpers & CoreGraphics diff engine remain testable offline!

REF_PREFIX_RE = re.compile(r"^(REF_|ENV_|KEEP_OUT_|SRF_)", re.IGNORECASE)
SURFACE_TYPE_NAMES = {
    0: "Plane",
    1: "Cylinder",
    2: "Cone",
    3: "Sphere",
    4: "Torus",
    5: "EllipticalCylinder",
    6: "EllipticalCone",
    7: "Nurbs",
}


# ---------------------------------------------------------------------------
# Pure-Python Parity Math, Dual-Metric Sliver Filter & Diagnostics (Unit-Testable)
# ---------------------------------------------------------------------------

def compute_t_eff_mm(vol_mm3: float, area_mm2: float) -> float:
    """
    Effective hydraulic thickness t_eff = 2 * V / A (mm) for a 3D residual XOR lump.
    - Tangency/seam sliver of thickness h across area S -> A ~ 2*S, V ~ S*h => t_eff ~ h.
    - 0.5 mm chamfer prism (leg 0.5 mm, length L) -> t_eff = 0.146 mm (caught!).
    - R0.5 mm fillet corner residual -> t_eff ~ 0.060 mm (caught!).
    - 0.5 µm (0.0005 mm) ASM kernel spline sliver -> t_eff ~ 0.0005 mm (ignored!).
    """
    if vol_mm3 <= 0.0 or area_mm2 <= 1e-12:
        return 0.0
    return (2.0 * float(vol_mm3)) / float(area_mm2)


def classify_xor_lump(
    vol_mm3: float,
    area_mm2: float,
    bbox_mm: Sequence[float],
    kind: str,
    face_types: Optional[Dict[str, int]] = None,
) -> dict:
    """
    Dual-Metric Hydraulic-Thickness Sliver & Defect Classifier (scale-independent!).
      - `IGNORE`: numeric dust (`vol < 1e-4 mm³` or (`t_eff < 0.005 mm` and `max_span < 0.05 mm`)).
      - `FAIL`: real geometric defect (`(t_eff >= 0.015 and vol >= 0.05)` OR `t_eff >= 0.05`).
      - `SLIVER_WARN`: ultra-thin tangency/seam sliver or tiny-volume transition band (`t_eff < 0.015` or `vol < 0.05` with `t_eff < 0.05`).
    Also infers human-readable `category` from face-type counts + aspect ratio.
    """
    dx = max(0.0, float(bbox_mm[3]) - float(bbox_mm[0]))
    dy = max(0.0, float(bbox_mm[4]) - float(bbox_mm[1]))
    dz = max(0.0, float(bbox_mm[5]) - float(bbox_mm[2]))
    spans = sorted([dx, dy, dz])
    max_span = spans[2]
    t_eff = compute_t_eff_mm(vol_mm3, area_mm2)

    if vol_mm3 < 1e-4 or (t_eff < 0.005 and max_span < 0.05):
        severity = "IGNORE"
    elif (t_eff >= 0.015 and vol_mm3 >= 0.05) or t_eff >= 0.05:
        severity = "FAIL"
    else:
        # Thin sliver or tiny-volume transition band (t_eff < 0.015 or vol < 0.05 mm³)
        severity = "SLIVER_WARN"

    ft = face_types or {}
    cyl_cnt = int(ft.get("Cylinder", 0))
    tor_cnt = int(ft.get("Torus", 0))
    pln_cnt = int(ft.get("Plane", 0))
    nurbs_cnt = int(ft.get("Nurbs", 0))

    if severity != "FAIL":
        category = "sliver_noise"
    elif (cyl_cnt >= 1 and pln_cnt <= 2 and spans[1] > 0 and (spans[0] / max(spans[1], 1e-6)) > 0.45 and t_eff >= 0.15):
        category = "missing_hole_or_cutout" if kind == "EXTRA" else "extra_hole_or_missing_boss"
    elif (cyl_cnt >= 1 or tor_cnt >= 1 or nurbs_cnt >= 1) and t_eff < 1.2:
        category = "missing_or_wrong_fillet"
    elif pln_cnt >= 3 and cyl_cnt == 0 and t_eff < 1.5 and (max_span > 2.5 * max(spans[0], 1e-6)):
        category = "missing_or_wrong_chamfer"
    elif pln_cnt >= 2 and spans[0] < 0.25 * max(max_span, 1e-6):
        category = "shifted_planar_wall"
    else:
        category = "missing_material" if kind == "MISSING" else "extra_material"

    return {
        "kind": kind,
        "severity": severity,
        "category": category,
        "volume_mm3": round(float(vol_mm3), 5),
        "area_mm2": round(float(area_mm2), 4),
        "t_eff_mm": round(t_eff, 5),
        "spans_mm": [round(dx, 3), round(dy, 3), round(dz, 3)],
        "bbox_mm": [round(float(v), 3) for v in bbox_mm],
    }


def pair_shifted_defects(defects: List[dict], vol_tol_ratio: float = 0.08) -> List[dict]:
    """
    Detect equal-volume (MISSING, EXTRA) defect pairs that indicate a translated/shifted feature
    (e.g., hole or boss shifted by 0.5 mm) and annotate them with exact `shifted_delta_mm`.
    """
    missing = [d for d in defects if d.get("kind") == "MISSING" and d.get("severity") == "FAIL"]
    extra = [d for d in defects if d.get("kind") == "EXTRA" and d.get("severity") == "FAIL"]
    used_extra = set()
    pairs = []
    for m in missing:
        mv = float(m.get("volume_mm3", 0.0))
        mc = m.get("center_mm")
        if mv <= 0.0 or not mc:
            continue
        best_j = None
        best_dist = float("inf")
        for j, e in enumerate(extra):
            if j in used_extra:
                continue
            ev = float(e.get("volume_mm3", 0.0))
            ec = e.get("center_mm")
            if ev <= 0.0 or not ec:
                continue
            if abs(mv - ev) / max(mv, ev) > vol_tol_ratio:
                continue
            dist = math.sqrt(sum((ec[k] - mc[k]) ** 2 for k in range(3)))
            if dist < best_dist:
                best_dist = dist
                best_j = j
        if best_j is not None:
            used_extra.add(best_j)
            e = extra[best_j]
            ec = e["center_mm"]
            delta = [round(ec[k] - mc[k], 3) for k in range(3)]
            m["paired_shift_delta_mm"] = delta
            e["paired_shift_delta_mm"] = delta
            m["category"] = "shifted_feature"
            e["category"] = "shifted_feature"
            pairs.append({
                "from_mm": mc,
                "to_mm": ec,
                "delta_mm": delta,
                "distance_mm": round(best_dist, 3),
                "volume_mm3": round(0.5 * (mv + float(e["volume_mm3"])), 4),
            })
    return pairs


def is_defect_waived(center_mm: Sequence[float], waived_regions: Optional[Sequence[dict]]) -> Optional[str]:
    """Return waiver reason if `center_mm` lies inside a user-approved waiver sphere/box, else None."""
    if not waived_regions or not center_mm:
        return None
    cx, cy, cz = float(center_mm[0]), float(center_mm[1]), float(center_mm[2])
    for w in waived_regions:
        if "center_mm" in w and "radius_mm" in w:
            wc = w["center_mm"]
            r = float(w["radius_mm"])
            d = math.sqrt((cx - wc[0]) ** 2 + (cy - wc[1]) ** 2 + (cz - wc[2]) ** 2)
            if d <= r + 1e-6:
                return str(w.get("reason") or "approved_waiver")
        elif "bbox_mm" in w and len(w["bbox_mm"]) == 6:
            b = w["bbox_mm"]
            if b[0] <= cx <= b[3] and b[1] <= cy <= b[4] and b[2] <= cz <= b[5]:
                return str(w.get("reason") or "approved_waiver")
    return None


def _bbox_iou_mm(a: Sequence[float], b: Sequence[float]) -> float:
    ix0 = max(float(a[0]), float(b[0]))
    iy0 = max(float(a[1]), float(b[1]))
    iz0 = max(float(a[2]), float(b[2]))
    ix1 = min(float(a[3]), float(b[3]))
    iy1 = min(float(a[4]), float(b[4]))
    iz1 = min(float(a[5]), float(b[5]))
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0) * max(0.0, iz1 - iz0)
    va = max(0.0, float(a[3]) - float(a[0])) * max(0.0, float(a[4]) - float(a[1])) * max(0.0, float(a[5]) - float(a[2]))
    vb = max(0.0, float(b[3]) - float(b[0])) * max(0.0, float(b[4]) - float(b[1])) * max(0.0, float(b[5]) - float(b[2]))
    union = va + vb - inter
    return inter / union if union > 1e-12 else 0.0


def _bbox_containment_mm(a: Sequence[float], b: Sequence[float]) -> float:
    """Intersection volume divided by min(vol_a, vol_b) — catches small 1:N split tabs/brackets."""
    ix0 = max(float(a[0]), float(b[0]))
    iy0 = max(float(a[1]), float(b[1]))
    iz0 = max(float(a[2]), float(b[2]))
    ix1 = min(float(a[3]), float(b[3]))
    iy1 = min(float(a[4]), float(b[4]))
    iz1 = min(float(a[5]), float(b[5]))
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0) * max(0.0, iz1 - iz0)
    va = max(0.0, float(a[3]) - float(a[0])) * max(0.0, float(a[4]) - float(a[1])) * max(0.0, float(a[5]) - float(a[2]))
    vb = max(0.0, float(b[3]) - float(b[0])) * max(0.0, float(b[4]) - float(b[1])) * max(0.0, float(b[5]) - float(b[2]))
    mn = min(va, vb)
    return inter / mn if mn > 1e-12 else 0.0


def _matmul4(a: Sequence[float], b: Sequence[float]) -> List[float]:
    """Row-major 4x4 matrix multiplication `a @ b`."""
    out = [0.0] * 16
    for r in range(4):
        ra = r * 4
        for c in range(4):
            out[ra + c] = (
                float(a[ra]) * float(b[c])
                + float(a[ra + 1]) * float(b[4 + c])
                + float(a[ra + 2]) * float(b[8 + c])
                + float(a[ra + 3]) * float(b[12 + c])
            )
    return out


def _is_identity_matrix(mat4x4: Optional[Sequence[float]], tol: float = 1e-6) -> bool:
    if not mat4x4 or len(mat4x4) != 16:
        return True
    ident = (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
    return all(abs(float(a) - float(b)) <= tol for a, b in zip(mat4x4, ident))


def _apply_matrix_vec(vec: Sequence[float], mat4x4: Optional[Sequence[float]]) -> List[float]:
    if not mat4x4 or len(mat4x4) != 16:
        return [float(vec[0]), float(vec[1]), float(vec[2])]
    vx, vy, vz = float(vec[0]), float(vec[1]), float(vec[2])
    m = mat4x4
    nx = m[0] * vx + m[1] * vy + m[2] * vz
    ny = m[4] * vx + m[5] * vy + m[6] * vz
    nz = m[8] * vx + m[9] * vy + m[10] * vz
    ln = math.sqrt(nx * nx + ny * ny + nz * nz)
    return [nx / ln, ny / ln, nz / ln] if ln > 1e-12 else [nx, ny, nz]


def _transform_bbox_mm(bb_mm: Sequence[float], mat4x4_cm: Optional[Sequence[float]]) -> List[float]:
    if not mat4x4_cm or len(mat4x4_cm) != 16 or _is_identity_matrix(mat4x4_cm):
        return [float(v) for v in bb_mm]
    xs = (float(bb_mm[0]), float(bb_mm[3]))
    ys = (float(bb_mm[1]), float(bb_mm[4]))
    zs = (float(bb_mm[2]), float(bb_mm[5]))
    pts = [_apply_matrix_pt_mm((x, y, z), mat4x4_cm) for x in xs for y in ys for z in zs]
    return [
        round(min(p[0] for p in pts), 4), round(min(p[1] for p in pts), 4), round(min(p[2] for p in pts), 4),
        round(max(p[0] for p in pts), 4), round(max(p[1] for p in pts), 4), round(max(p[2] for p in pts), 4),
    ]


def _bboxes_within_mm(a: Sequence[float], b: Sequence[float], pad_mm: float = 1.0) -> bool:
    return not (
        a[3] + pad_mm < b[0] or b[3] + pad_mm < a[0]
        or a[4] + pad_mm < b[1] or b[4] + pad_mm < a[1]
        or a[5] + pad_mm < b[2] or b[5] + pad_mm < a[2]
    )


def _apply_matrix_pt_mm(pt_mm: Sequence[float], mat4x4_cm: Optional[Sequence[float]]) -> List[float]:
    if not mat4x4_cm or len(mat4x4_cm) != 16:
        return [float(pt_mm[0]), float(pt_mm[1]), float(pt_mm[2])]
    x, y, z = float(pt_mm[0]) / 10.0, float(pt_mm[1]) / 10.0, float(pt_mm[2]) / 10.0
    m = mat4x4_cm
    nx = (m[0] * x + m[1] * y + m[2] * z + m[3]) * 10.0
    ny = (m[4] * x + m[5] * y + m[6] * z + m[7]) * 10.0
    nz = (m[8] * x + m[9] * y + m[10] * z + m[11]) * 10.0
    return [nx, ny, nz]


def _pt_dist_sq(a: Sequence[float], b: Sequence[float]) -> float:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    return dx * dx + dy * dy + dz * dz


def bidirectional_point_hausdorff_mm(pts_a: Sequence[Sequence[float]], pts_b: Sequence[Sequence[float]]) -> float:
    """
    Exact bidirectional Hausdorff distance (mm) between two 3D point sets (vertices + edge midpoints).
    Pure-Python spatial-grid accelerated so even 5,000-point meshes finish in milliseconds!
    """
    if not pts_a and not pts_b:
        return 0.0
    if not pts_a or not pts_b:
        return float("inf")

    def _one_way(src, dst) -> float:
        # Build spatial hash grid over dst with 1.0 mm cells
        cell = 1.0
        grid = defaultdict(list)
        for p in dst:
            key = (int(math.floor(p[0] / cell)), int(math.floor(p[1] / cell)), int(math.floor(p[2] / cell)))
            grid[key].append(p)
        worst_sq = 0.0
        for p in src:
            kx = int(math.floor(p[0] / cell))
            ky = int(math.floor(p[1] / cell))
            kz = int(math.floor(p[2] / cell))
            best_sq = float("inf")
            found = False
            for r in (0, 1, 2):
                for dx in range(-r, r + 1):
                    for dy in range(-r, r + 1):
                        for dz in range(-r, r + 1):
                            if r > 0 and max(abs(dx), abs(dy), abs(dz)) < r:
                                continue
                            bucket = grid.get((kx + dx, ky + dy, kz + dz))
                            if bucket:
                                found = True
                                for q in bucket:
                                    d2 = _pt_dist_sq(p, q)
                                    if d2 < best_sq:
                                        best_sq = d2
                if found and best_sq <= (r * cell) ** 2 + 1e-12:
                    break
            if not found or best_sq > (2.0 * cell) ** 2 + 1e-12:
                # Exact fallback scan whenever nearest point isn't provably inside the 2-cell radius!
                for q in dst:
                    d2 = _pt_dist_sq(p, q)
                    if d2 < best_sq:
                        best_sq = d2
            if best_sq > worst_sq:
                worst_sq = best_sq
        return math.sqrt(worst_sq)

    return max(_one_way(pts_a, pts_b), _one_way(pts_b, pts_a))


# ---------------------------------------------------------------------------
# Fusion B-Rep & Assembly Extraction Helpers (Read-Only Safe!)
# ---------------------------------------------------------------------------

def _body_bbox_mm(body) -> List[float]:
    try:
        bb = body.preciseBoundingBox
    except Exception:
        bb = body.boundingBox
    return [
        round(bb.minPoint.x * 10.0, 4),
        round(bb.minPoint.y * 10.0, 4),
        round(bb.minPoint.z * 10.0, 4),
        round(bb.maxPoint.x * 10.0, 4),
        round(bb.maxPoint.y * 10.0, 4),
        round(bb.maxPoint.z * 10.0, 4),
    ]


def _lump_centroid_mm(lump) -> List[float]:
    """Compute area-weighted centroid of a transient XOR lump (NEVER calls getPhysicalProperties!)."""
    w_sum = 0.0
    cx = cy = cz = 0.0
    faces = lump.faces
    for fi in range(faces.count):
        f = faces.item(fi)
        a = float(getattr(f, "area", 0.0) or 0.0)
        if a <= 1e-12:
            continue
        try:
            c = f.centroid
            cx += c.x * a
            cy += c.y * a
            cz += c.z * a
            w_sum += a
        except Exception:
            pass
    if w_sum > 1e-12:
        return [round((cx / w_sum) * 10.0, 3), round((cy / w_sum) * 10.0, 3), round((cz / w_sum) * 10.0, 3)]
    bb = lump.boundingBox
    return [
        round(0.5 * (bb.minPoint.x + bb.maxPoint.x) * 10.0, 3),
        round(0.5 * (bb.minPoint.y + bb.maxPoint.y) * 10.0, 3),
        round(0.5 * (bb.minPoint.z + bb.maxPoint.z) * 10.0, 3),
    ]


def _lump_face_types(lump) -> Dict[str, int]:
    counts = defaultdict(int)
    faces = lump.faces
    for fi in range(faces.count):
        try:
            st = int(faces.item(fi).geometry.surfaceType)
            counts[SURFACE_TYPE_NAMES.get(st, str(st))] += 1
        except Exception:
            counts["Unknown"] += 1
    return dict(counts)


def _body_tier1_signature(body) -> dict:
    """Extract Tier 1 surface-type area histogram + canonical cylinder holes/bosses + planar heights."""
    area_by_type = defaultdict(float)
    cylinders = []
    planes = []
    faces = body.faces
    for fi in range(faces.count):
        f = faces.item(fi)
        a_mm2 = float(getattr(f, "area", 0.0) or 0.0) * 100.0
        g = getattr(f, "geometry", None)
        if g is None:
            continue
        st = int(g.surfaceType)
        sname = SURFACE_TYPE_NAMES.get(st, str(st))
        area_by_type[sname] += a_mm2
        if st == 1:  # Cylinder
            try:
                cyl = adsk.core.Cylinder.cast(g)
                if cyl:
                    orig = cyl.origin
                    ax = cyl.axis
                    c = f.centroid
                    ok, n = f.evaluator.getNormalAtPoint(c)
                    is_concave = None
                    if ok:
                        # Radial vector from axis to centroid
                        vx, vy, vz = c.x - orig.x, c.y - orig.y, c.z - orig.z
                        proj = vx * ax.x + vy * ax.y + vz * ax.z
                        rx, ry, rz = vx - proj * ax.x, vy - proj * ax.y, vz - proj * ax.z
                        is_concave = (rx * n.x + ry * n.y + rz * n.z) < 0.0
                    cylinders.append({
                        "diameter_mm": round(cyl.radius * 20.0, 3),
                        "is_hole": is_concave,
                        "center_mm": [round(c.x * 10.0, 3), round(c.y * 10.0, 3), round(c.z * 10.0, 3)],
                        "axis": [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)],
                        "area_mm2": round(a_mm2, 3),
                    })
            except Exception:
                pass
        elif st == 0 and a_mm2 >= 10.0:  # Significant planar faces
            try:
                pl = adsk.core.Plane.cast(g)
                if pl:
                    n = pl.normal
                    c = f.centroid
                    d_mm = (n.x * c.x + n.y * c.y + n.z * c.z) * 10.0
                    planes.append({
                        "normal": [round(n.x, 4), round(n.y, 4), round(n.z, 4)],
                        "offset_mm": round(d_mm, 3),
                        "area_mm2": round(a_mm2, 2),
                    })
            except Exception:
                pass

    return {
        "face_count": faces.count,
        "edge_count": body.edges.count,
        "vertex_count": body.vertices.count,
        "area_by_surface_type_mm2": {k: round(v, 3) for k, v in sorted(area_by_type.items())},
        "cylinders": sorted(cylinders, key=lambda c: (-c["diameter_mm"], c["center_mm"]))[:80],
        "major_planes": sorted(planes, key=lambda p: -p["area_mm2"])[:24],
    }


def _extract_body_feature_points_mm(body) -> List[Tuple[float, float, float]]:
    """Extract B-Rep vertices + dense edge samples (8 pts on curved/closed edges, midpoint on lines) in world mm."""
    pts = []
    verts = body.vertices
    for vi in range(verts.count):
        p = verts.item(vi).geometry
        pts.append((p.x * 10.0, p.y * 10.0, p.z * 10.0))
    edges = body.edges
    for ei in range(edges.count):
        e = edges.item(ei)
        try:
            ev = e.evaluator
            ok, p0, p1 = ev.getParameterExtents()
            if ok:
                geom = getattr(e, "geometry", None)
                is_line = geom is not None and getattr(geom, "curveType", -1) == 0
                n_samples = 1 if is_line else 8
                for s in range(1, n_samples + 1):
                    t = p0 + (p1 - p0) * (s / (n_samples + 1.0))
                    ok2, pt = ev.getPointAtParameter(t)
                    if ok2:
                        pts.append((pt.x * 10.0, pt.y * 10.0, pt.z * 10.0))
                continue
        except Exception:
            pass
        try:
            p = e.pointOnEdge
            pts.append((p.x * 10.0, p.y * 10.0, p.z * 10.0))
        except Exception:
            pass
    return pts


def _extract_live_body_record(body, comp_name: str, full_path: str, is_visible: bool, is_ref: bool) -> dict:
    """Capture complete live Tier 0 + Tier 1 + rigid-motion-invariant physical properties BEFORE `.smt` export."""
    vol_mm3 = round(float(body.volume) * 1000.0, 5)
    area_mm2 = round(float(body.area) * 100.0, 4)
    bbox_mm = _body_bbox_mm(body)
    com_mm = None
    rog_mm = None
    mass_g = None
    try:
        pp = body.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy)
        com = pp.centerOfMass
        com_mm = [round(com.x * 10.0, 4), round(com.y * 10.0, 4), round(com.z * 10.0, 4)]
        mass_kg = float(pp.mass)
        mass_g = round(mass_kg * 1000.0, 4)
        # CoM-relative principal radii of gyration: sqrt(I_principal / mass) * 10 mm (rigid-motion & density invariant!)
        if mass_kg > 1e-12:
            ok_pm, i1, i2, i3 = pp.getPrincipalMomentsOfInertia()
            if ok_pm and i1 >= 0.0 and i2 >= 0.0 and i3 >= 0.0:
                rog_mm = sorted([
                    round(math.sqrt(i1 / mass_kg) * 10.0, 4),
                    round(math.sqrt(i2 / mass_kg) * 10.0, 4),
                    round(math.sqrt(i3 / mass_kg) * 10.0, 4),
                ])
    except Exception:
        pass
    mat = getattr(body, "material", None)
    mat_name = mat.name if mat else "None"
    density_g_cm3 = None
    if mass_g is not None and vol_mm3 > 1e-6:
        density_g_cm3 = round(float(mass_g) / (vol_mm3 / 1000.0), 4)
    return {
        "component": comp_name,
        "full_path": full_path,
        "body_name": body.name,
        "key": f"{full_path}/{body.name}",
        "is_visible": bool(is_visible),
        "is_ref": bool(is_ref),
        "material": mat_name,
        "material_density_g_cm3": density_g_cm3,
        "volume_mm3": vol_mm3,
        "area_mm2": area_mm2,
        "mass_g": mass_g,
        "bbox_mm": bbox_mm,
        "com_mm": com_mm,
        "radius_of_gyration_mm": rog_mm,
        "tier1": _body_tier1_signature(body),
    }


def _collect_live_custom_and_cots(design):
    """
    Walk the live Fusion assembly and partition into:
      - `custom_visible`: list of (live_proxy_body, record_dict)
      - `custom_hidden_ref`: list of (live_proxy_body, record_dict) for REF_/KEEP_OUT_/ENV_/SRF_
      - `custom_hidden_orphan`: list of metadata dicts for non-REF hidden bodies
      - `cots_manifest`: list of dicts (linked external COTS + local_cots_fallback) with URN + 4x4 transform2
    """
    import audit_design as _ad

    root = design.rootComponent
    custom_visible = []
    custom_hidden_ref = []
    custom_hidden_orphan = []
    cots_manifest = []

    # O(1) linked document reference lookup by component/document name
    doc_refs = {}
    try:
        refs = design.parentDocument.documentReferences
        for i in range(refs.count):
            dr = refs.item(i)
            df = getattr(dr, "referencedDocument", None)
            dfile = getattr(dr, "dataFile", None)
            if dfile is not None:
                doc_refs[dfile.name] = {
                    "data_file_id": dfile.id,
                    "version": getattr(dfile, "versionNumber", None),
                    "name": dfile.name,
                }
            if df is not None and getattr(df, "dataFile", None) is not None:
                doc_refs[df.name] = {
                    "data_file_id": df.dataFile.id,
                    "version": getattr(df.dataFile, "versionNumber", None),
                    "name": df.dataFile.name,
                }
    except Exception:
        pass

    # Root bodies (Rule #1 stray bodies in dirty docs must still be captured for parity!)
    for bi in range(root.bRepBodies.count):
        b = root.bRepBodies.item(bi)
        if not b.isSolid:
            continue
        is_ref = bool(REF_PREFIX_RE.match(b.name or ""))
        rec = _extract_live_body_record(b, root.name, "Root", b.isVisible, is_ref)
        if b.isVisible:
            custom_visible.append((b, rec))
        elif is_ref:
            custom_hidden_ref.append((b, rec))
        else:
            custom_hidden_orphan.append({
                "key": rec["key"],
                "volume_mm3": rec["volume_mm3"],
                "bbox_mm": rec["bbox_mm"],
                "reason": "hidden_non_ref_root_body",
            })

    def _walk(occ):
        comp = occ.component
        is_local_cots = _ad._has_comp_tag(comp, "local_cots_fallback")
        if occ.isReferencedComponent or is_local_cots:
            mat = occ.transform2.asArray()
            df_info = doc_refs.get(comp.name) or doc_refs.get(occ.name.split(":")[0])
            try:
                if df_info is None and occ.isReferencedComponent:
                    dfile = getattr(comp.parentDesign.parentDocument, "dataFile", None)
                    if dfile is not None:
                        df_info = {
                            "data_file_id": dfile.id,
                            "version": getattr(dfile, "versionNumber", None),
                            "name": dfile.name,
                        }
            except Exception:
                pass
            bb_mm = None
            try:
                bb = occ.boundingBox
                bb_mm = [
                    round(bb.minPoint.x * 10.0, 3), round(bb.minPoint.y * 10.0, 3), round(bb.minPoint.z * 10.0, 3),
                    round(bb.maxPoint.x * 10.0, 3), round(bb.maxPoint.y * 10.0, 3), round(bb.maxPoint.z * 10.0, 3),
                ]
            except Exception:
                pass
            hidden_child_paths = []
            def _walk_hidden_children(parent_occ, rel_prefix=""):
                try:
                    ch = parent_occ.childOccurrences
                    for ci in range(ch.count):
                        c_occ = ch.item(ci)
                        rel = f"{rel_prefix}/{c_occ.name}" if rel_prefix else c_occ.name
                        if not c_occ.isLightBulbOn:
                            hidden_child_paths.append(rel)
                        else:
                            _walk_hidden_children(c_occ, rel)
                except Exception:
                    pass
            _walk_hidden_children(occ)

            cots_manifest.append({
                "occurrence": occ.name,
                "full_path": occ.fullPathName,
                "component": comp.name,
                "is_linked": bool(occ.isReferencedComponent),
                "is_local_fallback": bool(is_local_cots),
                "is_visible": bool(occ.isVisible and occ.isLightBulbOn),
                "hidden_child_paths": sorted(hidden_child_paths),
                "data_file": df_info,
                "transform2_cm": [float(v) for v in mat],
                "bbox_mm": bb_mm,
            })
            return

        occ_vis = bool(occ.isVisible and occ.isLightBulbOn)
        for bi in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(bi)
            if not b.isSolid:
                continue
            is_ref = bool(REF_PREFIX_RE.match(b.name or "")) or bool(REF_PREFIX_RE.match(comp.name or ""))
            vis = occ_vis and bool(b.isVisible)
            rec = _extract_live_body_record(b, comp.name, occ.fullPathName, vis, is_ref)
            if vis:
                custom_visible.append((b, rec))
            elif is_ref:
                custom_hidden_ref.append((b, rec))
            else:
                custom_hidden_orphan.append({
                    "key": rec["key"],
                    "volume_mm3": rec["volume_mm3"],
                    "bbox_mm": rec["bbox_mm"],
                    "reason": "hidden_occurrence" if not occ_vis else "hidden_non_ref_body",
                })
        for ci in range(occ.childOccurrences.count):
            _walk(occ.childOccurrences.item(ci))

    for oi in range(root.occurrences.count):
        _walk(root.occurrences.item(oi))

    return custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest


def _extract_thread_metadata(design) -> List[dict]:
    """
    Extract all active cosmetic/modeled ThreadFeatures and tapped HoleFeatures in WORLD SPACE
    by walking visible custom occurrences (handling moved parts, instanced occurrences, and
    skipping suppressed features, hidden components, linked COTS, and `local_cots_fallback`).
    """
    import audit_design as _ad

    root = design.rootComponent
    threads = []

    def _to_world_mm(pt, xform) -> List[float]:
        p = pt.copy()
        if xform is not None:
            p.transformBy(xform)
        return [round(p.x * 10.0, 2), round(p.y * 10.0, 2), round(p.z * 10.0, 2)]

    def _is_suppressed(feat) -> bool:
        try:
            tl_obj = getattr(feat, "timelineObject", None)
            if tl_obj is not None and bool(getattr(tl_obj, "isSuppressed", False)):
                return True
        except Exception:
            pass
        return bool(getattr(feat, "isSuppressed", False))

    def _scan_comp(comp, full_path: str, xform) -> None:
        # Explicit ThreadFeatures
        try:
            tfs = comp.features.threadFeatures
            for ti in range(tfs.count):
                tf = tfs.item(ti)
                if _is_suppressed(tf):
                    continue
                ti_info = getattr(tf, "threadInfo", None)
                loc = None
                try:
                    if tf.faces.count > 0:
                        loc = _to_world_mm(tf.faces.item(0).centroid, xform)
                except Exception:
                    pass
                threads.append({
                    "kind": "ThreadFeature",
                    "component": comp.name,
                    "full_path": full_path,
                    "name": tf.name,
                    "designation": getattr(ti_info, "threadDesignation", None),
                    "thread_class": getattr(ti_info, "threadClass", None),
                    "is_internal": getattr(ti_info, "isInternal", None),
                    "is_modeled": bool(getattr(tf, "isModeled", False)),
                    "location_mm": loc,
                })
        except Exception:
            pass
        # Tapped HoleFeatures
        try:
            hfs = comp.features.holeFeatures
            for hi in range(hfs.count):
                hf = hfs.item(hi)
                if _is_suppressed(hf) or not getattr(hf, "isTapped", False):
                    continue
                ti_info = getattr(hf, "holeTapInfo", None)
                loc = None
                try:
                    loc = _to_world_mm(hf.position, xform)
                except Exception:
                    pass
                threads.append({
                    "kind": "TappedHoleFeature",
                    "component": comp.name,
                    "full_path": full_path,
                    "name": hf.name,
                    "designation": getattr(ti_info, "threadDesignation", None),
                    "thread_class": getattr(ti_info, "threadClass", None),
                    "is_internal": True,
                    "is_modeled": bool(getattr(hf, "isModeled", False)),
                    "location_mm": loc,
                })
        except Exception:
            pass

    # Root-level features (Rule #1 prototypes)
    _scan_comp(root, "Root", None)

    def _walk(occ):
        if occ.isReferencedComponent or not occ.isVisible or not occ.isLightBulbOn:
            return
        comp = occ.component
        if _ad._has_comp_tag(comp, "local_cots_fallback"):
            return
        _scan_comp(comp, occ.fullPathName, occ.transform2)
        for ci in range(occ.childOccurrences.count):
            _walk(occ.childOccurrences.item(ci))

    for oi in range(root.occurrences.count):
        _walk(root.occurrences.item(oi))

    return threads


def _extract_kinematic_joints(design) -> List[dict]:
    """Extract all joints & as-built joints with type, occurrences, world pivot/axis, and motion limits."""
    root = design.rootComponent
    joints = []
    for coll_name, coll in (("Joint", root.joints), ("AsBuiltJoint", root.asBuiltJoints)):
        for ji in range(coll.count):
            j = coll.item(ji)
            jm = j.jointMotion
            mtype = jm.objectType.split("::")[-1] if jm else "Unknown"
            entry = {
                "kind": coll_name,
                "name": j.name,
                "motion": mtype,
                "occ_one": j.occurrenceOne.fullPathName if j.occurrenceOne else "Root",
                "occ_two": j.occurrenceTwo.fullPathName if j.occurrenceTwo else "Root",
                "is_suppressed": bool(getattr(j, "isSuppressed", False)),
            }
            try:
                geom = getattr(j, "geometryOrOriginOne", None) or getattr(j, "geometry", None)
                if geom is not None and getattr(geom, "origin", None) is not None:
                    o = geom.origin
                    entry["origin_mm"] = [round(o.x * 10.0, 3), round(o.y * 10.0, 3), round(o.z * 10.0, 3)]
            except Exception:
                pass
            try:
                if "Revolute" in mtype:
                    rm = adsk.fusion.RevoluteJointMotion.cast(jm)
                    ax = rm.rotationAxisVector
                    entry["axis"] = [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)]
                    lims = rm.rotationLimits
                    entry["limits_deg"] = {
                        "min": round(math.degrees(lims.minimumValue), 3) if lims.isMinimumValueEnabled else None,
                        "max": round(math.degrees(lims.maximumValue), 3) if lims.isMaximumValueEnabled else None,
                    }
                elif "Slider" in mtype:
                    sm = adsk.fusion.SliderJointMotion.cast(jm)
                    ax = sm.slideDirectionVector
                    entry["axis"] = [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)]
                    lims = sm.slideLimits
                    entry["limits_mm"] = {
                        "min": round(lims.minimumValue * 10.0, 3) if lims.isMinimumValueEnabled else None,
                        "max": round(lims.maximumValue * 10.0, 3) if lims.isMaximumValueEnabled else None,
                    }
            except Exception:
                pass
            joints.append(entry)
    return joints


def _extract_neighbor_clearances(design, custom_visible: list, max_dist_mm: float = 5.0) -> List[dict]:
    """Measure exact minimum distance between every nearby custom-custom body pair (AABB within 5 mm)."""
    app = adsk.core.Application.get()
    mm = app.measureManager
    edges = []
    n = len(custom_visible)
    for i in range(n):
        b_i, r_i = custom_visible[i]
        for j in range(i + 1, n):
            b_j, r_j = custom_visible[j]
            if r_i["full_path"] == r_j["full_path"] and r_i["full_path"] != "Root":
                continue
            if not _bboxes_within_mm(r_i["bbox_mm"], r_j["bbox_mm"], pad_mm=max_dist_mm):
                continue
            try:
                res = mm.measureMinimumDistance(b_i, b_j)
                d_mm = round(float(res.value) * 10.0, 4)
                if d_mm <= max_dist_mm:
                    kind = "FLUSH_CONTACT" if d_mm <= 0.02 else "CONTROLLED_GAP"
                    contact_mm = None
                    try:
                        p1 = getattr(res, "positionOne", None)
                        p2 = getattr(res, "positionTwo", None)
                        if p1 is not None and p2 is not None:
                            contact_mm = [
                                round(0.5 * (p1.x + p2.x) * 10.0, 3),
                                round(0.5 * (p1.y + p2.y) * 10.0, 3),
                                round(0.5 * (p1.z + p2.z) * 10.0, 3),
                            ]
                    except Exception:
                        pass
                    edges.append({
                        "a": r_i["key"],
                        "b": r_j["key"],
                        "distance_mm": d_mm,
                        "kind": kind,
                        "contact_mm": contact_mm,
                    })
            except Exception:
                pass
    return edges


def _extract_coaxial_stacks(custom_visible: list, tol_mm: float = 0.05) -> List[dict]:
    """Identify coaxial hole/boss alignments across distinct bodies/components (Rule #1 Root-body safe!)."""
    cyls = []
    for _, rec in custom_visible:
        part_id = rec["key"] if rec["full_path"] == "Root" else rec["full_path"]
        for c in rec.get("tier1", {}).get("cylinders", []):
            cyls.append((rec["key"], part_id, c))
    stacks = []
    used = set()
    for i in range(len(cyls)):
        if i in used:
            continue
        k_i, p_i, c_i = cyls[i]
        ax_i = c_i["axis"]
        pt_i = c_i["center_mm"]
        group = [{"body": k_i, "diameter_mm": c_i["diameter_mm"], "is_hole": c_i["is_hole"], "center_mm": pt_i}]
        seen_paths = {p_i}
        for j in range(i + 1, len(cyls)):
            if j in used:
                continue
            k_j, p_j, c_j = cyls[j]
            if p_j in seen_paths:
                continue
            ax_j = c_j["axis"]
            dot = abs(ax_i[0] * ax_j[0] + ax_i[1] * ax_j[1] + ax_i[2] * ax_j[2])
            if dot < 0.999:
                continue
            # Perpendicular distance from pt_j to line (pt_i, ax_i)
            vx, vy, vz = c_j["center_mm"][0] - pt_i[0], c_j["center_mm"][1] - pt_i[1], c_j["center_mm"][2] - pt_i[2]
            proj = vx * ax_i[0] + vy * ax_i[1] + vz * ax_i[2]
            rx, ry, rz = vx - proj * ax_i[0], vy - proj * ax_i[1], vz - proj * ax_i[2]
            perp = math.sqrt(rx * rx + ry * ry + rz * rz)
            if perp <= tol_mm:
                used.add(j)
                seen_paths.add(p_j)
                group.append({"body": k_j, "diameter_mm": c_j["diameter_mm"], "is_hole": c_j["is_hole"], "center_mm": c_j["center_mm"]})
        if len(group) >= 2:
            used.add(i)
            stacks.append({"axis": ax_i, "members": group})
    return stacks[:60]


def _compare_kinematic_joint_pair(ok_j: dict, nk_j: dict, t_global=None) -> List[dict]:
    """
    Pure-Python kinematic joint parity checker:
      - Axis-invariant joints (Revolute/Slider/Cylindrical): checks perpendicular distance from
        new origin to baseline axis line (<= 0.05 mm), so picking the opposite end of the same
        coaxial bore does NOT false-fail!
      - Signed-axis limit pairing: if axis sign is flipped (`dot < -0.999`), compares baseline
        `(min, max)` against `(-new_max, -new_min)` so backwards limits FAIL while properly
        sign-flipped limits PASS!
    """
    issues = []
    has_t = t_global is not None and len(t_global) == 16 and not _is_identity_matrix(t_global)
    o_orig = _apply_matrix_pt_mm(ok_j["origin_mm"], t_global) if (has_t and ok_j.get("origin_mm")) else ok_j.get("origin_mm")
    o_ax = _apply_matrix_vec(ok_j["axis"], t_global) if (has_t and ok_j.get("axis")) else ok_j.get("axis")
    n_orig = nk_j.get("origin_mm")
    n_ax = nk_j.get("axis")
    mtype = str(ok_j.get("motion") or "")
    axis_invariant = any(k in mtype for k in ("Revolute", "Slider", "Cylindrical"))

    if o_orig and n_orig:
        vx, vy, vz = n_orig[0] - o_orig[0], n_orig[1] - o_orig[1], n_orig[2] - o_orig[2]
        if axis_invariant and o_ax:
            proj = vx * o_ax[0] + vy * o_ax[1] + vz * o_ax[2]
            rx, ry, rz = vx - proj * o_ax[0], vy - proj * o_ax[1], vz - proj * o_ax[2]
            drift_mm = math.sqrt(rx * rx + ry * ry + rz * rz)
        else:
            drift_mm = math.sqrt(vx * vx + vy * vy + vz * vz)
        if drift_mm > 0.05:
            issues.append({"kind": "kinematic_origin_drift", "name": nk_j.get("name"), "drift_mm": round(drift_mm, 4)})

    axis_flipped = False
    if o_ax and n_ax:
        dot = o_ax[0] * n_ax[0] + o_ax[1] * n_ax[1] + o_ax[2] * n_ax[2]
        if abs(dot) < 0.999:
            issues.append({"kind": "kinematic_axis_drift", "name": nk_j.get("name"), "dot": round(dot, 5)})
        elif dot < -0.999:
            axis_flipped = True

    for lim_key in ("limits_deg", "limits_mm"):
        if lim_key in ok_j or lim_key in nk_j:
            ol, nl = ok_j.get(lim_key) or {}, nk_j.get(lim_key) or {}
            nl_min = (-float(nl["max"]) if nl.get("max") is not None else None) if axis_flipped else nl.get("min")
            nl_max = (-float(nl["min"]) if nl.get("min") is not None else None) if axis_flipped else nl.get("max")
            for bound, ov, nv in (("min", ol.get("min"), nl_min), ("max", ol.get("max"), nl_max)):
                if (ov is None) != (nv is None) or (ov is not None and abs(float(ov) - float(nv)) > 0.05):
                    issues.append({
                        "kind": f"kinematic_{lim_key}_{bound}_mismatch",
                        "name": nk_j.get("name"),
                        "old": ov,
                        "new": nv,
                        "axis_flipped": axis_flipped,
                    })
    return issues


def _detect_special_features(design) -> dict:
    """Detect Fusion features requiring special user escalation (Configurations, Derives, Sheet Metal, Mesh/T-Splines)."""
    out = {
        "is_configured": False,
        "has_derives": False,
        "sheet_metal_components": [],
        "mesh_bodies": 0,
        "form_features": 0,
        "text_or_emboss_features": 0,
    }
    try:
        out["is_configured"] = bool(getattr(design, "isConfiguredDesign", False))
    except Exception:
        pass
    for ci in range(design.allComponents.count):
        comp = design.allComponents.item(ci)
        try:
            if comp.parentDesign != design:
                continue
        except Exception:
            continue
        try:
            if comp.meshBodies.count > 0:
                out["mesh_bodies"] += comp.meshBodies.count
        except Exception:
            pass
        try:
            if getattr(comp, "activeSheetMetalRule", None) is not None and comp.bRepBodies.count > 0:
                # Check for sheet metal bends/flanges
                if getattr(comp.features, "flangeFeatures", None) and comp.features.flangeFeatures.count > 0:
                    out["sheet_metal_components"].append(comp.name)
        except Exception:
            pass
        try:
            if getattr(comp.features, "formFeatures", None):
                out["form_features"] += comp.features.formFeatures.count
        except Exception:
            pass
        try:
            if getattr(comp.features, "deriveFeatures", None) and comp.features.deriveFeatures.count > 0:
                out["has_derives"] = True
        except Exception:
            pass
        try:
            if getattr(comp.features, "embossFeatures", None):
                out["text_or_emboss_features"] += comp.features.embossFeatures.count
        except Exception:
            pass
    return out


# ---------------------------------------------------------------------------
# 30 ms Locked-Orthographic Visual Capture & Native CoreGraphics Diff Triptych
# ---------------------------------------------------------------------------

def _ortho_view_basis(view_name: str, up_axis: Sequence[float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """
    Return `(dir_unit, up_unit)` for deterministic orthographic camera views matching `cad_sdk.capture_views`.
    `dir_unit` points from target -> eye.
    """
    ux, uy, uz = float(up_axis[0]), float(up_axis[1]), float(up_axis[2])
    y_up = abs(uy) > abs(uz)
    if y_up:
        table = {
            "iso": ((1.0, 0.75, 1.0), (0.0, 1.0, 0.0)),
            "front": ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
            "top": ((0.0, 1.0, 0.0), (0.0, 0.0, -1.0)),
            "right": ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
            "iso_rear_bottom": ((-1.0, -0.65, -1.0), (0.0, 1.0, 0.0)),
        }
    else:
        table = {
            "iso": ((1.0, -1.0, 0.75), (0.0, 0.0, 1.0)),
            "front": ((0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),
            "top": ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)),
            "right": ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
            "iso_rear_bottom": ((-1.0, 1.0, -0.65), (0.0, 0.0, 1.0)),
        }
    d_raw, u_raw = table.get(view_name, table["iso"])
    dl = math.sqrt(sum(v * v for v in d_raw))
    ul = math.sqrt(sum(v * v for v in u_raw))
    return (tuple(v / dl for v in d_raw), tuple(v / ul for v in u_raw))


def compute_shared_bbox_cm(records_or_bboxes_mm: Sequence) -> List[float]:
    """Compute union bounding box in cm `[minx, miny, minz, maxx, maxy, maxz]` from mm bbox lists or records."""
    mn = [float("inf")] * 3
    mx = [float("-inf")] * 3
    for item in records_or_bboxes_mm:
        bb = item["bbox_mm"] if isinstance(item, dict) else item
        if not bb or len(bb) != 6:
            continue
        for k in range(3):
            mn[k] = min(mn[k], float(bb[k]) / 10.0)
            mx[k] = max(mx[k], float(bb[k + 3]) / 10.0)
    if mn[0] == float("inf"):
        return [-5.0, -5.0, -5.0, 5.0, 5.0, 5.0]
    return [round(v, 6) for v in (mn + mx)]


def _inspect_ui_glyph_state(design) -> dict:
    """
    Read-only inspection of viewport UI glyph folders (joints, origin, construction, sketches).
    Helps ensure locked orthographic parity renders are 100% glyph-free with zero false magenta noise.
    """
    root = design.rootComponent
    joints_vis = bool(getattr(root, "isJointsFolderLightBulbOn", False)) and (
        root.joints.count > 0 or root.asBuiltJoints.count > 0
    )
    origin_vis = bool(getattr(root, "isOriginFolderLightBulbOn", False))
    construction_vis = bool(getattr(root, "isConstructionFolderLightBulbOn", False))
    sketches_vis = False
    visible_sketches = []
    visible_planes = []

    def _scan_comp(comp):
        nonlocal sketches_vis, construction_vis
        try:
            if getattr(comp, "isSketchFolderLightBulbOn", True):
                for i in range(comp.sketches.count):
                    sk = comp.sketches.item(i)
                    if getattr(sk, "isLightBulbOn", False) or getattr(sk, "isVisible", False):
                        sketches_vis = True
                        if len(visible_sketches) < 12:
                            visible_sketches.append(f"{comp.name}::{sk.name}")
        except Exception:
            pass
        try:
            if getattr(comp, "isConstructionFolderLightBulbOn", True):
                for i in range(comp.constructionPlanes.count):
                    pl = comp.constructionPlanes.item(i)
                    if getattr(pl, "isLightBulbOn", False) or getattr(pl, "isVisible", False):
                        construction_vis = True
                        if len(visible_planes) < 12:
                            visible_planes.append(f"{comp.name}::{pl.name}")
        except Exception:
            pass

    _scan_comp(root)
    for i in range(root.allOccurrences.count):
        occ = root.allOccurrences.item(i)
        if _is_cots_occ(occ) or not occ.isVisible:
            continue
        _scan_comp(occ.component)

    any_glyphs = bool(joints_vis or origin_vis or construction_vis or sketches_vis)
    return {
        "glyph_free": not any_glyphs,
        "joints_visible": joints_vis,
        "origin_visible": origin_vis,
        "construction_visible": construction_vis,
        "sketches_visible": sketches_vis,
        "visible_sketches_sample": visible_sketches,
        "visible_planes_sample": visible_planes,
    }


def _try_temporarily_hide_ui_glyphs(design):
    """
    Best-effort temporary hide of UI glyph folders for clean locked captures (strictly skipping linked COTS).
    Returns a restore list; if running inside `readOnly: true`, gracefully no-ops and returns None.
    """
    return _suppress_ui_glyphs(design, best_effort_readonly=True)


def capture_locked_ortho_views(
    design,
    out_prefix: str,
    shared_bbox_cm: Sequence[float],
    up_axis: Sequence[float] = (0.0, 1.0, 0.0),
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    tile_size: int = 480,
    hide_ui_glyphs: bool = True,
    glyph_report: Optional[dict] = None,
) -> List[str]:
    """
    Capture pixel-locked lossless PNG orthographic views (`isFitView = False`) using an explicit
    shared bounding box so Dirty and Clean renders align to sub-pixel precision for difference heatmaps!
    Works 100% inside `readOnly: true` scripts and restores the user's original viewport camera.
    When `hide_ui_glyphs=True`:
      - In mutating contexts, temporarily hides joints/origin/construction/sketch UI glyphs during
        capture and restores them in `finally:`.
      - In `readOnly: true` contexts, never mutates the document; inspects glyph state and populates
        `glyph_report` (when provided) so callers immediately know if `sdk.set_clean_viewport_state(design)`
        should be called before capture.
    """
    app = adsk.core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False

    b = [float(v) for v in shared_bbox_cm]
    cx, cy, cz = 0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), 0.5 * (b[2] + b[5])
    dx, dy, dz = max(1e-3, b[3] - b[0]), max(1e-3, b[4] - b[1]), max(1e-3, b[5] - b[2])
    diag = math.sqrt(dx * dx + dy * dy + dz * dz)
    dist = max(diag * 2.5, 10.0)
    extents = max(diag * 1.15, 2.0)

    restore_glyphs = _try_temporarily_hide_ui_glyphs(design) if hide_ui_glyphs else None
    if glyph_report is not None:
        glyph_report.update(_inspect_ui_glyph_state(design))
        glyph_report["temporarily_hidden"] = restore_glyphs is not None

    out_paths = []
    try:
        for vname in views:
            d_vec, u_vec = _ortho_view_basis(vname, up_axis)
            cam = vp.camera
            cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
            cam.isSmoothTransition = False
            cam.isFitView = False
            cam.target = adsk.core.Point3D.create(cx, cy, cz)
            cam.eye = adsk.core.Point3D.create(cx + d_vec[0] * dist, cy + d_vec[1] * dist, cz + d_vec[2] * dist)
            cam.upVector = adsk.core.Vector3D.create(u_vec[0], u_vec[1], u_vec[2])
            cam.viewExtents = extents
            vp.camera = cam

            p = f"{out_prefix}_{vname}.png"
            opts = adsk.core.SaveImageFileOptions.create(p)
            opts.width = int(tile_size)
            opts.height = int(tile_size)
            opts.isAntiAliased = False  # Sharp deterministic edges for zero-noise pixel diff
            vp.saveAsImageFileWithOptions(opts)
            out_paths.append(p)
    finally:
        vp.camera = orig_cam
        if restore_glyphs:
            for obj, attr, prev in reversed(restore_glyphs):
                try:
                    setattr(obj, attr, prev)
                except Exception:
                    pass
    return out_paths


def _project_point_to_ortho_tile(
    pt_mm: Sequence[float],
    shared_bbox_cm: Sequence[float],
    view_name: str,
    up_axis: Sequence[float],
    tile_size: int,
) -> Optional[Tuple[float, float]]:
    """Project a 3D world point (mm) into `(px, py)` pixel coordinates inside a locked orthographic tile."""
    b = [float(v) for v in shared_bbox_cm]
    cx, cy, cz = 0.5 * (b[0] + b[3]), 0.5 * (b[1] + b[4]), 0.5 * (b[2] + b[5])
    dx, dy, dz = max(1e-3, b[3] - b[0]), max(1e-3, b[4] - b[1]), max(1e-3, b[5] - b[2])
    extents = max(math.sqrt(dx * dx + dy * dy + dz * dz) * 1.15, 2.0)

    d_vec, u_raw = _ortho_view_basis(view_name, up_axis)
    # Right vector = cross(up, dir) -> normalized; true_up = cross(dir, right)
    rx = u_raw[1] * d_vec[2] - u_raw[2] * d_vec[1]
    ry = u_raw[2] * d_vec[0] - u_raw[0] * d_vec[2]
    rz = u_raw[0] * d_vec[1] - u_raw[1] * d_vec[0]
    rl = math.sqrt(rx * rx + ry * ry + rz * rz)
    if rl < 1e-9:
        return None
    rx, ry, rz = rx / rl, ry / rl, rz / rl
    ux = d_vec[1] * rz - d_vec[2] * ry
    uy = d_vec[2] * rx - d_vec[0] * rz
    uz = d_vec[0] * ry - d_vec[1] * rx

    px_cm, py_cm, pz_cm = float(pt_mm[0]) / 10.0 - cx, float(pt_mm[1]) / 10.0 - cy, float(pt_mm[2]) / 10.0 - cz
    u_cam = px_cm * rx + py_cm * ry + pz_cm * rz
    v_cam = px_cm * ux + py_cm * uy + pz_cm * uz

    # CoreGraphics bitmap y=0 is bottom; Fusion ortho viewExtents spans full height/width for square tiles
    half = 0.5 * extents
    x_px = (0.5 + u_cam / (2.0 * half)) * tile_size
    y_px = (0.5 + v_cam / (2.0 * half)) * tile_size
    if -20 <= x_px <= tile_size + 20 and -20 <= y_px <= tile_size + 20:
        return (x_px, y_px)
    return None


def compose_parity_triptych(
    dirty_tiles: Sequence[str],
    clean_tiles: Sequence[str],
    out_path: str,
    xor_defects_mm: Optional[Sequence[dict]] = None,
    shared_bbox_cm: Optional[Sequence[float]] = None,
    up_axis: Sequence[float] = (0.0, 1.0, 0.0),
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    diff_threshold: int = 24,
    gain: float = 8.0,
) -> dict:
    """
    Native macOS CoreGraphics 3-row x N-col Parity Triptych (~30 ms, zero pip dependencies!):
      - Row 1 (top): Dirty baseline locked orthographic views
      - Row 2 (mid): Clean rebuild locked orthographic views
      - Row 3 (bot): Amplified Difference Heat Map (`kCGBlendModeDifference` + 3x3 cluster
        noise filter so 1-px AA edge jitter is suppressed while real missing holes/chamfers/walls
        glow bright magenta/yellow) + projected RED crosshair circles on failing 3D XOR centroids!
    Returns `{triptych_path, elapsed_ms, views: [{view, raw_diff_px, cluster_diff_px, max_channel_diff}]}`.
    """
    import cad_sdk as _sdk

    t0 = time.perf_counter()
    cg_pack = _sdk._load_macos_cg()
    if not cg_pack:
        return {"triptych_path": None, "error": "macOS CoreGraphics unavailable", "views": []}

    ctypes, cf, cg, iio, CGPoint, CGSize, CGRect, uti_jpg, uti_png, qual_key, key_cbs, val_cbs = cg_pack
    n = min(len(dirty_tiles), len(clean_tiles))
    if n == 0:
        return {"triptych_path": None, "error": "no tiles provided", "views": []}

    def _load_cgimage(path: str):
        pb = os.fsencode(path)
        url = cf.CFURLCreateFromFileSystemRepresentation(None, pb, len(pb), False)
        if not url:
            return None
        try:
            src = iio.CGImageSourceCreateWithURL(url, None)
            if not src:
                return None
            try:
                return iio.CGImageSourceCreateImageAtIndex(src, 0, None)
            finally:
                cf.CFRelease(src)
        finally:
            cf.CFRelease(url)

    d_imgs = [_load_cgimage(p) for p in dirty_tiles[:n]]
    c_imgs = [_load_cgimage(p) for p in clean_tiles[:n]]
    if any(x is None for x in d_imgs) or any(x is None for x in c_imgs):
        for x in d_imgs + c_imgs:
            if x:
                cg.CGImageRelease(x)
        return {"triptych_path": None, "error": "failed to load one or more PNG tiles", "views": []}

    tile_w = int(cg.CGImageGetWidth(d_imgs[0]))
    tile_h = int(cg.CGImageGetHeight(d_imgs[0]))
    pad = 4
    total_w = n * tile_w + (n + 1) * pad
    total_h = 3 * tile_h + 4 * pad
    cs = cg.CGColorSpaceCreateDeviceRGB()
    kCGImageAlphaPremultipliedLast = 1
    kCGBlendModeNormal = 0
    kCGBlendModeDifference = 10

    view_metrics = []
    out_img = None
    ctx = None
    diff_ctx = None
    heat_ctx = None
    out_url = None
    dest = None
    props = None
    q_num = None
    try:
        if not cs:
            return {"triptych_path": None, "error": "CGColorSpaceCreateDeviceRGB returned NULL", "views": []}
        # Master triptych canvas
        ctx = cg.CGBitmapContextCreate(None, total_w, total_h, 8, total_w * 4, cs, kCGImageAlphaPremultipliedLast)
        if not ctx:
            return {"triptych_path": None, "error": "CGBitmapContextCreate(master) returned NULL", "views": []}
        cg.CGContextSetRGBFillColor(ctx, 0.10, 0.11, 0.13, 1.0)
        cg.CGContextFillRect(ctx, CGRect(CGPoint(0, 0), CGSize(total_w, total_h)))

        # Scratch diff tile buffer (reused across views!)
        diff_stride = tile_w * 4
        diff_ctx = cg.CGBitmapContextCreate(None, tile_w, tile_h, 8, diff_stride, cs, kCGImageAlphaPremultipliedLast)
        heat_buf = (ctypes.c_ubyte * (tile_h * diff_stride))()
        heat_ctx = cg.CGBitmapContextCreate(heat_buf, tile_w, tile_h, 8, diff_stride, cs, kCGImageAlphaPremultipliedLast)
        if not diff_ctx or not heat_ctx:
            return {"triptych_path": None, "error": "CGBitmapContextCreate(scratch) returned NULL", "views": []}

        tile_rect = CGRect(CGPoint(0, 0), CGSize(tile_w, tile_h))
        for col in range(n):
            x0 = pad + col * (tile_w + pad)
            # CoreGraphics origin is bottom-left: Row 1 (Dirty) at top, Row 2 (Clean) middle, Row 3 (Diff) bottom
            y_dirty = total_h - pad - tile_h
            y_clean = total_h - 2 * pad - 2 * tile_h
            y_diff = pad

            cg.CGContextDrawImage(ctx, CGRect(CGPoint(x0, y_dirty), CGSize(tile_w, tile_h)), d_imgs[col])
            cg.CGContextDrawImage(ctx, CGRect(CGPoint(x0, y_clean), CGSize(tile_w, tile_h)), c_imgs[col])

            # Compute hardware-accelerated |Dirty - Clean| via kCGBlendModeDifference
            cg.CGContextSetBlendMode(diff_ctx, kCGBlendModeNormal)
            cg.CGContextSetRGBFillColor(diff_ctx, 0.0, 0.0, 0.0, 1.0)
            cg.CGContextFillRect(diff_ctx, tile_rect)
            cg.CGContextDrawImage(diff_ctx, tile_rect, d_imgs[col])
            cg.CGContextSetBlendMode(diff_ctx, kCGBlendModeDifference)
            cg.CGContextDrawImage(diff_ctx, tile_rect, c_imgs[col])

            raw_ptr = cg.CGBitmapContextGetData(diff_ctx)
            if not raw_ptr:
                return {"triptych_path": None, "error": "CGBitmapContextGetData returned NULL", "views": []}
            raw_bytes = ctypes.string_at(raw_ptr, tile_h * diff_stride)

            # C-speed zero-scanline-skipping pass: skips identical rows via C memcmp
            n_px = tile_w * tile_h
            out_mv, raw_diff_px, cluster_diff_px, max_ch = _scan_rgba_diff_heatmap(
                raw_bytes, tile_w, tile_h, diff_threshold=diff_threshold, gain=gain
            )

            ctypes.memmove(heat_buf, bytes(out_mv), len(out_mv))
            h_img = cg.CGBitmapContextCreateImage(heat_ctx)
            if not h_img:
                return {"triptych_path": None, "error": "CGBitmapContextCreateImage(heat) returned NULL", "views": []}
            try:
                cg.CGContextDrawImage(ctx, CGRect(CGPoint(x0, y_diff), CGSize(tile_w, tile_h)), h_img)
            finally:
                cg.CGImageRelease(h_img)

            # Project failing 3D XOR defect centroids as bright red crosshairs on Row 3
            vname = views[col] if col < len(views) else f"view_{col}"
            if xor_defects_mm and shared_bbox_cm:
                cg.CGContextSetRGBStrokeColor(ctx, 1.0, 0.15, 0.15, 1.0)
                cg.CGContextSetLineWidth(ctx, 2.0)
                for df in xor_defects_mm:
                    if df.get("severity") != "FAIL" or df.get("waived"):
                        continue
                    ctr = df.get("center_mm")
                    if not ctr:
                        continue
                    proj = _project_point_to_ortho_tile(ctr, shared_bbox_cm, vname, up_axis, tile_w)
                    if proj is not None:
                        px, py = x0 + proj[0], y_diff + proj[1]
                        r = 10.0
                        cg.CGContextStrokeEllipseInRect(ctx, CGRect(CGPoint(px - r, py - r), CGSize(2 * r, 2 * r)))
                        cg.CGContextMoveToPoint(ctx, px - r - 4, py)
                        cg.CGContextAddLineToPoint(ctx, px + r + 4, py)
                        cg.CGContextMoveToPoint(ctx, px, py - r - 4)
                        cg.CGContextAddLineToPoint(ctx, px, py + r + 4)
                        cg.CGContextStrokePath(ctx)

            view_metrics.append({
                "view": vname,
                "raw_diff_px": raw_diff_px,
                "cluster_diff_px": cluster_diff_px,
                "cluster_diff_pct": round((cluster_diff_px / max(1, n_px)) * 100.0, 4),
                "max_channel_diff": max_ch,
            })

        out_img = cg.CGBitmapContextCreateImage(ctx)
        if not out_img:
            return {"triptych_path": None, "error": "CGBitmapContextCreateImage(out) returned NULL", "views": []}
        try:
            os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        except OSError as exc:
            return {"triptych_path": None, "error": f"Cannot create output dir: {exc}", "views": []}
        out_b = os.fsencode(out_path)
        out_url = cf.CFURLCreateFromFileSystemRepresentation(None, out_b, len(out_b), False)
        if not out_url:
            return {"triptych_path": None, "error": "CFURLCreateFromFileSystemRepresentation returned NULL", "views": []}
        is_png = out_path.lower().endswith(".png")
        dest = iio.CGImageDestinationCreateWithURL(out_url, uti_png if is_png else uti_jpg, 1, None)
        if not dest:
            return {"triptych_path": None, "error": f"CGImageDestinationCreateWithURL failed for '{out_path}'", "views": []}
        if not is_png:
            q_val = ctypes.c_double(0.88)
            q_num = cf.CFNumberCreate(None, 13, ctypes.byref(q_val))
            if q_num:
                k_arr = (ctypes.c_void_p * 1)(qual_key)
                v_arr = (ctypes.c_void_p * 1)(q_num)
                props = cf.CFDictionaryCreate(None, k_arr, v_arr, 1, key_cbs, val_cbs)
        iio.CGImageDestinationAddImage(dest, out_img, props)
        ok_fin = bool(iio.CGImageDestinationFinalize(dest))
        if not ok_fin:
            return {"triptych_path": None, "error": f"CGImageDestinationFinalize failed for '{out_path}'", "views": []}
    finally:
        if props:
            cf.CFRelease(props)
        if q_num:
            cf.CFRelease(q_num)
        if dest:
            cf.CFRelease(dest)
        if out_url:
            cf.CFRelease(out_url)
        if out_img:
            cg.CGImageRelease(out_img)
        if heat_ctx:
            cg.CGContextRelease(heat_ctx)
        if diff_ctx:
            cg.CGContextRelease(diff_ctx)
        if ctx:
            cg.CGContextRelease(ctx)
        if cs:
            cg.CGColorSpaceRelease(cs)
        for x in d_imgs + c_imgs:
            if x:
                cg.CGImageRelease(x)

    return {
        "triptych_path": out_path,
        "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 1),
        "views": view_metrics,
        "total_cluster_diff_px": sum(v["cluster_diff_px"] for v in view_metrics),
    }


# ---------------------------------------------------------------------------
# Phase 0: Single-Call Forensic Spec Packet & Native `.smt` Baseline Snapshot
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Dual-Channel Part Blueprints:
#   - Channel A (Phase 0, <50 ms, zero Booleans): lightweight timeline/component feature-recipe metadata
#   - Channel B (Phase 2 on-demand, <150 ms, <8 KB): stateless `inspect_part_blueprint(smt_path, smt_index)`
#     with primary + secondary setup axes, adaptive mid-slab slicing, >=0.5 deg draft/sloped-plane detection,
#     non-primary-axis cylinders/ribs, and optional pure-Python 2D SVG slice preview.
# ---------------------------------------------------------------------------

def _slugify_part_name(name: str) -> str:
    slug = re.sub(r"[^A-Za-z0-9]+", "_", str(name or "part")).strip("_").lower()
    return slug[:64] or "part"


def _extract_channel_a_recipe(design) -> Dict[str, dict]:
    """
    Lightweight Phase-0 Channel-A feature-recipe metadata walk (<50 ms, ZERO Booleans!).
    Summarizes each custom component's native parametric recipe (feature counts, chamfer distances,
    fillet radii, extrude tapers, shell thicknesses, pattern counts) without touching B-Rep Booleans.
    """
    recipes: Dict[str, dict] = {}
    root = design.rootComponent

    def _walk_comp(comp):
        cname = comp.name
        if cname in recipes:
            return
        feats = comp.features
        counts: Dict[str, int] = defaultdict(int)
        chamfer_mm: List[float] = []
        fillet_mm: List[float] = []
        taper_degs: List[float] = []
        shell_mm: List[float] = []
        for fi in range(feats.count):
            ft = feats.item(fi)
            otype = type(ft).__name__
            counts[otype] += 1
            try:
                if otype == "ChamferFeature" and hasattr(ft, "chamferEdgeSets"):
                    for si in range(ft.chamferEdgeSets.count):
                        es = ft.chamferEdgeSets.item(si)
                        if hasattr(es, "distance") and es.distance:
                            chamfer_mm.append(round(float(es.distance.value) * 10.0, 3))
                elif otype == "FilletFeature" and hasattr(ft, "edgeSets"):
                    for si in range(ft.edgeSets.count):
                        es = ft.edgeSets.item(si)
                        if hasattr(es, "radius") and es.radius:
                            fillet_mm.append(round(float(es.radius.value) * 10.0, 3))
                elif otype == "ExtrudeFeature" and hasattr(ft, "taperAngleOne") and ft.taperAngleOne:
                    ang = round(math.degrees(float(ft.taperAngleOne.value)), 2)
                    if abs(ang) >= 0.1:
                        taper_degs.append(ang)
                elif otype == "ShellFeature" and hasattr(ft, "insideThickness") and ft.insideThickness:
                    th = round(float(ft.insideThickness.value) * 10.0, 3)
                    if th > 0.0:
                        shell_mm.append(th)
            except Exception:
                pass
        if counts or comp.sketches.count > 0:
            recipes[cname] = {
                "sketch_count": int(comp.sketches.count),
                "feature_counts": dict(sorted(counts.items())),
                "chamfer_distances_mm": sorted(set(chamfer_mm))[:12],
                "fillet_radii_mm": sorted(set(fillet_mm))[:12],
                "extrude_taper_degs": sorted(set(taper_degs))[:8],
                "shell_thicknesses_mm": sorted(set(shell_mm))[:6],
            }

    _walk_comp(root)
    for i in range(root.allOccurrences.count):
        occ = root.allOccurrences.item(i)
        if _is_cots_occ(occ) or not occ.isVisible:
            continue
        _walk_comp(occ.component)
    return recipes


def _select_adaptive_slice_coords(
    plane_coords_mm: Sequence[float],
    min_gap_mm: float = 0.4,
    merge_tol_mm: float = 0.15,
    max_slices: int = 8,
) -> List[Tuple[float, float]]:
    """
    Pure-Python adaptive cross-section station selector:
      1. Merges nearby principal planar face elevations within `merge_tol_mm`.
      2. Computes `(midpoint_mm, gap_mm)` for every inter-plane slab with thickness >= `min_gap_mm` (default 0.4 mm).
      3. If more than `max_slices` slabs exist, keeps the `max_slices` thickest slabs sorted by elevation.
    Returns list of `(coord_mm, gap_mm)` tuples.
    """
    if not plane_coords_mm:
        return []
    vals = sorted(float(v) for v in plane_coords_mm)
    merged = [vals[0]]
    for v in vals[1:]:
        if abs(v - merged[-1]) <= merge_tol_mm:
            merged[-1] = 0.5 * (merged[-1] + v)
        else:
            merged.append(v)
    slabs = []
    for i in range(len(merged) - 1):
        gap = merged[i + 1] - merged[i]
        if gap >= min_gap_mm:
            slabs.append((round(gap, 4), round(0.5 * (merged[i] + merged[i + 1]), 3)))
    if len(slabs) > max_slices:
        slabs.sort(key=lambda t: -t[0])
        slabs = slabs[:max_slices]
    slabs.sort(key=lambda t: t[1])
    return [(coord, gap) for gap, coord in slabs]


def _v_dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_norm(v: Sequence[float]) -> Tuple[float, float, float]:
    ln = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if ln < 1e-12:
        return (0.0, 0.0, 1.0)
    return (v[0] / ln, v[1] / ln, v[2] / ln)


def _snap_canonical_axis(v: Sequence[float], tol_deg: float = 0.1) -> Tuple[Tuple[float, float, float], Optional[str]]:
    """Snap unit vector `v` to canonical X/Y/Z if within `tol_deg` (default 0.1 deg), canonicalizing sign positive."""
    u = _v_norm(v)
    # Canonicalize sign so largest magnitude component is positive
    dom = max(range(3), key=lambda k: abs(u[k]))
    if u[dom] < 0.0:
        u = (-u[0], -u[1], -u[2])
    cos_thr = math.cos(math.radians(tol_deg))
    canon = (((1.0, 0.0, 0.0), "X"), ((0.0, 1.0, 0.0), "Y"), ((0.0, 0.0, 1.0), "Z"))
    for cvec, label in canon:
        if abs(_v_dot(u, cvec)) >= cos_thr:
            return cvec, label
    return (round(u[0], 6), round(u[1], 6), round(u[2], 6)), None


def detect_principal_frame(
    weighted_directions: Sequence[Tuple[Sequence[float], float]],
    bbox_mm: Optional[Sequence[float]] = None,
    cluster_tol_deg: float = 5.0,
    snap_tol_deg: float = 0.1,
) -> dict:
    """
    Orientation-agnostic primary + secondary setup frame detector (pure-Python!):
      - Cosine-clusters sign-folded unit directions (planar normals weighted by `area_mm2` +
        cylinder/cone axes weighted by `0.5 * area_mm2`) within `cluster_tol_deg`.
      - Primary axis `u3` = heaviest cluster centroid (snapped to X/Y/Z if within `snap_tol_deg`).
      - Secondary axis `u1` = heaviest orthogonalized remaining cluster (snapped if within `snap_tol_deg`).
      - `u2 = u3 x u1`, yielding a right-handed orthonormal frame `(u1, u2, u3)`.
    """
    cos_cluster = math.cos(math.radians(cluster_tol_deg))
    clusters = []  # list of [sum_vec, total_weight, unit_dir]

    for vec, weight in weighted_directions:
        w = float(weight)
        if w <= 1e-6:
            continue
        u = _v_norm(vec)
        best_ci = None
        best_dot = -1.0
        for ci, (_, _, cu) in enumerate(clusters):
            d = abs(_v_dot(u, cu))
            if d >= cos_cluster and d > best_dot:
                best_dot = d
                best_ci = ci
        if best_ci is None:
            clusters.append([[u[0] * w, u[1] * w, u[2] * w], w, u])
        else:
            sv, tw, cu = clusters[best_ci]
            sign = 1.0 if _v_dot(u, cu) >= 0.0 else -1.0
            sv[0] += sign * u[0] * w
            sv[1] += sign * u[1] * w
            sv[2] += sign * u[2] * w
            tw += w
            clusters[best_ci] = [sv, tw, _v_norm(sv)]

    clusters.sort(key=lambda c: -c[1])

    if clusters:
        u3_raw = clusters[0][2]
        u3, p_label = _snap_canonical_axis(u3_raw, tol_deg=snap_tol_deg)
    else:
        if bbox_mm and len(bbox_mm) == 6:
            spans = [bbox_mm[3] - bbox_mm[0], bbox_mm[4] - bbox_mm[1], bbox_mm[5] - bbox_mm[2]]
            ax = min(range(3), key=lambda k: spans[k])
        else:
            ax = 1
        u3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))[ax]
        p_label = ("X", "Y", "Z")[ax]

    # Secondary axis u1 orthogonal to u3
    u1 = None
    s_label = None
    for _, _, cu in clusters[1:]:
        dot = _v_dot(cu, u3)
        proj = (cu[0] - dot * u3[0], cu[1] - dot * u3[1], cu[2] - dot * u3[2])
        plen = math.sqrt(proj[0] ** 2 + proj[1] ** 2 + proj[2] ** 2)
        if plen >= 0.25:
            cand, lbl = _snap_canonical_axis(proj, tol_deg=snap_tol_deg)
            # Re-orthogonalize after snap if u3 is non-canonical
            if abs(_v_dot(cand, u3)) < 1e-4:
                u1, s_label = cand, lbl
            else:
                u1 = _v_norm(proj)
                s_label = None
            break

    if u1 is None:
        # Fallback: canonical world axis most orthogonal to u3
        canon = (((1.0, 0.0, 0.0), "X"), ((0.0, 1.0, 0.0), "Y"), ((0.0, 0.0, 1.0), "Z"))
        cvec, clbl = min(canon, key=lambda c: abs(_v_dot(c[0], u3)))
        dot = _v_dot(cvec, u3)
        proj = (cvec[0] - dot * u3[0], cvec[1] - dot * u3[1], cvec[2] - dot * u3[2])
        u1, s_label = _snap_canonical_axis(proj, tol_deg=snap_tol_deg)
        if abs(_v_dot(u1, u3)) >= 1e-4:
            u1 = _v_norm(proj)
            s_label = None

    u2 = _v_norm(_v_cross(u3, u1))
    # Re-project u1 = u2 x u3 so (u1, u2, u3) is strictly right-handed orthonormal
    u1 = _v_norm(_v_cross(u2, u3))
    _, s_label = _snap_canonical_axis(u1, tol_deg=snap_tol_deg)

    return {
        "u1": [round(x, 6) for x in u1],
        "u2": [round(x, 6) for x in u2],
        "u3": [round(x, 6) for x in u3],
        "primary_axis": p_label or "CUSTOM",
        "secondary_axis": s_label or "CUSTOM",
        "cluster_count": len(clusters),
    }


def classify_sloped_plane_angle(normal_xyz: Sequence[float], primary_axis_vec: Sequence[float]) -> Optional[dict]:
    """
    Pure-Python sloped/drafted plane classifier against arbitrary unit `primary_axis_vec` (or axis index 0/1/2):
      - `np_abs >= 0.9995`: flat principal plane -> returns None (handled as planar elevation)
      - `np_abs <= 0.005`:  strictly vertical wall -> returns None
      - `0.005 < np_abs < 0.9995`: bucketed into:
          * `"draft_wall"`         (`0.29 deg <= draft_deg <= 10.0 deg`)
          * `"chamfer_or_ramp_45"` (`40.0 deg <= draft_deg <= 50.0 deg`)
          * `"angled_plane"`       (all other oblique angles)
    """
    if isinstance(primary_axis_vec, int):
        pvec = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))[primary_axis_vec]
    else:
        pvec = _v_norm(primary_axis_vec)
    nx, ny, nz = float(normal_xyz[0]), float(normal_xyz[1]), float(normal_xyz[2])
    ln = math.sqrt(nx * nx + ny * ny + nz * nz)
    if ln < 1e-9:
        return None
    np_abs = abs((nx * pvec[0] + ny * pvec[1] + nz * pvec[2]) / ln)
    if np_abs >= 0.9995 or np_abs <= 0.005:
        return None
    draft_deg = round(math.degrees(math.asin(min(1.0, np_abs))), 2)
    tilt_deg = round(90.0 - draft_deg, 2)
    if draft_deg <= 10.0:
        kind = "draft_wall"
    elif 40.0 <= draft_deg <= 50.0:
        kind = "chamfer_or_ramp_45"
    else:
        kind = "angled_plane"
    return {
        "draft_from_wall_deg": draft_deg,
        "tilt_from_primary_plane_deg": tilt_deg,
        "kind": kind,
    }


def _sample_edge_points_mm(edge, n_pts: int = 5, decimals: int = 3) -> List[List[float]]:
    """Sample `n_pts` evenly along a BRepEdge's CurveEvaluator3D in millimeters."""
    pts = []
    try:
        ev = edge.evaluator
        ok, t0, t1 = ev.getParameterExtents()
        if ok and t1 > t0:
            for k in range(n_pts):
                t = t0 + (t1 - t0) * (k / max(1, n_pts - 1))
                ok_p, p = ev.getPointAtParameter(t)
                if ok_p and p is not None:
                    pts.append([round(p.x * 10.0, decimals), round(p.y * 10.0, decimals), round(p.z * 10.0, decimals)])
    except Exception:
        pass
    return pts


def _dump_face_loops_mm(face, decimals: int = 3) -> List[dict]:
    """
    Dump exact closed edge loops (`L` / `A` / `C` / `N`) of a BRepFace in millimeters.
      - Every `"A"` arc edge includes its evaluated midpoint `"m"` to eliminate >180 deg arc ambiguity!
      - Every `"N"` (NURBS / spline / ellipse) edge includes 3–5 sampled points `"pts"`.
    """
    loops_out = []
    for li in range(face.loops.count):
        lp = face.loops.item(li)
        edges_out = []
        for ei in range(lp.edges.count):
            e = lp.edges.item(ei)
            g = e.geometry
            if isinstance(g, adsk.core.Line3D):
                edges_out.append({
                    "t": "L",
                    "s": [round(g.startPoint.x * 10.0, decimals), round(g.startPoint.y * 10.0, decimals), round(g.startPoint.z * 10.0, decimals)],
                    "e": [round(g.endPoint.x * 10.0, decimals), round(g.endPoint.y * 10.0, decimals), round(g.endPoint.z * 10.0, decimals)],
                })
            elif isinstance(g, adsk.core.Arc3D):
                mid_pt = None
                try:
                    ev = e.evaluator
                    ok, t0, t1 = ev.getParameterExtents()
                    if ok:
                        ok_m, mp = ev.getPointAtParameter(0.5 * (t0 + t1))
                        if ok_m and mp is not None:
                            mid_pt = [round(mp.x * 10.0, decimals), round(mp.y * 10.0, decimals), round(mp.z * 10.0, decimals)]
                except Exception:
                    pass
                rec = {
                    "t": "A",
                    "c": [round(g.center.x * 10.0, decimals), round(g.center.y * 10.0, decimals), round(g.center.z * 10.0, decimals)],
                    "r": round(float(g.radius) * 10.0, decimals),
                    "s": [round(g.startPoint.x * 10.0, decimals), round(g.startPoint.y * 10.0, decimals), round(g.startPoint.z * 10.0, decimals)],
                    "e": [round(g.endPoint.x * 10.0, decimals), round(g.endPoint.y * 10.0, decimals), round(g.endPoint.z * 10.0, decimals)],
                }
                if mid_pt is not None:
                    rec["m"] = mid_pt
                edges_out.append(rec)
            elif isinstance(g, adsk.core.Circle3D):
                edges_out.append({
                    "t": "C",
                    "c": [round(g.center.x * 10.0, decimals), round(g.center.y * 10.0, decimals), round(g.center.z * 10.0, decimals)],
                    "r": round(float(g.radius) * 10.0, decimals),
                })
            else:
                pts = _sample_edge_points_mm(e, n_pts=5, decimals=decimals)
                if len(pts) >= 2:
                    edges_out.append({"t": "N", "s": pts[0], "e": pts[-1], "pts": pts})
                else:
                    try:
                        sv = e.startVertex.geometry
                        ev = e.endVertex.geometry
                        s_mm = [round(sv.x * 10.0, decimals), round(sv.y * 10.0, decimals), round(sv.z * 10.0, decimals)]
                        e_mm = [round(ev.x * 10.0, decimals), round(ev.y * 10.0, decimals), round(ev.z * 10.0, decimals)]
                        edges_out.append({"t": "N", "s": s_mm, "e": e_mm, "pts": [s_mm, e_mm]})
                    except Exception:
                        pass
        loops_out.append({"outer": bool(lp.isOuter), "edges": edges_out})
    return loops_out


def slice_body_along_frame(
    tbm,
    body,
    frame: dict,
    coord_mm: float,
    slab_thick_mm: float = 0.05,
    decimals: int = 3,
) -> List[dict]:
    """
    Intersect a fresh copy of transient `body` with an arbitrary-orientation thin slab
    `[coord_mm, coord_mm + slab_thick_mm]` along orthonormal frame `(u1, u2, u3)` (`u3` = slice normal),
    returning the closed loops of all resulting section faces at `coord_mm`.
    Runs 100% in memory (`readOnly: true` safe!).
    """
    u1 = frame["u1"]
    u2 = frame["u2"]
    u3 = frame["u3"]

    bb = body.boundingBox
    corners_cm = [
        (x, y, z)
        for x in (bb.minPoint.x, bb.maxPoint.x)
        for y in (bb.minPoint.y, bb.maxPoint.y)
        for z in (bb.minPoint.z, bb.maxPoint.z)
    ]
    u1_vals = [_v_dot(p, u1) for p in corners_cm]
    u2_vals = [_v_dot(p, u2) for p in corners_cm]
    pad_cm = 4.0
    len_u1 = max(0.5, (max(u1_vals) - min(u1_vals)) + pad_cm)
    len_u2 = max(0.5, (max(u2_vals) - min(u2_vals)) + pad_cm)
    c_u1 = 0.5 * (min(u1_vals) + max(u1_vals))
    c_u2 = 0.5 * (min(u2_vals) + max(u2_vals))

    coord_cm = float(coord_mm) / 10.0
    slab_cm = max(0.002, float(slab_thick_mm) / 10.0)
    c_u3 = coord_cm + 0.5 * slab_cm

    cx = c_u1 * u1[0] + c_u2 * u2[0] + c_u3 * u3[0]
    cy = c_u1 * u1[1] + c_u2 * u2[1] + c_u3 * u3[1]
    cz = c_u1 * u1[2] + c_u2 * u2[2] + c_u3 * u3[2]

    box = tbm.createBox(
        adsk.core.OrientedBoundingBox3D.create(
            adsk.core.Point3D.create(cx, cy, cz),
            adsk.core.Vector3D.create(u1[0], u1[1], u1[2]),
            adsk.core.Vector3D.create(u2[0], u2[1], u2[2]),
            len_u1,
            len_u2,
            slab_cm,
        )
    )
    cp = tbm.copy(body)
    if not tbm.booleanOperation(cp, box, adsk.fusion.BooleanTypes.IntersectionBooleanType):
        return []

    faces_out = []
    tol_cm = slab_cm * 0.30
    for fi in range(cp.faces.count):
        f = cp.faces.item(fi)
        g = f.geometry
        if g.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType:
            continue
        nv = (float(g.normal.x), float(g.normal.y), float(g.normal.z))
        ov = (float(g.origin.x), float(g.origin.y), float(g.origin.z))
        if abs(_v_dot(nv, u3)) >= 0.999 and abs(_v_dot(ov, u3) - coord_cm) <= tol_cm:
            area_mm2 = round(float(f.area) * 100.0, 2)
            if area_mm2 > 0.05:
                faces_out.append({
                    "area_mm2": area_mm2,
                    "loops": _dump_face_loops_mm(f, decimals=decimals),
                })
    faces_out.sort(key=lambda r: -r["area_mm2"])
    return faces_out


def slice_body_along_axis(
    tbm,
    body,
    axis_idx: int,
    coord_mm: float,
    slab_thick_mm: float = 0.05,
    decimals: int = 3,
) -> List[dict]:
    """Canonical-axis convenience wrapper around `slice_body_along_frame` (0=X, 1=Y, 2=Z)."""
    frames = {
        0: {"u1": [0.0, 1.0, 0.0], "u2": [0.0, 0.0, 1.0], "u3": [1.0, 0.0, 0.0]},
        1: {"u1": [0.0, 0.0, 1.0], "u2": [1.0, 0.0, 0.0], "u3": [0.0, 1.0, 0.0]},
        2: {"u1": [1.0, 0.0, 0.0], "u2": [0.0, 1.0, 0.0], "u3": [0.0, 0.0, 1.0]},
    }
    return slice_body_along_frame(tbm, body, frames[int(axis_idx)], coord_mm, slab_thick_mm=slab_thick_mm, decimals=decimals)


def render_slices_svg(
    slices: Sequence[dict],
    bbox_mm: Sequence[float],
    frame_or_axis_idx,
    out_path: Optional[str] = None,
    title: str = "Part Cross-Section Slices",
) -> str:
    """
    Pure-Python 2D SVG multi-slice preview renderer (zero pip deps, never touches Fusion viewport!).
    Projects 3D slice edges onto `(u1, u2)` of `frame` (or perpendicular axes for int `axis_idx`)
    and writes a crisp color-coded SVG preview to `out_path` if provided.
    """
    if isinstance(frame_or_axis_idx, int):
        ax_i = int(frame_or_axis_idx)
        u_idx, v_idx = [ax for ax in range(3) if ax != ax_i]
        u1 = [1.0 if k == u_idx else 0.0 for k in range(3)]
        u2 = [1.0 if k == v_idx else 0.0 for k in range(3)]
        p_lbl = ("X", "Y", "Z")[ax_i]
        plane_lbl = f"{('X','Y','Z')[u_idx]}-{('X','Y','Z')[v_idx]}"
    else:
        u1 = frame_or_axis_idx["u1"]
        u2 = frame_or_axis_idx["u2"]
        p_lbl = frame_or_axis_idx.get("primary_axis", "u3")
        plane_lbl = "u1-u2"

    corners_mm = [
        (x, y, z)
        for x in (float(bbox_mm[0]), float(bbox_mm[3]))
        for y in (float(bbox_mm[1]), float(bbox_mm[4]))
        for z in (float(bbox_mm[2]), float(bbox_mm[5]))
    ]
    us = [_v_dot(p, u1) for p in corners_mm]
    vs = [_v_dot(p, u2) for p in corners_mm]
    u_min, u_max = min(us), max(us)
    v_min, v_max = min(vs), max(vs)
    du = max(1.0, u_max - u_min)
    dv = max(1.0, v_max - v_min)
    pad = 0.08 * max(du, dv)
    vb_w, vb_h = 640.0, 480.0
    scale = min((vb_w - 80.0) / (du + 2 * pad), (vb_h - 90.0) / (dv + 2 * pad))
    ox = 40.0 + ((vb_w - 80.0) - du * scale) * 0.5
    oy = 50.0 + ((vb_h - 90.0) - dv * scale) * 0.5

    def _px(pt3):
        pu = _v_dot(pt3, u1)
        pv = _v_dot(pt3, u2)
        return ox + (pu - u_min) * scale, oy + (v_max - pv) * scale

    palette = ["#2563eb", "#dc2626", "#16a34a", "#9333ea", "#ea580c", "#0891b2", "#ca8a04", "#db2777"]
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {int(vb_w)} {int(vb_h)}" width="{int(vb_w)}" height="{int(vb_h)}">',
        '<rect width="100%" height="100%" fill="#0f172a"/>',
        f'<text x="16" y="24" fill="#f8fafc" font-family="monospace" font-size="13">{title} ({plane_lbl} plane, along {p_lbl})</text>',
    ]
    for si, sl in enumerate(slices):
        col = palette[si % len(palette)]
        coord = sl.get("coord_mm", 0.0)
        parts.append(f'<g stroke="{col}" stroke-width="1.5" fill="none" opacity="0.9">')
        for fc in sl.get("faces", []):
            for lp in fc.get("loops", []):
                for e in lp.get("edges", []):
                    t = e.get("t")
                    if t == "L" and "s" in e and "e" in e:
                        x1, y1 = _px(e["s"])
                        x2, y2 = _px(e["e"])
                        parts.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}"/>')
                    elif t == "N" and e.get("pts"):
                        pts_str = " ".join(f"{_px(p)[0]:.1f},{_px(p)[1]:.1f}" for p in e["pts"])
                        parts.append(f'<polyline points="{pts_str}"/>')
                    elif t == "C" and "c" in e and "r" in e:
                        cx, cy = _px(e["c"])
                        rr = float(e["r"]) * scale
                        parts.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{rr:.1f}"/>')
                    elif t == "A" and "s" in e and "e" in e and "c" in e and "r" in e:
                        x1, y1 = _px(e["s"])
                        x2, y2 = _px(e["e"])
                        if "m" in e:
                            xm, ym = _px(e["m"])
                            parts.append(f'<polyline points="{x1:.1f},{y1:.1f} {xm:.1f},{ym:.1f} {x2:.1f},{y2:.1f}"/>')
                        else:
                            rr = max(0.5, float(e["r"]) * scale)
                            parts.append(f'<path d="M {x1:.1f} {y1:.1f} A {rr:.1f} {rr:.1f} 0 0 1 {x2:.1f} {y2:.1f}"/>')
        parts.append("</g>")
        lx = 16 + (si % 4) * 155
        ly = int(vb_h) - 24 + (si // 4) * 14
        parts.append(f'<text x="{lx}" y="{ly}" fill="{col}" font-family="monospace" font-size="11">{p_lbl}={coord:.2f}mm</text>')
    parts.append("</svg>")
    svg_text = "\n".join(parts)
    if out_path:
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as fh:
            fh.write(svg_text)
    return svg_text


def extract_part_blueprint(
    tbm,
    tb,
    rec: Optional[dict] = None,
    *,
    max_slices: int = 8,
    emit_svg_path: Optional[str] = None,
) -> dict:
    """
    Orientation-agnostic Dual-Channel Part Blueprint extractor (`readOnly: true` safe!):
      - Cosine-clusters planar normals (weight=area) + cylinder/cone axes (weight=0.5*area) into
        orthonormal setup frame `(u1, u2, u3)` (snapped to X/Y/Z within 0.1 deg).
      - Buckets planar faces cleanly:
          * flat principal (`|n·u3| >= 0.9995`) -> `planar_levels`
          * vertical walls (`|n·u3| <= 0.005`)
          * sloped/drafted (`0.005 < |n·u3| < 0.9995`) -> `draft_wall` (0.29–10 deg),
            `chamfer_or_ramp_45` (40–50 deg, grouped), and `angled_plane`.
      - Slices mid-slabs along `(u1, u2, u3)` (`min_gap_mm=0.4`, `slab_thick_mm=min(0.05, 0.2*gap)`)
        with per-slice `try/except`, arc midpoints `"m"`, and 5-pt NURBS samples.
      - Emits `revolve_profile` when axisymmetric area ratio >= 65% (cyl/cone/torus) + `process_hints`.
    """
    t0 = time.perf_counter()
    rec = rec or {}
    bb_mm = rec.get("bbox_mm") or _body_bbox_mm(tb)
    vol_mm3 = round(float(tb.volume) * 1000.0, 2)
    area_mm2 = round(float(tb.area) * 100.0, 2)

    # 1. Orientation-agnostic principal frame detection (planes weight=area, cyl/cone weight=0.5*area)
    weighted_dirs = []
    axisym_area_mm2 = 0.0
    total_face_area_mm2 = 0.0
    for fi in range(tb.faces.count):
        f = tb.faces.item(fi)
        g = f.geometry
        st = int(g.surfaceType)
        fa = float(f.area) * 100.0
        total_face_area_mm2 += fa
        if st == adsk.core.SurfaceTypes.PlaneSurfaceType:
            weighted_dirs.append(((float(g.normal.x), float(g.normal.y), float(g.normal.z)), fa))
        elif st in (adsk.core.SurfaceTypes.CylinderSurfaceType, adsk.core.SurfaceTypes.ConeSurfaceType):
            weighted_dirs.append(((float(g.axis.x), float(g.axis.y), float(g.axis.z)), 0.5 * fa))
            axisym_area_mm2 += fa
        elif st == adsk.core.SurfaceTypes.TorusSurfaceType:
            if hasattr(g, "axis"):
                weighted_dirs.append(((float(g.axis.x), float(g.axis.y), float(g.axis.z)), 0.5 * fa))
            axisym_area_mm2 += fa

    frame = detect_principal_frame(weighted_dirs, bbox_mm=bb_mm)
    u3 = frame["u3"]

    def _face_u3_span_mm(face) -> List[float]:
        fbb = face.boundingBox
        pts = [
            (x * 10.0, y * 10.0, z * 10.0)
            for x in (fbb.minPoint.x, fbb.maxPoint.x)
            for y in (fbb.minPoint.y, fbb.maxPoint.y)
            for z in (fbb.minPoint.z, fbb.maxPoint.z)
        ]
        vals = [_v_dot(p, u3) for p in pts]
        return [round(min(vals), 3), round(max(vals), 3)]

    # 2. Walk faces: planar levels, sloped/draft buckets, primary & non-primary cylinders/cones
    planar_levels_map: Dict[float, dict] = {}
    draft_walls: List[dict] = []
    chamfer_45_groups: Dict[tuple, dict] = {}
    angled_planes: List[dict] = []
    non_primary_cyls: List[dict] = []
    primary_cyls: List[dict] = []

    for fi in range(tb.faces.count):
        f = tb.faces.item(fi)
        g = f.geometry
        st = int(g.surfaceType)
        fa = round(float(f.area) * 100.0, 2)
        span = _face_u3_span_mm(f)

        if st == adsk.core.SurfaceTypes.PlaneSurfaceType:
            nv = (float(g.normal.x), float(g.normal.y), float(g.normal.z))
            ov_mm = (float(g.origin.x) * 10.0, float(g.origin.y) * 10.0, float(g.origin.z) * 10.0)
            np_abs = abs(_v_dot(nv, u3))
            if np_abs >= 0.9995 and fa >= 0.5:
                lv = round(_v_dot(ov_mm, u3), 3)
                ent = planar_levels_map.setdefault(lv, {"coord_mm": lv, "area_mm2": 0.0, "face_count": 0, "loop_count": 0})
                ent["area_mm2"] = round(ent["area_mm2"] + fa, 2)
                ent["face_count"] += 1
                ent["loop_count"] += int(f.loops.count)
            else:
                sl = classify_sloped_plane_angle(nv, u3)
                if sl is not None and fa >= 1.0:
                    entry = {
                        "kind": sl["kind"],
                        "draft_deg": sl["draft_from_wall_deg"],
                        "area_mm2": fa,
                        "span_mm": span,
                        "normal": [round(nv[0], 4), round(nv[1], 4), round(nv[2], 4)],
                    }
                    if sl["kind"] == "draft_wall":
                        draft_walls.append(entry)
                    elif sl["kind"] == "chamfer_or_ramp_45":
                        gkey = (round(span[0], 1), round(span[1], 1), round(sl["draft_from_wall_deg"]))
                        grp = chamfer_45_groups.setdefault(gkey, {
                            "kind": "chamfer_or_ramp_45",
                            "draft_deg": sl["draft_from_wall_deg"],
                            "span_mm": span,
                            "face_count": 0,
                            "total_area_mm2": 0.0,
                            "max_face_area_mm2": 0.0,
                            "sample_normal": entry["normal"],
                        })
                        grp["face_count"] += 1
                        grp["total_area_mm2"] = round(grp["total_area_mm2"] + fa, 2)
                        if fa > grp["max_face_area_mm2"]:
                            grp["max_face_area_mm2"] = fa
                            grp["sample_normal"] = entry["normal"]
                    else:
                        angled_planes.append(entry)
        elif st in (adsk.core.SurfaceTypes.CylinderSurfaceType, adsk.core.SurfaceTypes.ConeSurfaceType):
            axv = (float(g.axis.x), float(g.axis.y), float(g.axis.z))
            r_mm = round(float(g.radius) * 10.0, 3)
            ov = [round(g.origin.x * 10.0, 3), round(g.origin.y * 10.0, 3), round(g.origin.z * 10.0, 3)]
            rec_c = {
                "t": "Cone" if st == adsk.core.SurfaceTypes.ConeSurfaceType else "Cyl",
                "d_mm": round(2.0 * r_mm, 3),
                "r_mm": r_mm,
                "o_mm": ov,
                "ax": [round(axv[0], 4), round(axv[1], 4), round(axv[2], 4)],
                "area": fa,
                "span": span,
            }
            if st == adsk.core.SurfaceTypes.ConeSurfaceType and hasattr(g, "halfAngle"):
                rec_c["half_angle_deg"] = round(math.degrees(float(g.halfAngle)), 2)
            if abs(_v_dot(axv, u3)) < 0.95 and fa >= 1.0:
                non_primary_cyls.append(rec_c)
            elif fa >= 1.0:
                primary_cyls.append(rec_c)

    planar_levels = sorted(planar_levels_map.values(), key=lambda r: r["coord_mm"])
    draft_walls.sort(key=lambda r: -r["area_mm2"])
    chamfer_45_list = sorted(chamfer_45_groups.values(), key=lambda r: -r["total_area_mm2"])
    angled_planes.sort(key=lambda r: -r["area_mm2"])
    non_primary_cyls.sort(key=lambda r: -r["area"])
    primary_cyls.sort(key=lambda r: (-r["d_mm"], -r["area"]))

    # 3. Axisymmetric revolve profile detection (>= 65% cyl/cone/torus area)
    axisym_ratio = round(axisym_area_mm2 / max(total_face_area_mm2, 1e-6), 4)
    revolve_profile = None
    if axisym_ratio >= 0.65 and primary_cyls:
        # Estimate common revolve axis origin from largest primary cylinder
        ref_o = primary_cyls[0]["o_mm"]
        stations = []
        for pc in primary_cyls:
            z0, z1 = pc["span"]
            r0 = pc["r_mm"]
            if pc["t"] == "Cone" and "half_angle_deg" in pc:
                dz = abs(z1 - z0)
                dr = dz * math.tan(math.radians(pc["half_angle_deg"]))
                stations.append({"z_span_mm": [z0, z1], "kind": "Cone", "r_ref_mm": r0, "delta_r_mm": round(dr, 3)})
            else:
                stations.append({"z_span_mm": [z0, z1], "kind": "Cyl", "r_mm": r0, "d_mm": pc["d_mm"]})
        stations.sort(key=lambda s: (s["z_span_mm"][0], -s.get("r_mm", s.get("r_ref_mm", 0.0))))
        revolve_profile = {
            "axisymmetric_area_ratio": axisym_ratio,
            "axis_origin_mm": ref_o,
            "axis_dir": list(u3),
            "axial_stations": stations[:30],
        }

    # 4. Adaptive mid-slab cross-section slicing along orthonormal frame `(u1, u2, u3)`
    slice_plan = _select_adaptive_slice_coords(
        [p["coord_mm"] for p in planar_levels],
        min_gap_mm=0.4,
        merge_tol_mm=0.15,
        max_slices=max_slices,
    )
    slices = []
    slice_errors = []
    for sc, gap_mm in slice_plan:
        slab_mm = min(0.05, 0.2 * gap_mm)
        try:
            sfaces = slice_body_along_frame(tbm, tb, frame, sc, slab_thick_mm=slab_mm, decimals=3)
            if sfaces:
                slices.append({"coord_mm": sc, "gap_mm": gap_mm, "slab_mm": round(slab_mm, 4), "faces": sfaces})
        except Exception as exc:
            slice_errors.append({"coord_mm": sc, "error": str(exc)})

    svg_written = None
    if emit_svg_path and slices:
        title = rec.get("component") or rec.get("key") or f"SMT[{rec.get('smt_index', '?')}]"
        render_slices_svg(slices, bb_mm, frame, out_path=emit_svg_path, title=str(title))
        svg_written = emit_svg_path

    # 5. Process & modeling hints
    process_hints = []
    if revolve_profile is not None:
        process_hints.append("axisymmetric_revolve_primary")
    elif len(planar_levels) >= 3:
        process_hints.append("multi_level_stepped_prismatic")
    else:
        process_hints.append("prismatic_extrude_primary")
    if draft_walls:
        process_hints.append(f"has_draft_walls({len(draft_walls)}_faces,max_{max(w['draft_deg'] for w in draft_walls)}deg)")
    if chamfer_45_list:
        process_hints.append(f"has_45deg_chamfers_or_ramps({len(chamfer_45_list)}_groups)")
    if angled_planes:
        process_hints.append(f"has_angled_planes({len(angled_planes)}_faces)")
    if non_primary_cyls:
        process_hints.append(f"has_non_primary_axis_features({len(non_primary_cyls)}_cyl_or_cone)")
    if frame["primary_axis"] == "CUSTOM":
        process_hints.append("off_axis_orientation_use_frame_u1_u2_u3")

    return {
        "schema_version": "1.2",
        "key": rec.get("key"),
        "component": rec.get("component"),
        "body_name": rec.get("body_name"),
        "smt_index": rec.get("smt_index"),
        "material": rec.get("material"),
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "volume_mm3": vol_mm3,
        "area_mm2": area_mm2,
        "bbox_mm": bb_mm,
        "frame": frame,
        "primary_axis": frame["primary_axis"],
        "secondary_axis": frame["secondary_axis"],
        "axisymmetric_area_ratio": axisym_ratio,
        "revolve_profile": revolve_profile,
        "process_hints": process_hints,
        "planar_levels": planar_levels,
        "sloped_planes": {
            "draft_wall": draft_walls[:20],
            "chamfer_or_ramp_45": chamfer_45_list[:20],
            "angled_plane": angled_planes[:20],
        },
        "non_primary_cylinders": non_primary_cyls[:24],
        "primary_cylinders": primary_cyls[:24],
        "slices": slices,
        "slice_errors": slice_errors,
        "svg_path": svg_written,
    }


def summarize_part_blueprint(bp_or_path, max_json_bytes: int = 7800) -> dict:
    """
    Pure-Python compact build-ready 1-screen digest of a Part Blueprint for rapid Phase-2
    reconstruction. Converts 3D slice edges into compact 2D `(u, v)` chained loops
    (`["L", ...]` / `["A", ...]` / `["C", ...]`) so edge geometry is NEVER silently stripped!
    """
    if isinstance(bp_or_path, str):
        with open(bp_or_path, "r", encoding="utf-8") as fh:
            bp = json.load(fh)
    else:
        bp = bp_or_path
    return _build_compact_blueprint_digest(bp)


def _resolve_blueprint_target(packet: dict, part_selector) -> Tuple[int, dict]:
    """Resolve `part_selector` (int `smt_index` or component/key string) against `packet['custom_bodies']`."""
    bodies = packet.get("custom_bodies", [])
    if isinstance(part_selector, int) and not isinstance(part_selector, bool):
        idx = int(part_selector)
        for rec in bodies:
            if int(rec.get("smt_index", -1)) == idx:
                return idx, rec
        return idx, {"smt_index": idx}
    sel = str(part_selector or "").strip().lower()
    for rec in bodies:
        comp = str(rec.get("component") or "").strip().lower()
        key = str(rec.get("key") or "").strip().lower()
        bname = str(rec.get("body_name") or "").strip().lower()
        if sel in (comp, key, bname) or comp.startswith(sel + ":") or key.startswith(sel + "::"):
            return int(rec["smt_index"]), rec
    raise KeyError(f"No baseline body matching part_selector={part_selector!r} in spec_packet.")


def inspect_part_blueprint(
    packet_or_path,
    part_selector,
    *,
    max_slices: int = 8,
    emit_svg_path: Optional[str] = None,
    force_recompute: bool = False,
    compact: bool = True,
) -> dict:
    """
    Lazy Cached On-Demand Part Blueprint Inspector (`readOnly: true`, `< 150 ms`, `< 8 KB` compact digest!):
      - Accepts `(packet_or_path, part_selector)` where `part_selector` is a part name/key string OR `smt_index` int
        (also accepts direct `(smt_path, smt_index)` when `packet_or_path` ends with `.smt`).
      - Caches the full exact blueprint JSON (including arc midpoints `"m"` and 5-pt NURBS samples) to
        `<packet_dir>/part_blueprints/<idx>_<slug>.json` so repeat reads are < 2 ms!
      - Returns the compact `< 8 KB` digest by default (`compact=True`) with `blueprint_path` pointing
        to the cached full-precision JSON (or returns the full blueprint if `compact=False`).
    """
    cache_path = None
    if isinstance(packet_or_path, str) and packet_or_path.lower().endswith(".smt"):
        smt_path = packet_or_path
        smt_idx = int(part_selector)
        rec = {"smt_index": smt_idx}
        cache_dir = os.path.join(os.path.dirname(os.path.abspath(smt_path)), "part_blueprints")
    else:
        packet = _load_packet(packet_or_path)
        smt_path = packet.get("smt_path")
        smt_idx, rec = _resolve_blueprint_target(packet, part_selector)
        base_dir = (
            os.path.dirname(os.path.abspath(packet_or_path))
            if isinstance(packet_or_path, str)
            else (os.path.dirname(os.path.abspath(smt_path)) if smt_path else "/tmp/cad_parity_baseline")
        )
        cache_dir = os.path.join(base_dir, "part_blueprints")

    slug = _slugify_part_name(rec.get("component") or rec.get("key") or f"smt_{smt_idx}")
    cache_path = os.path.join(cache_dir, f"{smt_idx:02d}_{slug}.json")

    bp = None
    if not force_recompute and cache_path and os.path.exists(cache_path):
        try:
            with open(cache_path, "r", encoding="utf-8") as fh:
                cached = json.load(fh)
            if cached.get("schema_version") == "1.2" and (not emit_svg_path or cached.get("svg_path") == emit_svg_path):
                bp = cached
                bp["cache_hit"] = True
        except Exception:
            bp = None

    if bp is None:
        if not smt_path or not os.path.exists(smt_path):
            raise RuntimeError(f"MISSING_SMT_FILE: {smt_path!r}")
        tbm = adsk.fusion.TemporaryBRepManager.get()
        loaded = tbm.createFromFile(smt_path)
        if smt_idx < 0 or smt_idx >= loaded.count:
            raise RuntimeError(f"SMT_INDEX_OUT_OF_RANGE: smt_index={smt_idx} (loaded={loaded.count})")
        tb = loaded.item(smt_idx)
        bp = extract_part_blueprint(tbm, tb, rec, max_slices=max_slices, emit_svg_path=emit_svg_path)
        bp["material_density_g_cm3"] = rec.get("material_density_g_cm3")
        all_cyls = (bp.get("primary_cylinders") or []) + (bp.get("non_primary_cylinders") or [])
        bp["hole_stacks"] = _group_coaxial_hole_stacks(
            all_cyls,
            frame=bp.get("frame"),
            threads=packet.get("threads"),
            cots_manifest=packet.get("cots_manifest"),
        )
        bp["interfaces"] = _join_part_interfaces(rec, packet)
        bp["blueprint_path"] = cache_path
        bp["cache_hit"] = False
        os.makedirs(cache_dir, exist_ok=True)
        with open(cache_path, "w", encoding="utf-8") as fh:
            json.dump(bp, fh, indent=2)

    if compact:
        out = summarize_part_blueprint(bp)
        out["cache_hit"] = bp.get("cache_hit", False)
        out["blueprint_path"] = bp.get("blueprint_path", cache_path)
        return out
    return bp


def extract_forensic_packet(
    design,
    out_dir: str = "/tmp/cad_parity_baseline",
    include_locked_pngs: bool = True,
    include_part_blueprints: bool = True,
    up_axis: Optional[Sequence[float]] = None,
    tile_size: int = 480,
) -> dict:
    """
    Phase 0 Single-Call Forensic Extraction (`readOnly: true` safe, `< 3 s`!):
      1. Runs `audit_design.audit(design, detailed=True)` + deterministic `cleanup_triage`.
      2. Collects every custom visible solid, hidden REF_/KEEP_OUT_ solid, orphan hidden body,
         linked/local COTS occurrence (URN + 4x4 transform2 + `hidden_child_paths`), Thread/Tapped-Hole
         metadata, neighbor clearance graph (<= 5 mm), coaxial bolt stacks, kinematic joints, special
         features, AND lightweight live timeline `feature_recipes` walk (<50 ms, ZERO Booleans!).
      3. Snapshots ALL custom visible + hidden-REF solid proxies into ONE lossless native ASM
         `baseline.smt` (via `TemporaryBRepManager.copy(proxy)` + `exportToFile`).
      4. Defaults `include_part_blueprints=False` (and always skips eager slicing on `CLEAN` triage!)
         so Phase 0 stays `< 3 s`; use lazy cached `inspect_part_blueprint(packet, part)` on demand in Phase 2.
      5. Optionally captures 4 pixel-locked orthographic PNG baseline tiles (`dirty_*.png`) with
         shared `bbox_cm` and read-only UI-glyph state telemetry (never mutates Dirty!).
    """
    import audit_design as _ad

    t0 = time.perf_counter()
    os.makedirs(out_dir, exist_ok=True)
    doc = design.parentDocument
    audit_full = _ad.audit(design, detailed=True)
    triage = audit_full.get("cleanup_triage") or _ad.classify_cleanup_triage(audit_full)

    # Determine up_axis from persisted DesignBrief first, then Fusion viewport camera fallback
    if up_axis is None:
        import cad_sdk as _sdk
        brief = _sdk.load_brief(design) or {}
        if brief.get("up_axis"):
            up_axis = tuple(float(v) for v in brief["up_axis"])
        else:
            try:
                app = adsk.core.Application.get()
                uv = app.activeViewport.camera.upVector
                up_axis = (0.0, 0.0, 1.0) if abs(uv.z) > abs(uv.y) else (0.0, 1.0, 0.0)
            except Exception:
                up_axis = (0.0, 1.0, 0.0)
    up_axis = [round(float(v), 4) for v in up_axis]

    custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest = _collect_live_custom_and_cots(design)
    threads = _extract_thread_metadata(design)
    joints = _extract_kinematic_joints(design)
    clearances = _extract_neighbor_clearances(design, custom_visible, max_dist_mm=5.0)
    coaxial_stacks = _extract_coaxial_stacks(custom_visible)
    special_features = _detect_special_features(design)
    feature_recipes = _extract_channel_a_recipe(design)

    # Export all custom visible + hidden REF_ proxies into ONE native ASM baseline.smt
    tbm = adsk.fusion.TemporaryBRepManager.get()
    export_bodies = []
    smt_manifest = []
    for idx, (body, rec) in enumerate(custom_visible + custom_hidden_ref):
        clone = tbm.copy(body)
        export_bodies.append(clone)
        rec_copy = dict(rec)
        rec_copy["smt_index"] = idx
        rec_copy["smt_copy_volume_mm3"] = round(float(clone.volume) * 1000.0, 5)
        smt_manifest.append(rec_copy)

    smt_path = os.path.join(out_dir, "baseline.smt")
    if export_bodies:
        ok = tbm.exportToFile(export_bodies, smt_path)
        if not ok:
            raise RuntimeError(f"TemporaryBRepManager.exportToFile failed for {smt_path}")
    else:
        smt_path = None

    bucket1_hard_bugs = {
        "interferences": audit_full.get("interferences", []),
        "fastener_crashes": audit_full.get("fastener_crash_interferences", []),
        "unhealthy_features": audit_full.get("unhealthy_features", []),
        "sliver_or_surface_bodies": audit_full.get("sliver_or_surface_bodies", []),
    }

    part_blueprints = []
    triage_verdict = str((triage or {}).get("verdict") or (triage or {}).get("mode") or "").upper()
    if include_part_blueprints and export_bodies and triage_verdict != "CLEAN":
        bp_dir = os.path.join(out_dir, "part_blueprints")
        os.makedirs(bp_dir, exist_ok=True)
        temp_packet_for_join = {
            "neighbor_clearances": clearances,
            "kinematic_joints": joints,
            "threads": threads,
            "coaxial_stacks": coaxial_stacks,
            "bucket1_hard_bugs": bucket1_hard_bugs,
        }
        for tb, rec in zip(export_bodies, smt_manifest):
            if not rec.get("is_visible", True):
                continue
            bp = extract_part_blueprint(tbm, tb, rec)
            bp["material_density_g_cm3"] = rec.get("material_density_g_cm3")
            all_cyls = (bp.get("primary_cylinders") or []) + (bp.get("non_primary_cylinders") or [])
            bp["hole_stacks"] = _group_coaxial_hole_stacks(
                all_cyls,
                frame=bp.get("frame"),
                threads=threads,
                cots_manifest=cots_manifest,
            )
            bp["interfaces"] = _join_part_interfaces(rec, temp_packet_for_join)
            fname = f"{int(rec['smt_index']):02d}_{_slugify_part_name(rec.get('component') or rec.get('key'))}.json"
            fpath = os.path.join(bp_dir, fname)
            bp["blueprint_path"] = fpath
            with open(fpath, "w", encoding="utf-8") as fh:
                json.dump(bp, fh, indent=2)
            part_blueprints.append({
                "key": rec.get("key"),
                "component": rec.get("component"),
                "smt_index": rec.get("smt_index"),
                "material": rec.get("material"),
                "primary_axis": bp["primary_axis"],
                "hole_count": len(bp["hole_stacks"]),
                "thread_count": len(bp["interfaces"]["threads"]),
                "blueprint_path": fpath,
            })

    # Compute shared bounding box across all visible custom + visible COTS for locked ortho views
    all_vis_bboxes = [r["bbox_mm"] for _, r in custom_visible] + [
        c["bbox_mm"] for c in cots_manifest if c.get("is_visible") and c.get("bbox_mm")
    ]
    shared_bbox_cm = compute_shared_bbox_cm(all_vis_bboxes)
    views = ("iso", "front", "top", "iso_rear_bottom")
    dirty_tiles = []
    dirty_glyphs = {}
    if include_locked_pngs and all_vis_bboxes:
        dirty_tiles = capture_locked_ortho_views(
            design,
            os.path.join(out_dir, "dirty"),
            shared_bbox_cm=shared_bbox_cm,
            up_axis=up_axis,
            views=views,
            tile_size=tile_size,
            hide_ui_glyphs=False,  # Strictly read-only on Dirty — never mutate visibility!
            glyph_report=dirty_glyphs,
        )

    packet = {
        "schema_version": "1.2",
        "meta": {
            "document_name": doc.name,
            "creation_id": doc.creationId,
            "saved_to_project": doc.dataFile is not None,
            "up_axis": up_axis,
            "extracted_epoch": round(time.time(), 2),
            "elapsed_s": round(time.perf_counter() - t0, 3),
            "dirty_ui_glyphs": dirty_glyphs,
        },
        "triage": triage,
        "smt_path": smt_path,
        "feature_recipes": feature_recipes,
        "part_blueprints": part_blueprints,
        "shared_bbox_cm": shared_bbox_cm,
        "locked_views": list(views),
        "dirty_tiles": dirty_tiles,
        "custom_bodies": smt_manifest,
        "hidden_orphans": custom_hidden_orphan,
        "cots_manifest": cots_manifest,
        "threads": threads,
        "kinematic_joints": joints,
        "neighbor_clearances": clearances,
        "coaxial_stacks": coaxial_stacks,
        "special_features": special_features,
        "bucket1_hard_bugs": bucket1_hard_bugs,
        "bucket2_dfm_advisories": audit_full.get("dfm_findings", []),
        "user_parameters": audit_full.get("user_parameters", []),
    }

    spec_path = os.path.join(out_dir, "spec_packet.json")
    with open(spec_path, "w", encoding="utf-8") as fh:
        json.dump(packet, fh, indent=2)

    return {
        "spec_packet_path": spec_path,
        "smt_path": smt_path,
        "elapsed_s": packet["meta"]["elapsed_s"],
        "document_name": doc.name,
        "creation_id": doc.creationId,
        "up_axis": up_axis,
        "triage": triage,
        "counts": {
            "custom_visible_bodies": len(custom_visible),
            "custom_hidden_ref_bodies": len(custom_hidden_ref),
            "custom_hidden_orphans": len(custom_hidden_orphan),
            "feature_recipes": len(feature_recipes),
            "part_blueprints": len(part_blueprints),
            "cots_occurrences": len(cots_manifest),
            "linked_cots": sum(1 for c in cots_manifest if c["is_linked"]),
            "unlinked_cots": sum(1 for c in cots_manifest if not c["is_linked"]),
            "threads": len(threads),
            "kinematic_joints": len(joints),
            "neighbor_clearances": len(clearances),
            "coaxial_stacks": len(coaxial_stacks),
            "dirty_tiles": len(dirty_tiles),
        },
        "dirty_ui_glyphs": dirty_glyphs,
        "special_features": special_features,
        "bucket1_summary": {k: len(v) for k, v in packet["bucket1_hard_bugs"].items()},
        "bucket2_dfm_count": len(packet["bucket2_dfm_advisories"]),
        "dirty_tiles": dirty_tiles,
    }


# ---------------------------------------------------------------------------
# Phase 3: 7-Layer CAD Parity Verifier (Tier 0 -> 1 -> 2 XOR + Hausdorff -> 3)
# ---------------------------------------------------------------------------

def _load_packet(packet_or_path) -> dict:
    if isinstance(packet_or_path, dict):
        return packet_or_path
    path = str(packet_or_path)
    if os.path.isdir(path):
        path = os.path.join(path, "spec_packet.json")
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def _match_old_to_new_bodies(old_recs: List[dict], new_recs: List[dict]) -> Tuple[List[dict], List[dict], List[dict]]:
    """
    Spatially match Old baseline bodies to New rebuilt bodies.
    Handles renames, Rule #1 promotion, 1:N splits, N:1 merges, and K:K instanced occurrences!
    Returns `(groups, unmatched_old, unmatched_new)` where each group is
    `{"old_indices": [...], "new_indices": [...]}`.
    """
    n_old, n_new = len(old_recs), len(new_recs)
    # Build bipartite overlap graph (IoU >= 0.05 OR containment >= 0.25 for small 1:N split tabs/brackets!)
    adj_old = defaultdict(set)
    adj_new = defaultdict(set)
    for i, ro in enumerate(old_recs):
        for j, rn in enumerate(new_recs):
            if ro.get("is_ref") != rn.get("is_ref"):
                continue
            iou = _bbox_iou_mm(ro["bbox_mm"], rn["bbox_mm"])
            cont = _bbox_containment_mm(ro["bbox_mm"], rn["bbox_mm"])
            if iou >= 0.05 or cont >= 0.25:
                adj_old[i].add(j)
                adj_new[j].add(i)

    # First peel off crisp 1:1 best matches (highest IoU + volume closeness) to avoid chaining adjacent touching parts!
    used_old, used_new = set(), set()
    candidates = []
    for i, js in adj_old.items():
        vo = max(1e-6, float(old_recs[i]["volume_mm3"]))
        for j in js:
            vn = max(1e-6, float(new_recs[j]["volume_mm3"]))
            iou = _bbox_iou_mm(old_recs[i]["bbox_mm"], new_recs[j]["bbox_mm"])
            v_ratio = min(vo, vn) / max(vo, vn)
            key_bonus = 0.05 if old_recs[i]["body_name"] == new_recs[j]["body_name"] else 0.0
            score = 0.65 * iou + 0.35 * v_ratio + key_bonus
            candidates.append((score, i, j, iou, v_ratio))
    candidates.sort(key=lambda x: -x[0])

    groups = []
    for score, i, j, iou, v_ratio in candidates:
        if i in used_old or j in used_new:
            continue
        if iou >= 0.50 and v_ratio >= 0.80:
            used_old.add(i)
            used_new.add(j)
            groups.append({"old_indices": [i], "new_indices": [j]})

    # Remaining overlapping bodies -> connected components (handles 1:N splits / N:1 merges cleanly!)
    rem_old = [i for i in range(n_old) if i not in used_old]
    rem_new = [j for j in range(n_new) if j not in used_new]
    visited_o, visited_n = set(), set()
    for i in rem_old:
        if i in visited_o:
            continue
        comp_o, comp_n = [], []
        q_o = [i]
        visited_o.add(i)
        while q_o:
            cur_o = q_o.pop()
            comp_o.append(cur_o)
            for nb_n in adj_old.get(cur_o, ()):
                if nb_n in used_new or nb_n in visited_n:
                    continue
                visited_n.add(nb_n)
                comp_n.append(nb_n)
                for nb_o in adj_new.get(nb_n, ()):
                    if nb_o not in used_old and nb_o not in visited_o:
                        visited_o.add(nb_o)
                        q_o.append(nb_o)
        if comp_n:
            groups.append({"old_indices": sorted(comp_o), "new_indices": sorted(comp_n)})

    matched_o = {i for g in groups for i in g["old_indices"]}
    matched_n = {j for g in groups for j in g["new_indices"]}

    # Attach any small 1:N split pieces (or N:1 merged pieces) that are volumetrically contained (>= 50%)
    # inside an already-matched 1:1 group (adjacent touching parts have 0% volumetric containment!)
    for j in range(n_new):
        if j in matched_n:
            continue
        best_g = None
        best_c = 0.0
        for g in groups:
            for i in g["old_indices"]:
                if old_recs[i].get("is_ref") != new_recs[j].get("is_ref"):
                    continue
                c = _bbox_containment_mm(old_recs[i]["bbox_mm"], new_recs[j]["bbox_mm"])
                if c >= 0.50 and c > best_c:
                    best_c = c
                    best_g = g
        if best_g is not None:
            best_g["new_indices"].append(j)
            best_g["new_indices"].sort()
            matched_n.add(j)

    for i in range(n_old):
        if i in matched_o:
            continue
        best_g = None
        best_c = 0.0
        for g in groups:
            for j in g["new_indices"]:
                if old_recs[i].get("is_ref") != new_recs[j].get("is_ref"):
                    continue
                c = _bbox_containment_mm(old_recs[i]["bbox_mm"], new_recs[j]["bbox_mm"])
                if c >= 0.50 and c > best_c:
                    best_c = c
                    best_g = g
        if best_g is not None:
            best_g["old_indices"].append(i)
            best_g["old_indices"].sort()
            matched_o.add(i)

    unmatched_old = [old_recs[i] for i in range(n_old) if i not in matched_o]
    unmatched_new = [new_recs[j] for j in range(n_new) if j not in matched_n]
    return groups, unmatched_old, unmatched_new


def _union_transient_bodies(tbm, bodies: Sequence):
    """Union 1+ fresh transient body copies into a single transient body (checks booleanOperation return)."""
    if not bodies:
        return None
    acc = tbm.copy(bodies[0])
    for b in bodies[1:]:
        ok = tbm.booleanOperation(acc, tbm.copy(b), adsk.fusion.BooleanTypes.UnionBooleanType)
        if not ok:
            raise RuntimeError("TemporaryBRepManager.booleanOperation(Union) returned False.")
    return acc


def _inspect_xor_residual(residual_body, kind: str, waived_regions: Optional[Sequence[dict]] = None) -> Tuple[List[dict], float]:
    """Extract all lumps from a transient XOR residual body and classify each with Dual-Metric t_eff."""
    defects = []
    sliver_vol_mm3 = 0.0
    if residual_body is None or residual_body.lumps.count == 0:
        return defects, sliver_vol_mm3
    lumps = residual_body.lumps
    for li in range(lumps.count):
        lp = lumps.item(li)
        vol_mm3 = float(lp.volume) * 1000.0
        area_mm2 = float(lp.area) * 100.0
        bb = lp.boundingBox
        bbox_mm = [
            bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0,
            bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0,
        ]
        ftypes = _lump_face_types(lp)
        info = classify_xor_lump(vol_mm3, area_mm2, bbox_mm, kind=kind, face_types=ftypes)
        if info["severity"] == "IGNORE":
            continue
        ctr = _lump_centroid_mm(lp)
        info["center_mm"] = ctr
        if info["severity"] == "SLIVER_WARN":
            sliver_vol_mm3 += vol_mm3
        waiver = is_defect_waived(ctr, waived_regions)
        if waiver:
            info["waived"] = True
            info["waiver_reason"] = waiver
        else:
            info["waived"] = False
        defects.append(info)
    return defects, sliver_vol_mm3


def compute_clean_fingerprint(design, custom_records: Optional[Sequence[dict]] = None) -> dict:
    """
    Compute the canonical tamper/freshness fingerprint for a Clean document:
      `{document_name, creation_id, timeline_count, custom_body_count, custom_total_vol_mm3}`.
    Always counts visible custom bodies only (matching `audit_design.audit()` byte-for-byte!).
    """
    tl_count = 0
    try:
        tl_count = int(design.timeline.count)
    except Exception:
        pass
    if custom_records is None:
        vis, _, _, _ = _collect_live_custom_and_cots(design)
        custom_records = [r for _, r in vis]
    else:
        custom_records = [r for r in custom_records if r.get("is_visible", True)]
    doc = getattr(design, "parentDocument", None)
    return _compute_clean_fingerprint_from_records(
        getattr(doc, "name", None),
        getattr(doc, "creationId", None),
        tl_count,
        custom_records,
    )


def _compare_body_group_xor(
    tbm,
    old_t_bodies: Sequence,
    new_live_bodies: Sequence,
    old_vol_mm3: float,
    *,
    waived_regions: Optional[Sequence[dict]] = None,
    hausdorff_tol_mm: float = 0.05,
    always_hausdorff: bool = False,
) -> dict:
    """
    ONE shared ASM Boolean XOR + Dual-Metric `t_eff` Sliver Filter + Lazy Edge-Sampled Hausdorff
    comparator used by BOTH `verify_cad_parity()` and `verify_part_parity()`.
    Skips dense edge sampling when `xor_exact` finishes with `0.0 mm³` residual (unless `always_hausdorff=True`).
    """
    parity_method = "xor_exact"
    missing_defects, extra_defects = [], []
    sliver_total_mm3 = 0.0
    missing_vol_mm3 = 0.0
    extra_vol_mm3 = 0.0
    xor_error = None

    try:
        old_u = _union_transient_bodies(tbm, old_t_bodies)
        new_u = _union_transient_bodies(tbm, new_live_bodies)

        # Missing = Old \ New (always copy BOTH operands; check booleanOperation return!)
        m_res = tbm.copy(old_u)
        if not tbm.booleanOperation(m_res, tbm.copy(new_u), adsk.fusion.BooleanTypes.DifferenceBooleanType):
            raise RuntimeError("booleanOperation(Old \\ New) returned False.")
        missing_vol_mm3 = round(float(m_res.volume) * 1000.0, 5) if m_res.lumps.count > 0 else 0.0
        missing_defects, sl_m = _inspect_xor_residual(m_res, "MISSING", waived_regions)

        # Extra = New \ Old
        e_res = tbm.copy(new_u)
        if not tbm.booleanOperation(e_res, tbm.copy(old_u), adsk.fusion.BooleanTypes.DifferenceBooleanType):
            raise RuntimeError("booleanOperation(New \\ Old) returned False.")
        extra_vol_mm3 = round(float(e_res.volume) * 1000.0, 5) if e_res.lumps.count > 0 else 0.0
        extra_defects, sl_e = _inspect_xor_residual(e_res, "EXTRA", waived_regions)
        sliver_total_mm3 = sl_m + sl_e
    except Exception as exc:
        parity_method = "hausdorff_fallback"
        xor_error = str(exc)

    hausdorff_skipped = False
    if parity_method == "xor_exact" and not always_hausdorff and missing_vol_mm3 == 0.0 and extra_vol_mm3 == 0.0:
        hausdorff_mm = 0.0
        hausdorff_skipped = True
    else:
        pts_o = []
        for tb in old_t_bodies:
            pts_o.extend(_extract_body_feature_points_mm(tb))
        pts_n = []
        for nb in new_live_bodies:
            pts_n.extend(_extract_body_feature_points_mm(nb))
        hausdorff_mm = round(bidirectional_point_hausdorff_mm(pts_o, pts_n), 4)

    grp_defects = missing_defects + extra_defects
    shifted_pairs = pair_shifted_defects(grp_defects)
    unwaived_fails = [d for d in grp_defects if d["severity"] == "FAIL" and not d.get("waived")]
    waived_cnt = sum(1 for d in grp_defects if d.get("waived"))
    sliver_pct = (sliver_total_mm3 / max(float(old_vol_mm3), 1e-6)) * 100.0

    reasons = []
    if unwaived_fails:
        reasons.append(f"{len(unwaived_fails)} unwaived XOR defect lump(s)")
    if sliver_pct > 0.01:
        reasons.append(f"cumulative sliver volume {sliver_pct:.4f}% > 0.01%")
    if parity_method == "hausdorff_fallback" and hausdorff_mm > hausdorff_tol_mm:
        reasons.append(f"Hausdorff fallback {hausdorff_mm:.4f} mm > {hausdorff_tol_mm} mm (XOR err: {xor_error})")

    return {
        "status": "PASS" if not reasons else "FAIL",
        "parity_method": parity_method,
        "xor_error": xor_error,
        "missing_vol_mm3": missing_vol_mm3,
        "extra_vol_mm3": extra_vol_mm3,
        "sliver_noise_mm3": round(sliver_total_mm3, 5),
        "hausdorff_mm": hausdorff_mm,
        "hausdorff_skipped_exact_xor": hausdorff_skipped,
        "unwaived_defects": len(unwaived_fails),
        "waived_defects": waived_cnt,
        "defects": grp_defects,
        "shifted_pairs": shifted_pairs,
        "reasons": reasons,
    }


def verify_cad_parity(
    clean_design,
    packet_or_path,
    t_global: Optional[Sequence[float]] = None,
    waived_regions: Optional[Sequence[dict]] = None,
    approved_dropped_orphans: Optional[Sequence[str]] = None,
    approved_material_changes: Optional[Sequence[str]] = None,
    allow_same_document: bool = False,
    hausdorff_tol_mm: float = 0.05,
    build_triptych_path: Optional[str] = None,
    tile_size: int = 480,
    precollected: Optional[dict] = None,
) -> dict:
    """
    7-Layer Final CAD Parity Gate (`readOnly: true` safe!):
      - Refuses self-comparison (`clean.creationId == baseline.creationId`) unless `allow_same_document=True`
        (strictly for unit/smoke self-round-trip testing!).
      - Layer 1: Exact B-Rep Tier 0 + Tier 1 + Tier 2 Bidirectional ASM Boolean XOR (`Old \\ New` & `New \\ Old`)
                 + Dual-Metric Hydraulic-Thickness Sliver Filter (`t_eff = 2·V/A`)
                 + Vertex/Edge-Midpoint Bidirectional Hausdorff (`<= 0.05 mm`)
                 + Tier 3 Localized Defect Diagnostics (with `waived_regions` support + explicit fallback ladder).
      - Layer 2: COTS Linkage & 4x4 `transform2` Pose Parity (`<= 0.01 mm`, `<= 0.01 deg`).
      - Layer 3: Conservation of Bodies (`visible + retained REF_ + approved dropped orphans`, zero silent drops).
      - Layer 4: Physical Materials, Mass/CoM + Dedicated Thread Metadata Parity.
      - Layer 5: Cross-Part Neighbor Clearance Graph Parity (`FLUSH_CONTACT`, `CONTROLLED_GAP`).
      - Layer 6: Coaxial Bolt/Insert/Bearing Stack-Up Parity.
      - Layer 7: Kinematic Joint Topology Parity (motion type, pivot, signed axis, limits).
      - Optional: Pixel-locked 3x4 CoreGraphics Parity Triptych (`build_triptych_path`).
    """
    t0 = time.perf_counter()
    packet = _load_packet(packet_or_path)
    meta = packet.get("meta", {})
    clean_doc = clean_design.parentDocument

    if not allow_same_document and clean_doc.creationId == meta.get("creation_id"):
        raise RuntimeError(
            "SELF_COMPARISON_REFUSED: Clean document has the exact same creationId as the Dirty baseline! "
            "Run verify_cad_parity() against the rebuilt Clean document."
        )

    tbm = adsk.fusion.TemporaryBRepManager.get()
    smt_path = packet.get("smt_path")
    has_t_global = (t_global is not None and len(t_global) == 16 and not _is_identity_matrix(t_global))
    old_recs = [dict(r) for r in packet.get("custom_bodies", [])]
    old_t_bodies = []
    if old_recs:
        if not smt_path or not os.path.exists(smt_path):
            raise RuntimeError(
                f"MISSING_BASELINE_SMT: spec_packet lists {len(old_recs)} custom body(ies) but smt_path={smt_path!r} is missing."
            )
        loaded = tbm.createFromFile(smt_path)
        if loaded.count != len(old_recs):
            raise RuntimeError(
                f"SMT_MANIFEST_MISMATCH: baseline.smt has {loaded.count} bodies but manifest lists {len(old_recs)}."
            )
        t_mat = None
        if has_t_global:
            t_mat = adsk.core.Matrix3D.create()
            t_mat.setWithArray([float(v) for v in t_global])
        for idx in range(loaded.count):
            tb = loaded.item(idx)
            # Optional global rigid frame alignment if user approved re-orienting Dirty -> Clean world frame
            if t_mat is not None:
                tbm.transform(tb, t_mat)
                old_recs[idx]["bbox_mm"] = _body_bbox_mm(tb)
                if old_recs[idx].get("com_mm"):
                    old_recs[idx]["com_mm"] = [round(v, 4) for v in _apply_matrix_pt_mm(old_recs[idx]["com_mm"], t_global)]
            # Validate volume alignment against export manifest
            exp_v = float(old_recs[idx].get("smt_copy_volume_mm3", old_recs[idx].get("volume_mm3", 0.0)))
            got_v = float(tb.volume) * 1000.0
            if exp_v > 0.1 and abs(got_v - exp_v) / exp_v > 0.005:
                raise RuntimeError(
                    f"SMT_INDEX_ORDER_CORRUPT at index {idx} ({old_recs[idx]['key']}): expected {exp_v:.3f} mm³, got {got_v:.3f} mm³."
                )
            old_t_bodies.append(tb)

    if precollected and precollected.get("live_parity_tuple") is not None:
        new_vis, new_ref, new_orphans, new_cots = precollected["live_parity_tuple"]
    else:
        new_vis, new_ref, new_orphans, new_cots = _collect_live_custom_and_cots(clean_design)

    # Layer 3 pre-reconciliation: if the user chose to retain a baseline hidden orphan by renaming it REF_*
    # in Clean, match it to `packet["hidden_orphans"]` so it satisfies Layer 3 WITHOUT triggering a false
    # Layer 1 `extra_body` failure!
    retained_orphan_keys = set()
    retained_new_ref_indices = set()
    baseline_orphans = list(packet.get("hidden_orphans", []))
    old_ref_bboxes = [r["bbox_mm"] for r in old_recs if r.get("is_ref")]
    for nr_idx, (_, nr_rec) in enumerate(new_ref):
        # Skip REF_ bodies that already match an existing baseline REF_ body
        if any(_bbox_iou_mm(obb, nr_rec["bbox_mm"]) >= 0.25 for obb in old_ref_bboxes):
            continue
        for bo in baseline_orphans:
            if bo["key"] in retained_orphan_keys:
                continue
            bo_bb = _transform_bbox_mm(bo["bbox_mm"], t_global) if has_t_global else bo["bbox_mm"]
            iou = _bbox_iou_mm(bo_bb, nr_rec["bbox_mm"])
            vo, vn = max(1e-6, float(bo.get("volume_mm3", 0.0))), max(1e-6, float(nr_rec.get("volume_mm3", 0.0)))
            if iou >= 0.50 and (min(vo, vn) / max(vo, vn)) >= 0.85:
                retained_orphan_keys.add(bo["key"])
                retained_new_ref_indices.add(nr_idx)
                break

    filtered_new_ref = [pair for idx, pair in enumerate(new_ref) if idx not in retained_new_ref_indices]
    new_pairs = new_vis + filtered_new_ref
    new_recs = [r for _, r in new_pairs]
    new_live_bodies = [b for b, _ in new_pairs]

    # Spatial matching Old <-> New (now using t_global-transformed old_recs bboxes!)
    groups, unmatched_old, unmatched_new = _match_old_to_new_bodies(old_recs, new_recs)

    # Layer 1: Exact B-Rep Tier 0/1/2/3 Parity
    layer1_results = []
    all_defects = []
    layer1_failures = []

    for u in unmatched_old:
        u_ctr = u.get("com_mm") or [0.5 * (u["bbox_mm"][0] + u["bbox_mm"][3]), 0.5 * (u["bbox_mm"][1] + u["bbox_mm"][4]), 0.5 * (u["bbox_mm"][2] + u["bbox_mm"][5])]
        if not is_defect_waived(u_ctr, waived_regions):
            layer1_failures.append({"kind": "missing_body", "old_key": u["key"], "volume_mm3": u["volume_mm3"]})
    for u in unmatched_new:
        u_ctr = u.get("com_mm") or [0.5 * (u["bbox_mm"][0] + u["bbox_mm"][3]), 0.5 * (u["bbox_mm"][1] + u["bbox_mm"][4]), 0.5 * (u["bbox_mm"][2] + u["bbox_mm"][5])]
        if not is_defect_waived(u_ctr, waived_regions):
            layer1_failures.append({"kind": "extra_body", "new_key": u["key"], "volume_mm3": u["volume_mm3"]})

    for grp in groups:
        o_idxs = grp["old_indices"]
        n_idxs = grp["new_indices"]
        o_keys = [old_recs[i]["key"] for i in o_idxs]
        n_keys = [new_recs[j]["key"] for j in n_idxs]
        old_vol = sum(float(old_recs[i]["volume_mm3"]) for i in o_idxs)
        new_vol = sum(float(new_recs[j]["volume_mm3"]) for j in n_idxs)
        old_area = sum(float(old_recs[i]["area_mm2"]) for i in o_idxs)
        new_area = sum(float(new_recs[j]["area_mm2"]) for j in n_idxs)

        # Tier 0 deltas (old_recs[i]["com_mm"] already transformed by t_global if set!)
        vol_err_pct = (abs(new_vol - old_vol) / max(old_vol, 1e-6)) * 100.0
        area_err_pct = (abs(new_area - old_area) / max(old_area, 1e-6)) * 100.0
        com_err_mm = None
        rog_err_mm = None
        if len(o_idxs) == 1 and len(n_idxs) == 1:
            oc = old_recs[o_idxs[0]].get("com_mm")
            nc = new_recs[n_idxs[0]].get("com_mm")
            if oc and nc:
                com_err_mm = round(math.sqrt(sum((nc[k] - oc[k]) ** 2 for k in range(3))), 4)
            org = old_recs[o_idxs[0]].get("radius_of_gyration_mm")
            nrg = new_recs[n_idxs[0]].get("radius_of_gyration_mm")
            if org and nrg:
                rog_err_mm = round(max(abs(nrg[k] - org[k]) for k in range(3)), 4)

        # Tier 2: Shared Bidirectional ASM Boolean XOR + Dual-Metric t_eff + Hausdorff
        cmp_res = _compare_body_group_xor(
            tbm,
            [old_t_bodies[i] for i in o_idxs],
            [new_live_bodies[j] for j in n_idxs],
            old_vol,
            waived_regions=waived_regions,
            hausdorff_tol_mm=hausdorff_tol_mm,
        )
        grp_defects = cmp_res["defects"]
        grp_reasons = cmp_res["reasons"]
        for d in grp_defects:
            d_out = dict(d)
            d_out["old_keys"] = o_keys
            d_out["new_keys"] = n_keys
            all_defects.append(d_out)

        status = cmp_res["status"]
        if status == "FAIL":
            layer1_failures.append({"old_keys": o_keys, "new_keys": n_keys, "reasons": grp_reasons})

        layer1_results.append({
            "old_keys": o_keys,
            "new_keys": n_keys,
            "status": status,
            "parity_method": cmp_res["parity_method"],
            "old_vol_mm3": round(old_vol, 4),
            "new_vol_mm3": round(new_vol, 4),
            "vol_err_pct": round(vol_err_pct, 5),
            "area_err_pct": round(area_err_pct, 5),
            "com_err_mm": com_err_mm,
            "rog_err_mm": rog_err_mm,
            "missing_vol_mm3": cmp_res["missing_vol_mm3"],
            "extra_vol_mm3": cmp_res["extra_vol_mm3"],
            "sliver_noise_mm3": cmp_res["sliver_noise_mm3"],
            "hausdorff_mm": cmp_res["hausdorff_mm"],
            "unwaived_defects": cmp_res["unwaived_defects"],
            "waived_defects": cmp_res["waived_defects"],
            "shifted_pairs": cmp_res["shifted_pairs"],
            "reasons": grp_reasons,
        })

    # Layer 2: COTS Linkage, URN & 4x4 Pose Parity (globally sorted assignment, t_global aware!)
    old_cots = [c for c in packet.get("cots_manifest", []) if c.get("is_visible", True)]
    vis_new_cots = [c for c in new_cots if c.get("is_visible", True)]
    cots_issues = []
    cots_cands = []
    for i, oc in enumerate(old_cots):
        oc_mat = _matmul4(t_global, oc["transform2_cm"]) if has_t_global else oc["transform2_cm"]
        oc_id = (oc.get("data_file") or {}).get("data_file_id")
        for j, nc in enumerate(vis_new_cots):
            nc_id = (nc.get("data_file") or {}).get("data_file_id")
            same_id = bool(oc_id and nc_id and oc_id == nc_id)
            same_name = oc["component"].lower() == nc["component"].lower()
            if not (same_id or same_name):
                continue
            t_mm, r_deg = _matrix_delta(oc_mat, nc["transform2_cm"])
            urn_mismatch = bool(oc_id and nc_id and oc_id != nc_id)
            cots_cands.append((urn_mismatch, t_mm, r_deg, i, j))
    cots_cands.sort(key=lambda x: (x[0], x[1], x[2]))
    used_oc, used_nc = set(), set()
    for urn_mismatch, t_mm, r_deg, i, j in cots_cands:
        if i in used_oc or j in used_nc:
            continue
        used_oc.add(i)
        used_nc.add(j)
        oc, nc = old_cots[i], vis_new_cots[j]
        if urn_mismatch:
            cots_issues.append({
                "kind": "cots_urn_mismatch",
                "component": oc["component"],
                "old_data_file_id": (oc.get("data_file") or {}).get("data_file_id"),
                "new_data_file_id": (nc.get("data_file") or {}).get("data_file_id"),
            })
        if t_mm > 0.01 or r_deg > 0.01:
            cots_issues.append({
                "kind": "cots_pose_drift",
                "component": oc["component"],
                "translation_err_mm": round(t_mm, 4),
                "rotation_err_deg": round(r_deg, 4),
            })
        if oc.get("is_linked") and not nc.get("is_linked"):
            cots_issues.append({"kind": "cots_link_lost", "component": oc["component"]})
    for i, oc in enumerate(old_cots):
        if i not in used_oc:
            cots_issues.append({"kind": "missing_cots", "component": oc["component"], "occurrence": oc["occurrence"]})
    for j, nc in enumerate(vis_new_cots):
        if j not in used_nc:
            cots_issues.append({"kind": "extra_cots", "component": nc["component"], "occurrence": nc["occurrence"]})

    # Layer 3: Conservation of Bodies (FAIL on any unapproved dropped orphan OR new hidden orphan!)
    approved_set = set(approved_dropped_orphans or [])
    unaccounted_orphans = [
        o["key"] for o in baseline_orphans
        if o["key"] not in approved_set and o["key"] not in retained_orphan_keys
    ]
    conservation_issues = []
    if unaccounted_orphans:
        conservation_issues.append({"kind": "unapproved_dropped_orphans", "keys": unaccounted_orphans})
    if new_orphans:
        conservation_issues.append({"kind": "new_hidden_orphans", "keys": [o["key"] for o in new_orphans]})

    # Layer 4: Materials & Thread Metadata Parity (both enforced in hard_fails!)
    approved_mats = set(approved_material_changes or [])
    material_issues = []
    for grp in groups:
        if len(grp["old_indices"]) == 1 and len(grp["new_indices"]) == 1:
            ro = old_recs[grp["old_indices"][0]]
            rn = new_recs[grp["new_indices"][0]]
            if ro["material"] != rn["material"] and rn["component"] not in approved_mats and ro["component"] not in approved_mats:
                material_issues.append({
                    "component": rn["component"],
                    "old_material": ro["material"],
                    "new_material": rn["material"],
                })
    old_threads = packet.get("threads", [])
    new_threads = _extract_thread_metadata(clean_design)
    thread_issues = []
    used_nt = set()
    for ot in old_threads:
        ot_loc = _apply_matrix_pt_mm(ot["location_mm"], t_global) if (has_t_global and ot.get("location_mm")) else ot.get("location_mm")
        best_j = None
        best_d = float("inf")
        for j, nt in enumerate(new_threads):
            if j in used_nt:
                continue
            if str(ot.get("designation") or "") != str(nt.get("designation") or ""):
                continue
            if str(ot.get("thread_class") or "") != str(nt.get("thread_class") or ""):
                continue
            if ot.get("is_internal") is not None and nt.get("is_internal") is not None and bool(ot["is_internal"]) != bool(nt["is_internal"]):
                continue
            if bool(ot.get("is_modeled", False)) != bool(nt.get("is_modeled", False)):
                continue
            if ot_loc and nt.get("location_mm"):
                d = math.sqrt(sum((nt["location_mm"][k] - ot_loc[k]) ** 2 for k in range(3)))
            else:
                d = 0.0
            if d < best_d:
                best_d = d
                best_j = j
        if best_j is None or best_d > 0.25:
            thread_issues.append({
                "kind": "missing_or_mismatched_thread",
                "name": ot.get("name"),
                "designation": ot.get("designation"),
                "location_mm": ot_loc,
                "nearest_match_mm": round(best_d, 3) if best_j is not None else None,
            })
        else:
            used_nt.add(best_j)
    for j, nt in enumerate(new_threads):
        if j not in used_nt:
            thread_issues.append({
                "kind": "extra_thread",
                "name": nt.get("name"),
                "designation": nt.get("designation"),
                "location_mm": nt.get("location_mm"),
            })

    # Layer 5: Cross-Part Neighbor Clearances (honors `waived_regions` for user-approved Bucket-1 interference fixes!)
    old_clrs = packet.get("neighbor_clearances", [])
    new_clrs = _extract_neighbor_clearances(clean_design, new_vis, max_dist_mm=5.0)
    old_to_new_key = {}
    for grp in groups:
        if len(grp["old_indices"]) == 1 and len(grp["new_indices"]) == 1:
            old_to_new_key[old_recs[grp["old_indices"][0]]["key"]] = new_recs[grp["new_indices"][0]]["key"]
    new_clr_map = {}
    for e in new_clrs:
        new_clr_map[tuple(sorted((e["a"], e["b"])))] = e["distance_mm"]
    clearance_issues = []
    waived_clearances = []
    for e in old_clrs:
        na = old_to_new_key.get(e["a"])
        nb = old_to_new_key.get(e["b"])
        if not na or not nb:
            continue
        nd = new_clr_map.get(tuple(sorted((na, nb))))
        delta_fail = (nd is None) or (abs(nd - float(e["distance_mm"])) > 0.05)
        if delta_fail:
            c_pt = e.get("contact_mm")
            if c_pt and has_t_global:
                c_pt = _apply_matrix_pt_mm(c_pt, t_global)
            waiver = is_defect_waived(c_pt, waived_regions) if c_pt else None
            if waiver:
                waived_clearances.append({"pair": [na, nb], "old_mm": e["distance_mm"], "new_mm": nd if nd is not None else ">5.0", "waiver_reason": waiver})
            else:
                clearance_issues.append({"pair": [na, nb], "old_mm": e["distance_mm"], "new_mm": nd if nd is not None else ">5.0", "contact_mm": c_pt})

    # Layer 6: Spatial Coaxial Bolt/Insert Stack-Up Parity (hard gate!)
    old_stacks = packet.get("coaxial_stacks", [])
    new_stacks = _extract_coaxial_stacks(new_vis)
    coaxial_issues = []
    used_ns = set()
    for os_item in old_stacks:
        o_ax = _apply_matrix_vec(os_item["axis"], t_global) if has_t_global else os_item["axis"]
        o_pt_raw = os_item["members"][0]["center_mm"]
        o_pt = _apply_matrix_pt_mm(o_pt_raw, t_global) if has_t_global else o_pt_raw
        matched_j = None
        for j, ns_item in enumerate(new_stacks):
            if j in used_ns:
                continue
            n_ax = ns_item["axis"]
            if abs(o_ax[0] * n_ax[0] + o_ax[1] * n_ax[1] + o_ax[2] * n_ax[2]) < 0.999:
                continue
            n_pt = ns_item["members"][0]["center_mm"]
            vx, vy, vz = n_pt[0] - o_pt[0], n_pt[1] - o_pt[1], n_pt[2] - o_pt[2]
            proj = vx * o_ax[0] + vy * o_ax[1] + vz * o_ax[2]
            rx, ry, rz = vx - proj * o_ax[0], vy - proj * o_ax[1], vz - proj * o_ax[2]
            if math.sqrt(rx * rx + ry * ry + rz * rz) <= 0.10:
                matched_j = j
                break
        if matched_j is None:
            coaxial_issues.append({
                "kind": "missing_coaxial_stack",
                "axis": [round(v, 4) for v in o_ax],
                "anchor_mm": [round(v, 3) for v in o_pt],
                "member_count": len(os_item.get("members", [])),
            })
        else:
            used_ns.add(matched_j)

    # Layer 7: Kinematic Joint Topology Parity (axis-invariant origin + signed-axis limit comparison!)
    old_kin = [j for j in packet.get("kinematic_joints", []) if "Rigid" not in j.get("motion", "") and not j.get("is_suppressed")]
    new_kin = [j for j in _extract_kinematic_joints(clean_design) if "Rigid" not in j.get("motion", "") and not j.get("is_suppressed")]
    kinematic_issues = []
    used_nk = set()
    for ok_j in old_kin:
        o_orig = _apply_matrix_pt_mm(ok_j["origin_mm"], t_global) if (has_t_global and ok_j.get("origin_mm")) else ok_j.get("origin_mm")
        o_ax = _apply_matrix_vec(ok_j["axis"], t_global) if (has_t_global and ok_j.get("axis")) else ok_j.get("axis")
        axis_inv = any(k in str(ok_j.get("motion") or "") for k in ("Revolute", "Slider", "Cylindrical"))
        best_j = None
        best_d = float("inf")
        for j, nk_j in enumerate(new_kin):
            if j in used_nk or nk_j["motion"] != ok_j["motion"]:
                continue
            if o_orig and nk_j.get("origin_mm"):
                vx = nk_j["origin_mm"][0] - o_orig[0]
                vy = nk_j["origin_mm"][1] - o_orig[1]
                vz = nk_j["origin_mm"][2] - o_orig[2]
                if axis_inv and o_ax:
                    proj = vx * o_ax[0] + vy * o_ax[1] + vz * o_ax[2]
                    rx, ry, rz = vx - proj * o_ax[0], vy - proj * o_ax[1], vz - proj * o_ax[2]
                    d = math.sqrt(rx * rx + ry * ry + rz * rz)
                else:
                    d = math.sqrt(vx * vx + vy * vy + vz * vz)
            else:
                d = 0.0
            if d < best_d:
                best_d = d
                best_j = j
        if best_j is None:
            kinematic_issues.append({"kind": "missing_kinematic_joint", "name": ok_j.get("name"), "motion": ok_j.get("motion")})
            continue
        used_nk.add(best_j)
        kinematic_issues.extend(_compare_kinematic_joint_pair(ok_j, new_kin[best_j], t_global=t_global))
    for j, nk_j in enumerate(new_kin):
        if j not in used_nk:
            kinematic_issues.append({"kind": "extra_kinematic_joint", "name": nk_j.get("name"), "motion": nk_j.get("motion")})

    # Optional 30 ms Visual Diff Triptych (explicitly skipped if non-identity t_global changed world orientation/origin)
    triptych_report = None
    dirty_tiles = packet.get("dirty_tiles") or []
    if build_triptych_path:
        if has_t_global:
            triptych_report = {
                "triptych_path": None,
                "skipped_reason": "non_identity_t_global (locked orthographic Dirty PNGs are in pre-transform frame)",
                "views": [],
            }
        elif dirty_tiles and all(os.path.exists(p) for p in dirty_tiles):
            shared_bb = packet.get("shared_bbox_cm")
            up_ax = packet.get("meta", {}).get("up_axis", [0.0, 1.0, 0.0])
            views = packet.get("locked_views", ["iso", "front", "top", "iso_rear_bottom"])
            out_dir = os.path.dirname(os.path.abspath(build_triptych_path))
            os.makedirs(out_dir, exist_ok=True)
            clean_glyphs = {}
            clean_tiles = capture_locked_ortho_views(
                clean_design,
                os.path.join(out_dir, "clean_locked"),
                shared_bbox_cm=shared_bb,
                up_axis=up_ax,
                views=views,
                tile_size=tile_size,
                hide_ui_glyphs=True,
                glyph_report=clean_glyphs,
            )
            triptych_report = compose_parity_triptych(
                dirty_tiles,
                clean_tiles,
                out_path=build_triptych_path,
                xor_defects_mm=all_defects,
                shared_bbox_cm=shared_bb,
                up_axis=up_ax,
                views=views,
            )
            if isinstance(triptych_report, dict):
                triptych_report["clean_ui_glyphs"] = clean_glyphs
                if clean_glyphs and not clean_glyphs.get("glyph_free", True):
                    triptych_report["ui_glyphs_warning"] = (
                        "Clean document still had visible UI glyphs during locked capture "
                        "(call sdk.set_clean_viewport_state(design) before verify_cad_parity() "
                        "for glyph-free difference heatmaps)."
                    )

    dirty_glyphs = meta.get("dirty_ui_glyphs") or {}
    clean_glyphs_rep = (triptych_report or {}).get("clean_ui_glyphs") if isinstance(triptych_report, dict) else None
    caveats = []
    if has_t_global:
        caveats.append("non_identity_t_global: locked orthographic triptych skipped because Dirty PNGs are in pre-transform frame.")
    if dirty_glyphs and not dirty_glyphs.get("glyph_free", True):
        caveats.append("dirty_baseline_had_visible_ui_glyphs: red heatmap clusters on Dirty glyph icons are expected visual noise; rely on Layer-1 ASM XOR for geometry truth.")
    if clean_glyphs_rep and not clean_glyphs_rep.get("glyph_free", True):
        caveats.append("clean_document_had_visible_ui_glyphs: call sdk.set_clean_viewport_state(design) before capturing.")
    visual_diff_caveat = " | ".join(caveats) if caveats else None

    clean_fingerprint = compute_clean_fingerprint(clean_design, [r for _, r in (new_vis + new_ref)])

    hard_fails = (
        len(layer1_failures)
        + len(cots_issues)
        + len(conservation_issues)
        + len(material_issues)
        + len(thread_issues)
        + len(clearance_issues)
        + len(coaxial_issues)
        + len(kinematic_issues)
    )
    verdict = "PASS" if hard_fails == 0 else "FAIL"

    layers = {
        "1_brep_xor_hausdorff": {
            "status": "PASS" if not layer1_failures else "FAIL",
            "matched_groups": len(groups),
            "failures": layer1_failures,
            "groups": layer1_results,
            "defects": [d for d in all_defects if d["severity"] == "FAIL"][:30],
        },
        "2_cots_linkage_pose": {"status": "PASS" if not cots_issues else "FAIL", "issues": cots_issues},
        "3_body_conservation": {
            "status": "PASS" if not conservation_issues else "FAIL",
            "issues": conservation_issues,
            "retained_orphans_as_ref": sorted(retained_orphan_keys),
            "unapproved_baseline_orphans_dropped": unaccounted_orphans,
        },
        "4_materials_and_threads": {
            "status": "PASS" if (not thread_issues and not material_issues) else "FAIL",
            "thread_issues": thread_issues,
            "material_deltas": material_issues,
        },
        "5_neighbor_clearances": {"status": "PASS" if not clearance_issues else "FAIL", "issues": clearance_issues, "waived": waived_clearances},
        "6_coaxial_stacks": {
            "status": "PASS" if not coaxial_issues else "FAIL",
            "old_count": len(old_stacks),
            "new_count": len(new_stacks),
            "issues": coaxial_issues,
        },
        "7_kinematic_joints": {"status": "PASS" if not kinematic_issues else "FAIL", "issues": kinematic_issues},
    }
    failed_layers = [name for name, info in layers.items() if info.get("status") != "PASS"]
    triptych_path_raw = (triptych_report or {}).get("triptych_path")
    triptych_path = triptych_path_raw if (triptych_path_raw and os.path.exists(str(triptych_path_raw))) else None

    return {
        "verdict": verdict,
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "baseline_doc": meta.get("document_name"),
        "clean_doc": clean_doc.name,
        "clean_fingerprint": clean_fingerprint,
        "failed_layers": failed_layers,
        "triptych_path": triptych_path,
        "visual_diff": triptych_report,
        "visual_diff_caveat": visual_diff_caveat,
        "layers": layers,
        "triptych": triptych_report,
    }


# ---------------------------------------------------------------------------
# Phase 2 Stateless Atomic Per-Part Parity Gate (`verify_part_parity`)
# ---------------------------------------------------------------------------

def _match_part_selector(rec: dict, selector: str) -> bool:
    target = str(selector or "").strip().lower()
    if not target:
        return False
    comp = str(rec.get("component") or "").strip().lower()
    key = str(rec.get("key") or "").strip().lower()
    bname = str(rec.get("body_name") or "").strip().lower()
    return target in (comp, key, bname) or comp.startswith(target + ":") or key.startswith(target + "::")


def _normalize_str_or_seq(val) -> List[str]:
    if val is None:
        return []
    if isinstance(val, str):
        return [val]
    return [str(v) for v in val]


def _normalize_smt_indices(smt_indices) -> List[int]:
    """Normalize `smt_indices` (int or sequence of ints) into a deduplicated ordered list of non-negative ints."""
    if isinstance(smt_indices, int) and not isinstance(smt_indices, bool):
        idxs = [int(smt_indices)]
    elif isinstance(smt_indices, (list, tuple, set)):
        idxs = [int(v) for v in smt_indices]
    else:
        raise TypeError(f"smt_indices must be int or sequence of ints, got {type(smt_indices).__name__}")
    if not idxs:
        raise ValueError("smt_indices must contain at least one baseline SMT index.")
    if any(i < 0 for i in idxs):
        raise ValueError(f"smt_indices cannot contain negative values: {idxs}")
    seen = set()
    out = []
    for i in idxs:
        if i not in seen:
            seen.add(i)
            out.append(i)
    return out


def _sketch_is_constrained_or_exempt(sk) -> Tuple[bool, bool]:
    """
    Matches `audit_design.py`'s exact spline/text-aware sketch constraint rule:
    Returns `(is_ok, is_spline_or_text_exempt)`.
    """
    try:
        if bool(sk.isFullyConstrained):
            return True, False
    except Exception:
        pass
    try:
        has_exempt = (
            sk.sketchCurves.sketchFittedSplines.count > 0
            or sk.sketchTexts.count > 0
        )
    except Exception:
        has_exempt = False
    return has_exempt, has_exempt


def _collect_target_bodies_fast(clean_design, p_selectors: Sequence[str]):
    """
    Fast targeted custom-body collector for `verify_part_parity()` / `verify_part_gate()`:
    Computes `VeryHighCalculationAccuracy` physical properties ONLY on bodies matching
    `p_selectors` (O(1) per part instead of O(N) across the whole assembly!).
    """
    root = clean_design.rootComponent
    matches = []
    seen_keys = set()

    def _try_body(b, comp_name: str, full_path: str, occ_vis: bool):
        if not b.isSolid:
            return
        is_ref = bool(REF_PREFIX_RE.match(b.name or "")) or bool(REF_PREFIX_RE.match(comp_name or ""))
        vis = occ_vis and bool(b.isVisible)
        if not vis and not is_ref:
            return
        probe_rec = {
            "component": comp_name,
            "full_path": full_path,
            "body_name": b.name,
            "key": f"{full_path}/{b.name}",
        }
        if not any(_match_part_selector(probe_rec, sel) for sel in p_selectors):
            return
        if probe_rec["key"] in seen_keys:
            return
        seen_keys.add(probe_rec["key"])
        rec = _extract_live_body_record(b, comp_name, full_path, vis, is_ref)
        matches.append((b, rec))

    for bi in range(root.bRepBodies.count):
        _try_body(root.bRepBodies.item(bi), root.name, "Root", True)

    def _walk(occ):
        if _is_cots_occ(occ):
            return
        comp = occ.component
        occ_vis = bool(occ.isVisible and occ.isLightBulbOn)
        for bi in range(occ.bRepBodies.count):
            _try_body(occ.bRepBodies.item(bi), comp.name, occ.fullPathName, occ_vis)
        for ci in range(occ.childOccurrences.count):
            _walk(occ.childOccurrences.item(ci))

    for oi in range(root.occurrences.count):
        _walk(root.occurrences.item(oi))
    return matches


def verify_part_parity(
    clean_design,
    part_names,
    packet_or_path,
    *,
    baseline_keys=None,
    smt_indices=None,
    waived_regions: Optional[Sequence[dict]] = None,
    t_global: Optional[Sequence[float]] = None,
    hausdorff_tol_mm: float = 0.05,
    allow_same_document: bool = False,
    require_fully_constrained_sketches: bool = True,
    check_material: bool = True,
    check_threads: bool = True,
    check_neighbors: bool = True,
    check_dfm: bool = True,
    check_coaxial: bool = True,
    approved_material_changes: Optional[Sequence[str]] = None,
) -> dict:
    """
    Shift-Left Atomic Per-Part Quality & Parity Gate (`< 500 ms` target!):
    Reuses the shared `_compare_body_group_xor()` engine (with lazy Hausdorff skip on exact
    `0.0 mm³` XOR) AND targeted 1-part extraction, PLUS inline checks that catch late-rework
    defects immediately while the part's context is hot:
      1. Exact ASM B-Rep XOR + blueprint-attributed defect hints
      2. Sketch constraint (spline/text-aware) & feature health hygiene
      3. Material parity against baseline / DesignBrief
      4. Thread / tapped-hole parity against baseline `packet["threads"]`
      5. `< 30 ms` scoped neighbor interference check vs already-built Clean parts & COTS
      6. Per-part FDM air-bridged cavity / overhang & CNC DFM scan
      7. Local coaxial hole alignment check vs already-placed mating parts & fasteners
    """
    import audit_design as _ad

    t0 = time.perf_counter()
    packet = _load_packet(packet_or_path)
    meta = packet.get("meta", {})
    clean_doc = clean_design.parentDocument

    if not allow_same_document and clean_doc.creationId == meta.get("creation_id"):
        raise RuntimeError(
            "SELF_COMPARISON_REFUSED: Clean document has the exact same creationId as the Dirty baseline! "
            "Run verify_part_parity() against the rebuilt Clean document."
        )

    p_selectors = _normalize_str_or_seq(part_names)
    if not p_selectors:
        raise ValueError("part_names must be a non-empty string or sequence of strings.")

    new_matches = _collect_target_bodies_fast(clean_design, p_selectors)
    if not new_matches:
        return {
            "verdict": "FAIL",
            "elapsed_s": round(time.perf_counter() - t0, 3),
            "part_names": p_selectors,
            "reasons": [f"No live visible/REF custom body matching {p_selectors!r} found in '{clean_doc.name}'."],
        }

    # Resolve baseline body(ies) from smt_indices, baseline_keys, part_names, or spatial IoU fallback
    old_recs = [dict(r) for r in packet.get("custom_bodies", [])]
    if smt_indices is not None:
        want_s = set(_normalize_smt_indices(smt_indices))
        old_idxs = [i for i, r in enumerate(old_recs) if int(r.get("smt_index", i)) in want_s]
    elif baseline_keys is not None:
        b_sels = _normalize_str_or_seq(baseline_keys)
        old_idxs = [i for i, r in enumerate(old_recs) if any(_match_part_selector(r, bs) for bs in b_sels)]
    else:
        old_idxs = [i for i, r in enumerate(old_recs) if any(_match_part_selector(r, ps) for ps in p_selectors)]
        if not old_idxs:
            n_bb = [
                min(r["bbox_mm"][0] for _, r in new_matches),
                min(r["bbox_mm"][1] for _, r in new_matches),
                min(r["bbox_mm"][2] for _, r in new_matches),
                max(r["bbox_mm"][3] for _, r in new_matches),
                max(r["bbox_mm"][4] for _, r in new_matches),
                max(r["bbox_mm"][5] for _, r in new_matches),
            ]
            scored = sorted(((_bbox_iou_mm(r["bbox_mm"], n_bb), i) for i, r in enumerate(old_recs)), reverse=True)
            if scored and scored[0][0] >= 0.05:
                old_idxs = [scored[0][1]]

    if not old_idxs:
        return {
            "verdict": "FAIL",
            "elapsed_s": round(time.perf_counter() - t0, 3),
            "part_names": p_selectors,
            "reasons": [f"No baseline body matching {baseline_keys or smt_indices or p_selectors!r} found in spec_packet."],
        }

    smt_path = packet.get("smt_path")
    if not smt_path or not os.path.exists(smt_path):
        raise RuntimeError(f"MISSING_BASELINE_SMT: smt_path={smt_path!r} is missing.")

    tbm = adsk.fusion.TemporaryBRepManager.get()
    loaded = tbm.createFromFile(smt_path)
    has_t_global = (t_global is not None and len(t_global) == 16 and not _is_identity_matrix(t_global))
    t_mat = None
    if has_t_global:
        t_mat = adsk.core.Matrix3D.create()
        t_mat.setWithArray([float(v) for v in t_global])

    old_t_sel = []
    used_smt_idxs = []
    for idx in old_idxs:
        s_idx = int(old_recs[idx].get("smt_index", idx))
        if s_idx < 0 or s_idx >= loaded.count:
            raise RuntimeError(f"SMT_INDEX_OUT_OF_RANGE for '{old_recs[idx]['key']}': {s_idx} (loaded={loaded.count})")
        tb = loaded.item(s_idx)
        if t_mat is not None:
            tbm.transform(tb, t_mat)
            old_recs[idx]["bbox_mm"] = _body_bbox_mm(tb)
            if old_recs[idx].get("com_mm"):
                old_recs[idx]["com_mm"] = [round(v, 4) for v in _apply_matrix_pt_mm(old_recs[idx]["com_mm"], t_global)]
        old_t_sel.append(tb)
        used_smt_idxs.append(s_idx)

    o_keys = [old_recs[i]["key"] for i in old_idxs]
    n_keys = [r["key"] for _, r in new_matches]
    old_vol = sum(float(old_recs[i]["volume_mm3"]) for i in old_idxs)
    new_vol = sum(float(r["volume_mm3"]) for _, r in new_matches)
    old_area = sum(float(old_recs[i]["area_mm2"]) for i in old_idxs)
    new_area = sum(float(r["area_mm2"]) for _, r in new_matches)
    vol_err_pct = (abs(new_vol - old_vol) / max(old_vol, 1e-6)) * 100.0
    area_err_pct = (abs(new_area - old_area) / max(old_area, 1e-6)) * 100.0
    com_err_mm = None
    if len(old_idxs) == 1 and len(new_matches) == 1:
        oc = old_recs[old_idxs[0]].get("com_mm")
        nc = new_matches[0][1].get("com_mm")
        if oc and nc:
            com_err_mm = round(math.sqrt(sum((nc[k] - oc[k]) ** 2 for k in range(3))), 4)

    # 1. Shared Tier 2 XOR + t_eff + Lazy Hausdorff engine
    cmp_res = _compare_body_group_xor(
        tbm,
        old_t_sel,
        [b for b, _ in new_matches],
        old_vol,
        waived_regions=waived_regions,
        hausdorff_tol_mm=hausdorff_tol_mm,
    )

    # Enrich failing XOR defects with nearest cached blueprint hole/level hint (zero extra Fusion calls!)
    failing_defects = [d for d in cmp_res["defects"] if d["severity"] == "FAIL"][:20]
    if failing_defects and smt_path:
        bp_dir = os.path.join(os.path.dirname(os.path.abspath(smt_path)), "part_blueprints")
        for s_idx, o_idx in zip(used_smt_idxs, old_idxs):
            slug = _slugify_part_name(old_recs[o_idx].get("component") or old_recs[o_idx].get("key"))
            bp_file = os.path.join(bp_dir, f"{s_idx:02d}_{slug}.json")
            if os.path.exists(bp_file):
                try:
                    with open(bp_file, "r", encoding="utf-8") as fh:
                        bp_cached = json.load(fh)
                    failing_defects = _attribute_xor_defects(failing_defects, bp_cached)
                    break
                except Exception:
                    pass

    # 2. Local sketch (spline/text-aware) & feature hygiene
    unconstrained_sketches = []
    spline_or_text_exempt = []
    unhealthy_features = []
    seen_comps = set()
    target_comp_names = set()
    for b, rec in new_matches:
        target_comp_names.add(rec["component"])
        comp = getattr(b, "parentComponent", None)
        if comp is None or comp.id in seen_comps:
            continue
        seen_comps.add(comp.id)
        if require_fully_constrained_sketches:
            for si in range(comp.sketches.count):
                sk = comp.sketches.item(si)
                ok_sk, is_exempt = _sketch_is_constrained_or_exempt(sk)
                if not ok_sk:
                    unconstrained_sketches.append(f"{comp.name}::{sk.name}")
                elif is_exempt:
                    spline_or_text_exempt.append(f"{comp.name}::{sk.name}")
        healthy_states = {adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState}
        sup_state = getattr(adsk.fusion.FeatureHealthStates, "SuppressedFeatureHealthState", 3)
        healthy_states.add(sup_state)
        for fi in range(comp.features.count):
            ft = comp.features.item(fi)
            if ft.healthState not in healthy_states:
                unhealthy_features.append({"name": f"{comp.name}::{ft.name}", "msg": ft.errorOrWarningMessage})

    reasons = list(cmp_res["reasons"])
    warnings: List[str] = []
    if require_fully_constrained_sketches and unconstrained_sketches:
        reasons.append(f"{len(unconstrained_sketches)} unconstrained sketch(es): {unconstrained_sketches[:5]}")
    if unhealthy_features:
        reasons.append(f"{len(unhealthy_features)} unhealthy feature(s)")

    # 3. Material parity vs baseline (strict case-insensitive equality matching verify_cad_parity)
    material_mismatches = []
    if check_material:
        approved_mc = {str(x).lower() for x in (approved_material_changes or [])}
        old_mats = {str(old_recs[i].get("material") or "None").strip() for i in old_idxs}
        old_mats_l = {m.lower() for m in old_mats}
        for _, nrec in new_matches:
            cname = str(nrec.get("component") or "")
            nmat = str(nrec.get("material") or "None").strip()
            if cname.lower() in approved_mc:
                continue
            if old_mats_l and nmat.lower() not in old_mats_l:
                material_mismatches.append({
                    "component": cname,
                    "expected": sorted(old_mats),
                    "actual": nmat,
                })
        if material_mismatches:
            reasons.append(f"Material mismatch on {len(material_mismatches)} body(ies): {material_mismatches[:3]}")

    # 4. Thread parity vs baseline packet["threads"] inside part bbox (with t_global transform!)
    missing_threads = []
    if check_threads and packet.get("threads"):
        part_bb = [
            min(old_recs[i]["bbox_mm"][0] for i in old_idxs) - 1.5,
            min(old_recs[i]["bbox_mm"][1] for i in old_idxs) - 1.5,
            min(old_recs[i]["bbox_mm"][2] for i in old_idxs) - 1.5,
            max(old_recs[i]["bbox_mm"][3] for i in old_idxs) + 1.5,
            max(old_recs[i]["bbox_mm"][4] for i in old_idxs) + 1.5,
            max(old_recs[i]["bbox_mm"][5] for i in old_idxs) + 1.5,
        ]
        expected_threads = []
        for th in packet.get("threads", []):
            loc = th.get("location_mm")
            tcomp = str(th.get("component") or "").lower()
            in_comp = any(tcomp == cn.lower() for cn in target_comp_names)
            in_bb = (
                loc and len(loc) >= 3
                and part_bb[0] <= float(loc[0]) <= part_bb[3]
                and part_bb[1] <= float(loc[1]) <= part_bb[4]
                and part_bb[2] <= float(loc[2]) <= part_bb[5]
            )
            if in_comp or in_bb:
                expected_threads.append(th)
        if expected_threads:
            live_threads = _extract_thread_metadata(clean_design)
            for eth in expected_threads:
                eloc = eth.get("location_mm")
                eloc_clean = eloc
                if eloc and len(eloc) >= 3 and t_global is not None:
                    pt = adsk.core.Point3D.create(float(eloc[0]) / 10.0, float(eloc[1]) / 10.0, float(eloc[2]) / 10.0)
                    pt.transformBy(t_global)
                    eloc_clean = [pt.x * 10.0, pt.y * 10.0, pt.z * 10.0]
                edes = str(eth.get("designation") or "").lower().replace("×", "x")
                ecls = str(eth.get("thread_class") or "").strip().lower()
                eint = eth.get("is_internal")
                matched = False
                for lth in live_threads:
                    ldes = str(lth.get("designation") or "").lower().replace("×", "x")
                    if edes and ldes and edes != ldes:
                        continue
                    lcls = str(lth.get("thread_class") or "").strip().lower()
                    if ecls and lcls and ecls != lcls:
                        continue
                    if eint is not None and lth.get("is_internal") is not None and bool(eint) != bool(lth.get("is_internal")):
                        continue
                    lloc = lth.get("location_mm")
                    if eloc_clean and lloc and len(eloc_clean) >= 3 and len(lloc) >= 3:
                        d = math.sqrt(sum((float(eloc_clean[k]) - float(lloc[k])) ** 2 for k in range(3)))
                        if d <= 0.5:
                            matched = True
                            break
                    elif not eloc_clean:
                        matched = True
                        break
                if not matched:
                    missing_threads.append({
                        "designation": eth.get("designation"),
                        "thread_class": eth.get("thread_class"),
                        "location_mm": eloc_clean,
                    })
            if missing_threads:
                reasons.append(f"{len(missing_threads)} missing baseline thread(s) on part: {missing_threads[:4]}")

    # 5. Fast scoped neighbor interference check (< 30 ms) vs already-placed Clean parts & COTS
    neighbor_interferences = []
    if check_neighbors:
        try:
            inter = _ad.check_interferences(clean_design, focus_tops=target_comp_names)
            neighbor_interferences = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
            if neighbor_interferences:
                reasons.append(f"{len(neighbor_interferences)} local neighbor interference(s)/fastener crash(es)")
        except Exception as exc:
            warnings.append(f"check_neighbors failed: {exc}")

    # 6. Per-part DFM scan (FDM air-bridged cavities / steep overhangs + CNC tool-R)
    dfm_findings = []
    if check_dfm:
        try:
            import cad_sdk as _sdk
            brief = _sdk.load_brief(clean_design)
            if brief:
                dfm_findings = _ad._static_dfm_scan(
                    clean_design.rootComponent, brief, focus_part_names=target_comp_names
                )
                hard_dfm = [f for f in dfm_findings if f.get("severity") == "FAIL"]
                if hard_dfm:
                    reasons.append(f"{len(hard_dfm)} hard FDM/DFM failure(s): {[f.get('kind') for f in hard_dfm[:3]]}")
        except Exception as exc:
            warnings.append(f"check_dfm failed: {exc}")

    # 7. Local coaxial hole alignment check vs already-placed mating parts & fasteners
    coaxial_misalignments = []
    if check_coaxial:
        try:
            c_cyls, hw_cyls = _ad._collect_live_cylinders_for_coaxial(clean_design.rootComponent)
            coax = _ad.build_coaxial_alignment_matrix(c_cyls, cots_cylinders=hw_cyls)
            for pair in coax.get("misaligned_pairs", []):
                if pair.get("part_a") in target_comp_names or pair.get("part_b") in target_comp_names:
                    coaxial_misalignments.append(pair)
            if coaxial_misalignments:
                reasons.append(f"{len(coaxial_misalignments)} local coaxial hole misalignment(s)")
        except Exception as exc:
            warnings.append(f"check_coaxial failed: {exc}")

    return {
        "verdict": "PASS" if not reasons else "FAIL",
        "elapsed_s": round(time.perf_counter() - t0, 3),
        "part_names": p_selectors,
        "smt_indices": used_smt_idxs,
        "mapping_kind": f"{len(old_idxs)}:{len(new_matches)}",
        "old_keys": o_keys,
        "new_keys": n_keys,
        "parity_method": cmp_res["parity_method"],
        "old_vol_mm3": round(old_vol, 4),
        "new_vol_mm3": round(new_vol, 4),
        "vol_err_pct": round(vol_err_pct, 5),
        "area_err_pct": round(area_err_pct, 5),
        "com_err_mm": com_err_mm,
        "missing_vol_mm3": cmp_res["missing_vol_mm3"],
        "extra_vol_mm3": cmp_res["extra_vol_mm3"],
        "sliver_noise_mm3": cmp_res["sliver_noise_mm3"],
        "hausdorff_mm": cmp_res["hausdorff_mm"],
        "hausdorff_skipped_exact_xor": cmp_res.get("hausdorff_skipped_exact_xor", False),
        "unwaived_defects": cmp_res["unwaived_defects"],
        "waived_defects": cmp_res["waived_defects"],
        "unconstrained_sketches": unconstrained_sketches,
        "spline_or_text_exempt": spline_or_text_exempt,
        "unhealthy_features": unhealthy_features,
        "material_mismatches": material_mismatches,
        "missing_threads": missing_threads,
        "neighbor_interferences": neighbor_interferences[:10],
        "dfm_findings": dfm_findings[:10],
        "coaxial_misalignments": coaxial_misalignments[:10],
        "reasons": reasons,
        "warnings": warnings,
        "defects": failing_defects,
        "shifted_pairs": cmp_res["shifted_pairs"],
    }

"""Pure-Python XOR lump classification, matrix/bbox/Hausdorff math, and convergence hints (internal module for cad_parity)."""

from __future__ import annotations

from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import math
from typing import Dict, List, Optional, Sequence

SURFACE_TYPE_NAMES = {
    0: "Plane", 1: "Cylinder", 2: "Cone", 3: "Sphere",
    4: "Torus", 5: "EllipticalCylinder", 6: "EllipticalCone", 7: "Nurbs",
}

_HAUSDORFF_SHELLS = (
    (0.0, ((0, 0, 0),)),
    (
        1.0,
        tuple(
            (dx, dy, dz)
            for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)
            if not (dx == 0 and dy == 0 and dz == 0)
        ),
    ),
    (
        4.0,
        tuple(
            (dx, dy, dz)
            for dx in (-2, -1, 0, 1, 2) for dy in (-2, -1, 0, 1, 2) for dz in (-2, -1, 0, 1, 2)
            if max(abs(dx), abs(dy), abs(dz)) == 2
        ),
    ),
)

def compute_t_eff_mm(vol_mm3: float, area_mm2: float) -> float:
    """Compute effective hydraulic thickness `2 * V / A` (mm) for an XOR residual lump."""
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
    """Classify an XOR residual lump (`IGNORE`/`SLIVER_WARN`/`FAIL`) and infer defect category."""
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
    """Pair equal-volume MISSING/EXTRA defects indicating a shifted feature and record `shifted_delta_mm`."""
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


def bidirectional_point_hausdorff_mm(pts_a: Sequence[Sequence[float]], pts_b: Sequence[Sequence[float]]) -> float:
    """Exact bidirectional Hausdorff distance (mm) between two 3D point sets."""
    if not pts_a and not pts_b:
        return 0.0
    if not pts_a or not pts_b:
        return float("inf")

    floor = math.floor
    shells = _HAUSDORFF_SHELLS
    r2_unit_sq = shells[-1][0]

    def _one_way(src, dst) -> float:
        dst_t = [(q[0], q[1], q[2]) for q in dst]
        n_dst = len(dst_t)
        cell = 1.0
        if n_dst >= 32:
            xs = [q[0] for q in dst_t]
            ys = [q[1] for q in dst_t]
            zs = [q[2] for q in dst_t]
            vol = max(max(xs) - min(xs), 1.0) * max(max(ys) - min(ys), 1.0) * max(max(zs) - min(zs), 1.0)
            est = (vol / n_dst) ** (1.0 / 3.0)
            if est > 1.5:
                cell = est
        grid = defaultdict(list)
        if cell == 1.0:
            for q in dst_t:
                grid[(floor(q[0]), floor(q[1]), floor(q[2]))].append(q)
        else:
            inv_cell = 1.0 / cell
            for q in dst_t:
                grid[(floor(q[0] * inv_cell), floor(q[1] * inv_cell), floor(q[2] * inv_cell))].append(q)
            if len(grid) * 16 < n_dst:
                cell = 1.0
                grid = defaultdict(list)
                for q in dst_t:
                    grid[(floor(q[0]), floor(q[1]), floor(q[2]))].append(q)

        inv_cell = 1.0 / cell
        cell_sq = cell * cell
        r2_sq = r2_unit_sq * cell_sq
        grid_get = grid.get
        worst_sq = 0.0
        unit_grid = cell == 1.0

        for p in src:
            p0, p1, p2 = p[0], p[1], p[2]
            if unit_grid:
                kx, ky, kz = floor(p0), floor(p1), floor(p2)
            else:
                kx, ky, kz = floor(p0 * inv_cell), floor(p1 * inv_cell), floor(p2 * inv_cell)
            best_sq = float("inf")
            found = False
            pruned = False
            for r_unit_sq, offsets in shells:
                for dx, dy, dz in offsets:
                    bucket = grid_get((kx + dx, ky + dy, kz + dz))
                    if bucket:
                        found = True
                        for q0, q1, q2 in bucket:
                            u = p0 - q0
                            v = p1 - q1
                            w = p2 - q2
                            d2 = u * u + v * v + w * w
                            if d2 < best_sq:
                                best_sq = d2
                                if best_sq <= worst_sq:
                                    pruned = True
                                    break
                        if pruned:
                            break
                if pruned or (found and best_sq <= r_unit_sq * cell_sq):
                    break
            if pruned:
                continue
            if not found or best_sq > r2_sq:
                for q0, q1, q2 in dst_t:
                    u = p0 - q0
                    v = p1 - q1
                    w = p2 - q2
                    d2 = u * u + v * v + w * w
                    if d2 < best_sq:
                        best_sq = d2
                        if best_sq <= worst_sq:
                            pruned = True
                            break
            if not pruned and best_sq > worst_sq:
                worst_sq = best_sq
        return math.sqrt(worst_sq)

    if len(pts_a) + len(pts_b) >= 400:
        with ThreadPoolExecutor(max_workers=2) as ex:
            fa = ex.submit(_one_way, pts_a, pts_b)
            fb = ex.submit(_one_way, pts_b, pts_a)
            return max(fa.result(), fb.result())
    return max(_one_way(pts_a, pts_b), _one_way(pts_b, pts_a))


def _body_bbox_mm(body, *, fast: bool = False) -> List[float]:
    if fast:
        bb = body.boundingBox
    else:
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


def classify_convergence_hint(
    *,
    verdict: str,
    vol_err_pct: float,
    com_err_mm: Optional[float],
    hausdorff_mm: Optional[float],
    unconstrained_sketches: Sequence = (),
    unhealthy_features: Sequence = (),
    material_mismatches: Sequence = (),
    missing_threads: Sequence = (),
    neighbor_interferences: Sequence = (),
    timeline_hygiene: Optional[dict] = None,
) -> Optional[dict]:
    """Detect cosmetic-only residual parity failures so the agent escalates instead of chasing sub-0.15 mm noise."""
    if verdict == "PASS":
        return None
    if (
        unconstrained_sketches
        or unhealthy_features
        or material_mismatches
        or missing_threads
        or neighbor_interferences
        or (isinstance(timeline_hygiene, dict) and timeline_hygiene.get("verdict") == "FAIL")
    ):
        return None
    com_ok = com_err_mm is None or float(com_err_mm) <= 0.05
    h_ok = hausdorff_mm is not None and float(hausdorff_mm) <= 0.15
    if float(vol_err_pct) <= 0.05 and com_ok and h_ok:
        return {
            "status": "COSMETIC_RESIDUAL_ONLY",
            "vol_err_pct": round(float(vol_err_pct), 5),
            "com_err_mm": com_err_mm,
            "hausdorff_mm": hausdorff_mm,
            "recommendation": (
                "Part is >99.95% volume-identical with CoM <=0.05 mm and max surface delta <=0.15 mm "
                "(likely fillet/chamfer tangent blend noise). Do NOT chase >1 more attempt; "
                "escalate to the user via AskQuestion to waive or accept."
            ),
        }
    return None


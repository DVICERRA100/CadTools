"""Pure-Python orthographic triptych composition, principal-frame slicing, and blueprint digest I/O (internal module for cad_parity)."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import re
import time
from typing import List, Optional, Sequence, Tuple

from _cg_render import scan_rgba_diff_heatmap as _scan_rgba_diff_heatmap
from cad_blueprint import build_compact_blueprint_digest as _build_compact_blueprint_digest

_SLUG_NON_ALNUM_RE = re.compile(r"[^a-zA-Z0-9]+")

def _ortho_view_basis(view_name: str, up_axis: Sequence[float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Return `(dir_unit, up_unit)` for deterministic orthographic views (`dir_unit`: target -> eye)."""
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
    tile_size: Optional[int] = None,
) -> dict:
    """Compose macOS CoreGraphics 3xN Dirty/Clean/Diff-Heatmap parity triptych with optional XOR crosshairs."""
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

    if tile_size is not None:
        tile_w = int(tile_size)
        tile_h = int(tile_size)
    else:
        tile_w = min(int(cg.CGImageGetWidth(d_imgs[0])), int(cg.CGImageGetWidth(c_imgs[0])))
        tile_h = min(int(cg.CGImageGetHeight(d_imgs[0])), int(cg.CGImageGetHeight(c_imgs[0])))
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
    out_url = None
    dest = None
    props = None
    q_num = None
    try:
        if not cs:
            return {"triptych_path": None, "error": "CGColorSpaceCreateDeviceRGB returned NULL", "views": []}
        ctx = cg.CGBitmapContextCreate(None, total_w, total_h, 8, total_w * 4, cs, kCGImageAlphaPremultipliedLast)
        if not ctx:
            return {"triptych_path": None, "error": "CGBitmapContextCreate(master) returned NULL", "views": []}
        cg.CGContextSetRGBFillColor(ctx, 0.10, 0.11, 0.13, 1.0)
        cg.CGContextFillRect(ctx, CGRect(CGPoint(0, 0), CGSize(total_w, total_h)))

        diff_stride = tile_w * 4
        diff_bytes = tile_h * diff_stride
        diff_ctx = cg.CGBitmapContextCreate(None, tile_w, tile_h, 8, diff_stride, cs, kCGImageAlphaPremultipliedLast)
        if not diff_ctx:
            return {"triptych_path": None, "error": "CGBitmapContextCreate(scratch) returned NULL", "views": []}

        # Phase A (main thread, CoreGraphics): draw Dirty & Clean tiles and compute raw difference buffers
        tile_rect = CGRect(CGPoint(0, 0), CGSize(tile_w, tile_h))
        y_dirty = total_h - pad - tile_h
        y_clean = total_h - 2 * pad - 2 * tile_h
        y_diff = pad
        raw_list = []
        heat_bufs = [(ctypes.c_ubyte * diff_bytes)() for _ in range(n)]
        for col in range(n):
            x0 = pad + col * (tile_w + pad)
            cg.CGContextDrawImage(ctx, CGRect(CGPoint(x0, y_dirty), CGSize(tile_w, tile_h)), d_imgs[col])
            cg.CGContextDrawImage(ctx, CGRect(CGPoint(x0, y_clean), CGSize(tile_w, tile_h)), c_imgs[col])

            cg.CGContextSetBlendMode(diff_ctx, kCGBlendModeNormal)
            cg.CGContextSetRGBFillColor(diff_ctx, 0.0, 0.0, 0.0, 1.0)
            cg.CGContextFillRect(diff_ctx, tile_rect)
            cg.CGContextDrawImage(diff_ctx, tile_rect, d_imgs[col])
            cg.CGContextSetBlendMode(diff_ctx, kCGBlendModeDifference)
            cg.CGContextDrawImage(diff_ctx, tile_rect, c_imgs[col])

            raw_ptr = cg.CGBitmapContextGetData(diff_ctx)
            if not raw_ptr:
                return {"triptych_path": None, "error": "CGBitmapContextGetData returned NULL", "views": []}
            raw_list.append(ctypes.string_at(raw_ptr, diff_bytes))

        # Phase B (parallel when n > 1): scan raw difference buffers into per-tile heatmaps
        def _scan_tile(col_idx: int):
            _, r_px, c_px, m_ch = _scan_rgba_diff_heatmap(
                raw_list[col_idx], tile_w, tile_h, diff_threshold=diff_threshold, gain=gain, out_buf=heat_bufs[col_idx]
            )
            return (r_px, c_px, m_ch)

        if n > 1:
            with ThreadPoolExecutor(max_workers=min(4, n)) as ex:
                scan_results = list(ex.map(_scan_tile, range(n)))
        else:
            scan_results = [_scan_tile(0)]

        # Phase C (main thread, CoreGraphics): draw heatmaps, project red XOR crosshairs, and encode output
        n_px = tile_w * tile_h
        for col in range(n):
            x0 = pad + col * (tile_w + pad)
            raw_diff_px, cluster_diff_px, max_ch = scan_results[col]
            h_ctx = cg.CGBitmapContextCreate(heat_bufs[col], tile_w, tile_h, 8, diff_stride, cs, kCGImageAlphaPremultipliedLast)
            if not h_ctx:
                return {"triptych_path": None, "error": "CGBitmapContextCreate(scratch) returned NULL", "views": []}
            h_img = None
            try:
                h_img = cg.CGBitmapContextCreateImage(h_ctx)
                if not h_img:
                    return {"triptych_path": None, "error": "CGBitmapContextCreateImage(heat) returned NULL", "views": []}
                cg.CGContextDrawImage(ctx, CGRect(CGPoint(x0, y_diff), CGSize(tile_w, tile_h)), h_img)
            finally:
                if h_img:
                    cg.CGImageRelease(h_img)
                cg.CGContextRelease(h_ctx)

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


def _slugify_part_name(name: str) -> str:
    slug = _SLUG_NON_ALNUM_RE.sub("_", str(name or "part")).strip("_").lower()
    return slug[:64] or "part"


def _select_adaptive_slice_coords(
    plane_coords_mm: Sequence[float],
    min_gap_mm: float = 0.4,
    merge_tol_mm: float = 0.15,
    max_slices: int = 8,
) -> List[Tuple[float, float]]:
    """Merge nearby planar elevations and select up to `max_slices` thickest inter-plane `(coord_mm, gap_mm)` stations."""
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


from _geom_math import v_cross as _v_cross, v_dot as _v_dot, v_norm as _v_norm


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
    """Cluster weighted face normals/axes into a right-handed orthonormal setup frame `(u1, u2, u3)`."""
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
    """Classify a sloped plane normal against `primary_axis_vec` into draft_wall, chamfer_or_ramp_45, or angled_plane."""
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


def _json_compact_bytes(obj) -> int:
    return len(json.dumps(obj, separators=(",", ":")).encode("utf-8"))


def _blueprint_digest_path(bp_path: str) -> str:
    stem, _ = os.path.splitext(bp_path)
    return f"{stem}.digest.json"


def _packet_base_dir(packet_or_path, smt_path: Optional[str] = None) -> str:
    if isinstance(packet_or_path, str):
        apath = os.path.abspath(packet_or_path)
        return apath if os.path.isdir(apath) else os.path.dirname(apath)
    if smt_path:
        return os.path.dirname(os.path.abspath(smt_path))
    return "/tmp/cad_parity_baseline"


def _part_blueprint_paths(base_dir: str, smt_idx: int, rec: dict, *, part_dir: Optional[str] = None) -> Tuple[str, str]:
    pdir = part_dir or rec.get("part_dir") or (
        os.path.join(base_dir, "parts", str(rec["part_id"])) if rec.get("part_id") else None
    )
    if pdir:
        bp_path = os.path.join(pdir, "blueprint.json")
        return bp_path, _blueprint_digest_path(bp_path)
    slug = _slugify_part_name(rec.get("component") or rec.get("key") or f"smt_{smt_idx}")
    bp_path = os.path.join(base_dir, "part_blueprints", f"{int(smt_idx):02d}_{slug}.json")
    return bp_path, _blueprint_digest_path(bp_path)


def _sample_endpoints(seq: list, k: int) -> list:
    n = len(seq)
    if k <= 0 or n == 0:
        return []
    if n <= k:
        return list(seq)
    if k == 1:
        return [seq[0]]
    idxs = [round(i * (n - 1) / (k - 1)) for i in range(k)]
    out = []
    seen = set()
    for idx in idxs:
        if idx not in seen:
            seen.add(idx)
            out.append(seq[idx])
    return out


def summarize_part_blueprint(bp_or_path, max_json_bytes: int = 7800) -> dict:
    """Build a compact 2D `(u, v)` blueprint digest capped strictly at `max_json_bytes`."""
    source_path = None
    if isinstance(bp_or_path, str):
        source_path = bp_or_path
        with open(bp_or_path, "r", encoding="utf-8") as fh:
            bp = json.load(fh)
    else:
        bp = bp_or_path

    digest = _build_compact_blueprint_digest(bp)
    if source_path and not digest.get("blueprint_path"):
        digest["blueprint_path"] = source_path

    budget = max(256, int(max_json_bytes))
    if _json_compact_bytes(digest) <= budget:
        return digest

    # Ensure full blueprint JSON is persisted on disk before trimming any fields
    if not digest.get("blueprint_path"):
        try:
            fallback_path, _ = _part_blueprint_paths(
                _packet_base_dir(None),
                int(digest.get("smt_index") or 0),
                digest,
            )
            os.makedirs(os.path.dirname(fallback_path), exist_ok=True)
            with open(fallback_path, "w", encoding="utf-8") as fh:
                json.dump(bp, fh, separators=(",", ":"))
            digest["blueprint_path"] = fallback_path
        except Exception:
            pass

    digest["truncated"] = True

    def _fits() -> bool:
        return _json_compact_bytes(digest) <= budget

    # Stage 1: Trim secondary cylinder lists, compile hints, sloped planes, process hints, and interfaces
    for cyl_key in ("primary_cylinders", "non_primary_cylinders", "extrude_clusters", "hole_ops"):
        val = digest.get(cyl_key)
        if isinstance(val, list) and len(val) > 0:
            orig_len = len(bp.get(cyl_key) or val)
            for cap in (6, 2, 0):
                if _fits():
                    return digest
                digest[f"{cyl_key}_total_count"] = orig_len
                digest[cyl_key] = val[:cap]

    if not _fits() and isinstance(digest.get("sloped_planes"), dict):
        sp = digest["sloped_planes"]
        for cap in (4, 2):
            if _fits():
                return digest
            digest["sloped_planes"] = {k: (v[:cap] if isinstance(v, list) else v) for k, v in sp.items()}
        if not _fits():
            digest["sloped_planes"] = {k: (len(v) if isinstance(v, list) else v) for k, v in sp.items()}

    if not _fits() and isinstance(digest.get("process_hints"), list) and len(digest["process_hints"]) > 4:
        digest["process_hints"] = digest["process_hints"][:4]

    if not _fits() and isinstance(digest.get("interfaces"), dict):
        ifaces = digest["interfaces"]
        for cap in (4, 2):
            if _fits():
                return digest
            trimmed_if = {}
            for k, v in ifaces.items():
                if isinstance(v, list):
                    trimmed_if[k] = v[:cap]
                    if len(v) > cap:
                        trimmed_if[f"{k}_total_count"] = len(v)
                else:
                    trimmed_if[k] = v
            digest["interfaces"] = trimmed_if

    if _fits():
        return digest

    # Stage 2: Sample planar_levels (preserving endpoints)
    if isinstance(digest.get("planar_levels"), list) and digest["planar_levels"]:
        orig_levels = list(digest["planar_levels"])
        orig_lv_total = len(bp.get("planar_levels") or orig_levels)
        for cap in (10, 6, 4, 2):
            if _fits():
                return digest
            if len(orig_levels) > cap:
                digest["planar_levels_total_count"] = orig_lv_total
                digest["planar_levels"] = _sample_endpoints(orig_levels, cap)

    # Stage 3: Trim hole_stacks
    if isinstance(digest.get("hole_stacks"), list) and digest["hole_stacks"]:
        orig_holes = list(digest["hole_stacks"])
        orig_h_total = len(bp.get("hole_stacks") or orig_holes)
        for cap in (16, 10, 6, 4, 2):
            if _fits():
                return digest
            if len(orig_holes) > cap:
                digest["hole_stacks_total_count"] = orig_h_total
                digest["hole_stacks"] = orig_holes[:cap]

    # Stage 4: Progressively thin slice faces, inner loops, segment counts, and slice count
    if isinstance(digest.get("slices"), list) and digest["slices"]:
        orig_slices = list(digest["slices"])
        orig_sl_total = len(bp.get("slices") or orig_slices)
        digest["slices_total_count"] = orig_sl_total

        def _thin_slices(slices_in: list, max_faces: int, max_loops: int, max_segs: int) -> list:
            out_sl = []
            for sl in slices_in:
                faces_out = []
                for fc in (sl.get("faces") or [])[:max_faces]:
                    raw_loops = list(fc.get("loops") or [])
                    # Preserve outer boundary loops first
                    raw_loops.sort(key=lambda lp: (0 if lp.get("outer") else 1))
                    loops_out = []
                    for lp in raw_loops[:max_loops]:
                        l2d = []
                        for chain in (lp.get("loops_2d") or []):
                            if isinstance(chain, list) and len(chain) > max_segs:
                                l2d.append(chain[:max_segs] + [["...", len(chain)]])
                            else:
                                l2d.append(chain)
                        loops_out.append({"outer": lp.get("outer"), "loops_2d": l2d})
                    faces_out.append({"area_mm2": fc.get("area_mm2"), "loops": loops_out})
                out_sl.append({"coord_mm": sl.get("coord_mm"), "gap_mm": sl.get("gap_mm"), "faces": faces_out})
            return out_sl

        for max_sl, max_fc, max_lp, max_sg in (
            (len(orig_slices), 2, 3, 24),
            (6, 2, 2, 16),
            (4, 1, 2, 12),
            (4, 1, 1, 8),
            (2, 1, 1, 6),
            (1, 1, 1, 4),
            (0, 0, 0, 0),
        ):
            if _fits():
                return digest
            sampled = _sample_endpoints(orig_slices, max_sl)
            digest["slices"] = _thin_slices(sampled, max_fc, max_lp, max_sg) if max_sl > 0 else []

    # Stage 5: Drop secondary metadata fields
    for drop_key in (
        "revolve_profile",
        "interfaces",
        "sloped_planes",
        "primary_cylinders",
        "non_primary_cylinders",
        "process_hints",
        "extrude_clusters",
        "hole_ops",
    ):
        if _fits():
            return digest
        digest.pop(drop_key, None)

    # Stage 6: Hard fallback for very tight budgets — preserve critical structural summary
    for fallback_key in (
        "slices",
        "hole_stacks",
        "planar_levels",
        "frame",
        "material_density_g_cm3",
        "material",
        "secondary_axis",
        "primary_cylinders_total_count",
        "non_primary_cylinders_total_count",
        "planar_levels_total_count",
        "hole_stacks_total_count",
        "slices_total_count",
    ):
        if _fits():
            return digest
        digest.pop(fallback_key, None)

    return digest


def _resolve_blueprint_target(packet: dict, part_selector) -> Tuple[int, dict]:
    """Resolve `part_selector` (int `smt_index` or `part_id`/component/key) against `packet['parts']` then `custom_bodies`."""
    bodies = packet.get("custom_bodies", [])
    by_smt = {int(r.get("smt_index", i)): r for i, r in enumerate(bodies)}
    is_int = isinstance(part_selector, int) and not isinstance(part_selector, bool)
    sel = "" if is_int else str(part_selector or "").strip().lower()
    for p in packet.get("parts") or ():
        c_idx = int(p["canonical_smt_index"])
        s_idxs = p.get("smt_indices") or (c_idx,)
        hit = (int(part_selector) == c_idx or int(part_selector) in s_idxs) if is_int else (
            sel in (str(p.get("part_id") or "").lower(), str(p.get("component") or "").lower(), str(p.get("body_name") or "").lower())
            or str(p.get("component") or "").lower().startswith(sel + ":")
            or any(sel == str((by_smt.get(int(si)) or {}).get("key") or "").lower() or str((by_smt.get(int(si)) or {}).get("key") or "").lower().startswith(sel + "::") for si in s_idxs)
        )
        if hit:
            rec = dict(by_smt.get(c_idx) or p)
            rec.update({"smt_index": c_idx, "part_id": p["part_id"]})
            if p.get("part_dir"):
                rec["part_dir"] = p["part_dir"]
            return c_idx, rec
    if is_int:
        idx = int(part_selector)
        return idx, by_smt.get(idx, {"smt_index": idx})
    for rec in bodies:
        comp, key, bname = (str(rec.get(k) or "").strip().lower() for k in ("component", "key", "body_name"))
        if sel in (comp, key, bname) or comp.startswith(sel + ":") or key.startswith(sel + "::"):
            return int(rec["smt_index"]), rec
    raise KeyError(f"No baseline body matching part_selector={part_selector!r} in spec_packet.")


def _write_blueprint_and_digest(
    bp: dict,
    bp_path: str,
    *,
    max_json_bytes: int = 7800,
    write_full: bool = True,
) -> Tuple[str, dict]:
    """Persist minified full blueprint JSON and compact 2D `(u, v)` digest JSON."""
    digest_path = _blueprint_digest_path(bp_path)
    bp["blueprint_path"] = bp_path
    bp["digest_path"] = digest_path
    os.makedirs(os.path.dirname(os.path.abspath(bp_path)), exist_ok=True)
    if write_full:
        with open(bp_path, "w", encoding="utf-8") as fh:
            json.dump(bp, fh, separators=(",", ":"))
    digest = summarize_part_blueprint(bp, max_json_bytes=max_json_bytes)
    digest["blueprint_path"] = bp_path
    digest["digest_path"] = digest_path
    with open(digest_path, "w", encoding="utf-8") as fh:
        json.dump(digest, fh, separators=(",", ":"))
    return digest_path, digest


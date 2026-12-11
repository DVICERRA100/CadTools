"""On-demand Clean-doc visual reference sheets and 3D XOR failure overlay diagnostics via CustomGraphics."""

from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
from typing import Any, List, Optional, Sequence, Tuple

from _cg_render import _stitch_tiles
from _geom_math import v_norm as _v_norm

try:
    import adsk.core
    import adsk.fusion
except Exception:
    adsk = None

_MIN_EXTENTS_CM = 0.2  # 2 mm floor so tiny parts & small XOR defects stay legible
_DEFAULT_FRAME = {"u1": (1.0, 0.0, 0.0), "u2": (0.0, 1.0, 0.0), "u3": (0.0, 0.0, 1.0)}


def _assert_clean_doc(clean_design, dirty_cid: Optional[str], allow_same: bool) -> None:
    if allow_same or not dirty_cid:
        return
    clean_doc = getattr(clean_design, "parentDocument", None)
    if clean_doc is not None and getattr(clean_doc, "creationId", None) == dirty_cid:
        raise RuntimeError(
            "DIRTY_DOCUMENT_MUTATION_REFUSED: CustomGraphics visuals flip doc.isModified and must "
            "run in the Clean document (pass allow_same_document=True to override)."
        )


def _make_color_effect(dif: Tuple[int, int, int], emi: Tuple[int, int, int], opacity: float):
    mk = adsk.core.Color.create
    return adsk.fusion.CustomGraphicsBasicMaterialColorEffect.create(
        mk(*dif, 255),
        mk(int(dif[0] * 0.65), int(dif[1] * 0.65), int(dif[2] * 0.65), 255),
        mk(215, 220, 225, 255), mk(*emi, 255), 22.0, float(opacity),
    )


def _quick_body_frame(tb) -> dict:
    import cad_parity as _cp

    weighted = []
    faces = getattr(tb, "faces", None)
    for fi in range(int(getattr(faces, "count", 0) or 0) if faces is not None else 0):
        f = faces.item(fi)
        a, g = float(getattr(f, "area", 0.0) or 0.0) * 100.0, getattr(f, "geometry", None)
        if g is None or a <= 1e-6:
            continue
        st = int(getattr(g, "surfaceType", -1))
        vec = getattr(g, "normal", None) if st == 0 else (getattr(g, "axis", None) if st == 1 else None)
        if vec is not None:
            weighted.append(((vec.x, vec.y, vec.z), a if st == 0 else a * 0.6))
    return _cp.detect_principal_frame(weighted, bbox_mm=_cp._body_bbox_mm(tb) if tb is not None else None)


def _frame_view_specs(frame: Optional[dict]) -> List[Tuple[str, Tuple[float, float, float], Tuple[float, float, float]]]:
    f = frame if (isinstance(frame, dict) and frame.get("u1") and frame.get("u2") and frame.get("u3")) else _DEFAULT_FRAME
    u1, u2, u3 = _v_norm(f["u1"]), _v_norm(f["u2"]), _v_norm(f["u3"])
    iso_f = _v_norm((u1[0] + u2[0] + 0.85 * u3[0], u1[1] + u2[1] + 0.85 * u3[1], u1[2] + u2[2] + 0.85 * u3[2]))
    iso_r = _v_norm((-u1[0] - u2[0] - 0.65 * u3[0], -u1[1] - u2[1] - 0.65 * u3[1], -u1[2] - u2[2] - 0.65 * u3[2]))
    return [("iso_front", iso_f, u3), ("iso_rear", iso_r, u3), ("top_u3", u3, u2), ("side_u1", u1, u3)]


def _render_cg_sheet(
    clean_design,
    body_specs: Sequence[Tuple[Any, Tuple[int, int, int], Tuple[int, int, int], float]],
    out_path: str, *, frame: Optional[dict], tile_size: int = 360,
) -> str:
    """Render 4 principal-frame CustomGraphics views with light-bulb hiding and 2 mm extents floor."""
    import cad_sdk as _sdk

    root, vp = clean_design.rootComponent, adsk.core.Application.get().activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False
    bbs = [getattr(s[0], "boundingBox", None) for s in body_specs if getattr(s[0], "boundingBox", None) is not None]
    if not bbs:
        raise RuntimeError("No valid bounding box for CustomGraphics bodies.")
    x0, y0, z0 = min(float(b.minPoint.x) for b in bbs), min(float(b.minPoint.y) for b in bbs), min(float(b.minPoint.z) for b in bbs)
    x1, y1, z1 = max(float(b.maxPoint.x) for b in bbs), max(float(b.maxPoint.y) for b in bbs), max(float(b.maxPoint.z) for b in bbs)
    cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
    diag = math.sqrt(max(1e-4, x1 - x0) ** 2 + max(1e-4, y1 - y0) ** 2 + max(1e-4, z1 - z0) ** 2)
    extents, dist = max(diag * 1.18, _MIN_EXTENTS_CM), max(diag * 2.5, 2.0)

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    hidden = [
        coll.item(i) for cn in ("occurrences", "bRepBodies")
        for coll in (getattr(root, cn, None),) if coll is not None
        for i in range(int(getattr(coll, "count", 0) or 0))
        if getattr(coll.item(i), "isLightBulbOn", False)
    ]
    cg_group, tile_paths, tmp_dir = None, [], tempfile.mkdtemp(prefix="cg_sheet_")
    try:
        if hidden:
            _sdk._set_light_bulb_batch(clean_design, hidden, False)
        # Sweep any stale CustomGraphicsGroups left behind by a prior interrupted render
        cgs = getattr(root, "customGraphicsGroups", None)
        if cgs is not None:
            for gi in range(int(getattr(cgs, "count", 0) or 0) - 1, -1, -1):
                try:
                    cgs.item(gi).deleteMe()
                except Exception:
                    pass
        cg_group = root.customGraphicsGroups.add()
        for tb, dif_rgb, emi_rgb, opacity in body_specs:
            cg_b = cg_group.addBRepBody(tb)
            cg_b.color = _make_color_effect(dif_rgb, emi_rgb, opacity)
            if opacity < 0.999 and hasattr(cg_b, "setOpacity"):
                cg_b.setOpacity(float(opacity), True)

        for vname, d_vec, u_vec in _frame_view_specs(frame):
            cam = vp.camera
            cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
            cam.isSmoothTransition, cam.isFitView = False, False
            cam.target = adsk.core.Point3D.create(cx, cy, cz)
            cam.eye = adsk.core.Point3D.create(cx + d_vec[0] * dist, cy + d_vec[1] * dist, cz + d_vec[2] * dist)
            cam.upVector, cam.viewExtents = adsk.core.Vector3D.create(*u_vec), extents
            vp.camera = cam
            if hasattr(vp, "refresh"):
                vp.refresh()
            if hasattr(adsk, "doEvents"):
                adsk.doEvents()
            tp = os.path.join(tmp_dir, f"{vname}.png")
            opts = adsk.core.SaveImageFileOptions.create(tp)
            opts.width, opts.height, opts.isAntiAliased = int(tile_size), int(tile_size), True
            opts.isBackgroundTransparent = False
            vp.saveAsImageFileWithOptions(opts)
            tile_paths.append(tp)
        return _stitch_tiles(tile_paths, out_path, cols=2, tile_size=int(tile_size), jpeg_quality=85, keep_tiles=False)
    finally:
        for fn in (
            lambda: cg_group.deleteMe() if cg_group is not None else None,
            lambda: _sdk._set_light_bulb_batch(clean_design, hidden, True) if hidden else None,
            lambda: setattr(vp, "camera", orig_cam),
        ):
            try:
                fn()
            except Exception:
                pass
        shutil.rmtree(tmp_dir, ignore_errors=True)


def render_part_reference(
    clean_design, packet_or_path, selector, *, tile_size: int = 360, force: bool = False, allow_same_document: bool = False
) -> dict:
    """On-demand Clean-doc 2x2 CustomGraphics reference sheet for one baseline part (skips trivial axisymmetric, caches by .smt)."""
    import cad_parity as _cp

    packet = _cp._load_packet(packet_or_path)
    _assert_clean_doc(clean_design, (packet.get("meta") or {}).get("creation_id"), allow_same_document)
    smt_idx, rec = _cp._resolve_blueprint_target(packet, selector)
    parts = packet.get("parts") or []
    part_entry = next((p for p in parts if rec.get("part_id") and p.get("part_id") == rec.get("part_id")), None) or next(
        (p for p in parts if smt_idx in (p.get("smt_indices") or ())), None
    )
    pid = str((part_entry or {}).get("part_id") or rec.get("part_id") or _cp._slugify_part_name(rec.get("component") or f"smt_{smt_idx}"))
    if part_entry and part_entry.get("is_trivial_axisymmetric") and not force:
        return {"part_id": pid, "sheet_path": None, "skipped": True, "reason": "trivial_axisymmetric", "cache_hit": False}

    smt_path = packet.get("smt_path")
    if not smt_path or not os.path.exists(smt_path):
        raise RuntimeError(f"MISSING_BASELINE_SMT: smt_path={smt_path!r}")
    part_dir = str((part_entry or {}).get("part_dir") or rec.get("part_dir") or os.path.join(_cp._packet_base_dir(packet_or_path, smt_path), "parts", pid))
    out_path, meta_path = os.path.join(part_dir, "baseline_sheet.jpg"), os.path.join(part_dir, ".baseline_sheet.meta")
    st = os.stat(smt_path)
    cur_meta = {
        "smt_mtime_ns": int(st.st_mtime_ns),
        "smt_size": int(st.st_size),
        "smt_index": int(smt_idx),
        "tile_size": int(tile_size),
    }
    if not force and os.path.isfile(out_path) and os.path.isfile(meta_path):
        try:
            with open(meta_path, "r", encoding="utf-8") as fh:
                if json.load(fh) == cur_meta:
                    return {"part_id": pid, "sheet_path": out_path, "skipped": False, "cache_hit": True}
        except Exception:
            pass

    bodies = _cp._load_smt_bodies_cached(adsk.fusion.TemporaryBRepManager.get(), smt_path)
    if smt_idx < 0 or smt_idx >= len(bodies):
        raise RuntimeError(f"SMT_INDEX_OUT_OF_RANGE: smt_index={smt_idx} (loaded={len(bodies)})")
    tb, frame, bp_path = bodies[smt_idx], None, os.path.join(part_dir, "blueprint.json")
    if os.path.isfile(bp_path):
        try:
            with open(bp_path, "r", encoding="utf-8") as fh:
                frame = json.load(fh).get("frame")
        except Exception:
            frame = None
    sheet = _render_cg_sheet(
        clean_design, [(tb, (148, 162, 178), (10, 12, 16), 1.0)], out_path,
        frame=frame or _quick_body_frame(tb), tile_size=tile_size,
    )
    os.makedirs(part_dir, exist_ok=True)
    with open(meta_path, "w", encoding="utf-8") as fh:
        json.dump(cur_meta, fh, separators=(",", ":"))
    return {"part_id": pid, "sheet_path": sheet, "skipped": False, "cache_hit": False}


def render_xor_overlay(
    clean_design, rebuilt_bodies: Sequence[Any], missing_body: Any, extra_body: Any, out_path: str,
    *, frame: Optional[dict] = None, tile_size: int = 360, dirty_creation_id: Optional[str] = None, allow_same_document: bool = False,
) -> Optional[str]:
    """Render Clean-doc 2x2 3D XOR overlay: translucent gray rebuilt + opaque red missing + opaque cyan extra."""
    _assert_clean_doc(clean_design, dirty_creation_id, allow_same_document)
    has_missing = missing_body is not None and int(getattr(getattr(missing_body, "lumps", None), "count", 0) or 0) > 0
    has_extra = extra_body is not None and int(getattr(getattr(extra_body, "lumps", None), "count", 0) or 0) > 0
    if not has_missing and not has_extra:
        return None
    tbm = adsk.fusion.TemporaryBRepManager.get()
    copied = [tbm.copy(rb) for rb in (rebuilt_bodies or ())]
    specs: List[Tuple[Any, Tuple[int, int, int], Tuple[int, int, int], float]] = [(tb_r, (170, 176, 184), (15, 15, 18), 0.32) for tb_r in copied]
    if has_missing:
        specs.append((missing_body, (235, 45, 45), (65, 10, 10), 1.0))
    if has_extra:
        specs.append((extra_body, (0, 200, 235), (0, 55, 65), 1.0))
    eff_frame = frame if (isinstance(frame, dict) and frame.get("u1") and frame.get("u2") and frame.get("u3")) else (
        _quick_body_frame(copied[0]) if copied else _DEFAULT_FRAME
    )
    return _render_cg_sheet(clean_design, specs, out_path, frame=eff_frame, tile_size=tile_size)

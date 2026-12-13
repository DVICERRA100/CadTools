"""Visual capture, kinematic sweep, part gate, and Stage-5 full sign-off bundle (internal module for cad_sdk)."""

from __future__ import annotations

import glob
import inspect
import json
import math
import os
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

try:
    import adsk.core
    import adsk.fusion
except Exception:
    adsk = None  # type: ignore

MM = 0.1  # 1 mm = 0.1 cm in Fusion


def _sdk():
    return sys.modules["cad_sdk"]


def _adsk():
    return _sdk().adsk


def capture_section_view(
    design: adsk.fusion.Design,
    cut_plane,
    path: str,
    offset_mm: float = 0.0,
    flip: bool = False,
    width: int = 640,
    height: int = 640,
    anti_aliased: bool = True,
) -> str:
    """Create a temporary hatched `SectionAnalysis`, save fitted viewport image, and clean up in `finally`."""
    app = _adsk().core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False
    sa_in = design.analyses.sectionAnalyses.createInput(cut_plane, offset_mm * MM)
    sa_in.isHatchShown = True
    if flip:
        sa_in.flip()
    sa = design.analyses.sectionAnalyses.add(sa_in)
    try:
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.isFitView = True
        vp.camera = cam
        opts = _adsk().core.SaveImageFileOptions.create(path)
        opts.width = width
        opts.height = height
        opts.isAntiAliased = anti_aliased
        vp.saveAsImageFileWithOptions(opts)
    finally:
        try:
            sa.deleteMe()
        except Exception:
            pass
        vp.camera = orig_cam
    return path


def _ensure_root_active(design) -> None:
    """Activate root component only when a non-root component is active."""
    try:
        active = getattr(design, "activeComponent", None)
        root = getattr(design, "rootComponent", None)
        if active is root:
            return
        if active is not None and root is not None:
            a_tok = _sdk()._safe_entity_token(active)
            r_tok = _sdk()._safe_entity_token(root)
            if a_tok and r_tok and a_tok == r_tok:
                return
        design.activateRootComponent()
    except Exception:
        pass


def _build_view_basis(up_axis):
    """Build orthonormal `(up, h1, h2, make_dir)` camera basis from `up_axis`."""
    if isinstance(up_axis, str):
        _axis_map = {
            "x": (1.0, 0.0, 0.0), "+x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0),
            "y": (0.0, 1.0, 0.0), "+y": (0.0, 1.0, 0.0), "-y": (0.0, -1.0, 0.0),
            "z": (0.0, 0.0, 1.0), "+z": (0.0, 0.0, 1.0), "-z": (0.0, 0.0, -1.0),
        }
        up_axis = _axis_map.get(up_axis.strip().lower(), (0.0, 0.0, 1.0))
    ux, uy, uz = up_axis
    up = _adsk().core.Vector3D.create(ux, uy, uz)
    ref = _adsk().core.Vector3D.create(1.0, 0.0, 0.0) if abs(ux) < 0.9 else _adsk().core.Vector3D.create(0.0, 0.0, 1.0)
    h1 = up.crossProduct(ref)
    h1.normalize()
    h2 = up.crossProduct(h1)
    h2.normalize()

    def _dir(a: float, b: float, c: float):
        v = _adsk().core.Vector3D.create(
            h1.x * a + h2.x * b + up.x * c,
            h1.y * a + h2.y * b + up.y * c,
            h1.z * a + h2.z * b + up.z * c,
        )
        v.normalize()
        return v

    return up, h1, h2, _dir


def _snap_viewport(
    vp,
    d_vec,
    up,
    h2,
    origin_pt,
    path: str,
    width: int,
    height: int,
    anti_aliased: bool = True,
) -> str:
    """Orient `vp.camera` along `d_vec`, fit view, and save viewport image to `path`."""
    cam = vp.camera
    cam.isSmoothTransition = False
    cam.target = origin_pt
    cam.eye = _adsk().core.Point3D.create(d_vec.x * 100.0, d_vec.y * 100.0, d_vec.z * 100.0)
    cam.upVector = h2 if abs(d_vec.dotProduct(up)) > 0.99 else up
    cam.isFitView = True
    vp.camera = cam
    opts = _adsk().core.SaveImageFileOptions.create(path)
    opts.width = width
    opts.height = height
    opts.isAntiAliased = anti_aliased
    if not vp.saveAsImageFileWithOptions(opts):
        raise _sdk().CADRuleError(f"Failed to save viewport image '{path}'.")
    return path


def set_clean_viewport_state(design: adsk.fusion.Design) -> dict:
    """Persistently hide UI glyph folders on Clean doc and ensure root component is active."""
    _ensure_root_active(design)
    hidden = _sdk()._suppress_ui_glyphs(design) or []
    return {
        "hidden_count": len(hidden),
        "glyph_free": True,
        "toggled": [(getattr(c, "name", "comp"), attr) for c, attr, _ in hidden[:20]],
    }


def _resolve_hide_occs(design, hide_occs) -> Tuple[List[Any], List[str]]:
    """Normalize `hide_occs` entries (Occurrence objects or string names) into live Occurrence objects."""
    if hide_occs is None:
        return [], []
    raw_items = [hide_occs] if isinstance(hide_occs, str) else list(hide_occs)
    root = getattr(design, "rootComponent", None) if design is not None else None
    resolved: List[Any] = []
    unresolved: List[str] = []

    def _lookup_by_name(name: str) -> Any:
        if root is None:
            return None
        if hasattr(root, "occurrences") and hasattr(root, "allOccurrences"):
            try:
                return _sdk().find_occ(root, name)
            except Exception:
                return None
        occs = getattr(root, "occurrences", None)
        if occs is not None and hasattr(occs, "count"):
            want = name.strip().lower()
            for idx in range(int(getattr(occs, "count", 0) or 0)):
                o = occs.item(idx)
                on = str(getattr(o, "name", "") or "").strip().lower()
                comp = getattr(o, "component", None)
                cn = str(getattr(comp, "name", "") or "").strip().lower() if comp is not None else ""
                if want in (on, cn) or on.split(":")[0] == want:
                    return o
        return None

    for item in raw_items:
        if item is None:
            continue
        if isinstance(item, str):
            found = _lookup_by_name(item)
            if found is not None and hasattr(found, "isLightBulbOn"):
                resolved.append(found)
            else:
                unresolved.append(item)
        elif hasattr(item, "isLightBulbOn"):
            resolved.append(item)
        elif isinstance(getattr(item, "name", None), str):
            found = _lookup_by_name(item.name)
            if found is not None and hasattr(found, "isLightBulbOn"):
                resolved.append(found)
            else:
                unresolved.append(item.name)
        else:
            unresolved.append(str(item))
    return resolved, unresolved


def capture_views(
    path_prefix: str,
    up_axis=(0.0, 1.0, 0.0),
    width: int = 640,
    height: int = 640,
    hide_occs: Optional[Sequence[Any]] = None,
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    fmt: str = "jpg",
    anti_aliased: bool = True,
    disable_sections: bool = False,
    hide_ui_glyphs: bool = True,
) -> list:
    """Save fitted viewport captures (default 640x640 JPEG), restoring camera, visibility, glyphs, and sections."""
    app = _adsk().core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False
    des = _adsk().fusion.Design.cast(app.activeProduct)

    saved_vis = []
    saved_secs = []
    saved_glyphs = []
    try:
        if hide_occs:
            norm_hide, _ = _resolve_hide_occs(des, hide_occs)
            for o in norm_hide:
                saved_vis.append((o, o.isLightBulbOn))
                o.isLightBulbOn = False

        if disable_sections and des is not None:
            for sa in des.analyses.sectionAnalyses:
                saved_secs.append((sa, sa.isLightBulbOn))
                sa.isLightBulbOn = False

        if hide_ui_glyphs and des is not None:
            saved_glyphs = _sdk()._suppress_ui_glyphs(des)

        up, _h1, h2, _dir = _build_view_basis(up_axis)
        all_dirs = {
            "iso": _dir(1, 1, 1),
            "iso_rear_bottom": _dir(-1, -1, -1),
            "front": _dir(0, 1, 0),
            "back": _dir(0, -1, 0),
            "side": _dir(1, 0, 0),
            "right": _dir(1, 0, 0),
            "left": _dir(-1, 0, 0),
            "top": _dir(0, 0, 1),
            "bottom": _dir(0, 0, -1),
        }
        ext = fmt.lstrip(".").lower()
        origin_pt = _adsk().core.Point3D.create(0, 0, 0)
        paths = []
        for label in views:
            if label not in all_dirs:
                raise ValueError(f"Unknown view '{label}'. Valid: {sorted(all_dirs.keys())}")
            path = f"{path_prefix}_{label}.{ext}"
            paths.append(_snap_viewport(vp, all_dirs[label], up, h2, origin_pt, path, width, height, anti_aliased))
    finally:
        _sdk()._restore_ui_glyphs(saved_glyphs)
        for o, was_on in saved_vis:
            o.isLightBulbOn = was_on
        for sa, was_on in saved_secs:
            sa.isLightBulbOn = was_on
        vp.camera = orig_cam
    return paths


def capture_contact_sheet(
    out_path,
    *pos_args,
    up_axis=(0.0, 1.0, 0.0),
    views: Sequence[str] = ("iso", "front", "top", "iso_rear_bottom"),
    tile_size: int = 384,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    anti_aliased: bool = True,
    disable_sections: bool = False,
    jpeg_quality: int = 82,
    keep_tiles: bool = False,
) -> str:
    """Capture 2 or 4 fitted square views and stitch into one compact JPEG contact sheet."""
    _extra = list(pos_args)
    if not isinstance(out_path, str):
        _des = out_path
        if not _extra or not isinstance(_extra[0], str):
            raise TypeError("capture_contact_sheet(design, out_path, ...) requires a string out_path.")
        out_path = _extra.pop(0)
        _ensure_root_active(_des)
    else:
        try:
            _des = _adsk().fusion.Design.cast(_adsk().core.Application.get().activeProduct)
            if _des is not None:
                _ensure_root_active(_des)
        except Exception:
            pass
    if _extra:
        up_axis = _extra.pop(0)
    if _extra:
        views = _extra.pop(0)
    if _extra:
        tile_size = _extra.pop(0)
    base, ext = os.path.splitext(out_path)
    if not ext:
        out_path = base + ".jpg"
    tile_prefix = f"{base}__tile"
    tile_paths = _sdk().capture_views(
        tile_prefix,
        up_axis=up_axis,
        width=tile_size,
        height=tile_size,
        hide_occs=hide_occs,
        views=views,
        fmt="jpg",
        anti_aliased=anti_aliased,
        disable_sections=disable_sections,
    )
    return _sdk()._stitch_tiles(
        tile_paths,
        out_path,
        cols=2,
        tile_size=tile_size,
        jpeg_quality=jpeg_quality,
        keep_tiles=keep_tiles,
    )


def capture_composite_sheet(
    design: adsk.fusion.Design,
    out_path: str,
    up_axis=(0.0, 1.0, 0.0),
    tile_size: int = 384,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    anti_aliased: bool = True,
    jpeg_quality: int = 82,
    keep_tiles: bool = False,
    hide_ui_glyphs: bool = True,
    layout: str = "2x2",
) -> str:
    """Capture a 2x2 or 1x2 composite JPEG (views + optional internal/section), restoring viewport state."""
    _ensure_root_active(design)
    base, ext = os.path.splitext(out_path)
    if not ext:
        out_path = base + ".jpg"
    tile_prefix = f"{base}__comp"

    app = _adsk().core.Application.get()
    vp = app.activeViewport
    orig_cam = vp.camera
    orig_cam.isSmoothTransition = False

    up, _h1, h2, _dir = _build_view_basis(up_axis)
    origin_pt = _adsk().core.Point3D.create(0, 0, 0)

    def _snap(d_vec, fname: str) -> str:
        return _snap_viewport(vp, d_vec, up, h2, origin_pt, fname, tile_size, tile_size, anti_aliased)

    is_strip = str(layout).strip().lower() == "1x2"
    saved_vis = []
    saved_glyphs = _sdk()._suppress_ui_glyphs(design) if hide_ui_glyphs else []
    sa = None
    tile_paths = []
    try:
        if not is_strip:
            tile_paths.append(_snap(_dir(1, 1, 1), f"{tile_prefix}_0_iso.jpg"))
            tile_paths.append(_snap(_dir(-1, -1, -1), f"{tile_prefix}_1_rear.jpg"))

        if hide_occs:
            norm_hide, _ = _resolve_hide_occs(design, hide_occs)
            for o in norm_hide:
                saved_vis.append((o, o.isLightBulbOn))
                o.isLightBulbOn = False
            if saved_vis:
                tile_paths.append(_snap(_dir(1, 1, 1), f"{tile_prefix}_2_internal.jpg"))
                for o, was_on in saved_vis:
                    o.isLightBulbOn = was_on
                saved_vis.clear()
            elif is_strip:
                tile_paths.append(_snap(_dir(1, 0, 0), f"{tile_prefix}_2_side.jpg"))
            else:
                tile_paths.append(_snap(_dir(0, 0, 1), f"{tile_prefix}_2_top.jpg"))
        elif is_strip:
            tile_paths.append(_snap(_dir(1, 0, 0), f"{tile_prefix}_2_side.jpg"))
        else:
            tile_paths.append(_snap(_dir(0, 0, 1), f"{tile_prefix}_2_top.jpg"))

        if section_plane is not None:
            sa_in = design.analyses.sectionAnalyses.createInput(section_plane, section_offset_mm * MM)
            sa_in.isHatchShown = True
            if section_flip:
                sa_in.flip()
            sa = design.analyses.sectionAnalyses.add(sa_in)
            tile_paths.append(_snap(_dir(1, 1, 1), f"{tile_prefix}_3_section.jpg"))
        elif is_strip:
            tile_paths.append(_snap(_dir(-1, 0, 0) if not hide_occs else _dir(1, 0, 0), f"{tile_prefix}_3_side_alt.jpg"))
        else:
            tile_paths.append(_snap(_dir(0, 1, 0), f"{tile_prefix}_3_front.jpg"))
    finally:
        _sdk()._restore_ui_glyphs(saved_glyphs)
        if sa is not None:
            try:
                sa.deleteMe()
            except Exception:
                pass
        for o, was_on in saved_vis:
            o.isLightBulbOn = was_on
        vp.camera = orig_cam

    return _sdk()._stitch_tiles(
        tile_paths,
        out_path,
        cols=2,
        tile_size=tile_size,
        jpeg_quality=jpeg_quality,
        keep_tiles=keep_tiles,
    )


def auto_section_plane(design: adsk.fusion.Design, up_axis: Optional[Sequence[float]] = None):
    """Pick a principal construction plane containing `up_axis` (YZ for Y-up, XZ for Z-up) for section views."""
    root = design.rootComponent
    if up_axis is not None and abs(float(up_axis[2])) > 0.7:
        return root.xZConstructionPlane
    return root.yZConstructionPlane


def run_kinematic_sweep(
    design: adsk.fusion.Design,
    joint=None,
    deltas_deg: Optional[Sequence[float]] = None,
    *,
    check_fn: Optional[Callable[[float], None]] = None,
    refresh_ui: bool = False,
) -> dict:
    """Non-aborting moving-only 5-pose kinematic sweep with auto-discovered driver joint and nominal pose restore."""
    import audit_design as _audit_mod
    import cad_compiler as _cc

    root = design.rootComponent
    brief = _sdk().load_brief(design)

    # Auto-discover non-rigid driver joint if omitted (across root AND all sub-assembly components)
    non_rigid_joints = []
    rigid_edges = []
    non_rigid_edges = []
    occ_names = [root.occurrences.item(i).name for i in range(root.occurrences.count)]
    grounded_names = [root.occurrences.item(i).name for i in range(root.occurrences.count) if root.occurrences.item(i).isGrounded]

    def _top_name(occ):
        if occ is None:
            return None
        cur = occ
        while getattr(cur, "assemblyContext", None) is not None:
            cur = cur.assemblyContext
        return cur.name

    def _comp_key(c):
        tok = getattr(c, "entityToken", None)
        if tok:
            return ("tok", str(tok))
        cid = getattr(c, "id", None)
        if cid is not None:
            return ("id", str(cid))
        return ("py", id(c))

    comps_to_scan = [root]
    seen_comp_keys = {_comp_key(root)}
    comp_top_occs: Dict[tuple, set] = {}

    def _add_comp(c):
        if c is None:
            return
        ck = _comp_key(c)
        if ck not in seen_comp_keys:
            seen_comp_keys.add(ck)
            comps_to_scan.append(c)

    all_comps = getattr(design, "allComponents", None)
    if all_comps is not None and hasattr(all_comps, "count"):
        for ci in range(all_comps.count):
            _add_comp(all_comps.item(ci))

    def _walk_occ_comps(occ_coll, top_name: Optional[str] = None):
        if occ_coll is None or not hasattr(occ_coll, "count"):
            return
        for oi in range(occ_coll.count):
            oc = occ_coll.item(oi)
            tname = top_name if top_name is not None else getattr(oc, "name", None)
            c = getattr(oc, "component", None)
            if c is not None:
                _add_comp(c)
                if tname:
                    comp_top_occs.setdefault(_comp_key(c), set()).add(tname)
            _walk_occ_comps(getattr(oc, "childOccurrences", None), top_name=tname)
            if c is not None:
                _walk_occ_comps(getattr(c, "occurrences", None), top_name=tname)

    _walk_occ_comps(getattr(root, "occurrences", None))

    seen_joint_keys = set()
    joint_owner_top_occs: Dict[tuple, set] = {}
    for scan_comp in comps_to_scan:
        is_sub_comp = scan_comp is not root
        owner_tops = comp_top_occs.get(_comp_key(scan_comp), set()) if is_sub_comp else set()
        for jattr in ("joints", "asBuiltJoints"):
            coll = getattr(scan_comp, jattr, None)
            if coll is None or not hasattr(coll, "count"):
                continue
            for ji in range(coll.count):
                j = coll.item(ji)
                if j is None:
                    continue
                jtok = getattr(j, "entityToken", None)
                jkey = ("tok", str(jtok)) if jtok else (("id", str(j.id)) if getattr(j, "id", None) is not None else ("py", id(j)))
                if jkey in seen_joint_keys:
                    continue
                seen_joint_keys.add(jkey)
                if getattr(j, "isSuppressed", False):
                    continue
                jm = getattr(j, "jointMotion", None)
                mtype = jm.objectType.split("::")[-1] if jm else "Unknown"
                o1 = _top_name(getattr(j, "occurrenceOne", None))
                o2 = _top_name(getattr(j, "occurrenceTwo", None))
                if "Rigid" in mtype:
                    if not is_sub_comp:
                        if o1 and o2:
                            rigid_edges.append((o1, o2))
                        elif o1 and not o2 and o1 not in grounded_names:
                            grounded_names.append(o1)
                        elif o2 and not o1 and o2 not in grounded_names:
                            grounded_names.append(o2)
                else:
                    non_rigid_joints.append(j)
                    if owner_tops:
                        joint_owner_top_occs[jkey] = set(owner_tops)
                    if o1 and o2:
                        non_rigid_edges.append((o1, o2))
    for rgi in range(root.rigidGroups.count):
        rg = root.rigidGroups.item(rgi)
        if getattr(rg, "isSuppressed", False):
            continue
        members = [_top_name(rg.occurrences.item(k)) for k in range(rg.occurrences.count)]
        for k in range(len(members) - 1):
            if members[k] and members[k + 1]:
                rigid_edges.append((members[k], members[k + 1]))

    if joint is None:
        if not non_rigid_joints:
            return {"status": "SKIPPED", "reason": "no_moving_joints", "poses": []}
        # Prefer a Revolute joint with both limits enabled, else any Revolute joint
        for j in non_rigid_joints:
            rm_cand = _adsk().fusion.RevoluteJointMotion.cast(j.jointMotion)
            if rm_cand is not None and rm_cand.rotationLimits.isMinimumValueEnabled and rm_cand.rotationLimits.isMaximumValueEnabled:
                joint = j
                break
        if joint is None:
            for j in non_rigid_joints:
                if _adsk().fusion.RevoluteJointMotion.cast(j.jointMotion) is not None:
                    joint = j
                    break
        if joint is None:
            joint = non_rigid_joints[0]

    rm = _adsk().fusion.RevoluteJointMotion.cast(joint.jointMotion)
    if rm is None:
        return {
            "status": "FAIL",
            "joint": getattr(joint, "name", "joint"),
            "reason": "UNSUPPORTED_MOVING_JOINT_DRIVER: moving non-revolute joint requires explicit kinematic verification.",
            "poses": [],
        }

    if deltas_deg is None:
        if rm.rotationLimits.isMinimumValueEnabled and rm.rotationLimits.isMaximumValueEnabled:
            nom_deg = math.degrees(rm.rotationValue)
            lo_deg = math.degrees(rm.rotationLimits.minimumValue) - nom_deg
            hi_deg = math.degrees(rm.rotationLimits.maximumValue) - nom_deg
            deltas_deg = [round(lo_deg + (hi_deg - lo_deg) * (k / 4.0), 3) for k in range(5)]
        elif not rm.rotationLimits.isMinimumValueEnabled and not rm.rotationLimits.isMaximumValueEnabled:
            # Continuous 360-degree revolute joint (fan impeller, motor rotor, wheel, gear): 5-pose full sweep
            deltas_deg = [0.0, 72.0, 144.0, 216.0, 288.0]
        else:
            return {
                "status": "FAIL",
                "joint": getattr(joint, "name", "joint"),
                "reason": "MISSING_KINEMATIC_SWEEP_RANGE: driver joint has partial rotationLimits and no deltas_deg provided.",
                "poses": [],
            }

    _, moving_tops = _cc.partition_moving_occurrences(occ_names, grounded_names, rigid_edges, non_rigid_edges)
    jtok_sel = getattr(joint, "entityToken", None)
    jkey_sel = ("tok", str(jtok_sel)) if jtok_sel else (("id", str(joint.id)) if getattr(joint, "id", None) is not None else ("py", id(joint)))
    if jkey_sel in joint_owner_top_occs:
        moving_tops = set(moving_tops) | joint_owner_top_occs[jkey_sel]
    focus_tops = moving_tops if moving_tops else None
    moving_base_names = {str(n).split(":")[0] for n in moving_tops}

    # Pre-collect body_records ONCE before pose loop; refresh ONLY moving bboxes per pose!
    body_records = None
    if hasattr(root, "bRepBodies"):
        try:
            sliver_dummy = {"sliver_or_surface_bodies": [], "hidden_custom_bodies": []}
            body_records = _audit_mod._collect_all_solids(root, sliver_dummy)
            for rec in body_records:
                top = str(rec.get("top") or "")
                comp = str(rec.get("comp") or top.split(":")[0])
                rec["_is_moving"] = (
                    (not focus_tops)
                    or (top in focus_tops)
                    or (top.split(":")[0] in moving_base_names)
                    or (comp in moving_base_names)
                )
        except Exception:
            body_records = None

    # Pre-resolve clearance specs & partition static<->static pairs so static clearances run ONCE (pose 0)!
    clr_specs = list(brief.get("clearances", [])) if (brief and brief.get("clearances")) else []
    eval_clr_sig_params = set()
    try:
        eval_clr_sig_params = set(inspect.signature(_audit_mod._evaluate_brief_clearances).parameters.keys())
    except (ValueError, TypeError):
        eval_clr_sig_params = set()
    supports_resolved_pairs = "resolved_pairs" in eval_clr_sig_params

    def _is_clr_entity_moving(ent_name: str, ent_obj=None) -> bool:
        if not moving_tops:
            return True
        s = str(ent_name or "").strip()
        head = s.split("/")[0]
        if (
            s in moving_tops
            or s.split(":")[0] in moving_base_names
            or head in moving_tops
            or head.split(":")[0] in moving_base_names
        ):
            return True
        if ent_obj is not None:
            top_n = _top_name(getattr(ent_obj, "assemblyContext", None) or (ent_obj if hasattr(ent_obj, "isGrounded") else None))
            if top_n and (top_n in moving_tops or top_n.split(":")[0] in moving_base_names):
                return True
        return False

    static_clr_specs: List[dict] = []
    moving_clr_specs: List[dict] = []
    static_resolved: List[tuple] = []
    moving_resolved: List[tuple] = []
    resolve_ent_fn = getattr(_audit_mod, "_resolve_entity_by_name", None)
    for spec in clr_specs:
        if not isinstance(spec, dict):
            continue
        ea = eb = None
        if callable(resolve_ent_fn) and _adsk() is not None:
            try:
                ea = resolve_ent_fn(root, spec.get("a", ""))
                eb = resolve_ent_fn(root, spec.get("b", ""))
            except Exception:
                ea = eb = None
        is_mov = _is_clr_entity_moving(spec.get("a", ""), ea) or _is_clr_entity_moving(spec.get("b", ""), eb)
        if is_mov:
            moving_clr_specs.append(spec)
            moving_resolved.append((spec, ea, eb))
        else:
            static_clr_specs.append(spec)
            static_resolved.append((spec, ea, eb))

    cached_static_checks: List[dict] = []
    cached_static_viols: List[dict] = []
    static_evaluated = False

    def _eval_clrs(specs_list, resolved_list):
        if not specs_list:
            return [], []
        sub_brief = {"clearances": specs_list}
        if supports_resolved_pairs:
            return _audit_mod._evaluate_brief_clearances(root, sub_brief, resolved_pairs=resolved_list)
        return _audit_mod._evaluate_brief_clearances(root, sub_brief)

    nominal = rm.rotationValue
    pose_rows = []
    worst_clearance_mm = None
    any_fail = False
    try:
        for d_deg in deltas_deg:
            rm.rotationValue = nominal + math.radians(float(d_deg))
            if refresh_ui:
                _adsk().doEvents()
            bad_tl = _sdk().unhealthy_timeline_items(design)

            if clr_specs:
                if not static_evaluated:
                    cached_static_checks, cached_static_viols = _eval_clrs(static_clr_specs, static_resolved)
                    static_evaluated = True
                mov_checks, mov_viols = _eval_clrs(moving_clr_specs, moving_resolved)
                clr_checks = list(cached_static_checks) + list(mov_checks)
                clr_viols = list(cached_static_viols) + list(mov_viols)
            else:
                clr_checks, clr_viols = [], []

            if body_records is not None:
                for rec in body_records:
                    if rec.get("_is_moving"):
                        rec["bbox"] = _audit_mod._bbox_tuple(rec["body"].boundingBox)
                inter = _audit_mod.check_interferences(design, focus_tops=focus_tops, body_records=body_records)
            else:
                inter = _audit_mod.check_interferences(design, focus_tops=focus_tops)
            cols = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
            custom_err = None
            if check_fn is not None:
                try:
                    check_fn(float(d_deg))
                except Exception as exc:
                    custom_err = str(exc)

            pose_min_clr = None
            for cc in clr_checks:
                mv = cc.get("measured_mm")
                if isinstance(mv, (int, float)):
                    if pose_min_clr is None or mv < pose_min_clr:
                        pose_min_clr = float(mv)
                    if worst_clearance_mm is None or mv < worst_clearance_mm:
                        worst_clearance_mm = float(mv)

            pose_ok = (not bad_tl) and (not clr_viols) and (not cols) and (custom_err is None)
            if not pose_ok:
                any_fail = True
            pose_rows.append({
                "delta_deg": round(float(d_deg), 3),
                "ok": pose_ok,
                "unhealthy_count": len(bad_tl),
                "collision_count": len(cols),
                "collisions_sample": cols[:3],
                "clearance_violations": clr_viols[:3],
                "min_clearance_mm": round(pose_min_clr, 3) if pose_min_clr is not None else None,
                "custom_error": custom_err,
            })
    finally:
        rm.rotationValue = nominal
        if refresh_ui:
            _adsk().doEvents()

    return {
        "status": "PASS" if not any_fail else "FAIL",
        "joint": getattr(joint, "name", "joint"),
        "moving_occurrences": sorted(moving_tops),
        "poses_deg": [r["delta_deg"] for r in pose_rows],
        "worst_clearance_mm": round(worst_clearance_mm, 3) if worst_clearance_mm is not None else None,
        "poses": pose_rows,
    }


def verify_and_capture(
    design: adsk.fusion.Design,
    out_path: str,
    up_axis=None,
    stress_deltas: Optional[dict] = None,
    sweep_spec: Optional[dict] = None,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    hide_occs: Optional[Sequence[adsk.fusion.Occurrence]] = None,
    tile_size: int = 384,
    detailed: bool = False,
) -> dict:
    """One-call Stage-5 verification bundle: stress test, kinematic sweep, audit, and 2x2 composite JPEG."""
    import audit_design as _audit_mod

    brief = _sdk().load_brief(design)
    if up_axis is None:
        up_axis = tuple(brief["up_axis"]) if (brief and brief.get("up_axis")) else (0.0, 1.0, 0.0)

    stress_result = {"status": "SKIPPED"}
    if stress_deltas:
        _sdk().stress_test_params_batch(design, stress_deltas)
        stress_result = {"status": "PASS", "tested_deltas": dict(stress_deltas)}

    sweep_result = {"status": "SKIPPED"}
    if sweep_spec:
        sweep_result = _sdk().run_kinematic_sweep(
            design,
            joint=sweep_spec.get("joint"),
            deltas_deg=sweep_spec.get("deltas_deg"),
            check_fn=sweep_spec.get("check_fn"),
        )
        if sweep_result.get("status") == "FAIL":
            raise _sdk().CADRuleError(f"Kinematic sweep failed: {sweep_result}")

    audit_report = _audit_mod.audit(design, detailed=detailed)
    sheet_path = _sdk().capture_composite_sheet(
        design,
        out_path,
        up_axis=up_axis,
        tile_size=tile_size,
        hide_occs=hide_occs,
        section_plane=section_plane,
        section_offset_mm=section_offset_mm,
        section_flip=section_flip,
    )
    return {
        "verdict": audit_report.get("verdict", "FAIL"),
        "sheet_path": sheet_path,
        "tiles": [
            "iso",
            "iso_rear_bottom",
            "internal_hidden" if hide_occs else "top",
            "hatched_section" if section_plane is not None else "front",
        ],
        "stress_test": stress_result,
        "kinematic_sweep": sweep_result,
        "audit": audit_report,
    }


def _extract_single_part_name(item: Any) -> str:
    if isinstance(item, str):
        return item
    comp = getattr(item, "component", None)
    if comp is not None:
        cname = getattr(comp, "name", None)
        if isinstance(cname, str) and cname.strip():
            return cname
    name = getattr(item, "name", None)
    if isinstance(name, str) and name.strip():
        return name
    raise TypeError(
        f"verify_part_gate part_names elements must be str, Component, or Occurrence; got {type(item).__name__}."
    )


def _normalize_part_names(part_names: Any) -> List[str]:
    if isinstance(part_names, str):
        return [part_names]
    if hasattr(part_names, "component") or isinstance(getattr(part_names, "name", None), str):
        return [_extract_single_part_name(part_names)]
    if isinstance(part_names, Sequence):
        return [_extract_single_part_name(item) for item in part_names]
    raise TypeError(
        f"verify_part_gate part_names must be str, Sequence, Component, or Occurrence; got {type(part_names).__name__}."
    )


def verify_part_gate(
    design: adsk.fusion.Design,
    part_names,
    packet_or_path=None,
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
    check_hygiene: bool = True,
    strict_hygiene: Optional[bool] = None,
    check_global: bool = True,
    approved_material_changes: Optional[Sequence[str]] = None,
) -> dict:
    """Per-part shift-left quality gate: delegates to `cad_parity.verify_part_parity()` in clean-sheet mode or runs greenfield checks."""
    names = _normalize_part_names(part_names)
    eff_check_hygiene = check_hygiene if strict_hygiene is None else bool(strict_hygiene)

    if packet_or_path is not None:
        import cad_parity as _cp
        return _cp.verify_part_parity(
            design,
            names,
            packet_or_path,
            baseline_keys=baseline_keys,
            smt_indices=smt_indices,
            waived_regions=waived_regions,
            t_global=t_global,
            hausdorff_tol_mm=hausdorff_tol_mm,
            allow_same_document=allow_same_document,
            require_fully_constrained_sketches=require_fully_constrained_sketches,
            check_material=check_material,
            check_threads=check_threads,
            check_neighbors=check_neighbors,
            check_dfm=check_dfm,
            check_coaxial=check_coaxial,
            check_hygiene=eff_check_hygiene,
            check_global=check_global,
            approved_material_changes=approved_material_changes,
        )

    import time as _time
    import audit_design as _ad

    t0 = _time.perf_counter()
    target_set = set(names)
    root = design.rootComponent
    brief = _sdk().load_brief(design) or {}
    reasons = []
    unconstrained = []
    unhealthy = []
    material_mismatches = []
    focus_bboxes_cm: List[Tuple[float, float, float, float, float, float]] = []

    for pname in names:
        occ = _sdk().find_occ(root, pname)
        if occ is None:
            reasons.append(f"Part occurrence '{pname}' not found.")
            continue
        comp = occ.component
        target_set.add(comp.name)
        target_set.add(occ.name)
        try:
            bb = getattr(occ, "boundingBox", None)
            if bb is not None and hasattr(bb, "minPoint") and hasattr(bb, "maxPoint"):
                focus_bboxes_cm.append((
                    float(bb.minPoint.x), float(bb.minPoint.y), float(bb.minPoint.z),
                    float(bb.maxPoint.x), float(bb.maxPoint.y), float(bb.maxPoint.z),
                ))
        except Exception:
            pass
        if require_fully_constrained_sketches:
            for si in range(comp.sketches.count):
                sk = comp.sketches.item(si)
                if not sk.isFullyConstrained:
                    exempt = (sk.sketchCurves.sketchFittedSplines.count > 0 or sk.sketchTexts.count > 0)
                    if not exempt:
                        unconstrained.append(f"{comp.name}::{sk.name}")
        healthy_states = {
            _adsk().fusion.FeatureHealthStates.HealthyFeatureHealthState,
            getattr(_adsk().fusion.FeatureHealthStates, "SuppressedFeatureHealthState", 3),
        }
        for fi in range(comp.features.count):
            ft = comp.features.item(fi)
            if ft.healthState not in healthy_states:
                unhealthy.append({"name": f"{comp.name}::{ft.name}", "msg": ft.errorOrWarningMessage})
        if check_material and brief.get("parts"):
            pspec = brief["parts"].get(comp.name) or brief["parts"].get(pname)
            if pspec and pspec.get("material"):
                exp_m = str(pspec["material"]).strip()
                act_m = (comp.material.name if comp.material else "None").strip()
                if act_m.lower() != exp_m.lower() and exp_m.lower() not in act_m.lower():
                    material_mismatches.append({"component": comp.name, "expected": exp_m, "actual": act_m})

    if unconstrained:
        reasons.append(f"{len(unconstrained)} unconstrained sketch(es): {unconstrained[:5]}")
    if unhealthy:
        reasons.append(f"{len(unhealthy)} unhealthy feature(s)")
    if material_mismatches:
        reasons.append(f"Material mismatch: {material_mismatches}")

    neighbor_interferences = []
    if check_neighbors and check_global:
        inter = _ad.check_interferences(design, focus_tops=target_set)
        neighbor_interferences = inter.get("interferences", []) + inter.get("fastener_crash_interferences", [])
        if neighbor_interferences:
            reasons.append(f"{len(neighbor_interferences)} local neighbor interference(s)")

    dfm_findings = []
    if check_dfm and check_global and brief:
        dfm_findings = _ad._static_dfm_scan(root, brief, focus_part_names=target_set)
        hard_dfm = [f for f in dfm_findings if f.get("severity") == "FAIL"]
        if hard_dfm:
            reasons.append(f"{len(hard_dfm)} hard FDM/DFM failure(s): {[f.get('kind') for f in hard_dfm[:3]]}")

    coaxial_misalignments = []
    if check_coaxial and check_global:
        try:
            c_cyls, hw_cyls = _sdk()._call_with_supported_kwargs(
                _ad._collect_live_cylinders_for_coaxial,
                root,
                focus_bboxes_cm=focus_bboxes_cm or None,
                focus_parts=target_set,
            )
            coax = _sdk()._call_with_supported_kwargs(
                _ad.build_coaxial_alignment_matrix,
                c_cyls,
                cots_cylinders=hw_cyls,
                focus_parts=target_set,
            )
            coaxial_misalignments = [
                p for p in coax.get("misaligned_pairs", [])
                if p.get("part_a") in target_set or p.get("part_b") in target_set
            ]
            if coaxial_misalignments:
                reasons.append(f"{len(coaxial_misalignments)} local coaxial hole misalignment(s)")
        except Exception:
            pass

    timeline_hygiene = None
    if eff_check_hygiene:
        try:
            hyg_full = _ad.audit_timeline_hygiene(design, part_names=names, check_global=check_global)
            if hyg_full.get("verdict") != "PASS":
                reasons.extend(hyg_full.get("reasons", []))
                timeline_hygiene = hyg_full
            else:
                timeline_hygiene = {"verdict": "PASS"}
        except Exception as exc:
            reasons.append(f"TIMELINE_HYGIENE_ERROR: {exc}")
            timeline_hygiene = {"verdict": "FAIL", "error": str(exc)}

    return {
        "verdict": "PASS" if not reasons else "FAIL",
        "mode": "greenfield",
        "check_global": bool(check_global),
        "elapsed_s": round(_time.perf_counter() - t0, 3),
        "part_names": names,
        "unconstrained_sketches": unconstrained,
        "unhealthy_features": unhealthy,
        "material_mismatches": material_mismatches,
        "neighbor_interferences": neighbor_interferences[:10],
        "dfm_findings": dfm_findings[:10],
        "coaxial_misalignments": coaxial_misalignments[:10],
        "timeline_hygiene": timeline_hygiene,
        "reasons": reasons,
    }


def _precollect_signoff_solids(design: adsk.fusion.Design, *, include_parity: bool = False) -> Optional[dict]:
    """Single-pass assembly solid traversal shared by `audit_design.audit()` and `cad_parity.verify_cad_parity()`."""
    root = getattr(design, "rootComponent", None)
    if root is None or not hasattr(root, "occurrences") or not hasattr(root, "bRepBodies"):
        return None

    import audit_design as _ad

    _cp = None
    if include_parity:
        import cad_parity as _cp_mod
        _cp = _cp_mod

    body_records: List[dict] = []
    keepout_records: List[dict] = []
    hidden_custom_bodies: List[str] = []
    sliver_or_surface_bodies: List[dict] = []

    custom_visible = []
    custom_hidden_ref = []
    custom_hidden_orphan = []
    cots_manifest = []

    doc_refs: Dict[str, dict] = {}
    if include_parity:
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

    def _add_audit_body(
        b,
        top_name: str,
        comp_path: str,
        occ_name: str,
        is_custom_comp: bool,
        hidden_branch: bool = False,
    ) -> None:
        bname = getattr(b, "name", "") or ""
        bmat = _ad._body_material_name(b)
        is_ko = _sdk()._is_keepout_entity(bname, comp_path)
        is_ref = is_ko or _sdk()._is_ref_or_placeholder(bname, comp_path, bmat)
        if not b.isSolid:
            if not hidden_branch and is_custom_comp and not is_ref:
                sliver_or_surface_bodies.append({
                    "body": f"{comp_path}/{bname}",
                    "kind": "open_surface",
                })
            return
        if is_ko:
            comp_leaf = str(comp_path).rsplit("/", 1)[-1].split(":")[0]
            keepout_records.append({
                "body": b,
                "top": top_name,
                "comp": comp_leaf,
                "occ_name": occ_name,
                "path": f"{comp_path}/{bname}",
                "bbox": _ad._bbox_tuple(b.boundingBox),
                "visible": (not hidden_branch) and bool(b.isVisible),
                "material": bmat or "None",
            })
            return
        if is_ref or hidden_branch:
            return
        if not b.isVisible:
            if is_custom_comp:
                hidden_custom_bodies.append(f"{comp_path}/{bname}")
            return
        vol_mm3 = None
        if is_custom_comp:
            vol_mm3 = round(b.volume * 1000.0, 3)
            if 0.0 < vol_mm3 < 10.0:
                sliver_or_surface_bodies.append({
                    "body": f"{comp_path}/{bname}",
                    "kind": "micro_sliver",
                    "volume_mm3": vol_mm3,
                })
        is_hw = _ad._is_hardware_leaf(comp_path, bname, top_name)
        comp_leaf = str(comp_path).rsplit("/", 1)[-1].split(":")[0]
        body_records.append({
            "body": b,
            "top": top_name,
            "comp": comp_leaf,
            "occ_name": occ_name,
            "path": f"{comp_path}/{bname}",
            "bbox": _ad._bbox_tuple(b.boundingBox),
            "vol_mm3": vol_mm3,
            "is_hw_leaf": is_hw,
            "is_custom": is_custom_comp,
        })

    # Root bodies (single pass for both audit and parity)
    root_bodies = root.bRepBodies
    for bi in range(root_bodies.count):
        b = root_bodies.item(bi)
        _add_audit_body(b, "Root", root.name, "Root", True, hidden_branch=False)
        if include_parity and _cp is not None and b.isSolid:
            is_ref = bool(_cp.REF_PREFIX_RE.match(b.name or ""))
            rec = _cp._extract_live_body_record(b, root.name, "Root", b.isVisible, is_ref)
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

    def _walk_hidden_cots_children(parent_occ, hidden_out: List[str], rel_prefix: str = "") -> None:
        try:
            ch = parent_occ.childOccurrences
            for ci in range(ch.count):
                c_occ = ch.item(ci)
                rel = f"{rel_prefix}/{c_occ.name}" if rel_prefix else c_occ.name
                if not c_occ.isLightBulbOn:
                    hidden_out.append(rel)
                else:
                    _walk_hidden_cots_children(c_occ, hidden_out, rel)
        except Exception:
            pass

    def _walk(occ, top_name: str, parent_is_cots: bool = False, parent_visible: bool = True) -> None:
        occ_vis = parent_visible and bool(occ.isLightBulbOn and occ.isVisible)
        comp = occ.component
        is_local_cots = _ad._has_comp_tag(comp, "local_cots_fallback")
        is_cots_here = bool(occ.isReferencedComponent) or is_local_cots
        is_cots = parent_is_cots or is_cots_here

        # Parity COTS manifest entry (topmost COTS occurrence only, matching _collect_live_custom_and_cots)
        if include_parity and is_cots_here and not parent_is_cots:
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
            hidden_child_paths: List[str] = []
            _walk_hidden_cots_children(occ, hidden_child_paths)
            cots_manifest.append({
                "occurrence": occ.name,
                "full_path": getattr(occ, "fullPathName", occ.name),
                "component": comp.name,
                "is_linked": bool(occ.isReferencedComponent),
                "is_local_fallback": bool(is_local_cots),
                "is_visible": bool(occ.isVisible and occ.isLightBulbOn),
                "hidden_child_paths": sorted(hidden_child_paths),
                "data_file": df_info,
                "transform2_cm": [float(v) for v in mat],
                "bbox_mm": bb_mm,
            })

        cname = getattr(occ, "fullPathName", None) or comp.name
        bodies = occ.bRepBodies
        is_custom = not is_cots
        for bi in range(bodies.count):
            b = bodies.item(bi)
            _add_audit_body(b, top_name, cname, occ.name, is_custom, hidden_branch=not occ_vis)
            if include_parity and _cp is not None and is_custom and b.isSolid:
                is_ref = bool(_cp.REF_PREFIX_RE.match(b.name or "")) or bool(_cp.REF_PREFIX_RE.match(comp.name or ""))
                vis = occ_vis and bool(b.isVisible)
                rec = _cp._extract_live_body_record(b, comp.name, getattr(occ, "fullPathName", cname), vis, is_ref)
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

        # Recurse into all branches so hidden keep-out / NO GO / FOV volumes are always captured (matches _collect_all_solids)
        children = occ.childOccurrences
        for ci in range(children.count):
            _walk(children.item(ci), top_name, is_cots, occ_vis)

    root_occs = root.occurrences
    for oi in range(root_occs.count):
        occ = root_occs.item(oi)
        _walk(occ, occ.name, False, True)

    return {
        "body_records": body_records,
        "keepout_records": keepout_records,
        "hidden_custom_bodies": hidden_custom_bodies,
        "sliver_or_surface_bodies": sliver_or_surface_bodies,
        "live_parity_tuple": (custom_visible, custom_hidden_ref, custom_hidden_orphan, cots_manifest) if include_parity else None,
    }


def _unlink_locked_tiles(triptych_path: str) -> None:
    """Remove temporary `clean_locked_*.png` tiles alongside a stitched triptych."""
    trip_dir = os.path.dirname(os.path.abspath(triptych_path))
    for tmp_png in glob.glob(os.path.join(trip_dir, "clean_locked_*.png")):
        try:
            os.unlink(tmp_png)
        except OSError:
            pass


def _write_signoff_json(path: str, payload: dict) -> None:
    """Write compact sign-off bundle JSON atomically to `path`."""
    abs_p = os.path.abspath(path)
    os.makedirs(os.path.dirname(abs_p), exist_ok=True)
    tmp_p = f"{abs_p}.tmp.{os.getpid()}"
    with open(tmp_p, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, separators=(",", ":"))
    os.replace(tmp_p, abs_p)


def _build_parity_cache_key(
    clean_fingerprint: Optional[str],
    parity_packet_path: str,
    *,
    triptych_path: Optional[str],
    waived_regions: Any,
    approved_dropped_orphans: Any,
    approved_material_changes: Any,
    approved_dropped_cots: Any,
    approved_cots_replacements: Any,
    allow_same_document: bool,
) -> Optional[str]:
    """Compute a deterministic cache key for a persisted `verify_cad_parity` result."""
    if not clean_fingerprint:
        return None
    import hashlib
    abs_pkt = os.path.abspath(str(parity_packet_path))
    try:
        st = os.stat(abs_pkt)
        pkt_sig = [abs_pkt, int(st.st_mtime_ns), int(st.st_size)]
    except OSError:
        pkt_sig = [abs_pkt, None, None]
    key_obj = {
        "clean_fingerprint": str(clean_fingerprint),
        "packet": pkt_sig,
        "triptych_path": os.path.abspath(str(triptych_path)) if triptych_path else None,
        "waived_regions": list(waived_regions or ()),
        "approved_dropped_orphans": list(approved_dropped_orphans or ()),
        "approved_material_changes": list(approved_material_changes or ()),
        "approved_dropped_cots": list(approved_dropped_cots or ()),
        "approved_cots_replacements": approved_cots_replacements,
        "allow_same_document": bool(allow_same_document),
    }
    raw = json.dumps(key_obj, sort_keys=True, default=str, separators=(",", ":"))
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()[:24]


def _compute_assembly_signoff(
    design: adsk.fusion.Design,
    *,
    json_path: str = "/tmp/signoff_bundle.json",
    parity_packet_path: Optional[str] = None,
    triptych_path: Optional[str] = None,
    render_triptych: bool = False,
    up_axis=None,
    stress_deltas: Optional[dict] = None,
    sweep_spec: Optional[dict] = None,
    auto_sweep: bool = True,
    waived_regions: Optional[Sequence[dict]] = None,
    approved_dropped_orphans: Optional[Sequence[str]] = None,
    approved_material_changes: Optional[Sequence[str]] = None,
    approved_dropped_cots: Optional[Sequence] = None,
    approved_cots_replacements: Optional[Any] = None,
    waived_cots_collisions: Optional[Sequence[dict]] = None,
    waived_keepouts: Optional[Sequence[dict]] = None,
    allow_same_document: bool = False,
    tile_size: int = 320,
    resume_parity: bool = True,
    parity_cache_path: Optional[str] = None,
) -> Tuple[dict, dict, Optional[str], Any]:
    """Run deterministic Stage-5 verification (viewport clean, stress test, sweep, audit, parity) without sheet rendering."""
    import time as _time
    import audit_design as _audit_mod

    t0 = _time.perf_counter()
    brief = _sdk().load_brief(design)
    if up_axis is None:
        up_axis = tuple(brief["up_axis"]) if (brief and brief.get("up_axis")) else (0.0, 1.0, 0.0)

    viewport_state = _sdk().set_clean_viewport_state(design)

    stress_result = {"status": "SKIPPED"}
    if stress_deltas:
        try:
            _sdk().stress_test_params_batch(design, stress_deltas, require_sensitivity=True)
            stress_result = {"status": "PASS", "tested_deltas": dict(stress_deltas)}
        except Exception as exc:
            stress_result = {"status": "FAIL", "tested_deltas": dict(stress_deltas), "error": str(exc)}

    if sweep_spec:
        sweep_result = _sdk().run_kinematic_sweep(
            design,
            joint=sweep_spec.get("joint"),
            deltas_deg=sweep_spec.get("deltas_deg"),
            check_fn=sweep_spec.get("check_fn"),
        )
    elif auto_sweep:
        sweep_result = _sdk().run_kinematic_sweep(design)
    else:
        sweep_result = {"status": "SKIPPED", "poses": []}

    precollected = _sdk()._precollect_signoff_solids(design, include_parity=bool(parity_packet_path))
    _signoff_packet = None
    if parity_packet_path and os.path.exists(str(parity_packet_path)):
        try:
            with open(str(parity_packet_path), "r", encoding="utf-8") as _pf:
                _signoff_packet = json.load(_pf)
        except Exception:
            _signoff_packet = None
    audit_full = _sdk()._call_with_supported_kwargs(
        _audit_mod.audit,
        design,
        detailed=True,
        precollected=precollected,
        packet=_signoff_packet,
        waived_cots_collisions=waived_cots_collisions,
        waived_keepouts=waived_keepouts,
        stress_test_results=stress_result if stress_result.get("status") != "SKIPPED" else None,
    )
    if (
        isinstance(audit_full, dict)
        and audit_full.get("response_format") != "concise"
        and "top_level_occurrences" in audit_full
    ):
        audit_report = _audit_mod.build_concise_report(audit_full)
        if "cleanup_triage" in audit_full:
            audit_report["cleanup_triage"] = audit_full["cleanup_triage"]
    else:
        audit_report = audit_full

    parity_report = None
    parity_reused_from_cache = False
    eff_triptych_path = triptych_path
    if parity_packet_path:
        import cad_parity as _cp
        if render_triptych:
            if eff_triptych_path is None:
                eff_triptych_path = os.path.join(os.path.dirname(os.path.abspath(parity_packet_path)), "parity_triptych.jpg")
        else:
            eff_triptych_path = None
        eff_cache_path = parity_cache_path or f"{os.path.splitext(os.path.abspath(json_path))[0]}.parity_checkpoint.json"
        cache_key = _build_parity_cache_key(
            audit_report.get("clean_fingerprint"),
            parity_packet_path,
            triptych_path=eff_triptych_path,
            waived_regions=waived_regions,
            approved_dropped_orphans=approved_dropped_orphans,
            approved_material_changes=approved_material_changes,
            approved_dropped_cots=approved_dropped_cots,
            approved_cots_replacements=approved_cots_replacements,
            allow_same_document=allow_same_document,
        )
        if resume_parity and cache_key and os.path.exists(eff_cache_path):
            try:
                with open(eff_cache_path, "r", encoding="utf-8") as _cf:
                    cached_obj = json.load(_cf)
                cached_rep = cached_obj.get("parity_report") if isinstance(cached_obj, dict) else None
                cached_trip = (
                    (cached_rep or {}).get("triptych_path")
                    or ((cached_rep or {}).get("triptych") or {}).get("triptych_path")
                ) if isinstance(cached_rep, dict) else None
                trip_ok = (not cached_trip) or os.path.exists(str(cached_trip))
                if (
                    isinstance(cached_obj, dict)
                    and cached_obj.get("cache_key") == cache_key
                    and isinstance(cached_rep, dict)
                    and trip_ok
                ):
                    parity_report = cached_rep
                    parity_reused_from_cache = True
            except Exception:
                parity_report = None

        if parity_report is None:
            parity_report = _sdk()._call_with_supported_kwargs(
                _cp.verify_cad_parity,
                design,
                parity_packet_path,
                waived_regions=waived_regions,
                approved_dropped_orphans=approved_dropped_orphans,
                approved_material_changes=approved_material_changes,
                approved_dropped_cots=approved_dropped_cots,
                approved_cots_replacements=approved_cots_replacements,
                allow_same_document=allow_same_document,
                build_triptych_path=eff_triptych_path,
                tile_size=tile_size,
                precollected=precollected,
                hide_ui_glyphs=False,
            )
            if cache_key and isinstance(parity_report, dict):
                try:
                    _write_signoff_json(
                        eff_cache_path,
                        {
                            "cache_key": cache_key,
                            "clean_fingerprint": audit_report.get("clean_fingerprint"),
                            "parity_report": parity_report,
                        },
                    )
                except Exception:
                    pass

    resolved_triptych = (
        (parity_report or {}).get("triptych_path")
        or ((parity_report or {}).get("triptych") or {}).get("triptych_path")
    )
    if resolved_triptych and not os.path.exists(str(resolved_triptych)):
        resolved_triptych = None

    fail_reasons = list(audit_report.get("fail_reasons", []))
    if stress_result.get("status") == "FAIL" and not any("param_stress_test" in r or "stress_test" in r for r in fail_reasons):
        fail_reasons.append(f"stress_test FAIL: {stress_result.get('error')}")
    if sweep_result.get("status") == "FAIL":
        fail_reasons.append(f"kinematic_sweep FAIL: {sweep_result.get('reason') or 'pose collision/violation'}")
    elif sweep_result.get("status") == "SKIPPED":
        # Moving mechanisms (non-rigid, unsuppressed joints) cannot skip kinematic sweep
        j_list = (audit_full.get("kinematic_joints") or audit_full.get("joints") or []) if isinstance(audit_full, dict) else []
        has_moving_joint = any(
            isinstance(j, dict)
            and not j.get("is_suppressed")
            and "rigid" not in str(j.get("motion") or j.get("joint_type") or "").lower()
            and bool(str(j.get("motion") or j.get("joint_type") or "").strip())
            for j in j_list
        )
        if has_moving_joint:
            fail_reasons.append(
                "kinematic_sweep_skipped_with_moving_joints: moving mechanism has non-rigid joint(s) but sweep was SKIPPED"
            )

    # Deterministic waived_regions radius & justification cap (<= 10.0 mm)
    for wr in (waived_regions or ()):
        if not isinstance(wr, dict):
            continue
        wr_r = float(wr.get("radius_mm") or 0.0)
        wr_reason = str(wr.get("reason") or "").strip()
        if wr_r > 10.0:
            fail_reasons.append(f"waived_region_excessive_radius: radius_mm={wr_r:.2f} > 10.0 mm limit")
        if not wr_reason:
            fail_reasons.append("waived_region_missing_reason: every waived_region requires a non-empty reason")

    parity_failed_layers: List[str] = []
    if parity_report is not None:
        parity_failed_layers = list(
            parity_report.get("failed_layers")
            or [
                lname for lname, linfo in (parity_report.get("layers") or {}).items()
                if isinstance(linfo, dict) and linfo.get("status") != "PASS"
            ]
        )
        if parity_report.get("verdict") != "PASS":
            fail_reasons.append(f"cad_parity FAIL: {parity_failed_layers}")
        # Verify clean_fingerprint consistency between audit and parity reports
        a_fp = audit_report.get("clean_fingerprint")
        p_fp = parity_report.get("clean_fingerprint")
        if a_fp and p_fp and a_fp != p_fp:
            fail_reasons.append(f"clean_fingerprint_mismatch: audit={a_fp} != parity={p_fp}")

    _af = audit_full if isinstance(audit_full, dict) else {}
    _ar = audit_report if isinstance(audit_report, dict) else {}
    _top_occs = _af.get("top_level_occurrences") or []
    _hyg = _af.get("timeline_hygiene") if isinstance(_af.get("timeline_hygiene"), dict) else {}
    timeline_hygiene_verdict = _hyg.get("verdict")
    _grounded_tops = [
        str(o.get("name") or "") for o in _top_occs
        if isinstance(o, dict) and o.get("grounded")
    ]
    _multi_grounded = list(
        _af.get("multiple_grounded_occurrences")
        or _hyg.get("multiple_grounded_occurrences")
        or []
    )
    if not _multi_grounded and len(_grounded_tops) > 1:
        _multi_grounded = _grounded_tops
    _tl_leaves = int(_af.get("timeline_leaf_count", 0) or 0)
    if (
        len(_multi_grounded) > 1
        and (_tl_leaves >= 6 or _hyg.get("pin_unpin_transients") or (_tl_leaves == 0 and len(_grounded_tops) > 1))
        and not any("grounded" in r.lower() for r in fail_reasons)
    ):
        fail_reasons.append(
            f"multiple_grounded_occurrences: {len(_multi_grounded)} grounded root occurrences ({_multi_grounded[:5]})"
        )
    if timeline_hygiene_verdict == "FAIL" and not fail_reasons:
        fail_reasons.append("timeline_hygiene FAIL: audit reported failing timeline hygiene verdict")

    _sweep_skipped_no_poses = (
        sweep_result is None
        or (
            isinstance(sweep_result, dict)
            and sweep_result.get("status") == "SKIPPED"
            and not (sweep_result.get("poses_deg") or sweep_result.get("poses"))
        )
    )
    is_single_custom_part = bool(
        parity_report is None
        and _sweep_skipped_no_poses
        and len(_top_occs) <= 1
        and int(_af.get("component_count", 0) or 0) <= 2
        and int(_ar.get("verified_hardware_fits_count", 0) or 0) == 0
        and not _af.get("cots_occurrences")
        and not _af.get("linked_components")
        and not _af.get("fastener_occurrences")
        and not any(isinstance(o, dict) and o.get("linked") for o in _top_occs)
    )

    verdict = "PASS" if not fail_reasons else "FAIL"
    full_payload = {
        "verdict": verdict,
        "is_single_custom_part": is_single_custom_part,
        "timeline_hygiene_verdict": timeline_hygiene_verdict,
        "elapsed_s": round(_time.perf_counter() - t0, 3),
        "clean_fingerprint": audit_report.get("clean_fingerprint"),
        "viewport_state": viewport_state,
        "stress_test": stress_result,
        "kinematic_sweep": sweep_result,
        "audit": audit_full,
        "parity": parity_report,
        "artifacts": {
            "composite_sheet_path": None,
            "triptych_path": resolved_triptych,
            "full_json_path": json_path,
        },
        "fail_reasons": fail_reasons,
    }

    parity_layers_compact = None
    if parity_report is not None:
        raw_vdiff = parity_report.get("visual_diff") or parity_report.get("triptych")
        if isinstance(raw_vdiff, dict) and "triptych_path" in raw_vdiff:
            raw_vdiff = {k: v for k, v in raw_vdiff.items() if k != "triptych_path"}
        parity_layers_compact = {
            "verdict": parity_report.get("verdict"),
            "clean_fingerprint": parity_report.get("clean_fingerprint"),
            "parity_reused_from_cache": parity_reused_from_cache,
            "failed_layers": parity_failed_layers,
            "layer_statuses": {
                k: (v.get("status") if isinstance(v, dict) else v)
                for k, v in (parity_report.get("layers") or {}).items()
            },
            "waived_regions_count": len(waived_regions or []),
            "visual_diff": raw_vdiff,
        }

    coax_inline = audit_report.get("coaxial_alignment")
    if (
        isinstance(coax_inline, dict)
        and coax_inline.get("misaligned_count", 0) == 0
        and ("aligned_count" in coax_inline or "misaligned_count" in coax_inline)
    ):
        coax_inline = {
            "aligned_count": coax_inline.get("aligned_count", 0),
            "misaligned_count": 0,
        }

    sweep_inline = sweep_result
    if isinstance(sweep_result, dict) and sweep_result.get("status") == "PASS":
        sweep_inline = {
            "status": "PASS",
            "joint": sweep_result.get("joint"),
            "poses_deg": sweep_result.get("poses_deg", []),
            "worst_clearance_mm": sweep_result.get("worst_clearance_mm"),
        }

    inline = {
        "verdict": verdict,
        "is_single_custom_part": is_single_custom_part,
        "elapsed_s": full_payload["elapsed_s"],
        "clean_fingerprint": full_payload["clean_fingerprint"],
        "truncated": bool(audit_report.get("truncated", False)),
        "timeline_hygiene_verdict": timeline_hygiene_verdict,
        "fail_reasons": fail_reasons,
        "stress_test": stress_result,
        "kinematic_sweep": sweep_inline,
        "audit_counts": audit_report.get("counts"),
        "verified_hardware_fits_count": audit_report.get("verified_hardware_fits_count", 0),
        "coaxial_alignment": coax_inline,
        "custom_materials_mass": audit_report.get("custom_materials_mass", [])[:15],
        "parity_summary": parity_layers_compact,
        "artifacts": full_payload["artifacts"],
    }

    failures_list = audit_report.get("failures", [])
    if failures_list or verdict != "PASS":
        inline["failures"] = failures_list[:15]
        inline["failures_total_count"] = audit_report.get("failures_total_count", len(failures_list))

    clr_list = audit_report.get("clearance_checks", [])
    if clr_list or verdict != "PASS":
        inline["clearance_checks"] = clr_list[:20]
        inline["clearance_checks_total_count"] = audit_report.get("clearance_checks_total_count", len(clr_list))

    dfm_list = audit_report.get("dfm_findings", [])
    if dfm_list or verdict != "PASS":
        inline["dfm_findings"] = dfm_list[:10]
        inline["dfm_findings_total_count"] = audit_report.get("dfm_findings_total_count", len(dfm_list))

    susp_list = audit_report.get("suspicious_fit_candidates", [])
    if susp_list or verdict != "PASS":
        inline["suspicious_fit_candidates"] = susp_list[:8]

    mat_mis_list = audit_report.get("brief_material_mismatches", [])
    if mat_mis_list or verdict != "PASS":
        inline["brief_material_mismatches"] = mat_mis_list

    return full_payload, inline, resolved_triptych, up_axis


def verify_assembly_signoff(
    design: adsk.fusion.Design,
    *,
    json_path: str = "/tmp/signoff_bundle.json",
    parity_packet_path: Optional[str] = None,
    up_axis=None,
    stress_deltas: Optional[dict] = None,
    sweep_spec: Optional[dict] = None,
    auto_sweep: bool = True,
    waived_regions: Optional[Sequence[dict]] = None,
    approved_dropped_orphans: Optional[Sequence[str]] = None,
    approved_material_changes: Optional[Sequence[str]] = None,
    approved_dropped_cots: Optional[Sequence] = None,
    approved_cots_replacements: Optional[Any] = None,
    waived_cots_collisions: Optional[Sequence[dict]] = None,
    waived_keepouts: Optional[Sequence[dict]] = None,
    allow_same_document: bool = False,
    resume_parity: bool = True,
    parity_cache_path: Optional[str] = None,
) -> dict:
    """Stage-5 verification without viewport renders: viewport clean, stress test, sweep, audit, parity, and JSON receipt."""
    full_payload, inline, _resolved_triptych, _up = _compute_assembly_signoff(
        design,
        json_path=json_path,
        parity_packet_path=parity_packet_path,
        triptych_path=None,
        render_triptych=False,
        up_axis=up_axis,
        stress_deltas=stress_deltas,
        sweep_spec=sweep_spec,
        auto_sweep=auto_sweep,
        waived_regions=waived_regions,
        approved_dropped_orphans=approved_dropped_orphans,
        approved_material_changes=approved_material_changes,
        approved_dropped_cots=approved_dropped_cots,
        approved_cots_replacements=approved_cots_replacements,
        waived_cots_collisions=waived_cots_collisions,
        waived_keepouts=waived_keepouts,
        allow_same_document=allow_same_document,
        resume_parity=resume_parity,
        parity_cache_path=parity_cache_path,
    )
    try:
        _write_signoff_json(json_path, full_payload)
    except Exception as exc:
        full_payload["artifacts"]["full_json_path"] = None
        full_payload.setdefault("warnings", []).append(f"Failed writing signoff JSON '{json_path}': {exc}")
    return inline


def _render_signoff_sheets_impl(
    design: adsk.fusion.Design,
    *,
    sheet_path: str = "/tmp/clean_sheet.jpg",
    triptych_path: Optional[str] = None,
    parity_packet_path: Optional[str] = None,
    up_axis=None,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    hide_occs: Optional[Sequence[Any]] = None,
    tile_size: int = 320,
    allow_triptych_render: bool = True,
) -> dict:
    """Render Stage-5 composite sheet (and optional parity triptych), normalizing string `hide_occs` safely."""
    if up_axis is None:
        brief = _sdk().load_brief(design)
        up_axis = tuple(brief["up_axis"]) if (brief and brief.get("up_axis")) else (0.0, 1.0, 0.0)

    resolved_hide_occs, unresolved_hide_occs = _resolve_hide_occs(design, hide_occs)

    if section_plane is False:
        eff_section = None
    elif section_plane is not None:
        eff_section = section_plane
    else:
        eff_section = _sdk().auto_section_plane(design, up_axis=up_axis)
    sheet_layout = "1x2" if parity_packet_path else "2x2"

    sheet_out = _sdk()._call_with_supported_kwargs(
        _sdk().capture_composite_sheet,
        design,
        sheet_path,
        up_axis=up_axis,
        tile_size=tile_size,
        hide_occs=resolved_hide_occs or None,
        section_plane=eff_section,
        section_offset_mm=section_offset_mm,
        section_flip=section_flip,
        hide_ui_glyphs=False,
        layout=sheet_layout,
    )

    resolved_triptych: Optional[str] = triptych_path if (triptych_path and os.path.exists(str(triptych_path))) else None
    if allow_triptych_render and parity_packet_path and resolved_triptych is None:
        eff_trip = triptych_path or os.path.join(
            os.path.dirname(os.path.abspath(str(parity_packet_path))),
            "parity_triptych.jpg",
        )
        if os.path.exists(eff_trip):
            resolved_triptych = eff_trip
        elif os.path.exists(str(parity_packet_path)):
            try:
                with open(str(parity_packet_path), "r", encoding="utf-8") as _pf:
                    packet = json.load(_pf)
            except Exception:
                packet = None
            dirty_tiles = (packet or {}).get("dirty_tiles") or []
            if dirty_tiles and all(os.path.exists(str(p)) for p in dirty_tiles):
                import cad_parity as _cp
                out_dir = os.path.dirname(os.path.abspath(eff_trip))
                os.makedirs(out_dir, exist_ok=True)
                shared_bb = packet.get("shared_bbox_cm")
                pkt_up = packet.get("meta", {}).get("up_axis", list(up_axis) if isinstance(up_axis, (list, tuple)) else [0.0, 1.0, 0.0])
                views = packet.get("locked_views", ["iso", "front", "top", "iso_rear_bottom"])
                clean_tiles = _cp.capture_locked_ortho_views(
                    design,
                    os.path.join(out_dir, "clean_locked"),
                    shared_bbox_cm=shared_bb,
                    up_axis=pkt_up,
                    views=views,
                    tile_size=tile_size,
                    hide_ui_glyphs=False,
                )
                trip_rep = _cp.compose_parity_triptych(
                    dirty_tiles,
                    clean_tiles,
                    out_path=eff_trip,
                    xor_defects_mm=[],
                    shared_bbox_cm=shared_bb,
                    up_axis=pkt_up,
                    views=views,
                )
                cand_trip = (trip_rep or {}).get("triptych_path") if isinstance(trip_rep, dict) else eff_trip
                if cand_trip and os.path.exists(str(cand_trip)):
                    resolved_triptych = str(cand_trip)
                _unlink_locked_tiles(eff_trip)

    return {
        "sheet_path": sheet_out,
        "triptych_path": resolved_triptych,
        "layout": sheet_layout,
        "up_axis": list(up_axis) if isinstance(up_axis, (list, tuple)) else up_axis,
        "section_enabled": eff_section is not None,
        "hidden_occurrences": [getattr(o, "name", str(o)) for o in resolved_hide_occs],
        "unresolved_hide_occs": unresolved_hide_occs,
        "tile_size": int(tile_size),
    }


def render_signoff_sheets(
    design: adsk.fusion.Design,
    *,
    sheet_path: str = "/tmp/clean_sheet.jpg",
    triptych_path: Optional[str] = None,
    parity_packet_path: Optional[str] = None,
    up_axis=None,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    hide_occs: Optional[Sequence[Any]] = None,
    tile_size: int = 320,
) -> dict:
    """Render Stage-5 composite contact/section sheet (and parity triptych if applicable), normalizing string `hide_occs`."""
    return _render_signoff_sheets_impl(
        design,
        sheet_path=sheet_path,
        triptych_path=triptych_path,
        parity_packet_path=parity_packet_path,
        up_axis=up_axis,
        section_plane=section_plane,
        section_offset_mm=section_offset_mm,
        section_flip=section_flip,
        hide_occs=hide_occs,
        tile_size=tile_size,
        allow_triptych_render=True,
    )


def full_signoff_bundle(
    design: adsk.fusion.Design,
    *,
    sheet_path: str = "/tmp/clean_sheet.jpg",
    json_path: str = "/tmp/signoff_bundle.json",
    parity_packet_path: Optional[str] = None,
    triptych_path: Optional[str] = None,
    up_axis=None,
    stress_deltas: Optional[dict] = None,
    sweep_spec: Optional[dict] = None,
    auto_sweep: bool = True,
    section_plane=None,
    section_offset_mm: float = 0.0,
    section_flip: bool = False,
    hide_occs: Optional[Sequence[Any]] = None,
    waived_regions: Optional[Sequence[dict]] = None,
    approved_dropped_orphans: Optional[Sequence[str]] = None,
    approved_material_changes: Optional[Sequence[str]] = None,
    approved_dropped_cots: Optional[Sequence] = None,
    approved_cots_replacements: Optional[Any] = None,
    waived_cots_collisions: Optional[Sequence[dict]] = None,
    waived_keepouts: Optional[Sequence[dict]] = None,
    allow_same_document: bool = False,
    tile_size: int = 320,
    resume_parity: bool = True,
    parity_cache_path: Optional[str] = None,
) -> dict:
    """Unified Stage-5 sign-off bundle: delegates to verification core + `render_signoff_sheets()` and writes JSON cache."""
    from concurrent.futures import ThreadPoolExecutor

    full_payload, inline, resolved_triptych, resolved_up = _compute_assembly_signoff(
        design,
        json_path=json_path,
        parity_packet_path=parity_packet_path,
        triptych_path=triptych_path,
        render_triptych=bool(parity_packet_path),
        up_axis=up_axis,
        stress_deltas=stress_deltas,
        sweep_spec=sweep_spec,
        auto_sweep=auto_sweep,
        waived_regions=waived_regions,
        approved_dropped_orphans=approved_dropped_orphans,
        approved_material_changes=approved_material_changes,
        approved_dropped_cots=approved_dropped_cots,
        approved_cots_replacements=approved_cots_replacements,
        waived_cots_collisions=waived_cots_collisions,
        waived_keepouts=waived_keepouts,
        allow_same_document=allow_same_document,
        tile_size=tile_size,
        resume_parity=resume_parity,
        parity_cache_path=parity_cache_path,
    )

    with ThreadPoolExecutor(max_workers=2) as io_pool:
        unlink_fut = io_pool.submit(_unlink_locked_tiles, str(resolved_triptych)) if resolved_triptych else None

        render_res = _render_signoff_sheets_impl(
            design,
            sheet_path=sheet_path,
            triptych_path=resolved_triptych,
            parity_packet_path=parity_packet_path,
            up_axis=resolved_up,
            section_plane=section_plane,
            section_offset_mm=section_offset_mm,
            section_flip=section_flip,
            hide_occs=hide_occs,
            tile_size=tile_size,
            allow_triptych_render=False,
        )
        full_payload["artifacts"]["composite_sheet_path"] = render_res["sheet_path"]
        full_payload["artifacts"]["triptych_path"] = resolved_triptych

        write_fut = io_pool.submit(_write_signoff_json, json_path, full_payload)
        try:
            write_fut.result()
        except Exception as exc:
            full_payload["artifacts"]["full_json_path"] = None
            full_payload.setdefault("warnings", []).append(f"Failed writing signoff JSON '{json_path}': {exc}")
        if unlink_fut is not None:
            try:
                unlink_fut.result()
            except Exception as exc:
                full_payload.setdefault("warnings", []).append(f"Failed cleaning temp locked tiles: {exc}")

    return inline


def snapshot_readonly_state(doc, design) -> dict:
    """Capture `(isModified, timeline.count, markerPosition)` before a read-only script for mutation detection."""
    tl = getattr(design, "timeline", None)
    return {
        "is_modified": bool(getattr(doc, "isModified", False)),
        "timeline_count": int(getattr(tl, "count", 0) or 0) if tl is not None else 0,
        "marker_position": int(getattr(tl, "markerPosition", 0) or 0) if tl is not None else 0,
    }


def assert_readonly_unchanged(doc, design, before: dict) -> None:
    """Raise RuntimeError if a read-only script mutated document state (`isModified`, `timeline.count`, or `markerPosition`)."""
    after = snapshot_readonly_state(doc, design)
    diffs = [k for k in ("is_modified", "timeline_count", "marker_position") if before.get(k) != after.get(k)]
    if diffs:
        raise RuntimeError(
            f"READONLY_INVARIANT_VIOLATION: document mutated during readOnly execution ({diffs}: before={before}, after={after})."
        )


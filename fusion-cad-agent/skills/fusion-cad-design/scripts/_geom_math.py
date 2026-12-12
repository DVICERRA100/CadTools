"""Pure-Python geometry, rigid-transform, COTS-tree, timeline-leaf, and clean-fingerprint helpers (zero Fusion imports)."""

from __future__ import annotations

import math
import re
from typing import Any, List, Optional, Sequence, Tuple

MM = 0.1  # Fusion internal unit is cm (1 mm = 0.1 cm)
REF_PREFIX_RE = re.compile(r"^(REF_|ENV_|KEEP_OUT_|SRF_)", re.IGNORECASE)
KEEP_OUT_RE = re.compile(r"(?:^KEEP_OUT_|keep[\s_-]*out|no[\s_-]*go|cutaway|(?<![A-Za-z0-9])fov(?![A-Za-z0-9]))", re.IGNORECASE)
PLACEHOLDER_RE = re.compile(r"(?:^(?:REF_|ENV_|SRF_)|(?<![A-Za-z0-9])placeholder(?![A-Za-z0-9]))", re.IGNORECASE)
ALWAYS_BANNED_DIRECT_EDIT_TYPES = frozenset({
    "DeleteFaceFeature",
    "DirectEditFeature",
    "ReplaceFaceFeature",
})

_STANDARD_FASTENER_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:"
    r"DIN[\s_-]*(?:912|931|933|934|985|125|127|7991|7380|91[3-6]|965)(?![0-9])"
    r"|ISO[\s_-]*(?:4762|4014|4017|4032|4035|7045|7089|7380|10642|14581|14583)(?![0-9])"
    r"|ASME[\s_-]*B18(?:\.\d+)*(?![0-9])"
    r"|(?:SHCS|BHCS|FHCS)(?![A-Za-z])"
    r"|(?:socket[\s_-]+head|cap[\s_-]+screws?|machine[\s_-]+screws?|set[\s_-]+screws?|grub[\s_-]+screws?"
    r"|hex(?:agon)?[\s_-]+bolts?|hex(?:agon)?[\s_-]+nuts?|lock[\s_-]+nuts?|nylocs?|flange[\s_-]+nuts?"
    r"|flat[\s_-]+washers?|spring[\s_-]+washers?|fender[\s_-]+washers?)(?![A-Za-z])"
    r"|(?:screws?|bolts?|nuts?|washers?)(?![A-Za-z])"
    r")",
    re.IGNORECASE,
)
_NON_FASTENER_HARDWARE_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:"
    r"inserts?|heat[\s_-]*set|bearings?|bushings?|dowels?|retaining|standoffs?|magnets?|motors?"
    r")(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_STRUCTURAL_EXCLUSION_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:"
    r"boss(?:es)?|flanges|flange(?![\s_-]+(?:nuts?|bolts?|screws?)(?![A-Za-z]))"
    r"|seats?|traps?|pockets?|holes?|bores?|brackets?|mounts?|plates?|housings?|covers?|frames?"
    r"|clamps?|spacers?|collars?|shafts?|lead[\s_-]*screws?|ball[\s_-]*screws?|spindles?|adapters?|knobs?|thumb[\s_-]*screws?"
    r"|nozzles?|barrels?|blocks?|carriers?|shells?|enclosures?|lids?|bases?|arms?|links?"
    r"|chassis|shrouds?|gearbox(?:es)?|panels?|handles?|retainers?|guides?"
    r")(?![A-Za-z0-9])",
    re.IGNORECASE,
)


def is_standard_fastener_name(name: str) -> bool:
    """True when `name` identifies a standard catalog fastener, excluding structural hosts and non-fastener COTS."""
    s = str(name or "").strip()
    if not s:
        return False
    if _NON_FASTENER_HARDWARE_RE.search(s):
        return False
    if _STRUCTURAL_EXCLUSION_RE.search(s):
        return False
    return bool(_STANDARD_FASTENER_RE.search(s))


def is_keepout_entity(name: str = "", comp_name: str = "") -> bool:
    """True for keep-out / no-go / cutaway / FOV volumes (enforced even when hidden)."""
    return bool(KEEP_OUT_RE.search(name or "") or KEEP_OUT_RE.search(comp_name or ""))


def is_ref_or_placeholder(name: str = "", comp_name: str = "", material_name: Optional[str] = None) -> bool:
    """True for keep-out, reference, placeholder, or Air-material helper volumes (exempt from physical-solid checks)."""
    if is_keepout_entity(name, comp_name):
        return True
    if PLACEHOLDER_RE.search(name or "") or PLACEHOLDER_RE.search(comp_name or ""):
        return True
    return str(material_name or "").strip().lower() == "air"

_UI_GLYPH_ATTRS = (
    "isJointsFolderLightBulbOn",
    "isOriginFolderLightBulbOn",
    "isConstructionFolderLightBulbOn",
    "isSketchFolderLightBulbOn",
)


def v_dot(a: Sequence[float], b: Sequence[float]) -> float:
    return float(a[0]) * float(b[0]) + float(a[1]) * float(b[1]) + float(a[2]) * float(b[2])


def v_cross(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (
        float(a[1]) * float(b[2]) - float(a[2]) * float(b[1]),
        float(a[2]) * float(b[0]) - float(a[0]) * float(b[2]),
        float(a[0]) * float(b[1]) - float(a[1]) * float(b[0]),
    )


def v_norm(v: Sequence[float]) -> Tuple[float, float, float]:
    ln = math.sqrt(float(v[0]) ** 2 + float(v[1]) ** 2 + float(v[2]) ** 2)
    return (0.0, 0.0, 1.0) if ln < 1e-12 else (float(v[0]) / ln, float(v[1]) / ln, float(v[2]) / ln)


def matrix_pose_delta(m1: Sequence[float], m2: Sequence[float]) -> Tuple[float, float]:
    """Return `(translation_delta_mm, rotation_delta_deg)` between two row-major 4x4 Fusion cm matrices."""
    tx = (float(m2[3]) - float(m1[3])) * 10.0
    ty = (float(m2[7]) - float(m1[7])) * 10.0
    tz = (float(m2[11]) - float(m1[11])) * 10.0
    t_mm = math.sqrt(tx * tx + ty * ty + tz * tz)
    tr = 0.0
    for r in range(3):
        for c in range(3):
            tr += float(m1[r * 4 + c]) * float(m2[r * 4 + c])
    cos_ang = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    r_deg = math.degrees(math.acos(cos_ang))
    return t_mm, r_deg


def orthonormalize_rigid_4x4(arr: Sequence[float]) -> List[float]:
    """Re-orthonormalize the 3x3 rotation block of a row-major 4x4 rigid matrix (handles degenerate columns and reflections)."""
    a = [float(v) for v in arr]
    if len(a) != 16:
        raise ValueError(f"Expected 16-element 4x4 matrix, got {len(a)}")
    c0 = [a[0], a[4], a[8]]
    c1 = [a[1], a[5], a[9]]
    c2 = [a[2], a[6], a[10]]

    n0 = math.sqrt(c0[0] * c0[0] + c0[1] * c0[1] + c0[2] * c0[2])
    if n0 < 1e-12:
        return [
            1.0, 0.0, 0.0, a[3],
            0.0, 1.0, 0.0, a[7],
            0.0, 0.0, 1.0, a[11],
            0.0, 0.0, 0.0, 1.0,
        ]
    u0 = [v / n0 for v in c0]

    d01 = u0[0] * c1[0] + u0[1] * c1[1] + u0[2] * c1[2]
    v1 = [c1[k] - d01 * u0[k] for k in range(3)]
    n1 = math.sqrt(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2])
    if n1 < 1e-12:
        # Degenerate c1 parallel to u0: try c2, else pick least-aligned canonical axis
        d02 = u0[0] * c2[0] + u0[1] * c2[1] + u0[2] * c2[2]
        v2 = [c2[k] - d02 * u0[k] for k in range(3)]
        n2 = math.sqrt(v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2])
        if n2 >= 1e-12:
            u2_tmp = [v / n2 for v in v2]
            # u1 = u2 x u0 (right-handed)
            u1 = [
                u2_tmp[1] * u0[2] - u2_tmp[2] * u0[1],
                u2_tmp[2] * u0[0] - u2_tmp[0] * u0[2],
                u2_tmp[0] * u0[1] - u2_tmp[1] * u0[0],
            ]
        else:
            ref = [1.0, 0.0, 0.0] if abs(u0[0]) < 0.9 else [0.0, 1.0, 0.0]
            dr = u0[0] * ref[0] + u0[1] * ref[1] + u0[2] * ref[2]
            vr = [ref[k] - dr * u0[k] for k in range(3)]
            nr = math.sqrt(vr[0] * vr[0] + vr[1] * vr[1] + vr[2] * vr[2])
            u1 = [v / nr for v in vr]
    else:
        u1 = [v / n1 for v in v1]

    # Right-handed u2 = u0 x u1 (preserve reflection only if input clearly had det < 0)
    u2 = [
        u0[1] * u1[2] - u0[2] * u1[1],
        u0[2] * u1[0] - u0[0] * u1[2],
        u0[0] * u1[1] - u0[1] * u1[0],
    ]
    n2_check = math.sqrt(c2[0] * c2[0] + c2[1] * c2[1] + c2[2] * c2[2])
    if n2_check >= 1e-12 and (u2[0] * c2[0] + u2[1] * c2[1] + u2[2] * c2[2]) < 0.0:
        u2 = [-v for v in u2]

    return [
        u0[0], u1[0], u2[0], a[3],
        u0[1], u1[1], u2[1], a[7],
        u0[2], u1[2], u2[2], a[11],
        0.0, 0.0, 0.0, 1.0,
    ]


def bboxes_overlap(b1: Sequence[float], b2: Sequence[float], pad: float = 0.0) -> bool:
    """Fast 3D AABB overlap test for `[x0, y0, z0, x1, y1, z1]` tuples (any consistent unit)."""
    return not (
        b1[3] + pad < b2[0]
        or b2[3] + pad < b1[0]
        or b1[4] + pad < b2[1]
        or b2[4] + pad < b1[1]
        or b1[5] + pad < b2[2]
        or b2[5] + pad < b1[2]
    )


def _is_occ_self_cots(occ) -> bool:
    """Return True if `occ` itself (without walking ancestors) is linked or tagged `local_cots_fallback`."""
    try:
        if bool(getattr(occ, "isReferencedComponent", False)):
            return True
    except Exception:
        pass
    try:
        comp = getattr(occ, "component", None)
        if comp is not None:
            attrs = getattr(comp, "attributes", None)
            if attrs is not None and getattr(attrs, "count", None) != 0:
                if attrs.itemByName("senior_cad", "local_cots_fallback") is not None:
                    return True
                role = attrs.itemByName("senior_cad", "component_role")
                if role is not None and str(getattr(role, "value", "")).strip() == "local_cots_fallback":
                    return True
    except Exception:
        pass
    return False


def is_cots_occ(occ) -> bool:
    """Return True if `occ` or any ancestor in `assemblyContext` is a linked reference or `local_cots_fallback`."""
    if occ is None:
        return False
    if _is_occ_self_cots(occ):
        return True
    try:
        cur = getattr(occ, "assemblyContext", None)
    except Exception:
        return False
    if cur is None:
        return False
    seen = {id(occ)}
    while cur is not None:
        oid = id(cur)
        if oid in seen:
            break
        seen.add(oid)
        if _is_occ_self_cots(cur):
            return True
        try:
            cur = getattr(cur, "assemblyContext", None)
        except Exception:
            cur = None
    return False


def walk_custom_occs(root, *, is_cots_fn=None):
    """Yield non-COTS occurrences top-down from `root.occurrences`, pruning linked/COTS subtrees."""
    if root is None:
        return
    top_occs = getattr(root, "occurrences", None)
    if top_occs is None:
        return

    def _iter_coll(coll):
        if coll is None:
            return
        if hasattr(coll, "count") and hasattr(coll, "item"):
            for i in range(int(coll.count)):
                yield coll.item(i)
        else:
            for item in coll:
                yield item

    seen_keys = set()

    def _occ_key(occ):
        try:
            tok = getattr(occ, "entityToken", None)
            if tok:
                return ("tok", str(tok))
        except Exception:
            pass
        try:
            fp = getattr(occ, "fullPathName", None)
            if fp:
                return ("fp", str(fp))
        except Exception:
            pass
        return ("id", id(occ))

    def _walk(occ, depth: int):
        okey = _occ_key(occ)
        if okey in seen_keys:
            return
        seen_keys.add(okey)
        try:
            if bool(getattr(occ, "isReferencedComponent", False)):
                return
        except Exception:
            pass
        try:
            if is_cots_fn is not None:
                if is_cots_fn(occ):
                    return
            elif depth == 0:
                if is_cots_occ(occ):
                    return
            else:
                if _is_occ_self_cots(occ):
                    return
        except Exception:
            pass
        yield occ
        children = getattr(occ, "childOccurrences", None)
        if children is not None:
            for ch in _iter_coll(children):
                yield from _walk(ch, depth + 1)

    for occ in _iter_coll(top_occs):
        yield from _walk(occ, 0)


def iter_timeline_leaves(tl) -> List[Tuple[Any, Optional[Any]]]:
    """Return deduplicated `(item, parent_group)` pairs for every leaf TimelineObject across collapsed and expanded groups."""
    leaves: List[Tuple[Any, Optional[Any]]] = []
    seen_indices = set()
    try:
        n = int(tl.count)
    except Exception:
        return leaves

    def _key(it):
        try:
            idx = it.index
            if idx is not None and int(idx) >= 0:
                return ("idx", int(idx))
        except Exception:
            pass
        try:
            ent = it.entity
            tok = getattr(ent, "entityToken", None) if ent is not None else None
            if tok:
                return ("tok", tok)
        except Exception:
            pass
        return ("id", id(it))

    for i in range(n):
        it = tl.item(i)
        if getattr(it, "isGroup", False):
            grp_count = getattr(it, "count", 0)
            for j in range(grp_count):
                sub = it.item(j)
                k = _key(sub)
                if k not in seen_indices:
                    seen_indices.add(k)
                    leaves.append((sub, it))
        else:
            k = _key(it)
            if k not in seen_indices:
                seen_indices.add(k)
                leaves.append((it, getattr(it, "parentGroup", None)))
    return leaves


def _custom_components_for_glyphs(design) -> List[Any]:
    """Collect root + all non-COTS custom components cleanly (never touching linked COTS components)."""
    root = getattr(design, "rootComponent", None)
    if root is None:
        return []
    comps: List[Any] = [root]
    seen = {getattr(root, "id", id(root))}

    # Collect custom components via top-down COTS-pruned occurrence walk (never descending into COTS!)
    cots_comp_ids = set()
    try:
        if getattr(root, "occurrences", None) is not None:
            for occ in walk_custom_occs(root):
                comp = getattr(occ, "component", None)
                if comp is None:
                    continue
                cid = getattr(comp, "id", id(comp))
                if cid not in seen:
                    seen.add(cid)
                    comps.append(comp)
        else:
            all_occs = getattr(root, "allOccurrences", None)
            if all_occs is not None:
                for i in range(all_occs.count):
                    occ = all_occs.item(i)
                    comp = getattr(occ, "component", None)
                    if comp is None:
                        continue
                    cid = getattr(comp, "id", id(comp))
                    if is_cots_occ(occ):
                        cots_comp_ids.add(cid)
                    elif cid not in seen:
                        seen.add(cid)
                        comps.append(comp)
    except Exception:
        pass

    # Fallback when `allOccurrences` is empty/mocked (e.g. unit test mocks with `design.allComponents`)
    if len(comps) == 1:
        try:
            all_c = getattr(design, "allComponents", None)
            if all_c is not None:
                for i in range(all_c.count):
                    c = all_c.item(i)
                    cid = getattr(c, "id", id(c))
                    if cid not in seen and cid not in cots_comp_ids:
                        seen.add(cid)
                        comps.append(c)
        except Exception:
            pass
    return [c for c in comps if getattr(c, "id", id(c)) not in cots_comp_ids]


def suppress_ui_glyphs(design, *, best_effort_readonly: bool = False) -> Optional[List[Tuple[Any, str, bool]]]:
    """Hide joint/origin/construction/sketch glyph folders on custom components and return a restore list (or None if read-only)."""
    saved: List[Tuple[Any, str, bool]] = []
    if design is None:
        return saved
    comps = _custom_components_for_glyphs(design)
    try:
        for comp in comps:
            for attr in _UI_GLYPH_ATTRS:
                if hasattr(comp, attr):
                    was = bool(getattr(comp, attr))
                    if was:
                        setattr(comp, attr, False)
                        saved.append((comp, attr, was))
        return saved
    except Exception:
        if best_effort_readonly:
            restore_ui_glyphs(saved)
            return None
        return saved


def restore_ui_glyphs(saved: Optional[Sequence[Tuple[Any, str, bool]]]) -> None:
    """Restore UI glyph folder visibility captured by `suppress_ui_glyphs()`."""
    if not saved:
        return
    for comp, attr, was in reversed(list(saved)):
        try:
            setattr(comp, attr, was)
        except Exception:
            pass


def compute_clean_fingerprint_from_records(
    doc_name: Optional[str],
    creation_id: Optional[str],
    timeline_count: int,
    visible_custom_records: Sequence[dict],
) -> dict:
    """Compute the canonical clean-document fingerprint from visible custom solid body records (excluding COTS and REF_/KEEP_OUT_)."""
    filtered = []
    total_vol = 0.0
    for r in visible_custom_records:
        if r.get("is_cots"):
            continue
        if r.get("is_visible") is False:
            continue
        raw_name = r.get("name") or r.get("body_name")
        if not raw_name and r.get("path"):
            raw_name = str(r["path"]).rsplit("/", 1)[-1]
        if is_ref_or_placeholder(str(raw_name or ""), str(r.get("comp") or ""), r.get("material")):
            continue
        filtered.append(r)
        v = r.get("volume_mm3")
        if v is None:
            v = r.get("vol_mm3", 0.0)
        total_vol += float(v or 0.0)
    return {
        "document_name": doc_name,
        "creation_id": creation_id,
        "timeline_count": int(timeline_count),
        "custom_body_count": len(filtered),
        "custom_total_vol_mm3": round(total_vol, 3),
    }

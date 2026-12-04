"""
cad_blueprint.py — Build-Ready 2D Part Blueprint Compiler & XOR Defect Attributor.

Pure-Python (zero Fusion runtime required for offline tests!) companion to `cad_parity.py`:
  1. `chain_edges_to_2d_loops(edges_3d, frame)`: projects unordered 3D slice edges into ordered
     2D `(u, v)` chained loops (`["L", u0, v0, u1, v1]`, `["A", su, sv, mu, mv, eu, ev, cu, cv, r]`,
     `["C", cu, cv, r]`) ready to pass straight into `shape2d.Loop2D(...)`.
  2. `group_coaxial_hole_stacks(cylinders, threads, cots_manifest)`: collapses stepped bore +
     counterbore cylinders into unified hole specs with joined ISO thread & mating COTS metadata.
  3. `join_part_interfaces(part_rec, packet)`: attaches per-part slices of neighbor clearances,
     kinematic joints, threads, coaxial stacks, and Bucket-1 hard bugs directly onto the blueprint.
  4. `attribute_xor_defects_to_blueprint(defects, bp)`: matches failing XOR defect centroids to
     exact blueprint holes/planar levels/blends so fixes happen without follow-up B-Rep queries.
  5. `build_compact_blueprint_digest(bp)`: compact 1-screen digest that NEVER silently strips
     edge coordinates into useless counts.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple


def _dot3(a: Sequence[float], b: Sequence[float]) -> float:
    return float(a[0]) * float(b[0]) + float(a[1]) * float(b[1]) + float(a[2]) * float(b[2])


def _project_pt_uv(pt_mm: Sequence[float], frame: dict) -> Tuple[float, float]:
    ori = frame.get("origin_mm") or (0.0, 0.0, 0.0)
    u1 = frame.get("u1") or (1.0, 0.0, 0.0)
    u2 = frame.get("u2") or (0.0, 1.0, 0.0)
    dx = float(pt_mm[0]) - float(ori[0])
    dy = float(pt_mm[1]) - float(ori[1])
    dz = float(pt_mm[2]) - float(ori[2])
    u = dx * float(u1[0]) + dy * float(u1[1]) + dz * float(u1[2])
    v = dx * float(u2[0]) + dy * float(u2[1]) + dz * float(u2[2])
    return (round(u, 4), round(v, 4))


def _project_pt_uvz(pt_mm: Sequence[float], frame: dict) -> Tuple[float, float, float]:
    ori = frame.get("origin_mm") or (0.0, 0.0, 0.0)
    u1 = frame.get("u1") or (1.0, 0.0, 0.0)
    u2 = frame.get("u2") or (0.0, 1.0, 0.0)
    u3 = frame.get("u3") or frame.get("primary_axis") or (0.0, 0.0, 1.0)
    dx = float(pt_mm[0]) - float(ori[0])
    dy = float(pt_mm[1]) - float(ori[1])
    dz = float(pt_mm[2]) - float(ori[2])
    u = dx * float(u1[0]) + dy * float(u1[1]) + dz * float(u1[2])
    v = dx * float(u2[0]) + dy * float(u2[1]) + dz * float(u2[2])
    z = dx * float(u3[0]) + dy * float(u3[1]) + dz * float(u3[2])
    return (round(u, 4), round(v, 4), round(z, 4))


def _reverse_seg_2d(seg: list) -> list:
    if seg[0] == "L":
        return ["L", seg[3], seg[4], seg[1], seg[2]]
    if seg[0] == "A":
        # ["A", su, sv, mu, mv, eu, ev, cu, cv, r] -> swap start/end, keep mid/center/r
        return ["A", seg[5], seg[6], seg[3], seg[4], seg[1], seg[2], seg[7], seg[8], seg[9]]
    return list(seg)


def _seg_endpoints(seg: list) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    if seg[0] == "L":
        return (seg[1], seg[2]), (seg[3], seg[4])
    if seg[0] == "A":
        return (seg[1], seg[2]), (seg[5], seg[6])
    return (0.0, 0.0), (0.0, 0.0)


def chain_edges_to_2d_loops(
    edges_3d: Sequence[dict],
    frame: dict,
    *,
    tol_mm: float = 0.08,
) -> List[List[list]]:
    """
    Project unordered 3D edge records (`{"t": "L"|"A"|"C"|"N", ...}`) into the part's setup frame
    `(u1, u2)` and chain connected lines/arcs into ordered closed 2D loops ready for `shape2d.Loop2D`.
    Full circles become single-element loops `[["C", cu, cv, r]]`.
    """
    loops: List[List[list]] = []
    open_segs: List[list] = []

    for e in edges_3d:
        t = str(e.get("t", "")).upper()
        if t == "C" and e.get("c") is not None and e.get("r") is not None:
            cu, cv = _project_pt_uv(e["c"], frame)
            loops.append([["C", cu, cv, round(float(e["r"]), 4)]])
        elif t == "L" and e.get("s") is not None and e.get("e") is not None:
            su, sv = _project_pt_uv(e["s"], frame)
            eu, ev = _project_pt_uv(e["e"], frame)
            if math.hypot(eu - su, ev - sv) > 1e-4:
                open_segs.append(["L", su, sv, eu, ev])
        elif t == "A" and e.get("s") is not None and e.get("e") is not None and e.get("c") is not None:
            su, sv = _project_pt_uv(e["s"], frame)
            eu, ev = _project_pt_uv(e["e"], frame)
            cu, cv = _project_pt_uv(e["c"], frame)
            r = round(float(e.get("r", math.hypot(su - cu, sv - cv))), 4)
            if e.get("m") is not None:
                mu, mv = _project_pt_uv(e["m"], frame)
            else:
                chx, chy = 0.5 * (su + eu) - cu, 0.5 * (sv + ev) - cv
                chl = math.hypot(chx, chy)
                if chl > 1e-6:
                    mu, mv = round(cu + r * chx / chl, 4), round(cv + r * chy / chl, 4)
                else:
                    dx, dy = eu - su, ev - sv
                    dl = math.hypot(dx, dy) or 1.0
                    mu, mv = round(cu + r * (dy / dl), 4), round(cv - r * (dx / dl), 4)
            open_segs.append(["A", su, sv, mu, mv, eu, ev, cu, cv, r])
        elif t == "N" and e.get("pts"):
            pts2 = [_project_pt_uv(p, frame) for p in e["pts"]]
            for i in range(len(pts2) - 1):
                if math.hypot(pts2[i + 1][0] - pts2[i][0], pts2[i + 1][1] - pts2[i][1]) > 1e-4:
                    open_segs.append(["L", pts2[i][0], pts2[i][1], pts2[i + 1][0], pts2[i + 1][1]])

    used = [False] * len(open_segs)
    for i in range(len(open_segs)):
        if used[i]:
            continue
        used[i] = True
        chain = [open_segs[i]]
        while True:
            _, cur_end = _seg_endpoints(chain[-1])
            chain_start, _ = _seg_endpoints(chain[0])
            if len(chain) >= 2 and math.hypot(cur_end[0] - chain_start[0], cur_end[1] - chain_start[1]) <= tol_mm:
                break
            best_j = -1
            best_mode = None
            best_d = tol_mm + 1e-9
            for j in range(len(open_segs)):
                if used[j]:
                    continue
                js, je = _seg_endpoints(open_segs[j])
                d_fs = math.hypot(js[0] - cur_end[0], js[1] - cur_end[1])
                if d_fs < best_d:
                    best_d, best_j, best_mode = d_fs, j, ("fwd", False)
                d_fe = math.hypot(je[0] - cur_end[0], je[1] - cur_end[1])
                if d_fe < best_d:
                    best_d, best_j, best_mode = d_fe, j, ("fwd", True)
                d_bs = math.hypot(je[0] - chain_start[0], je[1] - chain_start[1])
                if d_bs < best_d:
                    best_d, best_j, best_mode = d_bs, j, ("bwd", False)
                d_be = math.hypot(js[0] - chain_start[0], js[1] - chain_start[1])
                if d_be < best_d:
                    best_d, best_j, best_mode = d_be, j, ("bwd", True)
            if best_j < 0:
                break
            used[best_j] = True
            seg = _reverse_seg_2d(open_segs[best_j]) if best_mode[1] else open_segs[best_j]
            if best_mode[0] == "fwd":
                chain.append(seg)
            else:
                chain.insert(0, seg)
        loops.append(chain)

    return loops


def _cyl_span_along_axis(cyl: dict, ori: Tuple[float, float, float], u: Tuple[float, float, float]) -> Optional[Tuple[float, float]]:
    sp = cyl.get("span") or cyl.get("axial_span_mm")
    if isinstance(sp, (list, tuple)) and len(sp) >= 2:
        a, b = float(sp[0]), float(sp[1])
        return (min(a, b), max(a, b))
    bb = cyl.get("bbox_mm")
    if isinstance(bb, (list, tuple)) and len(bb) >= 6:
        pts = [(bb[ix], bb[iy], bb[iz]) for ix in (0, 3) for iy in (1, 4) for iz in (2, 5)]
        projs = [p[0] * u[0] + p[1] * u[1] + p[2] * u[2] for p in pts]
        return (min(projs), max(projs))
    s0 = ori[0] * u[0] + ori[1] * u[1] + ori[2] * u[2]
    depth = cyl.get("depth_mm")
    if depth is not None:
        return (s0 - abs(float(depth)), s0 + abs(float(depth)))
    return None


def _spans_gap_mm(s1: Optional[Tuple[float, float]], s2: Optional[Tuple[float, float]]) -> float:
    if s1 is None or s2 is None:
        return 0.0
    return max(0.0, max(s1[0] - s2[1], s2[0] - s1[1]))


def group_coaxial_hole_stacks(
    cylinders: Sequence[dict],
    *,
    frame: Optional[dict] = None,
    threads: Optional[Sequence[dict]] = None,
    cots_manifest: Optional[Sequence[dict]] = None,
    radial_tol_mm: float = 0.12,
    max_axial_gap_mm: float = 25.0,
) -> List[dict]:
    """
    Group coaxial cylindrical features (e.g. through-bore + counterbore) into unified hole stacks
    and join matching baseline `threads` and `cots_manifest` fastener entries.
    Accepts both compact `extract_part_blueprint()` keys (`o_mm`, `ax`, `d_mm`, `r_mm`, `span`)
    and verbose keys (`origin_mm`/`center_mm`, `axis`, `dia_mm`/`radius_mm`, `axial_span_mm`).
    """
    stacks: List[dict] = []
    for cyl in cylinders:
        ori = cyl.get("o_mm") or cyl.get("origin_mm") or cyl.get("center_mm")
        ax = cyl.get("ax") or cyl.get("axis")
        dia = cyl.get("d_mm")
        if dia is None:
            dia = cyl.get("dia_mm")
        if dia is None:
            rad = cyl.get("r_mm") if cyl.get("r_mm") is not None else cyl.get("radius_mm")
            if rad is not None:
                dia = 2.0 * float(rad)
        if ori is None or ax is None or dia is None:
            continue
        alen = math.sqrt(sum(float(v) ** 2 for v in ax))
        if alen < 1e-9:
            continue
        u = (float(ax[0]) / alen, float(ax[1]) / alen, float(ax[2]) / alen)
        ori_t = (float(ori[0]), float(ori[1]), float(ori[2]))
        c_span = _cyl_span_along_axis(cyl, ori_t, u)
        cyl_norm = dict(cyl, _dia_mm=float(dia), _span=c_span)
        placed = False
        for st in stacks:
            su = st["_u"]
            if abs(_dot3(u, su)) < 0.995:
                continue
            so = st["_ori"]
            dx, dy, dz = ori_t[0] - so[0], ori_t[1] - so[1], ori_t[2] - so[2]
            proj = dx * su[0] + dy * su[1] + dz * su[2]
            perp = math.sqrt((dx - proj * su[0]) ** 2 + (dy - proj * su[1]) ** 2 + (dz - proj * su[2]) ** 2)
            if perp <= radial_tol_mm and _spans_gap_mm(st["_span"], c_span) <= max_axial_gap_mm:
                st["_members"].append(cyl_norm)
                if st["_span"] is not None and c_span is not None:
                    st["_span"] = (min(st["_span"][0], c_span[0]), max(st["_span"][1], c_span[1]))
                elif c_span is not None:
                    st["_span"] = c_span
                placed = True
                break
        if not placed:
            stacks.append({"_u": u, "_ori": ori_t, "_span": c_span, "_members": [cyl_norm]})

    out: List[dict] = []
    for idx, st in enumerate(stacks):
        members = st["_members"]
        dias = sorted({round(float(m["_dia_mm"]), 3) for m in members})
        thru_d = dias[0] if dias else 0.0
        cb_d = dias[-1] if len(dias) >= 2 else None
        ori = st["_ori"]
        u = st["_u"]
        st_span = st["_span"]

        # Match baseline thread metadata within 1.5 mm perpendicular AND axial proximity
        matched_thread = None
        for th in (threads or []):
            tloc = th.get("location_mm")
            if not tloc or len(tloc) < 3:
                continue
            dx, dy, dz = float(tloc[0]) - ori[0], float(tloc[1]) - ori[1], float(tloc[2]) - ori[2]
            proj = dx * u[0] + dy * u[1] + dz * u[2]
            perp = math.sqrt((dx - proj * u[0]) ** 2 + (dy - proj * u[1]) ** 2 + (dz - proj * u[2]) ** 2)
            t_s = float(tloc[0]) * u[0] + float(tloc[1]) * u[1] + float(tloc[2]) * u[2]
            if perp <= 1.5 and (st_span is None or (st_span[0] - max_axial_gap_mm <= t_s <= st_span[1] + max_axial_gap_mm)):
                matched_thread = {
                    "designation": th.get("designation"),
                    "thread_class": th.get("thread_class"),
                    "is_internal": th.get("is_internal", True),
                    "is_modeled": th.get("is_modeled", False),
                }
                break

        # Match COTS fasteners whose bbox center lies within 1.5 mm of the hole axis AND overlaps axially
        mating_cots = []
        for cm in (cots_manifest or []):
            bb = cm.get("bbox_mm")
            if not bb or len(bb) < 6:
                continue
            cc = (0.5 * (bb[0] + bb[3]), 0.5 * (bb[1] + bb[4]), 0.5 * (bb[2] + bb[5]))
            dx, dy, dz = cc[0] - ori[0], cc[1] - ori[1], cc[2] - ori[2]
            proj = dx * u[0] + dy * u[1] + dz * u[2]
            perp = math.sqrt((dx - proj * u[0]) ** 2 + (dy - proj * u[1]) ** 2 + (dz - proj * u[2]) ** 2)
            if perp > 1.5:
                continue
            if st_span is not None:
                c_pts = [(bb[ix], bb[iy], bb[iz]) for ix in (0, 3) for iy in (1, 4) for iz in (2, 5)]
                c_projs = [p[0] * u[0] + p[1] * u[1] + p[2] * u[2] for p in c_pts]
                if _spans_gap_mm(st_span, (min(c_projs), max(c_projs))) > 12.0:
                    continue
            mating_cots.append(cm.get("occurrence") or cm.get("component"))

        entry = {
            "id": f"H{idx + 1}",
            "origin_mm": [round(v, 3) for v in ori],
            "axis": [round(v, 4) for v in u],
            "thru_d_mm": thru_d,
            "cb_d_mm": cb_d,
            "diameters_mm": dias,
            "thread": matched_thread,
            "mating_cots": mating_cots[:4],
        }
        if st_span is not None:
            entry["axial_span_mm"] = [round(st_span[0], 3), round(st_span[1], 3)]
        if frame is not None:
            uvz = _project_pt_uvz(ori, frame)
            entry["uvz_mm"] = list(uvz)
        out.append(entry)
    return out


def join_part_interfaces(part_rec: dict, packet: dict) -> dict:
    """
    Slice assembly-level `spec_packet.json` metadata down to the exact interfaces touching
    `part_rec` (neighbor clearances, kinematic joints, threads, coaxial stacks, Bucket-1 bugs).
    """
    comp = str(part_rec.get("component") or "").strip().lower()
    key = str(part_rec.get("key") or "").strip().lower()
    bb = part_rec.get("bbox_mm") or [0, 0, 0, 0, 0, 0]

    def _mentions(text: Optional[str]) -> bool:
        t = str(text or "").strip().lower()
        if not t:
            return False
        return bool(comp and (comp in t or t in comp)) or bool(key and (key in t or t in key))

    def _pt_in_bb(pt: Sequence[float], pad: float = 2.0) -> bool:
        if not pt or len(pt) < 3 or len(bb) < 6:
            return False
        return (
            bb[0] - pad <= float(pt[0]) <= bb[3] + pad
            and bb[1] - pad <= float(pt[1]) <= bb[4] + pad
            and bb[2] - pad <= float(pt[2]) <= bb[5] + pad
        )

    clearances = [
        c for c in packet.get("neighbor_clearances", [])
        if _mentions(c.get("a")) or _mentions(c.get("b"))
    ]
    joints = [
        j for j in packet.get("kinematic_joints", [])
        if (
            _mentions(j.get("occ_one"))
            or _mentions(j.get("occ_two"))
            or _mentions(j.get("occ1"))
            or _mentions(j.get("occ2"))
            or _mentions(j.get("name"))
        )
    ]
    threads = [
        th for th in packet.get("threads", [])
        if _mentions(th.get("component")) or _pt_in_bb(th.get("location_mm"))
    ]
    coaxial = [
        cs for cs in packet.get("coaxial_stacks", [])
        if any(
            _mentions(m.get("body") if isinstance(m, dict) else m)
            for m in (cs.get("parts") or cs.get("members") or [])
        )
    ]
    raw_bugs = packet.get("bucket1_hard_bugs")
    bug_items: List[Any] = []
    if isinstance(raw_bugs, dict):
        for b_key, b_val in raw_bugs.items():
            if isinstance(b_val, list):
                for item in b_val:
                    bug_items.append({"category": b_key, "item": item})
    elif isinstance(raw_bugs, list):
        bug_items = list(raw_bugs)
    hard_bugs = [b for b in bug_items if _mentions(str(b))]
    return {
        "neighbor_clearances": clearances[:16],
        "kinematic_joints": joints[:8],
        "threads": threads[:16],
        "coaxial_stacks": coaxial[:12],
        "bucket1_hard_bugs": hard_bugs[:8],
    }


def _resolve_frame_primary_vec(frame: dict) -> Optional[Tuple[float, float, float]]:
    """Resolve unit primary axis vector from `frame['u3']` or `frame['primary_axis']` (string or 3-vector)."""
    u3 = frame.get("u3")
    if isinstance(u3, (list, tuple)) and len(u3) >= 3:
        return (float(u3[0]), float(u3[1]), float(u3[2]))
    pa = frame.get("primary_axis")
    if isinstance(pa, (list, tuple)) and len(pa) >= 3:
        return (float(pa[0]), float(pa[1]), float(pa[2]))
    if isinstance(pa, str):
        canon = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0), "Z": (0.0, 0.0, 1.0)}
        return canon.get(pa.strip().upper().lstrip("+-"))
    return None


def attribute_xor_defects_to_blueprint(defects: Sequence[dict], bp: Optional[dict]) -> List[dict]:
    """
    Enrich failing XOR defect lumps with nearest blueprint hole (perpendicular axis distance)
    and planar-level context so the agent immediately knows WHICH feature is missing/extra.
    """
    if not bp:
        return [dict(d) for d in defects]
    holes = bp.get("hole_stacks") or []
    levels = bp.get("planar_levels") or []
    frame = bp.get("frame") or {}
    pa_vec = _resolve_frame_primary_vec(frame)
    out = []
    for d in defects:
        item = dict(d)
        ctr = item.get("center_mm")
        if not ctr or len(ctr) < 3:
            out.append(item)
            continue
        cx, cy, cz = float(ctr[0]), float(ctr[1]), float(ctr[2])
        hints = []
        best_h = None
        best_hd = 5.0
        for h in holes:
            ho = h.get("origin_mm")
            if not ho or len(ho) < 3:
                continue
            hax = h.get("axis")
            if hax and len(hax) >= 3:
                al = math.sqrt(sum(float(v) ** 2 for v in hax))
                if al > 1e-9:
                    ux, uy, uz = float(hax[0]) / al, float(hax[1]) / al, float(hax[2]) / al
                    dx, dy, dz = cx - float(ho[0]), cy - float(ho[1]), cz - float(ho[2])
                    proj = dx * ux + dy * uy + dz * uz
                    dist = math.sqrt((dx - proj * ux) ** 2 + (dy - proj * uy) ** 2 + (dz - proj * uz) ** 2)
                    span = h.get("axial_span_mm")
                    if span and len(span) >= 2:
                        s_pt = cx * ux + cy * uy + cz * uz
                        if s_pt < float(span[0]) - 8.0 or s_pt > float(span[1]) + 8.0:
                            continue
                else:
                    dist = math.sqrt((cx - float(ho[0])) ** 2 + (cy - float(ho[1])) ** 2 + (cz - float(ho[2])) ** 2)
            else:
                dist = math.sqrt((cx - float(ho[0])) ** 2 + (cy - float(ho[1])) ** 2 + (cz - float(ho[2])) ** 2)
            if dist < best_hd:
                best_hd = dist
                best_h = h
        if best_h is not None:
            th_s = f", thread={best_h['thread']['designation']}" if best_h.get("thread") else ""
            cb_s = f"/CB Ø{best_h['cb_d_mm']}" if best_h.get("cb_d_mm") else ""
            hints.append(f"near hole {best_h['id']} (Ø{best_h['thru_d_mm']}{cb_s}{th_s}, d={best_hd:.2f} mm)")

        if levels and pa_vec is not None:
            z_pt = cx * pa_vec[0] + cy * pa_vec[1] + cz * pa_vec[2]
            best_lv = min(levels, key=lambda lv: abs(float(lv.get("coord_mm", 0.0)) - z_pt))
            dz = abs(float(best_lv.get("coord_mm", 0.0)) - z_pt)
            if dz <= 2.5:
                hints.append(f"near planar level z={best_lv.get('coord_mm')} mm (dz={dz:.2f} mm)")

        if hints:
            item["blueprint_hint"] = "; ".join(hints)
        out.append(item)
    return out


def build_compact_blueprint_digest(bp: dict) -> dict:
    """
    Build a compact, build-ready 1-screen digest of a Part Blueprint that converts 3D slice edges
    into compact 2D `(u, v)` chained loops (`["L", ...]` / `["A", ...]` / `["C", ...]`) — ~4x
    smaller than verbose edge dicts and NEVER silently strips edge coordinates into useless counts!
    """
    frame = bp.get("frame") or {}
    sloped = bp.get("sloped_planes", {})
    if isinstance(sloped, list):
        sloped = {"angled_plane": sloped}

    slices_2d = []
    for sl in bp.get("slices", [])[:8]:
        faces_out = []
        for fc in sl.get("faces", [])[:4]:
            loops_2d = []
            for lp in fc.get("loops", [])[:6]:
                chained = lp.get("loops_2d")
                if chained is None:
                    chained = chain_edges_to_2d_loops(lp.get("edges", []), frame)
                loops_2d.append({
                    "outer": lp.get("outer"),
                    "loops_2d": chained,
                })
            faces_out.append({
                "area_mm2": fc.get("area_mm2"),
                "loops": loops_2d,
            })
        slices_2d.append({
            "coord_mm": sl.get("coord_mm"),
            "gap_mm": sl.get("gap_mm"),
            "faces": faces_out,
        })

    return {
        "component": bp.get("component"),
        "key": bp.get("key"),
        "smt_index": bp.get("smt_index"),
        "material": bp.get("material"),
        "material_density_g_cm3": bp.get("material_density_g_cm3"),
        "volume_mm3": bp.get("volume_mm3"),
        "bbox_mm": bp.get("bbox_mm"),
        "primary_axis": bp.get("primary_axis"),
        "secondary_axis": bp.get("secondary_axis"),
        "frame": frame,
        "process_hints": bp.get("process_hints", []),
        "revolve_profile": bp.get("revolve_profile"),
        "planar_levels": bp.get("planar_levels", [])[:20],
        "hole_stacks": bp.get("hole_stacks", [])[:24],
        "interfaces": bp.get("interfaces"),
        "sloped_planes": {
            "draft_wall": sloped.get("draft_wall", [])[:8],
            "chamfer_or_ramp_45": sloped.get("chamfer_or_ramp_45", [])[:8],
            "angled_plane": sloped.get("angled_plane", [])[:8],
        },
        "non_primary_cylinders": bp.get("non_primary_cylinders", [])[:12],
        "primary_cylinders": bp.get("primary_cylinders", [])[:12],
        "slices": slices_2d,
        "svg_path": bp.get("svg_path"),
        "blueprint_path": bp.get("blueprint_path"),
    }

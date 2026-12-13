"""Pure-Python 2D part blueprint compiler, coaxial hole grouper, interface joiner, and XOR defect attributor."""

from __future__ import annotations

import inspect
import math
import re
from typing import Any, Dict, List, Optional, Sequence, Tuple

from _geom_math import is_standard_fastener_name, v_dot as _dot3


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
    """Project 3D slice edges into frame `(u1, u2)` and chain into ordered 2D loops for `shape2d.Loop2D`."""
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
    """Group coaxial cylindrical features into unified hole stacks joined with matching threads and COTS fasteners."""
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
    """Slice assembly `spec_packet` metadata to interfaces touching `part_rec`."""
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
    """Annotate XOR defect lumps with nearest blueprint hole and planar-level hints."""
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


def _build_compile_hints(slices_2d: List[dict], hole_stacks: Sequence[dict]) -> Tuple[List[dict], List[dict]]:
    """Pre-cluster coplanar slice loops (+ symmetric mirror pairs) and compile-ready hole op groups."""
    extrude_clusters: List[dict] = []
    for sl in slices_2d:
        coord = sl.get("coord_mm")
        gap = sl.get("gap_mm")
        inner_loops = []
        for fc in sl.get("faces", []):
            for lp in fc.get("loops", []):
                if lp.get("outer") is False and lp.get("loops_2d"):
                    inner_loops.extend(lp["loops_2d"])
        mirror_pairs = 0
        if len(inner_loops) >= 2:
            # Count loops whose 2D centroid mirrors cleanly across u=0
            ctrs = []
            for segs in inner_loops:
                xs, ys = [], []
                for s in segs:
                    if s[0] == "L":
                        xs.extend((s[1], s[3]))
                        ys.extend((s[2], s[4]))
                    elif s[0] == "C":
                        xs.append(s[1])
                        ys.append(s[2])
                    elif s[0] == "A":
                        xs.extend((s[1], s[5]))
                        ys.extend((s[2], s[6]))
                if xs:
                    ctrs.append((sum(xs) / len(xs), sum(ys) / len(ys)))
            used_u = set()
            used_v = set()
            v_mirror_pairs = 0
            for i in range(len(ctrs)):
                for j in range(i + 1, len(ctrs)):
                    if i not in used_u and j not in used_u:
                        if abs(ctrs[i][0]) >= 2.0 and abs(ctrs[i][0] + ctrs[j][0]) <= 0.25 and abs(ctrs[i][1] - ctrs[j][1]) <= 0.25:
                            used_u.add(i)
                            used_u.add(j)
                            mirror_pairs += 1
                    if i not in used_v and j not in used_v:
                        if abs(ctrs[i][1]) >= 2.0 and abs(ctrs[i][1] + ctrs[j][1]) <= 0.25 and abs(ctrs[i][0] - ctrs[j][0]) <= 0.25:
                            used_v.add(i)
                            used_v.add(j)
                            v_mirror_pairs += 1
        else:
            v_mirror_pairs = 0
        if len(inner_loops) >= 2 or mirror_pairs > 0 or v_mirror_pairs > 0:
            extrude_clusters.append({
                "coord_mm": coord,
                "gap_mm": gap,
                "coplanar_inner_loops": len(inner_loops),
                "u_mirror_pairs": mirror_pairs,
                "v_mirror_pairs": v_mirror_pairs,
                "hint": "Consolidate all coplanar same-depth inner loops into ONE sketch+cut (or mirror symmetric pair).",
            })

    hole_groups: Dict[Tuple, dict] = {}
    for h in hole_stacks or []:
        ax = tuple(round(float(v), 2) for v in (h.get("axis") or (0, 0, 1))[:3])
        thru_d = round(float(h.get("thru_d_mm") or 0.0), 3)
        cb_d = round(float(h.get("cb_d_mm") or 0.0), 3) if h.get("cb_d_mm") else None
        cb_dep = round(float(h.get("cb_depth_mm") or 0.0), 3) if h.get("cb_depth_mm") else None
        th = h.get("thread") or {}
        desig = th.get("designation") if isinstance(th, dict) else None
        op_kind = "tapped_holes" if desig else ("counterbored_holes" if cb_d else "holes")
        key = (op_kind, ax, thru_d, cb_d, cb_dep, desig)
        grp = hole_groups.setdefault(key, {
            "op": op_kind,
            "axis": list(ax),
            "dia_mm": thru_d,
            "cb_dia_mm": cb_d,
            "cb_depth_mm": cb_dep,
            "designation": desig,
            "origins_mm": [],
        })
        if h.get("origin_mm"):
            grp["origins_mm"].append([round(float(v), 3) for v in h["origin_mm"][:3]])

    hole_ops = [
        {k: v for k, v in g.items() if v is not None}
        for g in list(hole_groups.values())[:12]
    ]
    return extrude_clusters[:8], hole_ops


def build_compact_blueprint_digest(bp: dict) -> dict:
    """Build compact 1-screen Part Blueprint digest with chained 2D `(u, v)` slice loops and compile hints."""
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

    hole_stacks = bp.get("hole_stacks", [])[:24]
    extrude_clusters, hole_ops = _build_compile_hints(slices_2d, hole_stacks)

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
        "hole_stacks": hole_stacks,
        "hole_ops": hole_ops,
        "extrude_clusters": extrude_clusters,
        "interfaces": bp.get("interfaces"),
        "sloped_planes": {
            "draft_wall": sloped.get("draft_wall", [])[:8],
            "chamfer_or_ramp_45": sloped.get("chamfer_or_ramp_45", [])[:8],
            "angled_plane": sloped.get("angled_plane", [])[:8],
        },
        "non_primary_cylinders": bp.get("non_primary_cylinders", [])[:12],
        "primary_cylinders": bp.get("primary_cylinders", [])[:12],
        "slices": slices_2d,
        "blueprint_path": bp.get("blueprint_path"),
    }


# Fusion origin construction plane local basis: (plane_name, sketch_x_world, sketch_y_world, sketch_n_world)
_ORIGIN_PLANE_BASES = (
    ("xy", (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    ("xz", (1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0)),
    ("yz", (0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)),
)


def _match_origin_plane(normal_xyz: Sequence[float]) -> Optional[Tuple[str, Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], float]]:
    """Match a world normal vector to Fusion's `'xy'|'xz'|'yz'` origin plane; returns `(plane, sx, sy, sn, sign)`."""
    nx, ny, nz = float(normal_xyz[0]), float(normal_xyz[1]), float(normal_xyz[2])
    mag = math.sqrt(nx * nx + ny * ny + nz * nz)
    if mag < 1e-9:
        return None
    ux, uy, uz = nx / mag, ny / mag, nz / mag
    for pname, sx, sy, sn in _ORIGIN_PLANE_BASES:
        dot = ux * sn[0] + uy * sn[1] + uz * sn[2]
        if abs(dot) >= 0.999:
            return (pname, sx, sy, sn, 1.0 if dot >= 0.0 else -1.0)
    return None


def _map_loop2d_to_origin_plane(
    segs: Sequence[Sequence],
    frame: dict,
    sx: Tuple[float, float, float],
    sy: Tuple[float, float, float],
) -> List[list]:
    """Transform chained 2D `(u, v)` blueprint segments into Fusion origin-plane `(sketch_x, sketch_y)` mm coordinates."""
    ori = frame.get("origin_mm") or (0.0, 0.0, 0.0)
    u_ax = frame.get("u1") or frame.get("u_axis") or (1.0, 0.0, 0.0)
    v_ax = frame.get("u2") or frame.get("v_axis") or (0.0, 1.0, 0.0)
    ori_x = float(ori[0]) * sx[0] + float(ori[1]) * sx[1] + float(ori[2]) * sx[2]
    ori_y = float(ori[0]) * sy[0] + float(ori[1]) * sy[1] + float(ori[2]) * sy[2]
    ux_x = float(u_ax[0]) * sx[0] + float(u_ax[1]) * sx[1] + float(u_ax[2]) * sx[2]
    vx_x = float(v_ax[0]) * sx[0] + float(v_ax[1]) * sx[1] + float(v_ax[2]) * sx[2]
    ux_y = float(u_ax[0]) * sy[0] + float(u_ax[1]) * sy[1] + float(u_ax[2]) * sy[2]
    vx_y = float(v_ax[0]) * sy[0] + float(v_ax[1]) * sy[1] + float(v_ax[2]) * sy[2]

    def _pt(u: float, v: float) -> Tuple[float, float]:
        return (round(ori_x + u * ux_x + v * vx_x, 4), round(ori_y + u * ux_y + v * vx_y, 4))

    out = []
    for s in segs:
        if not s or s[0] == "...":
            continue
        tag = str(s[0]).upper()
        if tag == "C" and len(s) == 4:
            x, y = _pt(float(s[1]), float(s[2]))
            out.append(["C", x, y, round(float(s[3]), 4)])
        elif tag == "L" and len(s) == 5:
            x0, y0 = _pt(float(s[1]), float(s[2]))
            x1, y1 = _pt(float(s[3]), float(s[4]))
            out.append(["L", x0, y0, x1, y1])
        elif tag == "A" and len(s) == 10:
            x0, y0 = _pt(float(s[1]), float(s[2]))
            xm, ym = _pt(float(s[3]), float(s[4]))
            x1, y1 = _pt(float(s[5]), float(s[6]))
            xc, yc = _pt(float(s[7]), float(s[8]))
            out.append(["A", x0, y0, xm, ym, x1, y1, xc, yc, round(float(s[9]), 4)])
    return out


_VALID_COMPILER_OPS = frozenset((
    "extrude", "extrude_through_all", "extrude_to_face",
    "holes", "counterbored_holes", "tapped_holes",
    "mirror", "circular_pattern", "revolve", "shell",
    "draft", "pocket", "loft", "split_body", "fillet", "chamfer",
))
_VALID_EXTRUDE_OPERATIONS = frozenset((
    "new_body", "join", "cut", "intersect", "new_component",
))
_OPERATION_TYPO_HINTS = {
    "new": "new_body",
    "newbody": "new_body",
    "new body": "new_body",
    "body": "new_body",
    "solid": "new_body",
    "newcomponent": "new_component",
    "new comp": "new_component",
    "new component": "new_component",
    "component": "new_component",
    "add": "join",
    "union": "join",
    "merge": "join",
    "sub": "cut",
    "subtract": "cut",
    "remove": "cut",
    "difference": "cut",
    "intersection": "intersect",
    "and": "intersect",
}
_OPERATION_BEARING_OPS = frozenset((
    "extrude", "extrude_through_all", "extrude_to_face", "revolve", "loft", "sweep",
))
_VALID_FACE_MODES = frozenset((
    "max", "min", "target", "largest",
))
_VALID_ONE_SIDE_DIRECTIONS = frozenset((
    "pos", "positive", "+", "neg", "negative", "-",
))
_VALID_EXTRUDE_DIRECTIONS = _VALID_ONE_SIDE_DIRECTIONS | frozenset(("symmetric",))
_MIDPLANE_NAME_RE = re.compile(r"(?:^|[^a-z])(?:mid(?:plane|_plane)?|sym(?:plane|_plane)|center(?:plane|_plane))(?:$|[^a-z])")
_ORIGIN_PLANE_NORMALS = {
    "xy": (0.0, 0.0, 1.0),
    "xz": (0.0, 1.0, 0.0),
    "yz": (1.0, 0.0, 0.0),
}
_HOLES_COMMON_KEYS = frozenset((
    "op", "name",
    "face", "plane", "face_normal", "face_mode", "target_coord_mm", "near_pt_mm", "start_offset_expr",
    "points", "points_3d_mm",
    "depth", "participant_bodies", "drill_dir_xyz",
    "tip_angle", "tip_angle_expr", "flat_bottom",
    "to_face", "target_face", "match_shape",
))
_HOLES_ALLOWED_KEYS = {
    "holes": _HOLES_COMMON_KEYS | frozenset(("dia",)),
    "counterbored_holes": _HOLES_COMMON_KEYS | frozenset(("dia", "cb_dia", "cb_depth", "screw_head_od_mm")),
    "tapped_holes": _HOLES_COMMON_KEYS | frozenset(("designation", "thread_class", "is_modeled")),
}
_HOLES_KEY_HINTS = {
    "centers": "points",
    "center": "points",
    "pts": "points",
    "locations": "points_3d_mm",
    "origins_mm": "points_3d_mm",
    "points_3d": "points_3d_mm",
    "diameter": "dia",
    "dia_mm": "dia",
    "d": "dia",
    "cb_diameter": "cb_dia",
    "cb_dia_mm": "cb_dia",
    "counterbore_dia": "cb_dia",
    "cb_depth_mm": "cb_depth",
    "counterbore_depth": "cb_depth",
    "thread": "designation",
    "thread_size": "designation",
    "size": "designation",
    "normal": "face_normal",
    "mode": "face_mode",
    "depth_mm": "depth",
    "direction": "drill_dir_xyz",
}


def _parse_unit_vec3(val: Any) -> Optional[Tuple[float, float, float]]:
    if isinstance(val, (str, bytes)) or not isinstance(val, (list, tuple)) or len(val) != 3:
        return None
    try:
        x, y, z = float(val[0]), float(val[1]), float(val[2])
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
        return None
    mag = math.sqrt(x * x + y * y + z * z)
    if mag < 1e-9:
        return None
    return (x / mag, y / mag, z / mag)


def _has_nonzero_start_offset(op: dict) -> bool:
    so = op.get("start_offset_expr")
    if so is None:
        return False
    s = str(so).strip().lower()
    return bool(s) and s not in ("0", "0 mm", "0.0", "0.0 mm", "+0", "-0", "0cm", "0 cm")


def _classify_midplane_target(op: dict) -> Tuple[Optional[str], Optional[str]]:
    """Return `(plane_kind, label)` where `plane_kind` is `'midplane'`, `'origin'`, or `None`."""
    raw_plane = op.get("plane")
    if raw_plane is None:
        if op.get("face_normal") is None:
            return ("origin", "xy")
        return (None, None)
    if isinstance(raw_plane, str):
        s = raw_plane.strip()
        low = s.lower()
        if low in _ORIGIN_PLANE_NORMALS:
            return ("origin", low)
        if _MIDPLANE_NAME_RE.search(low):
            return ("midplane", s)
        return (None, s)
    pname = str(getattr(raw_plane, "name", "") or "").strip()
    if pname and _MIDPLANE_NAME_RE.search(pname.lower()):
        return ("midplane", pname)
    return (None, pname or None)


def _parse_numeric_mm(val, param_values: Optional[Dict[str, float]] = None) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    if isinstance(val, (int, float)):
        return float(val)
    s = str(val).strip()
    if not s:
        return None
    if param_values and s in param_values:
        return float(param_values[s])
    low = s.lower()
    if low.endswith("mm"):
        try:
            return float(low[:-2].strip())
        except ValueError:
            return None
    if low.endswith("cm"):
        try:
            return float(low[:-2].strip()) * 10.0
        except ValueError:
            return None
    try:
        return float(low)
    except ValueError:
        return None


def _validate_escape_fn(op: dict, op_name: str, errors: List[dict]) -> None:
    fn = op.get("fn")
    if not callable(fn):
        errors.append({
            "code": "OP_INVALID_FN",
            "op": op_name,
            "message": f"Escape op {op_name!r} has non-callable 'fn' ({type(fn).__name__}); expected callable fn(comp, ctx).",
        })
        return
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):
        return
    try:
        sig.bind(None, None)
    except TypeError as exc:
        errors.append({
            "code": "OP_INVALID_FN_ARITY",
            "op": op_name,
            "message": (
                f"Escape op {op_name!r} callable 'fn' has incompatible signature {sig} ({exc}); "
                "compile_part invokes fn(comp, ctx) with 2 positional arguments."
            ),
        })


def _validate_op_operation(op: dict, kind: str, op_name: str, errors: List[dict]) -> Optional[str]:
    raw_op = op.get("operation")
    if raw_op is None and kind in ("extrude", "extrude_through_all", "extrude_to_face"):
        raw_op = op.get("mode")
    if raw_op is None:
        return "cut" if kind == "extrude_through_all" else "new_body"
    if not isinstance(raw_op, str):
        return None
    norm = raw_op.strip().lower()
    if norm not in _VALID_EXTRUDE_OPERATIONS:
        sugg = _OPERATION_TYPO_HINTS.get(norm)
        hint = f" Did you mean '{sugg}'?" if sugg else ""
        errors.append({
            "code": "OP_INVALID_OPERATION",
            "op": op_name,
            "message": (
                f"Invalid operation={raw_op!r} on {op_name!r}.{hint} "
                "Expected one of: 'new_body', 'join', 'cut', 'intersect', 'new_component'."
            ),
        })
    return norm


def _validate_holes_op(op: dict, kind: str, op_name: str, errors: List[dict]) -> None:
    allowed = _HOLES_ALLOWED_KEYS[kind]
    unknown = sorted(k for k in op.keys() if k not in allowed)
    if unknown:
        hints = []
        for k in unknown:
            sugg = _HOLES_KEY_HINTS.get(str(k).strip().lower())
            hints.append(f"{k!r} (did you mean {sugg!r}?)" if sugg else repr(k))
        errors.append({
            "code": "OP_INVALID_HOLES_SCHEMA",
            "op": op_name,
            "message": f"Unknown key(s) on {kind} op {op_name!r}: {', '.join(hints)}.",
        })

    pts_2d = op.get("points")
    pts_3d = op.get("points_3d_mm")
    if pts_2d is None and pts_3d is None:
        errors.append({
            "code": "OP_INVALID_HOLES_SCHEMA",
            "op": op_name,
            "message": f"{kind} op {op_name!r} missing required hole locations: provide 'points' (2D) or 'points_3d_mm' (3D).",
        })
    else:
        if pts_2d is not None:
            if isinstance(pts_2d, (str, bytes)) or not isinstance(pts_2d, (list, tuple)) or len(pts_2d) == 0:
                errors.append({
                    "code": "OP_INVALID_HOLES_SCHEMA",
                    "op": op_name,
                    "message": f"{kind} op {op_name!r} 'points' must be a non-empty sequence of (x, y) coordinates.",
                })
            elif any(isinstance(p, (list, tuple)) and len(p) != 2 for p in pts_2d):
                errors.append({
                    "code": "OP_INVALID_HOLES_SCHEMA",
                    "op": op_name,
                    "message": f"{kind} op {op_name!r} 'points' expects 2D (x, y) tuples (use 'points_3d_mm' for 3D points).",
                })
        if pts_3d is not None:
            if isinstance(pts_3d, (str, bytes)) or not isinstance(pts_3d, (list, tuple)) or len(pts_3d) == 0:
                errors.append({
                    "code": "OP_INVALID_HOLES_SCHEMA",
                    "op": op_name,
                    "message": f"{kind} op {op_name!r} 'points_3d_mm' must be a non-empty sequence of (x, y, z) coordinates.",
                })
            elif any(isinstance(p, (list, tuple)) and len(p) != 3 for p in pts_3d):
                errors.append({
                    "code": "OP_INVALID_HOLES_SCHEMA",
                    "op": op_name,
                    "message": f"{kind} op {op_name!r} 'points_3d_mm' expects 3D (x, y, z) tuples (use 'points' for 2D points).",
                })

    required_by_kind = {
        "holes": ("dia",),
        "counterbored_holes": ("dia", "cb_dia", "cb_depth"),
        "tapped_holes": ("designation",),
    }
    for req_k in required_by_kind[kind]:
        if op.get(req_k) is None:
            errors.append({
                "code": "OP_INVALID_HOLES_SCHEMA",
                "op": op_name,
                "message": f"{kind} op {op_name!r} missing required key {req_k!r}.",
            })

    fn_unit = None
    if op.get("face_normal") is not None:
        fn_unit = _parse_unit_vec3(op["face_normal"])
        if fn_unit is None:
            errors.append({
                "code": "OP_INVALID_HOLES_SCHEMA",
                "op": op_name,
                "message": f"{kind} op {op_name!r} has invalid face_normal={op['face_normal']!r}; expected non-zero 3-vector.",
            })

    dd_unit = None
    if op.get("drill_dir_xyz") is not None:
        dd_unit = _parse_unit_vec3(op["drill_dir_xyz"])
        if dd_unit is None:
            errors.append({
                "code": "OP_INVALID_HOLES_SCHEMA",
                "op": op_name,
                "message": f"{kind} op {op_name!r} has invalid drill_dir_xyz={op['drill_dir_xyz']!r}; expected non-zero 3-vector.",
            })

    if fn_unit is not None and dd_unit is not None:
        if abs(_dot3(fn_unit, dd_unit)) < 0.1:
            errors.append({
                "code": "OP_INVALID_HOLES_SCHEMA",
                "op": op_name,
                "message": (
                    f"{kind} op {op_name!r} has mismatched face_normal={op['face_normal']!r} and "
                    f"drill_dir_xyz={op['drill_dir_xyz']!r} (orthogonal; drill axis must align with face normal)."
                ),
            })

    raw_plane = op.get("plane")
    if isinstance(raw_plane, str) and fn_unit is not None:
        p_norm = _ORIGIN_PLANE_NORMALS.get(raw_plane.strip().lower())
        if p_norm is not None and abs(_dot3(p_norm, fn_unit)) < 0.99:
            errors.append({
                "code": "OP_INVALID_HOLES_SCHEMA",
                "op": op_name,
                "message": (
                    f"{kind} op {op_name!r} specifies conflicting plane={raw_plane!r} and "
                    f"face_normal={op['face_normal']!r} (plane takes precedence in compile_part)."
                ),
            })


def _validate_extrude_direction(
    op: dict,
    kind: str,
    op_name: str,
    ex_op: Optional[str],
    sym_origin_planes: set,
    errors: List[dict],
) -> None:
    raw_dir = op.get("direction")
    is_sym = bool(op.get("symmetric", False))
    if isinstance(raw_dir, str):
        d_norm = raw_dir.strip().lower()
        valid_dirs = _VALID_EXTRUDE_DIRECTIONS if kind == "extrude" else _VALID_ONE_SIDE_DIRECTIONS
        if d_norm not in valid_dirs:
            if d_norm in ("sym", "both", "mid", "midplane", "two_sides", "symmetric"):
                hint = (
                    " Did you mean direction='symmetric' or symmetric=True?"
                    if kind == "extrude"
                    else " Use direction='pos'|'neg', or op='extrude' with symmetric=True."
                )
            else:
                hint = ""
            errors.append({
                "code": "OP_INVALID_DIRECTION",
                "op": op_name,
                "message": f"Invalid direction={raw_dir!r} on {kind} op {op_name!r}.{hint}",
            })
        elif d_norm == "symmetric":
            is_sym = True

    plane_kind, plane_label = _classify_midplane_target(op)
    has_offset = _has_nonzero_start_offset(op)
    if is_sym and plane_kind == "origin" and plane_label and not has_offset:
        sym_origin_planes.add(plane_label)

    if raw_dir is not None or is_sym or has_offset or plane_kind is None:
        return

    ambiguous = False
    if plane_kind == "midplane":
        ambiguous = True
    elif plane_kind == "origin":
        if ex_op == "cut" or kind == "extrude_through_all":
            ambiguous = True
        elif ex_op in ("join", "intersect") and plane_label in sym_origin_planes:
            ambiguous = True

    if ambiguous:
        errors.append({
            "code": "OP_AMBIGUOUS_MIDPLANE_DIRECTION",
            "op": op_name,
            "message": (
                f"{kind} op {op_name!r} targets {plane_kind} plane {plane_label!r} ({ex_op}) without explicit "
                "'direction' or symmetric=True; cad_sdk.direction_toward_body() fails on midplanes. "
                "Pass direction='pos'|'neg'|'symmetric' or symmetric=True."
            ),
        })


def validate_part_spec(
    spec: dict,
    *,
    user_params: Optional[Sequence[str]] = None,
    strict_hygiene: bool = True,
    allow_micro_fillet: bool = False,
    allow_blend_chamfer: bool = False,
    expected_material: Optional[str] = None,
    param_values: Optional[Dict[str, float]] = None,
) -> dict:
    """Preflight validator for `compile_part()` specs (checks op kinds, escape fn arity, operation enums, holes schemas, face modes, midplane directions, material, param collisions, micro-fillets, blend chamfers, and cut stock bounds)."""
    errors: List[dict] = []
    hygiene_errors: List[dict] = []
    warnings: List[dict] = []

    if not isinstance(spec, dict):
        errors.append({"code": "SPEC_NOT_DICT", "message": "spec must be a dict"})
        return {"ok": False, "errors": errors, "hygiene_errors": hygiene_errors, "warnings": warnings}

    # 0. Hand-modeled standard fastener preflight gate
    raw_allow_cf = spec.get("allow_custom_fastener")
    allow_cf = bool(raw_allow_cf.strip()) if isinstance(raw_allow_cf, str) else bool(raw_allow_cf)
    spec_name = str(spec.get("name") or "")
    if strict_hygiene and not allow_cf and is_standard_fastener_name(spec_name):
        hygiene_errors.append({
            "code": "HYGIENE_HAND_MODELED_FASTENER",
            "message": (
                f"Part spec {spec_name!r} matches a standard catalog fastener — insert via "
                "sdk.insert_standard_fastener(...) instead of hand-modeling, or pass "
                "allow_custom_fastener='<reason>' for genuinely custom hardware."
            ),
        })

    # 1. Material consistency check when expected_material is known
    spec_mat = str(spec.get("material") or "").strip()
    exp_mat = str(expected_material or "").strip()
    if exp_mat and spec_mat:
        if spec_mat.lower() != exp_mat.lower() and spec_mat.lower() not in exp_mat.lower() and exp_mat.lower() not in spec_mat.lower():
            errors.append({
                "code": "SPEC_MATERIAL_MISMATCH",
                "message": f"spec material {spec_mat!r} does not match expected baseline material {exp_mat!r}",
            })

    # 2. Param name collision check against existing shared user_params
    shared_set = {str(n) for n in (user_params or ()) if n}
    raw_params = spec.get("params")
    if strict_hygiene and shared_set and raw_params:
        if isinstance(raw_params, dict):
            own_names = list(raw_params.keys())
        elif isinstance(raw_params, (list, tuple)):
            own_names = [str(p["name"]) for p in raw_params if isinstance(p, dict) and p.get("name")]
        else:
            own_names = []
        for pn in own_names:
            if pn in shared_set:
                hygiene_errors.append({
                    "code": "HYGIENE_PARAM_COLLISION",
                    "message": f"Part param {pn!r} collides with existing shared UserParameter.",
                })

    # 3. Op-level structural & hygiene checks
    ops = spec.get("ops") or []
    stock_z_lo: Optional[float] = None
    stock_z_hi: Optional[float] = None
    sym_origin_planes: set = set()
    for idx, op in enumerate(ops):
        if not isinstance(op, dict):
            continue
        op_name = str(op.get("name") or f"op_{idx}")
        if "fn" in op:
            _validate_escape_fn(op, op_name, errors)
            continue
        kind = str(op.get("op") or "").strip().lower()
        ex_op: Optional[str] = None
        if kind in _OPERATION_BEARING_OPS or ("operation" in op and op.get("operation") is not None):
            ex_op = _validate_op_operation(op, kind, op_name, errors)
        if kind and kind not in _VALID_COMPILER_OPS:
            hygiene_errors.append({
                "code": "HYGIENE_INVALID_OP_KIND",
                "op": op_name,
                "message": f"Unsupported op kind {kind!r} on {op_name!r}.",
            })
            continue
        fm = op.get("face_mode")
        if fm is not None:
            fm_norm = str(fm).strip().lower()
            if fm_norm not in _VALID_FACE_MODES:
                fm_hint = (
                    " Use face_mode='max'|'min'|'target'|'largest' with near_pt_mm=(x, y, z)."
                    if fm_norm in ("near", "nearest", "closest")
                    else " Expected one of: 'max', 'min', 'target', 'largest'."
                )
                errors.append({
                    "code": "OP_INVALID_FACE_MODE",
                    "op": op_name,
                    "message": f"Invalid face_mode={fm!r} on {op_name!r}.{fm_hint}",
                })
            elif fm_norm == "target" and op.get("target_coord_mm") is None:
                errors.append({
                    "code": "OP_INVALID_FACE_MODE",
                    "op": op_name,
                    "message": f"face_mode='target' on {op_name!r} requires 'target_coord_mm' (mm).",
                })
        if kind in ("holes", "counterbored_holes", "tapped_holes"):
            _validate_holes_op(op, kind, op_name, errors)
        elif kind in ("extrude", "extrude_through_all", "extrude_to_face"):
            _validate_extrude_direction(op, kind, op_name, ex_op, sym_origin_planes, errors)
            # Track explicit numeric Z intervals on default xy plane to detect cuts missing stock
            plane_s = str(op.get("plane") or "xy").strip().lower()
            if plane_s == "xy":
                zr = op.get("z_range")
                if isinstance(zr, (list, tuple)) and len(zr) == 2:
                    z0 = _parse_numeric_mm(zr[0], param_values)
                    z1 = _parse_numeric_mm(zr[1], param_values)
                    if z0 is not None and z1 is not None:
                        lo, hi = min(z0, z1), max(z0, z1)
                        if ex_op in ("new_body", "join", "new_component"):
                            stock_z_lo = lo if stock_z_lo is None else min(stock_z_lo, lo)
                            stock_z_hi = hi if stock_z_hi is None else max(stock_z_hi, hi)
                        elif ex_op == "cut" and stock_z_lo is not None and stock_z_hi is not None:
                            if hi < stock_z_lo - 1.0 or lo > stock_z_hi + 1.0:
                                errors.append({
                                    "code": "OP_CUT_MISSES_STOCK",
                                    "op": op_name,
                                    "message": f"Cut {op_name!r} z_range=[{lo}, {hi}] misses stock [{stock_z_lo}, {stock_z_hi}] mm.",
                                })
        elif kind == "fillet" and strict_hygiene and not allow_micro_fillet:
            r_val = _parse_numeric_mm(op.get("radius") if op.get("radius") is not None else op.get("radius_mm"), param_values)
            if r_val is not None and r_val < 0.25:
                hygiene_errors.append({
                    "code": "HYGIENE_MICRO_FILLET",
                    "op": op_name,
                    "message": f"Fillet {op_name!r} radius={r_val} mm < 0.25 mm (pass allow_micro_fillet=True if intentional).",
                })
        elif kind == "chamfer" and strict_hygiene and not allow_blend_chamfer:
            d_val = _parse_numeric_mm(op.get("dist") if op.get("dist") is not None else op.get("dist_mm"), param_values)
            if op.get("blend") is True or (d_val is not None and d_val > 6.0):
                hygiene_errors.append({
                    "code": "HYGIENE_BLEND_CHAMFER",
                    "op": op_name,
                    "message": f"Chamfer {op_name!r} distance={d_val} mm looks like a structural blend chamfer (use sketch geometry or pass allow_blend_chamfer=True).",
                })

    return {
        "ok": not errors and (not hygiene_errors if strict_hygiene else True),
        "errors": errors,
        "hygiene_errors": hygiene_errors,
        "warnings": warnings,
    }


def spec_from_digest(
    digest_or_path,
    *,
    name: Optional[str] = None,
    material: Optional[str] = None,
    include_holes: bool = True,
) -> dict:
    """Build a ready-to-compile `compile_part()` spec skeleton directly from a `digest.json` (zero manual coordinate transforms)."""
    import json
    import shape2d as s2d

    if isinstance(digest_or_path, str):
        with open(digest_or_path, "r", encoding="utf-8") as fh:
            digest = json.load(fh)
    else:
        digest = dict(digest_or_path or {})

    part_name = str(name or digest.get("component") or "Part")
    mat = material if material is not None else digest.get("material")
    frame = digest.get("frame") or {}
    w_ax = frame.get("u3") or frame.get("w_axis") or frame.get("primary_axis") or (0.0, 0.0, 1.0)
    if isinstance(w_ax, str):
        w_ax = _resolve_frame_primary_vec(frame) or (0.0, 0.0, 1.0)
    plane_match = _match_origin_plane(w_ax)
    bbox = digest.get("bbox_mm")
    ops: List[dict] = []

    if plane_match is not None:
        pname, sx, sy, sn, w_sign = plane_match
        slices = digest.get("slices") or []
        best_slice = None
        best_area = -1.0
        for sl in slices:
            for fc in sl.get("faces") or []:
                area = float(fc.get("area_mm2") or 0.0)
                if area > best_area and any(lp.get("outer") and lp.get("loops_2d") for lp in fc.get("loops") or []):
                    best_area = area
                    best_slice = (sl, fc)

        if best_slice is not None and isinstance(bbox, (list, tuple)) and len(bbox) == 6:
            _sl, fc = best_slice
            outer_shapes = []
            inner_shapes = []
            for lp in fc.get("loops") or []:
                for chain in lp.get("loops_2d") or []:
                    mapped = _map_loop2d_to_origin_plane(chain, frame, sx, sy)
                    if not mapped:
                        continue
                    try:
                        sh = s2d.Loop2D(mapped)
                    except Exception:
                        continue
                    if lp.get("outer"):
                        outer_shapes.append(sh)
                    else:
                        inner_shapes.append(sh)
            if outer_shapes:
                shape = outer_shapes[0]
                for extra_o in outer_shapes[1:]:
                    shape = shape | extra_o
                matched_hole_circles: List[Tuple[float, float, List[float]]] = []
                if include_holes:
                    for h in (digest.get("hole_ops") or []):
                        hm = _match_origin_plane(h.get("axis") or (0, 0, 1))
                        if hm is None or hm[0] != pname:
                            continue
                        radii: List[float] = []
                        for r_key in ("dia_mm", "cb_dia_mm"):
                            if h.get(r_key) is not None:
                                try:
                                    rv = float(h[r_key]) * 0.5
                                    if rv > 0.0:
                                        radii.append(rv)
                                except (TypeError, ValueError):
                                    pass
                        if not radii:
                            continue
                        for org in (h.get("origins_mm") or []):
                            if len(org) < 3:
                                continue
                            ox, oy, oz = float(org[0]), float(org[1]), float(org[2])
                            hx = ox * sx[0] + oy * sx[1] + oz * sx[2]
                            hy = ox * sy[0] + oy * sy[1] + oz * sy[2]
                            matched_hole_circles.append((hx, hy, radii))
                for hole_s in inner_shapes:
                    # Skip small fastener circles ONLY when include_holes=True and matched by a hole_ops entry
                    cspec = hole_s._circle_spec() if isinstance(hole_s, s2d.Loop2D) else None
                    if (
                        include_holes
                        and cspec is not None
                        and 0.7 <= cspec[2] <= 5.75
                        and any(
                            math.hypot(cspec[0] - hx, cspec[1] - hy) <= 0.35
                            and any(abs(cspec[2] - hr) <= 0.35 for hr in hradii)
                            for hx, hy, hradii in matched_hole_circles
                        )
                    ):
                        continue
                    shape = shape - hole_s

                ax_idx = 2 if pname == "xy" else (1 if pname == "xz" else 0)
                lo_mm = float(bbox[ax_idx])
                hi_mm = float(bbox[ax_idx + 3])
                thick_mm = round(hi_mm - lo_mm, 4)
                if thick_mm > 1e-3:
                    op_dict: Dict[str, Any] = {
                        "name": f"EX_{part_name}_Base",
                        "op": "extrude",
                        "plane": pname,
                        "shape": shape,
                        "distance": f"{thick_mm} mm",
                        "operation": "new_body",
                        "direction": "pos",
                    }
                    if abs(lo_mm) > 1e-4:
                        op_dict["start_offset_expr"] = f"{round(lo_mm, 4)} mm"
                    ops.append(op_dict)

    if include_holes:
        for h_idx, h in enumerate(digest.get("hole_ops") or []):
            hm = _match_origin_plane(h.get("axis") or (0, 0, 1))
            origins = h.get("origins_mm") or []
            if hm is None or not origins:
                continue
            hpname, hsx, hsy, hsn, _hsign = hm
            pts_2d = []
            for org in origins:
                if len(org) < 3:
                    continue
                ox, oy, oz = float(org[0]), float(org[1]), float(org[2])
                pts_2d.append((
                    round(ox * hsx[0] + oy * hsx[1] + oz * hsx[2], 4),
                    round(ox * hsy[0] + oy * hsy[1] + oz * hsy[2], 4),
                ))
            if not pts_2d:
                continue
            hop: Dict[str, Any] = {
                "name": f"HOLE_{part_name}_{h_idx + 1}",
                "op": h["op"],
                "face_normal": [int(round(v)) for v in hsn],
                "points": pts_2d,
            }
            if h["op"] == "tapped_holes":
                hop["designation"] = h.get("designation", "M3x0.5")
            elif h["op"] == "counterbored_holes":
                hop["dia"] = f"{h['dia_mm']} mm"
                hop["cb_dia"] = f"{h['cb_dia_mm']} mm"
                hop["cb_depth"] = f"{h['cb_depth_mm']} mm"
            else:
                hop["dia"] = f"{h['dia_mm']} mm"
            ops.append(hop)

    spec: Dict[str, Any] = {
        "name": part_name,
        "material": mat,
        "ops": ops,
        "meta": {
            "extrude_clusters": digest.get("extrude_clusters", []),
            "planar_levels": digest.get("planar_levels", []),
            "sloped_planes": digest.get("sloped_planes", {}),
            "revolve_profile": digest.get("revolve_profile"),
        },
    }
    if isinstance(bbox, (list, tuple)) and len(bbox) == 6:
        spec["assert_bbox"] = (list(bbox[:3]), list(bbox[3:6]), 0.25)
    return spec

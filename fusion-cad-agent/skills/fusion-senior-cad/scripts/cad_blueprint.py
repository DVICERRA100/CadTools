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
            if e.get("m") is not None:
                mu, mv = _project_pt_uv(e["m"], frame)
            else:
                mu, mv = round(0.5 * (su + eu), 4), round(0.5 * (sv + ev), 4)
            r = round(float(e.get("r", math.hypot(su - cu, sv - cv))), 4)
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
            best_rev = False
            best_d = tol_mm + 1e-9
            for j in range(len(open_segs)):
                if used[j]:
                    continue
                js, je = _seg_endpoints(open_segs[j])
                ds = math.hypot(js[0] - cur_end[0], js[1] - cur_end[1])
                if ds < best_d:
                    best_d = ds
                    best_j = j
                    best_rev = False
                de = math.hypot(je[0] - cur_end[0], je[1] - cur_end[1])
                if de < best_d:
                    best_d = de
                    best_j = j
                    best_rev = True
            if best_j < 0:
                break
            used[best_j] = True
            seg = _reverse_seg_2d(open_segs[best_j]) if best_rev else open_segs[best_j]
            chain.append(seg)
        loops.append(chain)

    return loops


def group_coaxial_hole_stacks(
    cylinders: Sequence[dict],
    *,
    frame: Optional[dict] = None,
    threads: Optional[Sequence[dict]] = None,
    cots_manifest: Optional[Sequence[dict]] = None,
    radial_tol_mm: float = 0.12,
) -> List[dict]:
    """
    Group coaxial cylindrical features (e.g. through-bore + counterbore) into unified hole stacks
    and join matching baseline `threads` and `cots_manifest` fastener entries.
    """
    stacks: List[dict] = []
    for cyl in cylinders:
        ori = cyl.get("origin_mm") or cyl.get("center_mm")
        ax = cyl.get("axis")
        dia = cyl.get("dia_mm")
        if dia is None and cyl.get("radius_mm") is not None:
            dia = 2.0 * float(cyl["radius_mm"])
        if ori is None or ax is None or dia is None:
            continue
        alen = math.sqrt(sum(float(v) ** 2 for v in ax))
        if alen < 1e-9:
            continue
        u = (float(ax[0]) / alen, float(ax[1]) / alen, float(ax[2]) / alen)
        placed = False
        for st in stacks:
            su = st["_u"]
            if abs(_dot3(u, su)) < 0.995:
                continue
            so = st["_ori"]
            dx, dy, dz = float(ori[0]) - so[0], float(ori[1]) - so[1], float(ori[2]) - so[2]
            proj = dx * su[0] + dy * su[1] + dz * su[2]
            perp = math.sqrt((dx - proj * su[0]) ** 2 + (dy - proj * su[1]) ** 2 + (dz - proj * su[2]) ** 2)
            if perp <= radial_tol_mm:
                st["_members"].append(cyl)
                placed = True
                break
        if not placed:
            stacks.append({"_u": u, "_ori": tuple(float(v) for v in ori), "_members": [cyl]})

    out: List[dict] = []
    for idx, st in enumerate(stacks):
        members = st["_members"]
        dias = sorted(
            set(
                round(float(m.get("dia_mm") if m.get("dia_mm") is not None else 2.0 * float(m.get("radius_mm", 0.0))), 3)
                for m in members
            )
        )
        thru_d = dias[0] if dias else 0.0
        cb_d = dias[-1] if len(dias) >= 2 else None
        ori = st["_ori"]
        u = st["_u"]

        # Match baseline thread metadata within 1.5 mm perpendicular to axis
        matched_thread = None
        for th in (threads or []):
            tloc = th.get("location_mm")
            if not tloc or len(tloc) < 3:
                continue
            dx, dy, dz = float(tloc[0]) - ori[0], float(tloc[1]) - ori[1], float(tloc[2]) - ori[2]
            proj = dx * u[0] + dy * u[1] + dz * u[2]
            perp = math.sqrt((dx - proj * u[0]) ** 2 + (dy - proj * u[1]) ** 2 + (dz - proj * u[2]) ** 2)
            if perp <= 1.5:
                matched_thread = {
                    "designation": th.get("designation"),
                    "thread_class": th.get("thread_class"),
                    "is_internal": th.get("is_internal", True),
                    "is_modeled": th.get("is_modeled", False),
                }
                break

        # Match COTS fasteners whose bbox center lies within 1.5 mm of the hole axis
        mating_cots = []
        for cm in (cots_manifest or []):
            bb = cm.get("bbox_mm")
            if not bb or len(bb) < 6:
                continue
            cc = (0.5 * (bb[0] + bb[3]), 0.5 * (bb[1] + bb[4]), 0.5 * (bb[2] + bb[5]))
            dx, dy, dz = cc[0] - ori[0], cc[1] - ori[1], cc[2] - ori[2]
            proj = dx * u[0] + dy * u[1] + dz * u[2]
            perp = math.sqrt((dx - proj * u[0]) ** 2 + (dy - proj * u[1]) ** 2 + (dz - proj * u[2]) ** 2)
            if perp <= 1.5:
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

    def _mentions(text: str) -> bool:
        t = str(text or "").lower()
        return bool(comp and (comp in t or t in comp)) or bool(key and key in t)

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
        if _mentions(j.get("occ1")) or _mentions(j.get("occ2")) or _mentions(j.get("name"))
    ]
    threads = [
        th for th in packet.get("threads", [])
        if _mentions(th.get("component")) or _pt_in_bb(th.get("location_mm"))
    ]
    coaxial = [
        cs for cs in packet.get("coaxial_stacks", [])
        if any(_mentions(m) for m in (cs.get("parts") or cs.get("members") or []))
    ]
    hard_bugs = [
        b for b in packet.get("bucket1_hard_bugs", [])
        if _mentions(str(b))
    ]
    return {
        "neighbor_clearances": clearances[:16],
        "kinematic_joints": joints[:8],
        "threads": threads[:16],
        "coaxial_stacks": coaxial[:12],
        "bucket1_hard_bugs": hard_bugs[:8],
    }


def attribute_xor_defects_to_blueprint(defects: Sequence[dict], bp: Optional[dict]) -> List[dict]:
    """
    Enrich failing XOR defect lumps with nearest blueprint hole / planar-level / sloped-plane
    context so the agent immediately knows WHICH feature is missing/extra without extra MCP calls.
    """
    if not bp:
        return [dict(d) for d in defects]
    holes = bp.get("hole_stacks") or []
    levels = bp.get("planar_levels") or []
    frame = bp.get("frame") or {}
    out = []
    for d in defects:
        item = dict(d)
        ctr = item.get("center_mm")
        if not ctr or len(ctr) < 3:
            out.append(item)
            continue
        hints = []
        # Check nearest hole stack
        best_h = None
        best_hd = 5.0
        for h in holes:
            ho = h.get("origin_mm")
            if not ho:
                continue
            dist = math.sqrt(sum((float(ctr[k]) - float(ho[k])) ** 2 for k in range(3)))
            if dist < best_hd:
                best_hd = dist
                best_h = h
        if best_h is not None:
            th_s = f", thread={best_h['thread']['designation']}" if best_h.get("thread") else ""
            cb_s = f"/CB Ø{best_h['cb_d_mm']}" if best_h.get("cb_d_mm") else ""
            hints.append(f"near hole {best_h['id']} (Ø{best_h['thru_d_mm']}{cb_s}{th_s}, d={best_hd:.2f} mm)")

        # Check nearest planar level along primary axis
        if levels and frame.get("primary_axis"):
            pa = frame["primary_axis"]
            z_pt = float(ctr[0]) * float(pa[0]) + float(ctr[1]) * float(pa[1]) + float(ctr[2]) * float(pa[2])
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

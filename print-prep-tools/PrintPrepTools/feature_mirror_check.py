"""Mirror Check: read-only report comparing an assembly with its mirrored copy (config "mirror")."""

import collections
import math
import re
import time

import adsk
import adsk.fusion

try:
    from . import pp_core as core
    from . import pp_log as log
    from . import pp_ui as ui
except ImportError:
    import pp_core as core
    import pp_log as log
    import pp_ui as ui

COMMAND = ui.Command(
    'printPrep_mirrorCheck', 'Mirror Check', False,
    'Read-only report comparing an assembly with its mirror: bodies, materials, appearances, mass per '
    'component and placement. The two occurrences are set in config.json.\n'
    'Changes nothing; never saves.', False, 'printPrep_sepCheck')

ROTATION_TOL_DEG = 0.1


def _clean(s, strip):
    for t in strip:
        s = s.replace(t, '')
    return re.sub(r'\s+', ' ', s).strip()


def _mirror_plane(cfg):
    m = cfg.get('mirror', {}) if isinstance(cfg, dict) else {}
    raw_n = m.get('plane_normal', [1.0, 0.0, 0.0])
    raw_p = m.get('plane_point', [0.0, 0.0, 0.0])
    try:
        nx, ny, nz = float(raw_n[0]), float(raw_n[1]), float(raw_n[2])
        mag = math.sqrt(nx * nx + ny * ny + nz * nz)
        if mag <= 1e-12:
            n_hat = (1.0, 0.0, 0.0)
        else:
            n_hat = (nx / mag, ny / mag, nz / mag)
    except Exception:
        n_hat = (1.0, 0.0, 0.0)
    try:
        p0 = (float(raw_p[0]), float(raw_p[1]), float(raw_p[2]))
    except Exception:
        p0 = (0.0, 0.0, 0.0)
    return p0, n_hat


def _reflect_point(p, p0, n_hat):
    d = (p[0] - p0[0]) * n_hat[0] + (p[1] - p0[1]) * n_hat[1] + (p[2] - p0[2]) * n_hat[2]
    return (p[0] - 2.0 * d * n_hat[0],
            p[1] - 2.0 * d * n_hat[1],
            p[2] - 2.0 * d * n_hat[2])


def _reflect_aabb(mn, mx, p0, n_hat):
    corners = [_reflect_point((x, y, z), p0, n_hat)
               for x in (mn[0], mx[0]) for y in (mn[1], mx[1]) for z in (mn[2], mx[2])]
    r_mn = (min(c[0] for c in corners), min(c[1] for c in corners), min(c[2] for c in corners))
    r_mx = (max(c[0] for c in corners), max(c[1] for c in corners), max(c[2] for c in corners))
    return r_mn, r_mx


def _dist_l2(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def _aabb_err(mn_a, mx_a, mn_b, mx_b):
    return max(max(abs(a - b) for a, b in zip(mn_a, mn_b)),
               max(abs(a - b) for a, b in zip(mx_a, mx_b)))


def _compile_placeholder_rules(cfg):
    if not isinstance(cfg, dict):
        return set(), set(), [], None
    printed_mats = set(cfg.get('printed_materials', ()))
    if not isinstance(cfg.get('placeholder'), dict):
        return printed_mats, set(), [], None
    rule = cfg['placeholder']
    mats = set(rule.get('materials', ()))
    pats = []
    for p in rule.get('name_patterns', ()):
        try:
            pats.append(re.compile(p, re.I))
        except (re.error, TypeError):
            pass
    return printed_mats, mats, pats, rule.get('max_density')


def _is_placeholder(b, printed_mats, ph_mats, ph_pats, max_rho, rho_cache):
    try:
        m = b.material
        name = m.name if m else ''
        if name in printed_mats:
            return False
        if name in ph_mats or any(p.search(b.name) for p in ph_pats):
            return True
        if max_rho is not None and m is not None:
            rho = core.density(m, rho_cache)
            if rho is not None and rho <= max_rho:
                return True
    except Exception:
        pass
    return False


def _find_two_occs(design, name_a, name_b):
    """Look up both occurrences in at most one tree scan (O(1) when both are top-level)."""
    root = design.rootComponent
    left = right = None
    try:
        left = root.occurrences.itemByName(name_a)
    except Exception:
        left = None
    try:
        right = root.occurrences.itemByName(name_b)
    except Exception:
        right = None
    if left is not None and right is not None:
        return left, right
    for o in core.all_occurrences(root):
        try:
            nm = o.name
        except Exception:
            continue
        if left is None and nm == name_a:
            left = o
        if right is None and nm == name_b:
            right = o
        if left is not None and right is not None:
            break
    return left, right


def _occ_live_aabb(o, bodies, printed_mats, ph_mats, ph_pats, max_rho, rho_cache):
    """Live AABB (in mm) computed as the union of b.boundingBox across o's own solid,
    non-placeholder bRepBodies. Skips occurrences that contain only placeholders/surfaces.
    Falls back to o.boundingBox only when legacy mock bodies have no .boundingBox."""
    solid_real = []
    for b in bodies:
        try:
            if getattr(b, 'isSolid', True) is False:
                continue
        except Exception:
            pass
        if _is_placeholder(b, printed_mats, ph_mats, ph_pats, max_rho, rho_cache):
            continue
        solid_real.append(b)
    if not solid_real:
        return None
    mn_x = mn_y = mn_z = float('inf')
    mx_x = mx_y = mx_z = float('-inf')
    found_body_bb = False
    for b in solid_real:
        try:
            bb = getattr(b, 'boundingBox', None)
        except Exception:
            bb = None
        if bb is None:
            continue
        try:
            p_mn, p_mx = bb.minPoint, bb.maxPoint
            mn_x = min(mn_x, p_mn.x)
            mn_y = min(mn_y, p_mn.y)
            mn_z = min(mn_z, p_mn.z)
            mx_x = max(mx_x, p_mx.x)
            mx_y = max(mx_y, p_mx.y)
            mx_z = max(mx_z, p_mx.z)
            found_body_bb = True
        except Exception:
            continue
    if found_body_bb:
        mn = (mn_x * 10.0, mn_y * 10.0, mn_z * 10.0)
        mx = (mx_x * 10.0, mx_y * 10.0, mx_z * 10.0)
    else:
        try:
            bb = o.boundingBox
        except Exception:
            bb = None
        if not bb:
            return None
        mn = (bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0)
        mx = (bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0)
    center = ((mn[0] + mx[0]) * 0.5, (mn[1] + mx[1]) * 0.5, (mn[2] + mx[2]) * 0.5)
    return center, mn, mx, solid_real


def _walk_side(top, strip, cfg=None, tol_mm=0.5, tol_deg=ROTATION_TOL_DEG, errors=None,
               collect_items=True, collect_moved=True, collect_boxes=True):
    """Single-pass recursive walk over one side of a mirror comparison, consolidating
    assembly_items, _moved_in_assembly, and live body-union AABB collection."""
    items = []
    inst = collections.OrderedDict()
    moved = []
    boxes = {}
    box_meta = {}
    printed_mats, ph_mats, ph_pats, max_rho = _compile_placeholder_rules(cfg)
    rho_cache = {}

    def walk(o, prefix, is_top):
        k = None
        comp = None
        try:
            comp = o.component
            k = _clean(comp.name, strip)
        except Exception:
            if collect_items and errors is not None:
                errors.append(core.path_of(o) or '?')
            if collect_boxes:
                try:
                    k = _clean(re.sub(r':\d+$', '', o.name), strip)
                except Exception:
                    k = None
            if k is None:
                return
        if collect_items:
            inst[k] = inst.get(k, 0) + 1

        bodies = []
        if collect_items or collect_boxes:
            try:
                bodies = list(o.bRepBodies)
            except Exception:
                if collect_items and errors is not None:
                    errors.append(core.path_of(o) or k)
                bodies = []

        if collect_items:
            for b in bodies:
                try:
                    items.append((k, core.body_key(b), b))
                except Exception:
                    if errors is not None:
                        errors.append('{}|{}'.format(core.path_of(o) or k, getattr(b, 'name', '?')))

        try:
            kids = list(o.childOccurrences)
        except Exception:
            if collect_items and errors is not None:
                errors.append((core.path_of(o) or k) + '+*')
            kids = []

        if collect_boxes and bodies and (not is_top or not kids):
            try:
                res = _occ_live_aabb(o, bodies, printed_mats, ph_mats, ph_pats, max_rho, rho_cache)
                if res is not None:
                    center, mn, mx, solid_real = res
                    boxes.setdefault(k, []).append((center, mn, mx))
                    skeys = []
                    for sb in solid_real:
                        try:
                            skeys.append(core.body_key(sb))
                        except Exception:
                            pass
                    box_meta.setdefault(k, []).append((o, skeys))
            except Exception:
                pass

        if collect_moved and kids:
            try:
                parent_tf = o.transform2
            except Exception:
                parent_tf = None
            defs = None
            for p in kids:
                rel_name = '{} > {}'.format(prefix, p.name) if prefix else p.name
                if parent_tf is not None:
                    d = getattr(p, 'nativeObject', None)
                    if d is None:
                        if defs is None:
                            try:
                                defs = {c.name: c for c in comp.occurrences} if comp is not None else {}
                            except Exception:
                                defs = {}
                        d = defs.get(p.name)
                    if d is not None:
                        try:
                            expect = d.transform2.copy()
                            expect.transformBy(parent_tf)
                            a, e = p.transform2.asArray(), expect.asArray()
                            delta = [(a[idx] - e[idx]) * 10.0 for idx in (3, 7, 11)]
                            dist_mm = math.sqrt(delta[0] ** 2 + delta[1] ** 2 + delta[2] ** 2)
                            angle_deg = _rot_angle_deg(a, e)
                            if dist_mm > tol_mm or angle_deg > tol_deg:
                                moved.append((rel_name, delta, dist_mm, angle_deg))
                        except Exception:
                            pass
                walk(p, rel_name, False)
        else:
            for p in kids:
                rel_name = '{} > {}'.format(prefix, p.name) if prefix else p.name
                walk(p, rel_name, False)

    walk(top, '', True)
    return {'items': items, 'inst': inst, 'moved': moved, 'boxes': boxes, 'box_meta': box_meta}


def assembly_items(occ, strip, errors=None):
    """[(clean component name, unique body key, body proxy)] and instance counts per clean name."""
    side = _walk_side(occ, strip, errors=errors, collect_items=True, collect_moved=False, collect_boxes=False)
    return side['items'], side['inst']


def unique_masses(item_lists, progress=None, errors=None, excluded=None, cfg=None, coms=None):
    """Mass in g per unique native body, computed once via native getPhysicalProperties().
    Excludes non-solid and (when cfg is provided) placeholder bodies from mass totals.
    When coms dict is supplied, also records native centerOfMass (cm) from the same properties call.
    Returns (masses, completed)."""
    uniq = collections.OrderedDict()
    for items in item_lists:
        for _, k, b in items:
            uniq.setdefault(k, b)
    printed_mats, ph_mats, ph_pats, max_rho = _compile_placeholder_rules(cfg)
    rho_cache = {}
    low = adsk.fusion.CalculationAccuracy.LowCalculationAccuracy
    masses = {}
    for i, (k, b) in enumerate(uniq.items()):
        if progress and progress(i, len(uniq)) is False:
            return masses, False
        nb = core.native(b)
        try:
            if getattr(nb, 'isSolid', True) is False:
                if excluded is not None:
                    excluded.setdefault('non_solid', []).append(getattr(nb, 'name', str(k)))
                continue
        except Exception:
            pass
        if cfg is not None and _is_placeholder(nb, printed_mats, ph_mats, ph_pats, max_rho, rho_cache):
            if excluded is not None:
                excluded.setdefault('placeholder', []).append(getattr(nb, 'name', str(k)))
            continue
        try:
            props = nb.getPhysicalProperties(low)
            masses[k] = props.mass * 1000
            if coms is not None:
                cm = getattr(props, 'centerOfMass', None)
                if cm is not None:
                    coms[k] = (float(cm.x), float(cm.y), float(cm.z))
        except Exception:
            if errors is not None:
                errors.append('mass:' + getattr(nb, 'name', str(k)))
    return masses, True


def assembly_stats(items, inst, masses):
    stats = collections.OrderedDict()
    for k, n in inst.items():
        stats[k] = {'inst': n, 'bodies': 0, 'mat': collections.Counter(), 'app': collections.Counter(), 'mass': 0.0}
    for k, bk, b in items:
        s = stats[k]
        s['bodies'] += 1
        try:
            mn = core.mat_name(b) or 'NONE'
        except Exception:
            mn = 'ERROR'
        try:
            an = core.app_name(b) or 'NONE'
        except Exception:
            an = 'ERROR'
        s['mat'][mn] += 1
        s['app'][an] += 1
        s['mass'] += masses.get(bk, 0.0)
    return stats


def _counter_diff(a, b):
    out = []
    for k in sorted(set(a) | set(b)):
        if a[k] != b[k]:
            out.append('{} {}/{}'.format(k, a[k], b[k]))
    return out


def _rot_angle_deg(a, e):
    """Rotation angle in degrees from R_rel = R_actual^T @ R_expect (handles mirrored frames)."""
    ra = ((a[0], a[1], a[2]), (a[4], a[5], a[6]), (a[8], a[9], a[10]))
    re_ = ((e[0], e[1], e[2]), (e[4], e[5], e[6]), (e[8], e[9], e[10]))
    rel = [[sum(ra[k][i] * re_[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    det = (rel[0][0] * (rel[1][1] * rel[2][2] - rel[1][2] * rel[2][1])
           - rel[0][1] * (rel[1][0] * rel[2][2] - rel[1][2] * rel[2][0])
           + rel[0][2] * (rel[1][0] * rel[2][1] - rel[1][1] * rel[2][0]))
    if det < 0:
        return 180.0
    tr = rel[0][0] + rel[1][1] + rel[2][2]
    cos_t = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    return math.degrees(math.acos(cos_t))


def _moved_in_assembly(top, tol_mm=0.5, tol_deg=ROTATION_TOL_DEG):
    """Recursively find occurrences whose assembly transform differs from their component definition."""
    side = _walk_side(top, (), tol_mm=tol_mm, tol_deg=tol_deg,
                      collect_items=False, collect_moved=True, collect_boxes=False)
    return side['moved']


def _iter_placed_occs(top):
    """Walk childOccurrences recursively using a deque; include top itself when it has no children."""
    try:
        kids = list(top.childOccurrences)
    except Exception:
        kids = []
    if not kids:
        yield top
        return
    q = collections.deque(kids)
    while q:
        o = q.popleft()
        yield o
        try:
            sub = list(o.childOccurrences)
        except Exception:
            sub = []
        if sub:
            q.extendleft(reversed(sub))


def _boxes(top, strip, cfg=None):
    """Per-key list of (center_mm, min_mm, max_mm) across all placed occurrences with solid real bodies."""
    side = _walk_side(top, strip, cfg=cfg, collect_items=False, collect_moved=False, collect_boxes=True)
    return side['boxes']


def _world_com_mm(occ, body_keys, masses, coms):
    """Mass-weighted world CoM (in mm) for an occurrence's solid bodies, or None if unavailable."""
    if not (body_keys and masses and coms):
        return None
    try:
        m = occ.transform2.asArray()
    except Exception:
        return None
    wx = wy = wz = total_m = 0.0
    for bk in body_keys:
        cm = coms.get(bk)
        mass = masses.get(bk)
        if cm is None or mass is None or mass <= 0.0:
            return None
        x, y, z = cm
        px = (m[0] * x + m[1] * y + m[2] * z + m[3]) * 10.0
        py = (m[4] * x + m[5] * y + m[6] * z + m[7]) * 10.0
        pz = (m[8] * x + m[9] * y + m[10] * z + m[11]) * 10.0
        wx += px * mass
        wy += py * mass
        wz += pz * mass
        total_m += mass
    if total_m <= 0.0:
        return None
    return (wx / total_m, wy / total_m, wz / total_m)


def _unpack_box(entry):
    if len(entry) >= 4:
        return entry[0], entry[1], entry[2], entry[3]
    return entry[0], entry[1], entry[2], None


def _match_bijective(list_a, list_b, p0, n_hat, tol=0.5):
    """O(N) spatial-hash exact-match pre-pass within tol, followed by greedy nearest-unmatched
    1-to-1 matching on leftovers using L2 center distance, reflected AABB extents error, and
    optional reflected CoM distance. Returns [(c_err, b_err, com_err)]."""
    n_a, n_b = len(list_a), len(list_b)
    if not n_a or not n_b:
        return []

    reflected_a = []
    for entry in list_a:
        ca, mna, mxa, coma = _unpack_box(entry)
        want_c = _reflect_point(ca, p0, n_hat)
        r_mn, r_mx = _reflect_aabb(mna, mxa, p0, n_hat)
        want_com = _reflect_point(coma, p0, n_hat) if coma is not None else None
        reflected_a.append((want_c, r_mn, r_mx, want_com))

    unpacked_b = [_unpack_box(entry) for entry in list_b]

    used_i, used_j, matched = set(), set(), []

    # Fast O(N) spatial-hash pre-pass for exact matches within tol
    cell = max(float(tol), 1e-3)
    inv_cell = 1.0 / cell
    grid = collections.defaultdict(list)
    for j, (cb, _mnb, _mxb, _comb) in enumerate(unpacked_b):
        key = (math.floor(cb[0] * inv_cell), math.floor(cb[1] * inv_cell), math.floor(cb[2] * inv_cell))
        grid[key].append(j)

    for i, (want_c, r_mn, r_mx, want_com) in enumerate(reflected_a):
        gx = math.floor(want_c[0] * inv_cell)
        gy = math.floor(want_c[1] * inv_cell)
        gz = math.floor(want_c[2] * inv_cell)
        best = None
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    bucket = grid.get((gx + dx, gy + dy, gz + dz))
                    if not bucket:
                        continue
                    for j in bucket:
                        if j in used_j:
                            continue
                        cb, mnb, mxb, comb = unpacked_b[j]
                        c_err = _dist_l2(want_c, cb)
                        if c_err > tol:
                            continue
                        b_err = _aabb_err(r_mn, r_mx, mnb, mxb)
                        if b_err > tol:
                            continue
                        com_err = _dist_l2(want_com, comb) if (want_com is not None and comb is not None) else 0.0
                        if com_err > tol:
                            continue
                        cand = (c_err, b_err, com_err, j)
                        if best is None or cand < best:
                            best = cand
        if best is not None:
            c_err, b_err, com_err, j = best
            used_i.add(i)
            used_j.add(j)
            matched.append((c_err, b_err, com_err))

    # Pairwise fallback only for unmatched leftovers
    rem_i = [i for i in range(n_a) if i not in used_i]
    rem_j = [j for j in range(n_b) if j not in used_j]
    if rem_i and rem_j:
        pairs = []
        for i in rem_i:
            want_c, r_mn, r_mx, want_com = reflected_a[i]
            for j in rem_j:
                cb, mnb, mxb, comb = unpacked_b[j]
                c_err = _dist_l2(want_c, cb)
                b_err = _aabb_err(r_mn, r_mx, mnb, mxb)
                com_err = _dist_l2(want_com, comb) if (want_com is not None and comb is not None) else 0.0
                pairs.append((c_err, b_err, com_err, i, j))
        pairs.sort(key=lambda t: (t[0], t[1], t[2], t[3], t[4]))
        for c_err, b_err, com_err, i, j in pairs:
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                matched.append((c_err, b_err, com_err))
                if len(matched) == min(n_a, n_b):
                    break
    return matched


def _enrich_boxes_with_com(boxes, box_meta, masses, coms):
    if not (masses and coms and box_meta):
        return boxes
    out = {}
    for k, entries in boxes.items():
        metas = box_meta.get(k) or []
        enriched = []
        for idx, (center, mn, mx) in enumerate(entries):
            com_mm = None
            if idx < len(metas):
                o, skeys = metas[idx]
                com_mm = _world_com_mm(o, skeys, masses, coms)
            enriched.append((center, mn, mx, com_mm))
        out[k] = enriched
    return out


def placement_report(left, right, cfg, side_a=None, side_b=None, masses=None, coms=None):
    """Compare occurrence placements across the configured mirror plane (default root YZ plane)."""
    m = cfg['mirror']
    tol = m.get('placement_tolerance_mm', 0.5)
    p0, n_hat = _mirror_plane(cfg)
    if side_a is None:
        side_a = _walk_side(left, m['strip'], cfg=cfg, tol_mm=tol, tol_deg=ROTATION_TOL_DEG,
                            collect_items=False, collect_moved=True, collect_boxes=True)
    if side_b is None:
        side_b = _walk_side(right, m['strip'], cfg=cfg, tol_mm=tol, tol_deg=ROTATION_TOL_DEG,
                            collect_items=False, collect_moved=True, collect_boxes=True)
    lines = []
    for top, side in ((left, side_a), (right, side_b)):
        for name, delta, dist_mm, angle_deg in side['moved']:
            if dist_mm > tol and angle_deg > ROTATION_TOL_DEG:
                lines.append('MOVED IN ASSEMBLY: {} > {} by ({:+.1f}, {:+.1f}, {:+.1f}) mm, rotated {:.1f} deg'.format(
                    top.name, name, delta[0], delta[1], delta[2], angle_deg))
            elif angle_deg > ROTATION_TOL_DEG:
                lines.append('MOVED IN ASSEMBLY: {} > {} rotated {:.1f} deg in place'.format(
                    top.name, name, angle_deg))
            else:
                lines.append('MOVED IN ASSEMBLY: {} > {} by ({:+.1f}, {:+.1f}, {:+.1f}) mm'.format(
                    top.name, name, *delta))
    a = _enrich_boxes_with_com(side_a['boxes'], side_a.get('box_meta'), masses, coms)
    b = _enrich_boxes_with_com(side_b['boxes'], side_b.get('box_meta'), masses, coms)
    for k in sorted(set(a) & set(b)):
        if len(a[k]) != len(b[k]):
            continue
        matched = _match_bijective(a[k], b[k], p0, n_hat, tol=tol)
        max_c = max((c_err for c_err, _, _ in matched), default=0.0)
        max_b = max((b_err for _, b_err, _ in matched), default=0.0)
        max_com = max((com_err for _, _, com_err in matched), default=0.0)
        if max_c > tol:
            lines.append('NOT MIRRORED: {} off by {:.1f} mm'.format(k, max_c))
        elif max_b > tol:
            lines.append('NOT MIRRORED (orientation/extents): {} AABB off by {:.1f} mm'.format(k, max_b))
        elif max_com > tol:
            lines.append('NOT MIRRORED (orientation/CoM): {} CoM off by {:.1f} mm'.format(k, max_com))
    return lines


def mirror_report(design, cfg, progress=None):
    """Returns (lines, number of differences, info). info['cancelled'] when progress returned False."""
    m = cfg['mirror']
    name_a, name_b = m.get('original') or m.get('leg', ''), m['mirror']
    if not (name_a and name_b):
        return ['Mirror check: set "mirror": {"original": ..., "mirror": ...} in config.json to the two '
                'occurrence names.'], 1, {}
    left, right = _find_two_occs(design, name_a, name_b)
    if not left or not right:
        return ['Mirror check: occurrence not found ({} / {})'.format(
            name_a if not left else 'ok', name_b if not right else 'ok')], 1, {}
    if left is right or (getattr(left, 'fullPathName', None) and left.fullPathName == right.fullPathName):
        return ['Mirror check: original and mirror resolve to the same occurrence ("{}").'.format(
            left.fullPathName)], 1, {}
    errors = []
    place_tol = m.get('placement_tolerance_mm', 0.5)
    side_a = _walk_side(left, m['strip'], cfg=cfg, tol_mm=place_tol, tol_deg=ROTATION_TOL_DEG, errors=errors)
    side_b = _walk_side(right, m['strip'], cfg=cfg, tol_mm=place_tol, tol_deg=ROTATION_TOL_DEG, errors=errors)
    ia, na = side_a['items'], side_a['inst']
    ib, nb = side_b['items'], side_b['inst']
    excluded = {}
    coms = {}
    masses, done = unique_masses([ia, ib], progress=progress, errors=errors, excluded=excluded, cfg=cfg, coms=coms)
    info = {'instances': len(ia) + len(ib), 'unique': len(masses), 'cancelled': not done}
    if not done:
        return ['Mirror check cancelled ({} of the unique bodies weighed).'.format(len(masses))], 0, info
    a, b = assembly_stats(ia, na, masses), assembly_stats(ib, nb, masses)
    tol = m['mass_tolerance_g']
    lines, diffs = [], 0
    ta = sum(s['mass'] for s in a.values())
    tb = sum(s['mass'] for s in b.values())
    lines.append('Original "{}" vs mirror "{}" (values original/mirror)'.format(name_a, name_b))
    lines.append('Totals: {} / {} components, {} / {} bodies, {:.3f} / {:.3f} g'.format(
        len(a), len(b), sum(s['bodies'] for s in a.values()), sum(s['bodies'] for s in b.values()), ta, tb))
    excl_parts = []
    if excluded.get('non_solid'):
        excl_parts.append('{} non-solid'.format(len(excluded['non_solid'])))
    if excluded.get('placeholder'):
        excl_parts.append('{} placeholder'.format(len(excluded['placeholder'])))
    if excl_parts:
        lines.append('Excluded from mass totals: {} unique body(ies).'.format(', '.join(excl_parts)))
    if errors:
        lines.append('{} item(s) could not be read and were skipped.'.format(len(errors)))
    for k in list(a) + [k for k in b if k not in a]:
        if k not in b:
            lines.append('ONLY IN ORIGINAL: {} ({} bodies, {:.3f} g)'.format(k, a[k]['bodies'], a[k]['mass']))
            diffs += 1
            continue
        if k not in a:
            lines.append('ONLY IN MIRROR: {} ({} bodies, {:.3f} g)'.format(k, b[k]['bodies'], b[k]['mass']))
            diffs += 1
            continue
        x, y = a[k], b[k]
        parts = []
        if x['inst'] != y['inst']:
            parts.append('instances {}/{}'.format(x['inst'], y['inst']))
        if x['bodies'] != y['bodies']:
            parts.append('bodies {}/{}'.format(x['bodies'], y['bodies']))
        md = _counter_diff(x['mat'], y['mat'])
        if md:
            parts.append('materials: ' + '; '.join(md))
        ad = _counter_diff(x['app'], y['app'])
        if ad:
            parts.append('appearances: ' + '; '.join(ad))
        if abs(x['mass'] - y['mass']) > tol:
            parts.append('mass {:.3f}/{:.3f} g (d {:+.3f})'.format(x['mass'], y['mass'], y['mass'] - x['mass']))
        if parts:
            diffs += 1
            lines.append('{}: {}'.format(k, ' | '.join(parts)))
    placement = placement_report(left, right, cfg, side_a=side_a, side_b=side_b, masses=masses, coms=coms)
    diffs += len(placement)
    lines.extend(placement)
    if not diffs:
        lines.append('No differences.')
    return lines, diffs, info


# ---------------------------------------------------------------- command

def created(args):
    cmd, handlers = ui.begin_command(args)
    if cmd is None:
        return
    ui.auto_execute(cmd)
    ui.on(cmd.execute, ui.Event, execute, handlers)


def execute(_args):
    des = ui.need_design()
    if not des:
        return
    t = log.Timer('Mirror Check')
    with ui.busy_guard():
        prog = ui.progress_dialog('Weighing body', 1)
        last_max = [1]
        last_ev = [time.perf_counter() - ui.DOEVENTS_INTERVAL]

        def tick(i, total):
            mx = max(total, 1)
            if mx != last_max[0]:
                prog.maximumValue = mx
                last_max[0] = mx
            prog.progressValue = i
            now = time.perf_counter()
            if now - last_ev[0] >= ui.DOEVENTS_INTERVAL:
                adsk.doEvents()
                last_ev[0] = now
            return not prog.wasCancelled

        try:
            lines, n, info = mirror_report(des, ui.CFG, tick)
        finally:
            ui.safe_hide(prog)
    t.lap('report')
    if info:
        lines.append('{} body instances, mass computed once for each of {} unique bodies.'.format(
            info['instances'], info['unique']))
    lines.append(t.summary())
    log.palette(lines)
    ui.UI.messageBox('\n'.join(lines[:45] + (['... (full report in the Text Commands palette)']
                                         if len(lines) > 45 else [])), ui.TITLE + ' - Mirror Check')

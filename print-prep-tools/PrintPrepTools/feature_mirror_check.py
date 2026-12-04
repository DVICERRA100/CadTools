"""Mirror Check: read-only report comparing an assembly with its mirrored copy (config "mirror")."""

import collections
import math
import re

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


def assembly_items(occ, strip, errors=None):
    """[(clean component name, unique body key, body proxy)] and instance counts per clean name."""
    items, inst = [], collections.OrderedDict()

    def walk(o):
        try:
            comp = o.component
            k = _clean(comp.name, strip)
        except Exception:
            if errors is not None:
                errors.append(core.path_of(o) or '?')
            return
        inst[k] = inst.get(k, 0) + 1
        try:
            bodies = list(o.bRepBodies)
        except Exception:
            if errors is not None:
                errors.append(core.path_of(o) or k)
            bodies = []
        for b in bodies:
            try:
                items.append((k, core.body_key(b), b))
            except Exception:
                if errors is not None:
                    errors.append('{}|{}'.format(core.path_of(o) or k, getattr(b, 'name', '?')))
        try:
            kids = list(o.childOccurrences)
        except Exception:
            if errors is not None:
                errors.append((core.path_of(o) or k) + '+*')
            kids = []
        for c in kids:
            walk(c)

    walk(occ)
    return items, inst


def unique_masses(item_lists, progress=None, errors=None, excluded=None, cfg=None):
    """Mass in g per unique native body, computed once. Excludes non-solid and (when cfg is provided)
    placeholder bodies from mass totals. Returns (masses, completed)."""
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
        try:
            if getattr(b, 'isSolid', True) is False:
                if excluded is not None:
                    excluded.setdefault('non_solid', []).append(getattr(b, 'name', str(k)))
                continue
        except Exception:
            pass
        if cfg is not None and _is_placeholder(b, printed_mats, ph_mats, ph_pats, max_rho, rho_cache):
            if excluded is not None:
                excluded.setdefault('placeholder', []).append(getattr(b, 'name', str(k)))
            continue
        try:
            masses[k] = b.getPhysicalProperties(low).mass * 1000
        except Exception:
            if errors is not None:
                errors.append('mass:' + getattr(b, 'name', str(k)))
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
    out = []

    def walk(parent, prefix):
        try:
            kids = list(parent.childOccurrences)
        except Exception:
            return
        if not kids:
            return
        try:
            defs = {o.name: o for o in parent.component.occurrences}
        except Exception:
            defs = {}
        try:
            parent_tf = parent.transform2
        except Exception:
            parent_tf = None
        for p in kids:
            rel_name = '{} > {}'.format(prefix, p.name) if prefix else p.name
            if parent_tf is not None:
                d = getattr(p, 'nativeObject', None)
                if d is None:
                    d = defs.get(p.name)
                if d is not None:
                    try:
                        expect = d.transform2.copy()
                        expect.transformBy(parent_tf)
                        a, e = p.transform2.asArray(), expect.asArray()
                        delta = [(a[k] - e[k]) * 10.0 for k in (3, 7, 11)]
                        dist_mm = math.sqrt(delta[0] ** 2 + delta[1] ** 2 + delta[2] ** 2)
                        angle_deg = _rot_angle_deg(a, e)
                        if dist_mm > tol_mm or angle_deg > tol_deg:
                            out.append((rel_name, delta, dist_mm, angle_deg))
                    except Exception:
                        pass
            walk(p, rel_name)

    walk(top, '')
    return out


def _iter_placed_occs(top):
    """Walk childOccurrences recursively; include top itself when it has no child occurrences."""
    try:
        kids = list(top.childOccurrences)
    except Exception:
        kids = []
    if not kids:
        yield top
        return
    stack = list(kids)
    while stack:
        o = stack.pop(0)
        yield o
        try:
            sub = list(o.childOccurrences)
        except Exception:
            sub = []
        stack[0:0] = sub


def _boxes(top, strip):
    """Per-key list of (center_mm, min_mm, max_mm) across all placed occurrences with bodies."""
    out = {}
    for p in _iter_placed_occs(top):
        try:
            if not p.bRepBodies.count:
                continue
            bb = p.boundingBox
            if not bb:
                continue
            mn = (bb.minPoint.x * 10.0, bb.minPoint.y * 10.0, bb.minPoint.z * 10.0)
            mx = (bb.maxPoint.x * 10.0, bb.maxPoint.y * 10.0, bb.maxPoint.z * 10.0)
            center = ((mn[0] + mx[0]) * 0.5, (mn[1] + mx[1]) * 0.5, (mn[2] + mx[2]) * 0.5)
            try:
                raw_name = p.component.name
            except Exception:
                raw_name = re.sub(r':\d+$', '', p.name)
            k = _clean(raw_name, strip)
            out.setdefault(k, []).append((center, mn, mx))
        except Exception:
            continue
    return out


def _match_bijective(list_a, list_b, p0, n_hat):
    """Greedy nearest-unmatched 1-to-1 matching between list_a and list_b using Euclidean (L2)
    center distance and reflected AABB extents error."""
    pairs = []
    for i, (ca, mna, mxa) in enumerate(list_a):
        want_c = _reflect_point(ca, p0, n_hat)
        r_mn, r_mx = _reflect_aabb(mna, mxa, p0, n_hat)
        for j, (cb, mnb, mxb) in enumerate(list_b):
            c_err = _dist_l2(want_c, cb)
            b_err = _aabb_err(r_mn, r_mx, mnb, mxb)
            pairs.append((c_err, b_err, i, j))
    pairs.sort(key=lambda t: (t[0], t[1], t[2], t[3]))
    used_i, used_j, matched = set(), set(), []
    for c_err, b_err, i, j in pairs:
        if i not in used_i and j not in used_j:
            used_i.add(i)
            used_j.add(j)
            matched.append((c_err, b_err))
            if len(matched) == len(list_a):
                break
    return matched


def placement_report(left, right, cfg):
    """Compare occurrence placements across the configured mirror plane (default root YZ plane)."""
    m = cfg['mirror']
    tol = m.get('placement_tolerance_mm', 0.5)
    p0, n_hat = _mirror_plane(cfg)
    lines = []
    for top in (left, right):
        for name, delta, dist_mm, angle_deg in _moved_in_assembly(top, tol_mm=tol, tol_deg=ROTATION_TOL_DEG):
            if dist_mm > tol and angle_deg > ROTATION_TOL_DEG:
                lines.append('MOVED IN ASSEMBLY: {} > {} by ({:+.1f}, {:+.1f}, {:+.1f}) mm, rotated {:.1f} deg'.format(
                    top.name, name, delta[0], delta[1], delta[2], angle_deg))
            elif angle_deg > ROTATION_TOL_DEG:
                lines.append('MOVED IN ASSEMBLY: {} > {} rotated {:.1f} deg in place'.format(
                    top.name, name, angle_deg))
            else:
                lines.append('MOVED IN ASSEMBLY: {} > {} by ({:+.1f}, {:+.1f}, {:+.1f}) mm'.format(
                    top.name, name, *delta))
    a, b = _boxes(left, m['strip']), _boxes(right, m['strip'])
    for k in sorted(set(a) & set(b)):
        if len(a[k]) != len(b[k]):
            continue
        matched = _match_bijective(a[k], b[k], p0, n_hat)
        max_c = max((c_err for c_err, _ in matched), default=0.0)
        max_b = max((b_err for _, b_err in matched), default=0.0)
        if max_c > tol:
            lines.append('NOT MIRRORED: {} off by {:.1f} mm'.format(k, max_c))
        elif max_b > tol:
            lines.append('NOT MIRRORED (orientation/extents): {} AABB off by {:.1f} mm'.format(k, max_b))
    return lines


def mirror_report(design, cfg, progress=None):
    """Returns (lines, number of differences, info). info['cancelled'] when progress returned False."""
    m = cfg['mirror']
    name_a, name_b = m.get('original') or m.get('leg', ''), m['mirror']
    if not (name_a and name_b):
        return ['Mirror check: set "mirror": {"original": ..., "mirror": ...} in config.json to the two '
                'occurrence names.'], 1, {}
    left, right = core.find_occ(design, name_a), core.find_occ(design, name_b)
    if not left or not right:
        return ['Mirror check: occurrence not found ({} / {})'.format(
            name_a if not left else 'ok', name_b if not right else 'ok')], 1, {}
    if left is right or (getattr(left, 'fullPathName', None) and left.fullPathName == right.fullPathName):
        return ['Mirror check: original and mirror resolve to the same occurrence ("{}").'.format(
            left.fullPathName)], 1, {}
    errors = []
    ia, na = assembly_items(left, m['strip'], errors=errors)
    ib, nb = assembly_items(right, m['strip'], errors=errors)
    excluded = {}
    masses, done = unique_masses([ia, ib], progress=progress, errors=errors, excluded=excluded, cfg=cfg)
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
    placement = placement_report(left, right, cfg)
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

        def tick(i, total):
            prog.maximumValue = max(total, 1)
            prog.progressValue = i
            if i % 10 == 0:
                adsk.doEvents()
            return not prog.wasCancelled

        try:
            lines, n, info = mirror_report(des, ui.CFG, tick)
        finally:
            prog.hide()
    t.lap('report')
    if info:
        lines.append('{} body instances, mass computed once for each of {} unique bodies.'.format(
            info['instances'], info['unique']))
    lines.append(t.summary())
    log.palette(lines)
    ui.UI.messageBox('\n'.join(lines[:45] + (['... (full report in the Text Commands palette)']
                                         if len(lines) > 45 else [])), ui.TITLE + ' - Mirror Check')

"""Mirror Check: read-only report comparing an assembly with its mirrored copy (config "mirror")."""

import collections
import re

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


def _clean(s, strip):
    for t in strip:
        s = s.replace(t, '')
    return s.strip()


def assembly_items(occ, strip):
    """[(clean component name, unique body key, body proxy)] and instance counts per clean name."""
    items, inst = [], collections.OrderedDict()

    def walk(o):
        comp = o.component
        k = _clean(comp.name, strip)
        inst[k] = inst.get(k, 0) + 1
        cid = comp.id
        for b in o.bRepBodies:
            items.append((k, (cid, b.name), b))
        for c in o.childOccurrences:
            walk(c)
    walk(occ)
    return items, inst


def unique_masses(item_lists, progress=None):
    """Mass in g per unique native body, computed once. Returns (masses, completed)."""
    uniq = collections.OrderedDict()
    for items in item_lists:
        for _, k, b in items:
            uniq.setdefault(k, b)
    low = adsk.fusion.CalculationAccuracy.LowCalculationAccuracy
    masses = {}
    for i, (k, b) in enumerate(uniq.items()):
        if progress and progress(i, len(uniq)) is False:
            return masses, False
        masses[k] = b.getPhysicalProperties(low).mass * 1000
    return masses, True


def assembly_stats(items, inst, masses):
    stats = collections.OrderedDict()
    for k, n in inst.items():
        stats[k] = {'inst': n, 'bodies': 0, 'mat': collections.Counter(), 'app': collections.Counter(), 'mass': 0.0}
    for k, bk, b in items:
        s = stats[k]
        s['bodies'] += 1
        s['mat'][core.mat_name(b) or 'NONE'] += 1
        s['app'][core.app_name(b) or 'NONE'] += 1
        s['mass'] += masses.get(bk, 0.0)
    return stats


def _counter_diff(a, b):
    out = []
    for k in sorted(set(a) | set(b)):
        if a[k] != b[k]:
            out.append('{} {}/{}'.format(k, a[k], b[k]))
    return out


def _moved_in_assembly(top):
    """Child occurrences whose assembly position differs from their component definition."""
    defs = {o.name: o for o in top.component.occurrences}
    out = []
    for p in top.childOccurrences:
        d = defs.get(p.name)
        if not d:
            continue
        expect = d.transform2.copy()
        expect.transformBy(top.transform2)
        a, e = p.transform2.asArray(), expect.asArray()
        if max(abs(a[k] - e[k]) for k in range(12)) > 1e-5:
            out.append((p.name, [(a[k] - e[k]) * 10 for k in (3, 7, 11)]))
    return out


def _centers(top, strip):
    out = {}
    for p in top.childOccurrences:
        bb = p.boundingBox
        if not bb or not p.bRepBodies.count:
            continue
        k = _clean(re.sub(r':\d+$', '', p.name), strip)
        out.setdefault(k, []).append([(bb.minPoint.x + bb.maxPoint.x) * 5,
                                      (bb.minPoint.y + bb.maxPoint.y) * 5,
                                      (bb.minPoint.z + bb.maxPoint.z) * 5])
    return out


def placement_report(left, right, cfg):
    """Mirror plane is the root YZ plane: a part at x should sit at -x on the other side."""
    tol = cfg['mirror'].get('placement_tolerance_mm', 0.5)
    lines = []
    for top in (left, right):
        for name, d in _moved_in_assembly(top):
            lines.append('MOVED IN ASSEMBLY: {} > {} by ({:+.1f}, {:+.1f}, {:+.1f}) mm'.format(top.name, name, *d))
    a, b = _centers(left, cfg['mirror']['strip']), _centers(right, cfg['mirror']['strip'])
    for k in sorted(set(a) & set(b)):
        if len(a[k]) != len(b[k]):
            continue
        for ca in a[k]:
            want = [-ca[0], ca[1], ca[2]]
            err = min(max(abs(w - c) for w, c in zip(want, cb)) for cb in b[k])
            if err > tol:
                lines.append('NOT MIRRORED: {} off by {:.1f} mm'.format(k, err))
                break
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
    ia, na = assembly_items(left, m['strip'])
    ib, nb = assembly_items(right, m['strip'])
    masses, done = unique_masses([ia, ib], progress)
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
    cmd = ui.new_command(args)
    if ui.busy(cmd):
        return
    ui.auto_execute(cmd)
    ui.on(cmd.execute, ui.Event, execute)


def execute(_args):
    des = ui.need_design()
    if not des:
        return
    t = log.Timer('Mirror Check')
    ui.STATE['busy'] = True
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
        ui.STATE['busy'] = False
    t.lap('report')
    if info:
        lines.append('{} body instances, mass computed once for each of {} unique bodies.'.format(
            info['instances'], info['unique']))
    lines.append(t.summary())
    log.palette(lines)
    ui.UI.messageBox('\n'.join(lines[:45] + (['... (full report in the Text Commands palette)']
                                         if len(lines) > 45 else [])), ui.TITLE + ' - Mirror Check')

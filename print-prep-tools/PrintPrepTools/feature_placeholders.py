"""Show Placeholders: toggle the visibility of placeholder bodies (massless references, Air, name patterns)."""

import collections

try:
    from . import pp_core as core
    from . import pp_log as log
    from . import pp_ui as ui
    from . import pp_visibility as vis
except ImportError:
    import pp_core as core
    import pp_log as log
    import pp_ui as ui
    import pp_visibility as vis

COMMAND = ui.Command(
    'printPrep_placeholders', 'Show Placeholders', True,
    'Toggle: show or hide placeholder bodies (massless FOV references, Air, name patterns from config.json).\n'
    'Highlighted icon = shown. Never saves.', True, None)

SHOWN = {}


def plan_placeholders(design, cfg, items):
    """Show or hide placeholder bodies (show when none is visible). An occurrence holding only
    placeholder bodies and no children is toggled as a whole, which keeps the change in this design."""
    own = vis.Owner(design)
    root = design.rootComponent
    allow_linked = cfg.get('isolate_linked_bodies', False)
    groups = collections.OrderedDict()
    for occ, b in items:
        groups.setdefault(core.path_of(occ), (occ, []))[1].append(b)
    rows = []
    for path, (occ, bodies) in groups.items():
        whole = occ is not None and occ.childOccurrences.count == 0 and occ.bRepBodies.count == len(bodies)
        comp = occ.component if occ else root
        rows.append((path, occ, bodies, whole, comp, whole or allow_linked or own.owned(comp)))
    # Placeholders that must stay visible (bodies of linked components) don't decide the toggle direction.
    pool = [b for r in rows if r[5] for b in r[2]] or [b for _, b in items]
    want = not any(b.isVisible for b in pool)
    changes, linked_left, seen = [], [], set()
    for path, occ, bodies, whole, comp, body_ok in rows:
        if whole and occ.isLightBulbOn != want:
            changes.append(vis.change('occ', path, occ, want))
        for b in bodies:
            k = (comp.id, b.name)
            if k in seen:
                continue
            seen.add(k)
            if want and not b.isLightBulbOn:
                changes.append(vis.change('body', path, b, True, b.name))
            elif not want and not whole and b.isLightBulbOn:
                if body_ok:
                    changes.append(vis.change('body', path, b, False, b.name))
                elif path not in linked_left:
                    linked_left.append(path)
    return want, changes, linked_left


# ---------------------------------------------------------------- command

def sync(_args=None):
    try:
        des = ui.active_design()
        on = bool(des and SHOWN.get(core.doc_id(des.parentDocument)))
    except Exception:
        return
    ui.set_checked(COMMAND.id, on)


def created(args):
    cmd = ui.new_command(args)
    if ui.busy(cmd):
        return
    ui.auto_execute(cmd)
    ui.on(cmd.execute, ui.Event, execute)
    ui.on(cmd.destroy, ui.Event, sync)


def execute(_args):
    des = ui.need_design()
    if not des:
        return
    t = log.Timer('Show Placeholders')
    scan = core.Scan(des, ui.CFG)
    t.lap('scan')
    show, changes, linked_left = plan_placeholders(des, ui.CFG, scan.placeholders)
    writes, _ = vis.apply(changes)
    t.lap('write')
    SHOWN[core.doc_id(des.parentDocument)] = show
    ui.set_checked(COMMAND.id, show)
    ui.APP.activeViewport.refresh()
    lines = ['{} {} placeholder body instance(s) ({} light bulb write(s)).'.format(
        'Showed' if show else 'Hid', len(scan.placeholders), writes)]
    if linked_left:
        lines.append('Left visible (bodies of linked components; hiding them would modify their source documents): '
                     + ', '.join(linked_left))
    log.palette(lines + [t.summary()])

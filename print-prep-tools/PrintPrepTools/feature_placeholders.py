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
    placeholder bodies and no children is toggled as a whole, which keeps the change in this design.
    Never writes body or bodies-folder light bulbs on linked components unless isolate_linked_bodies."""
    if not items:
        return False, [], []
    own = vis.Owner(design)
    root = design.rootComponent
    allow_linked = cfg.get('isolate_linked_bodies', False)
    groups = collections.OrderedDict()
    for occ, b in items:
        groups.setdefault(core.path_of(occ), (occ, []))[1].append(b)
    rows = []
    for path, (occ, bodies) in groups.items():
        whole = False
        if occ is not None:
            try:
                whole = occ.childOccurrences.count == 0 and occ.bRepBodies.count == len(bodies)
            except Exception:
                whole = False
        comp = occ.component if occ else root
        can_write_body = allow_linked or own.owned(comp)
        can_toggle = whole or can_write_body
        rows.append((path, occ, bodies, whole, comp, can_toggle, can_write_body))
    # Placeholders that can't be toggled (bodies of linked components) don't decide the toggle direction.
    pool = [b for r in rows if r[5] for b in r[2]] or [b for _, b in items]
    want = not any(b.isVisible for b in pool)
    changes, linked_left = [], []
    seen_body, seen_occ, seen_folder = set(), set(), set()
    for path, occ, bodies, whole, comp, can_toggle, can_write_body in rows:
        if want:
            if occ is not None and can_toggle:
                for anc in core.ancestors(occ):
                    ap = anc.fullPathName
                    if ap not in seen_occ:
                        seen_occ.add(ap)
                        if not anc.isLightBulbOn:
                            changes.append(vis.change('occ', ap, anc, True))
            elif occ is not None and not can_toggle and not occ.isVisible:
                if path not in linked_left:
                    linked_left.append(path)
            if not comp.isBodiesFolderLightBulbOn:
                if can_write_body:
                    fk = (core.doc_id(comp.parentDesign.parentDocument), comp.id)
                    if fk not in seen_folder:
                        seen_folder.add(fk)
                        changes.append(vis.change('folder', path, comp, True))
                elif path not in linked_left:
                    linked_left.append(path)
            for b in bodies:
                bk = core.body_key(b)
                if bk in seen_body:
                    continue
                seen_body.add(bk)
                if not b.isLightBulbOn:
                    if can_write_body:
                        changes.append(vis.change('body', path, b, True, b.name))
                    elif path not in linked_left:
                        linked_left.append(path)
        else:
            if whole and occ is not None:
                if path not in seen_occ:
                    seen_occ.add(path)
                    if occ.isLightBulbOn:
                        changes.append(vis.change('occ', path, occ, False))
                continue
            for b in bodies:
                bk = core.body_key(b)
                if bk in seen_body:
                    continue
                seen_body.add(bk)
                if b.isLightBulbOn:
                    if can_write_body:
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
    cmd, handlers = ui.begin_command(args, on_destroy=sync)
    if cmd is None:
        return
    ui.auto_execute(cmd)
    ui.on(cmd.execute, ui.Event, execute, handlers)


def execute(_args):
    des = ui.need_design()
    if not des:
        return
    did = core.doc_id(des.parentDocument)
    with ui.busy_guard():
        t = log.Timer('Show Placeholders')
        scan = core.Scan(des, ui.CFG, include_printed=False)
        t.lap('scan')
        if not scan.placeholders:
            SHOWN[did] = False
            ui.set_checked(COMMAND.id, False)
            lines = ['No placeholder bodies found.']
            if scan.errors:
                lines.append(scan.error_text())
            log.palette(lines + [t.summary()])
            return
        show, changes, linked_left = plan_placeholders(des, ui.CFG, scan.placeholders)
        writes, done = ui.run_changes(changes, 'Showing placeholders' if show else 'Hiding placeholders')
        t.lap('write')
    failed = [c for c in changes if c.get('failed')]
    if writes > 0:
        SHOWN[did] = show
        ui.set_checked(COMMAND.id, show)
    vp = getattr(ui.APP, 'activeViewport', None)
    if vp:
        vp.refresh()
    lines = ['{} {} placeholder body instance(s) ({} light bulb write(s)).{}'.format(
        'Showed' if show else 'Hid', len(scan.placeholders), writes,
        '' if done else ' CANCELLED part-way.')]
    if failed:
        lines.append('{} light bulb write(s) failed to apply.'.format(len(failed)))
    if linked_left:
        if show:
            lines.append('Skipped (hidden in linked components; showing them would modify their source documents): '
                         + ', '.join(linked_left))
        else:
            lines.append('Left visible (bodies of linked components; hiding them would modify their source documents): '
                         + ', '.join(linked_left))
    if scan.errors:
        lines.append(scan.error_text())
    log.palette(lines + [t.summary()])

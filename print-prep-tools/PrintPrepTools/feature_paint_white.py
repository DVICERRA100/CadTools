"""Paint Prints White: give every printed body the configured appearance (component bodies, not overrides).

Bodies of linked components can only be changed in their source documents; after confirmation those
are opened in their own tabs, changed and left unsaved."""

import collections
import html
import json

import adsk.core

try:
    from . import pp_core as core
    from . import pp_log as log
    from . import pp_ui as ui
except ImportError:
    import pp_core as core
    import pp_log as log
    import pp_ui as ui

COMMAND = ui.Command(
    'printPrep_printedWhite', 'Paint Prints White', False,
    'Give every body with a printed material the "Printed - Flat White" appearance (component bodies, '
    'not overrides). Shows the plan first.\n'
    'Never saves; linked sources are edited only after you confirm the list, and never saved.',
    True, 'printPrep_sepPrint')

EVENT_ID = 'printPrep_linkedApply'
HANDLERS = []
EVENT = {}


# ---------------------------------------------------------------- appearance

def find_appearance(app, name, skip_design=None):
    for i in range(app.documents.count):
        try:
            des = core.design_of(app.documents.item(i))
        except Exception:
            continue
        if des and des != skip_design:
            a = des.appearances.itemByName(name)
            if a:
                return a
    for i in range(app.materialLibraries.count):
        try:
            a = app.materialLibraries.item(i).appearances.itemByName(name)
        except Exception:
            a = None
        if a:
            return a
    return None


def ensure_appearance(app, design, cfg):
    name = cfg['appearance']
    a = design.appearances.itemByName(name)
    if a:
        return a, 'in design'
    src = find_appearance(app, name, design)
    if src:
        return design.appearances.addByCopy(src, name), 'copied into design'
    src = find_appearance(app, cfg['appearance_fallback'], design)
    if src:
        return design.appearances.addByCopy(src, name), 'created from fallback ' + cfg['appearance_fallback']
    raise RuntimeError('appearance {!r} not found in open documents or libraries'.format(name))


def plan_whiten(design, cfg, scan):
    """Unique printed bodies split into local (editable here) and linked (per source doc)."""
    me = core.doc_id(design.parentDocument)
    seen = set()
    local = {'change': [], 'white': []}
    linked = collections.OrderedDict()
    overrides = set()
    for occ, b in scan.printed:
        for o in core.ancestors(occ):
            try:
                if o.appearance:
                    overrides.add(o.fullPathName)
            except Exception:
                pass
        k = core.body_key(b)
        if k in seen:
            continue
        seen.add(k)
        nb = core.native(b)
        doc = nb.parentComponent.parentDesign.parentDocument
        if core.doc_id(doc) == me:
            bucket = local
        else:
            bucket = linked.setdefault(core.doc_id(doc), {'name': core.doc_name(doc), 'change': [], 'white': [],
                                                          'modified': bool(doc.isModified)})
        bucket['white' if core.app_name(nb) == cfg['appearance'] else 'change'].append(
            (core.path_of(occ) or 'ROOT', nb))
    return {'local': local, 'linked': linked, 'overrides': sorted(overrides)}


def plan_text(plan):
    lines = ['Local: {} to change, {} already white'.format(len(plan['local']['change']),
                                                          len(plan['local']['white']))]
    for g in plan['linked'].values():
        lines.append('Linked "{}": {} to change, {} already white'.format(
            g['name'], len(g['change']), len(g['white'])))
    if plan['overrides']:
        lines.append('{} occurrence appearance override(s) on printed paths (may mask body colour)'.format(
            len(plan['overrides'])))
    return lines


def apply_white(bodies, appearance):
    n = 0
    for _, nb in bodies:
        if nb.isValid:
            nb.appearance = appearance
            n += 1
    return n


# ---------------------------------------------------------------- linked source documents

def is_top_level(doc):
    try:
        doc.documentReferences
        return True
    except RuntimeError:
        return False


def recovered_twin(app, name):
    for i in range(app.documents.count):
        d = app.documents.item(i)
        n = core.doc_name(d)
        if n != name and n.startswith(name) and '~recovered' in n:
            return d
    return None


def open_source(app, dfid):
    for i in range(app.documents.count):
        d = app.documents.item(i)
        if '~recovered' in core.doc_name(d):
            continue
        if d.dataFile and d.dataFile.id == dfid and is_top_level(d):
            return d, False
    df = app.data.findFileById(dfid)
    if df is None:
        raise RuntimeError('data file not found: ' + dfid)
    d = app.documents.open(df, True)
    adsk.doEvents()
    return d, True


def whiten_source(app, dfid, name, cfg):
    """Open a linked component's source doc and whiten its own printed bodies. Never saves.
    Returns a report line."""
    if app.isOffLine:
        return 'SKIPPED "{}": Fusion is offline'.format(name)
    if recovered_twin(app, name):
        return 'SKIPPED "{}": a "~recovered" copy with unsaved edits is open'.format(name)
    doc, opened = open_source(app, dfid)
    if doc.isModified:
        return 'SKIPPED "{}": already has unsaved changes'.format(name)
    doc.activate()
    adsk.doEvents()
    des = core.design_of(doc)
    if not core.at_timeline_end(des):
        return 'SKIPPED "{}": timeline marker is not at the end'.format(name)
    plan = plan_whiten(des, cfg, core.Scan(des, cfg))
    a, how = ensure_appearance(app, des, cfg)
    n = apply_white(plan['local']['change'], a)
    return '"{}": {} changed, {} already white{}{}'.format(
        name, n, len(plan['local']['white']), ', opened' if opened else '', ', left UNSAVED' if n else '')


# ---------------------------------------------------------------- command

def start():
    # Documents can't be opened from inside a command event: the linked sources are handled from a custom event.
    ev = ui.APP.registerCustomEvent(EVENT_ID)
    EVENT['event'], EVENT['handler'] = ev, ui.on(ev, ui.Custom, linked_apply, HANDLERS)


def stop():
    if EVENT:
        try:
            EVENT['event'].remove(EVENT['handler'])
        except Exception:
            pass
    EVENT.clear()
    HANDLERS.clear()
    try:
        ui.APP.unregisterCustomEvent(EVENT_ID)
    except Exception:
        pass


def created(args):
    cmd = ui.new_command(args)
    if ui.busy(cmd):
        return
    des = ui.need_design()
    if not des:
        ui.auto_execute(cmd)
        return
    cmd.isExecutedWhenPreEmpted = False
    t = log.Timer('Paint Prints White plan')
    scan = core.Scan(des, ui.CFG)
    plan = plan_whiten(des, ui.CFG, scan)
    t.lap('scan+plan')
    log.info(t.summary())
    lines = plan_text(plan) + ([scan.error_text()] if scan.errors else [])
    inputs = cmd.commandInputs
    inputs.addTextBoxCommandInput('pp_plan', 'Plan', '<br>'.join(html.escape(s) for s in lines), 5, True)
    inputs.addBoolValueInput('pp_end', 'Apply at end of timeline only', True, '', True)
    has_linked = any(g['change'] for g in plan['linked'].values())
    lk = inputs.addBoolValueInput('pp_linked', 'Also edit linked source documents', True, '', False)
    lk.isEnabled = has_linked
    lk.tooltip = ('Opens each source document and applies the appearance to its own bodies. You confirm '
                  'the list first; sources are never saved.')
    ui.on(cmd.execute, ui.Event, lambda a: execute(a, plan))


def execute(args, plan):
    inputs = args.command.commandInputs
    des = ui.active_design()
    end_only = inputs.itemById('pp_end').value
    if end_only and not core.at_timeline_end(des):
        ui.UI.messageBox('The timeline marker is not at the end.\nMove it to the end, or untick '
                         '"Apply at end of timeline only".', ui.TITLE)
        return
    local = plan['local']
    n, how = 0, ''
    if local['change']:
        a, how = ensure_appearance(ui.APP, des, ui.CFG)
        n = apply_white(local['change'], a)
    lines = ['{} body(ies) changed, {} already white{}.'.format(
        n, len(local['white']), ' (appearance {})'.format(how) if how and how != 'in design' else '')]
    if n and not end_only and not core.at_timeline_end(des):
        lines.append('Applied with the marker mid-timeline; later features may revert it.')
    if plan['overrides']:
        lines.append('{} occurrence appearance override(s) on printed paths may still mask the colour:'.format(
            len(plan['overrides'])))
        lines += ['   ' + p for p in plan['overrides'][:10]]
    pending = [(k, g) for k, g in plan['linked'].items() if g['change']]
    if pending:
        lines.append('')
        lines.append('Linked bodies (not editable from this assembly):')
        for _, g in pending:
            lines.append('   "{}": {} to change, {} already white'.format(g['name'], len(g['change']), len(g['white'])))
    log.palette(lines)
    if pending and inputs.itemById('pp_linked').value:
        if ui.APP.isOffLine:
            lines += ['', 'Fusion is offline: linked source documents were not opened.']
        elif confirm_linked(pending):
            ui.APP.fireCustomEvent(EVENT_ID, json.dumps({
                'groups': [[k, g['name']] for k, g in pending], 'summary': lines}))
            return
        else:
            lines += ['', 'Linked source documents left alone.']
    elif pending:
        lines.append('Re-run with "Also edit linked source documents" to apply them in their sources.')
    ui.UI.messageBox('\n'.join(lines), ui.TITLE)


def confirm_linked(pending):
    rows = []
    for _, g in pending:
        rows.append('   "{}": {} body(ies){}'.format(
            g['name'], len(g['change']), '  (shows unsaved changes here; skipped if its own tab has them)'
            if g['modified'] else ''))
    msg = ('Open and edit these {} linked source document(s)?\n\n{}\n\n'
           'Each is opened in its own tab, the printed bodies get the appearance, and it is left UNSAVED '
           '(nothing is ever saved). Save them yourself, then update the references here.').format(
        len(pending), '\n'.join(rows))
    r = ui.UI.messageBox(msg, ui.TITLE, adsk.core.MessageBoxButtonTypes.YesNoButtonType,
                         adsk.core.MessageBoxIconTypes.QuestionIconType)
    return r == adsk.core.DialogResults.DialogYes


def linked_apply(args):
    p = json.loads(args.additionalInfo)
    home = ui.APP.activeDocument
    lines = list(p['summary']) + ['', 'Source documents:']
    for dfid, name in p['groups']:
        try:
            lines.append('   ' + whiten_source(ui.APP, dfid, name, ui.CFG))
        except Exception as e:
            lines.append('   FAILED "{}": {}'.format(name, e))
    home.activate()
    adsk.doEvents()
    lines += ['', 'Sources were left unsaved: the assembly shows the change only after you save them '
                  'and update the references.']
    log.palette(lines)
    ui.UI.messageBox('\n'.join(lines), ui.TITLE)

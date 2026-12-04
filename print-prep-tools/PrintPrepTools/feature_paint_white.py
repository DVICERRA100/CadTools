"""Paint Prints White: give every printed body the configured appearance (component bodies, not overrides).

Bodies of linked components can only be changed in their source documents; after confirmation those
are opened in their own tabs, changed and left unsaved."""

import collections
import html
import json
import re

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
    'Give every body with a printed material the configured appearance from config.json (component bodies, '
    'not overrides). Shows the plan first.\n'
    'Never saves; linked sources are edited only after you confirm the list, and never saved.',
    True, 'printPrep_sepPrint')

EVENT_ID = 'printPrep_linkedApply'
HANDLERS = []
EVENT = {}
_VER_RE = re.compile(r'\s+v\d+$', re.I)


# ---------------------------------------------------------------- appearance

def find_appearance(app, name, skip_design=None, libraries_only=False):
    skip_id = None
    if skip_design is not None:
        try:
            skip_id = core.doc_id(skip_design.parentDocument)
        except Exception:
            skip_id = None
    if not libraries_only:
        for i in range(app.documents.count):
            try:
                doc = app.documents.item(i)
                des = core.design_of(doc)
            except Exception:
                continue
            if not des:
                continue
            try:
                if skip_id is not None and core.doc_id(des.parentDocument) == skip_id:
                    continue
                a = des.appearances.itemByName(name)
            except Exception:
                a = None
            if a:
                return a
    libs = getattr(app, 'materialLibraries', None)
    if libs is not None:
        for i in range(libs.count):
            try:
                a = libs.item(i).appearances.itemByName(name)
            except Exception:
                a = None
            if a:
                return a
    return None


def _copy_or_library(app, design, name, src_name, label_doc, label_lib):
    src = find_appearance(app, src_name, design)
    if src:
        try:
            copied = design.appearances.addByCopy(src, name)
            if copied:
                return copied, label_doc
        except Exception:
            pass
        lib_src = find_appearance(app, src_name, design, libraries_only=True)
        if lib_src and lib_src is not src:
            try:
                copied = design.appearances.addByCopy(lib_src, name)
                if copied:
                    return copied, label_lib
            except Exception:
                pass
    return None, None


def ensure_appearance(app, design, cfg):
    name = cfg['appearance']
    a = design.appearances.itemByName(name)
    if a:
        return a, 'in design'
    a, how = _copy_or_library(app, design, name, name, 'copied into design', 'copied from library')
    if a:
        return a, how
    fb = cfg.get('appearance_fallback') or ''
    if fb:
        local_fb = design.appearances.itemByName(fb)
        if local_fb:
            try:
                copied = design.appearances.addByCopy(local_fb, name)
                if copied:
                    return copied, 'created from local fallback ' + fb
            except Exception:
                pass
        a, how = _copy_or_library(app, design, name, fb,
                                  'created from fallback ' + fb,
                                  'created from library fallback ' + fb)
        if a:
            return a, how
    raise RuntimeError('appearance {!r} not found in open documents or libraries'.format(name))


def plan_whiten(design, cfg, scan):
    """Unique printed bodies split into local (editable here) and linked (per source doc)."""
    me = core.doc_id(design.parentDocument)
    seen = set()
    local = {'change': [], 'white': []}
    linked = collections.OrderedDict()
    overrides = set()
    errors = []
    for occ, b in scan.printed:
        for o in core.ancestors(occ):
            try:
                if o.appearance:
                    overrides.add(o.fullPathName)
            except Exception:
                pass
        try:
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
        except Exception as e:
            errors.append('{} ({})'.format(core.path_of(occ) or 'ROOT', e))
    return {'local': local, 'linked': linked, 'overrides': sorted(overrides), 'errors': errors}


def plan_text(plan):
    lines = ['Local: {} to change, {} already white'.format(len(plan['local']['change']),
                                                            len(plan['local']['white']))]
    for g in plan['linked'].values():
        lines.append('Linked "{}": {} to change, {} already white'.format(
            g['name'], len(g['change']), len(g['white'])))
    if plan['overrides']:
        lines.append('{} occurrence appearance override(s) on printed paths (may mask body colour)'.format(
            len(plan['overrides'])))
    if plan.get('errors'):
        lines.append('{} body(ies) could not be inspected and were skipped'.format(len(plan['errors'])))
    return lines


def apply_white(bodies, appearance):
    n = 0
    failed = []
    for path, nb in bodies:
        try:
            if not nb.isValid:
                failed.append('{}: body no longer valid'.format(path))
                continue
            nb.appearance = appearance
            n += 1
        except Exception as e:
            failed.append('{} ({}): {}'.format(path, getattr(nb, 'name', '?'), e))
    return n, failed


# ---------------------------------------------------------------- linked source documents

def is_top_level(doc):
    try:
        doc.documentReferences
        return True
    except RuntimeError:
        return False


def _doc_stem(s):
    return _VER_RE.sub('', s.strip()).strip()


def recovered_twin(app, name):
    target = _doc_stem(name)
    for i in range(app.documents.count):
        d = app.documents.item(i)
        n = core.doc_name(d)
        if n == name or '~recovered' not in n:
            continue
        cand = _doc_stem(n.split('~recovered', 1)[0])
        if cand == target:
            return d
    return None


def open_source(app, dfid):
    for i in range(app.documents.count):
        d = app.documents.item(i)
        if '~recovered' in core.doc_name(d):
            continue
        try:
            df = d.dataFile
        except Exception:
            df = None
        if df and df.id == dfid and is_top_level(d):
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
    if des is None:
        return 'SKIPPED "{}": document has no Fusion design'.format(name)
    plan = plan_whiten(des, cfg, core.Scan(des, cfg))
    if not plan['local']['change']:
        return '"{}": 0 changed, {} already white{}'.format(
            name, len(plan['local']['white']), ', opened' if opened else '')
    if not core.at_timeline_end(des):
        return 'SKIPPED "{}": timeline marker is not at the end'.format(name)
    a, _how = ensure_appearance(app, des, cfg)
    n, failed = apply_white(plan['local']['change'], a)
    msg = '"{}": {} changed, {} already white{}{}'.format(
        name, n, len(plan['local']['white']), ', opened' if opened else '', ', left UNSAVED' if n else '')
    if failed:
        msg += ', {} failed'.format(len(failed))
    return msg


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
    cmd, handlers = ui.begin_command(args)
    if cmd is None:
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
    expected_doc_id = core.doc_id(des.parentDocument)
    ui.on(cmd.execute, ui.Event, lambda a: execute(a, plan, expected_doc_id), handlers)


def execute(args, plan, expected_doc_id=None):
    inputs = args.command.commandInputs
    des = ui.active_design()
    if not des or (expected_doc_id and core.doc_id(des.parentDocument) != expected_doc_id):
        ui.UI.messageBox('The active document changed before Paint Prints White ran; please re-run it.', ui.TITLE)
        return
    local = plan['local']
    end_only = inputs.itemById('pp_end').value
    if local['change'] and end_only and not core.at_timeline_end(des):
        ui.UI.messageBox('The timeline marker is not at the end.\nMove it to the end, or untick '
                         '"Apply at end of timeline only".', ui.TITLE)
        return
    n, how, failed = 0, '', []
    if local['change']:
        with ui.busy_guard():
            a, how = ensure_appearance(ui.APP, des, ui.CFG)
            n, failed = apply_white(local['change'], a)
    lines = ['{} body(ies) changed, {} already white{}.'.format(
        n, len(local['white']), ' (appearance {})'.format(how) if how and how != 'in design' else '')]
    if failed:
        lines.append('{} body(ies) failed to update:'.format(len(failed)))
        lines += ['   ' + f for f in failed[:10]]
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
    with ui.busy_guard():
        p = json.loads(args.additionalInfo)
        home = ui.APP.activeDocument
        lines = list(p['summary']) + ['', 'Source documents:']
        try:
            for dfid, name in p['groups']:
                try:
                    lines.append('   ' + whiten_source(ui.APP, dfid, name, ui.CFG))
                except Exception as e:
                    lines.append('   FAILED "{}": {}'.format(name, e))
        finally:
            try:
                if home and home.isValid:
                    home.activate()
                    adsk.doEvents()
            except Exception:
                pass
        lines += ['', 'Sources were left unsaved: the assembly shows the change only after you save them '
                      'and update the references.']
        log.palette(lines)
        ui.UI.messageBox('\n'.join(lines), ui.TITLE)

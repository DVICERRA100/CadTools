"""Isolate Prints: toggle showing only printed bodies, restoring the previous visibility afterwards.

What was changed is recorded in a JSON file per document (outside the design), so turning the
toggle off restores exactly that. Designs isolated by Cricket Tools v1.0 carry the record in a
design attribute instead; those are restored from it once and the attribute is removed."""

import collections
import json
import os
import re
import time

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
    'printPrep_isolatePrinted', 'Isolate Prints', True,
    'Toggle: show only printed bodies. Turn it off to restore the visibility it remembered.\n'
    'Highlighted icon = isolated. Only changes visibility; never saves.', True, None)

LEGACY_ATTR_GROUP = 'CricketTools'
LEGACY_ATTR_NAME = 'isolate_state'
SCHEMA = 1
MEMORY = {}


# ---------------------------------------------------------------- snapshot storage (outside the design)

def state_file(doc):
    return core.data_dir('state', re.sub(r'[^\w.-]+', '_', core.doc_id(doc)) + '.json')


def load_snapshot(doc):
    k = core.doc_id(doc)
    if k not in MEMORY:
        snap = core.load_json(state_file(doc))
        if not snap:
            return None
        MEMORY[k] = snap
    return MEMORY[k]


def save_snapshot(doc, snap):
    MEMORY[core.doc_id(doc)] = snap
    core.save_json(state_file(doc), snap)


def clear_snapshot(doc):
    MEMORY.pop(core.doc_id(doc), None)
    try:
        os.remove(state_file(doc))
    except OSError:
        pass


def legacy_attribute(design):
    return design.attributes.itemByName(LEGACY_ATTR_GROUP, LEGACY_ATTR_NAME)


def isolation_state(design):
    """'legacy', 'snapshot' or None. Cheap enough for documentActivated: no traversal."""
    if legacy_attribute(design):
        return 'legacy'
    doc = design.parentDocument
    if core.doc_id(doc) in MEMORY or os.path.exists(state_file(doc)):
        return 'snapshot'
    return None


# ---------------------------------------------------------------- visibility readers

class Live:
    def occ(self, occ, path):
        return occ.isLightBulbOn

    def body(self, body, node):
        return body.isLightBulbOn

    def folder(self, comp, node):
        return comp.isBodiesFolderLightBulbOn


class Legacy(Live):
    """Reads the visibility a legacy snapshot recorded (falls back to live values): lets a dry run plan
    the new isolate against the pre-isolation state of a design that is currently legacy-isolated."""

    def __init__(self, state):
        self.s = state

    def occ(self, occ, path):
        return self.s['occ'].get(path, occ.isLightBulbOn)

    def body(self, body, node):
        return self.s['body'].get('{}|{}'.format(node or 'ROOT', body.name), body.isLightBulbOn)

    def folder(self, comp, node):
        return self.s['folder'].get(comp.name, comp.isBodiesFolderLightBulbOn)


# ---------------------------------------------------------------- plan / snapshot / restore

def plan_isolate(design, cfg, printed, state=None):
    """Changes that leave only the printed bodies visible.

    Whole occurrences are hidden as high up as possible: occurrence light bulbs are stored per path in
    this design, so hiding even nested occurrences of linked assemblies leaves their sources alone.
    Body and bodies-folder light bulbs live in the component that owns the body, so for components of
    linked documents they are only touched with cfg['isolate_linked_bodies']; otherwise such
    components are reported (their non-printed bodies stay visible)."""
    st = state or Live()
    own = vis.Owner(design)
    root = design.rootComponent
    allow_linked = cfg.get('isolate_linked_bodies', False)
    include_hidden = cfg.get('isolate_include_hidden', False)
    report = {'targets': 0, 'skipped_hidden': 0, 'mixed_linked': [], 'hidden_linked': [], 'nested_linked_occ': 0}
    targets = {}
    nodes = collections.OrderedDict([('', None)])
    for occ, b in printed:
        node = core.path_of(occ)
        if not (st.body(b, node) or include_hidden):
            report['skipped_hidden'] += 1
            continue
        report['targets'] += 1
        targets.setdefault(node, set()).add(b.name)
        for o in core.ancestors(occ):
            nodes.setdefault(o.fullPathName, o)

    changes = []
    for path, occ in nodes.items():
        if occ is not None and not st.occ(occ, path):
            changes.append(vis.change('occ', path, occ, True))

    seen = set()
    for path, occ in nodes.items():
        comp = occ.component if occ else root
        bodies = list(occ.bRepBodies if occ else root.bRepBodies)
        if not bodies or comp.id in seen:
            continue
        seen.add(comp.id)
        mine = targets.get(path, set())
        folder_on = st.folder(comp, path)
        if not (allow_linked or own.owned(comp)):
            if mine and not folder_on:
                report['hidden_linked'].append(path)
            elif folder_on and any(b.name not in mine and st.body(b, path) for b in bodies):
                report['mixed_linked'].append(path)
            continue
        if not mine:
            if folder_on:
                changes.append(vis.change('folder', path, comp, False))
            continue
        if not folder_on:
            changes.append(vis.change('folder', path, comp, True))
        for b in bodies:
            want = b.name in mine
            if st.body(b, path) != want:
                changes.append(vis.change('body', path, b, want, b.name))

    for path, occ in nodes.items():
        kids = root.occurrences if occ is None else occ.childOccurrences
        parent_owned = occ is None or own.owned(occ.component)
        for c in kids:
            p = c.fullPathName
            if p not in nodes and st.occ(c, p):
                changes.append(vis.change('occ', p, c, False))
                if not parent_owned:
                    report['nested_linked_occ'] += 1
    return changes, report


def snapshot(design, changes, report):
    doc = design.parentDocument
    return {
        'schema': SCHEMA, 'doc': core.doc_name(doc), 'doc_id': core.doc_id(doc),
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'occ': [[c['path'], not c['want']] for c in changes if c['kind'] == 'occ'],
        'body': [[c['path'], c['name'], not c['want']] for c in changes if c['kind'] == 'body'],
        'folder': [[c['path'], not c['want']] for c in changes if c['kind'] == 'folder'],
        'report': report,
    }


def occurrence_map(design):
    out = {}
    for o in core.all_occurrences(design.rootComponent):
        try:
            out[o.fullPathName] = o
        except Exception:
            pass
    return out


def restore_changes(design, snap):
    """Changes back to the recorded values. Returns (changes, entries no longer found)."""
    by = occurrence_map(design)
    root = design.rootComponent
    changes, missing = [], 0
    for path, old in snap.get('occ', []):
        o = by.get(path)
        if o is None:
            missing += 1
        else:
            changes.append(vis.change('occ', path, o, old))
    for node, name, old in snap.get('body', []):
        holder = root if node == '' else by.get(node)
        b = holder.bRepBodies.itemByName(name) if holder else None
        if b is None:
            missing += 1
        else:
            changes.append(vis.change('body', node, b, old, name))
    for node, old in snap.get('folder', []):
        comp = root if node == '' else (by[node].component if node in by else None)
        if comp is None:
            missing += 1
        else:
            changes.append(vis.change('folder', node, comp, old))
    return changes, missing


def legacy_state(design):
    a = legacy_attribute(design)
    return json.loads(a.value) if a else None


def legacy_changes(design, state):
    """Changes back to a legacy (v1, full visibility) snapshot, for values that differ now."""
    occ_s, body_s, folder_s = state.get('occ', {}), state.get('body', {}), state.get('folder', {})
    root = design.rootComponent
    changes, seen, errors = [], set(), 0

    def comp_changes(comp, path, bodies, prefix):
        if comp.id not in seen:
            seen.add(comp.id)
            if comp.name in folder_s and comp.isBodiesFolderLightBulbOn != folder_s[comp.name]:
                changes.append(vis.change('folder', path, comp, folder_s[comp.name]))
        for b in bodies:
            k = '{}|{}'.format(prefix, b.name)
            nk = (comp.id, b.name)
            if k in body_s and nk not in seen and b.isLightBulbOn != body_s[k]:
                seen.add(nk)
                changes.append(vis.change('body', path, b, body_s[k], b.name))

    comp_changes(root, '', list(root.bRepBodies), 'ROOT')
    broken = []
    for o in core.all_occurrences(root, broken):
        try:
            p = o.fullPathName
            if p in occ_s and o.isLightBulbOn != occ_s[p]:
                changes.append(vis.change('occ', p, o, occ_s[p]))
            comp_changes(o.component, p, list(o.bRepBodies), p)
        except Exception:
            errors += 1
    return changes, errors + len(broken)


# ---------------------------------------------------------------- command

def sync(_args=None):
    # Fires while documents are still opening, when the design can't be walked yet: cheap lookups only.
    try:
        des = ui.active_design()
        on = bool(des and isolation_state(des))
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
    doc = des.parentDocument
    ui.STATE['busy'] = True
    try:
        before = core.modified_docs(ui.APP)
        mode = isolation_state(des)
        if mode == 'legacy':
            lines, isolated = _restore_legacy(des)
        elif mode == 'snapshot' and load_snapshot(doc) is None:
            clear_snapshot(doc)
            lines, isolated = ['The saved isolation state could not be read and was discarded: {}'.format(
                state_file(doc))], False
        elif mode == 'snapshot':
            lines, isolated = _restore(des, load_snapshot(doc))
        else:
            lines, isolated = _isolate(des)
        dirty = sorted(core.modified_docs(ui.APP) - before - {core.doc_name(doc)})
        if dirty:
            lines.append('Now also marked modified (unsaved): ' + ', '.join(dirty))
    finally:
        ui.STATE['busy'] = False
    ui.set_checked(COMMAND.id, isolated)
    ui.APP.activeViewport.refresh()
    log.palette(lines)


def _isolate(des):
    t = log.Timer('Isolate Prints')
    scan = core.Scan(des, ui.CFG)
    t.lap('scan')
    changes, rep = plan_isolate(des, ui.CFG, scan.printed)
    t.lap('plan')
    if not changes:
        return ['Isolate: nothing to change ({} printed body instance(s) found).'.format(len(scan.printed))], False
    save_snapshot(des.parentDocument, snapshot(des, changes, rep))
    t.lap('snapshot')
    writes, done = ui.run_changes(changes, 'Isolating')
    t.lap('write')
    lines = ['Isolated {} printed body instance(s): {} light bulb write(s) ({}).{}'.format(
        rep['targets'], writes, vis.counts(changes), '' if done else ' CANCELLED part-way; click again to restore.')]
    if rep['skipped_hidden']:
        lines.append('{} hidden printed body instance(s) left hidden.'.format(rep['skipped_hidden']))
    if rep['mixed_linked']:
        lines.append('{} linked component(s) also show non-printed bodies (hiding them would modify their source '
                     'documents; set "isolate_linked_bodies": true to allow):'.format(len(rep['mixed_linked'])))
        lines += ['   ' + p for p in rep['mixed_linked'][:15]]
    if rep['hidden_linked']:
        lines.append('{} printed body group(s) stay hidden by a linked bodies folder: {}'.format(
            len(rep['hidden_linked']), ', '.join(rep['hidden_linked'][:5])))
    if scan.errors:
        lines.append(scan.error_text())
    lines.append(t.summary())
    return lines, True


def _restore(des, snap):
    t = log.Timer('Restore visibility')
    changes, missing = restore_changes(des, snap)
    t.lap('resolve')
    writes, done = ui.run_changes(changes, 'Restoring')
    t.lap('write')
    if not done:
        return ['Restore CANCELLED part-way ({} write(s)); click again to finish.'.format(writes), t.summary()], True
    clear_snapshot(des.parentDocument)
    lines = ['Visibility restored: {} light bulb write(s) of {} recorded change(s).'.format(writes, len(changes))]
    if missing:
        lines.append('{} recorded item(s) no longer exist (renamed or deleted) and were skipped.'.format(missing))
    return lines + [t.summary()], False


def _restore_legacy(des):
    t = log.Timer('Restore legacy isolation')
    attr = legacy_attribute(des)
    state = json.loads(attr.value)
    t.lap('read attribute')
    changes, errors = legacy_changes(des, state)
    t.lap('compare')
    writes, done = ui.run_changes(changes, 'Restoring')
    t.lap('write')
    if not done:
        return ['Restore CANCELLED part-way ({} write(s)); the old snapshot is kept, click again to finish.'.format(
            writes), t.summary()], True
    attr.deleteMe()
    clear_snapshot(des.parentDocument)
    lines = ['Visibility restored from the old in-design snapshot ({} write(s): {}); the snapshot attribute '
             'was removed from the design.'.format(writes, vis.counts(changes))]
    if errors:
        lines.append('{} occurrence(s) could not be read and were skipped.'.format(errors))
    return lines + [t.summary()], False

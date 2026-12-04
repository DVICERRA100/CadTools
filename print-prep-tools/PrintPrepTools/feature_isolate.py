"""Isolate Prints: toggle showing only printed bodies, restoring the previous visibility afterwards.

What was changed is recorded in a JSON file per document (outside the design), so turning the
toggle off restores exactly that. Designs isolated by Cricket Tools v1.0 carry the record in a
design attribute instead; those are restored from it once and the attribute is removed."""

import collections
import hashlib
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
SCHEMA = 2
MEMORY = {}


# ---------------------------------------------------------------- snapshot storage (outside the design)

def _has_data_file(doc):
    try:
        return bool(doc.dataFile and doc.dataFile.id)
    except Exception:
        return False


def _unsaved_key(doc):
    return 'unsaved:' + core.tab_id(doc)


def _doc_key(doc):
    return core.doc_id(doc)


def _comp_key(comp):
    try:
        return core.doc_id(comp.parentDesign.parentDocument), comp.id
    except Exception:
        return '', comp.id


def _legacy_state_file(doc):
    return core.data_dir('state', re.sub(r'[^\w.-]+', '_', core.doc_id(doc)) + '.json')


def state_file(doc):
    did = core.doc_id(doc)
    prefix = re.sub(r'[^\w.-]+', '_', did)[:60]
    digest = hashlib.sha256(did.encode('utf-8')).hexdigest()[:12]
    return core.data_dir('state', '{}_{}.json'.format(prefix, digest))


def _valid_snapshot(snap, doc):
    if not isinstance(snap, dict):
        return False
    if snap.get('doc_id') != core.doc_id(doc):
        return False
    if not any(k in snap for k in ('occ', 'body', 'folder')):
        return False
    for k in ('occ', 'folder'):
        rows = snap.get(k, [])
        if not isinstance(rows, list):
            return False
        for row in rows:
            if not (isinstance(row, (list, tuple)) and len(row) == 2
                    and isinstance(row[0], str) and isinstance(row[1], bool)):
                return False
    rows = snap.get('body', [])
    if not isinstance(rows, list):
        return False
    for row in rows:
        if not (isinstance(row, (list, tuple)) and len(row) in (3, 4)
                and isinstance(row[0], str) and isinstance(row[1], str) and isinstance(row[2], bool)
                and (len(row) == 3 or row[3] is None or isinstance(row[3], str))):
            return False
    return True


def load_snapshot(doc):
    k = _doc_key(doc)
    if k in MEMORY:
        return MEMORY[k]
    if not _has_data_file(doc):
        return None
    path = state_file(doc)
    if not os.path.exists(path):
        legacy = _legacy_state_file(doc)
        if os.path.exists(legacy):
            path = legacy
        else:
            uk = _unsaved_key(doc)
            if uk in MEMORY:
                snap = dict(MEMORY.pop(uk))
                snap['doc_id'] = core.doc_id(doc)
                MEMORY[k] = snap
                return snap
            return None
    snap = core.load_json(path)
    if not _valid_snapshot(snap, doc):
        return None
    MEMORY[k] = snap
    return snap


def save_snapshot(doc, snap):
    data = dict(snap)
    data.setdefault('doc_id', core.doc_id(doc))
    if _has_data_file(doc):
        core.save_json(state_file(doc), data)
        MEMORY.pop(_unsaved_key(doc), None)
    MEMORY[_doc_key(doc)] = data


def clear_snapshot(doc):
    MEMORY.pop(_doc_key(doc), None)
    MEMORY.pop(_unsaved_key(doc), None)
    if _has_data_file(doc):
        for p in (state_file(doc), _legacy_state_file(doc)):
            try:
                os.remove(p)
            except OSError:
                pass


def legacy_attribute(design):
    return design.attributes.itemByName(LEGACY_ATTR_GROUP, LEGACY_ATTR_NAME)


def isolation_state(design):
    """'legacy', 'snapshot' or None. Cheap enough for documentActivated: no traversal."""
    if legacy_attribute(design):
        return 'legacy'
    doc = design.parentDocument
    if _doc_key(doc) in MEMORY or _unsaved_key(doc) in MEMORY:
        return 'snapshot'
    if _has_data_file(doc) and (os.path.exists(state_file(doc)) or os.path.exists(_legacy_state_file(doc))):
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
        targets.setdefault(node, set()).add(core.body_key(b))
        for o in core.ancestors(occ):
            nodes.setdefault(o.fullPathName, o)

    if report['targets'] == 0:
        return [], report

    changes = []
    for path, occ in nodes.items():
        if occ is not None and not st.occ(occ, path):
            changes.append(vis.change('occ', path, occ, True))

    seen = set()
    for path, occ in nodes.items():
        comp = occ.component if occ else root
        try:
            bodies = list(occ.bRepBodies if occ else root.bRepBodies)
        except Exception:
            continue
        ck = _comp_key(comp)
        if not bodies or ck in seen:
            continue
        seen.add(ck)
        mine = targets.get(path, set())
        folder_on = st.folder(comp, path)
        if not (allow_linked or own.owned(comp)):
            if mine and not folder_on:
                report['hidden_linked'].append(path)
            elif folder_on and any(core.body_key(b) not in mine and st.body(b, path) for b in bodies):
                report['mixed_linked'].append(path)
            continue
        if not mine:
            if folder_on:
                changes.append(vis.change('folder', path, comp, False))
            continue
        if not folder_on:
            changes.append(vis.change('folder', path, comp, True))
        for b in bodies:
            want = core.body_key(b) in mine
            if st.body(b, path) != want:
                tok = getattr(core.native(b), 'entityToken', None) or None
                changes.append(vis.change('body', path, b, want, b.name, token=tok))

    for path, occ in nodes.items():
        try:
            kids = list(root.occurrences if occ is None else occ.childOccurrences)
        except Exception:
            continue
        parent_owned = occ is None or own.owned(occ.component)
        for c in kids:
            try:
                p = c.fullPathName
                if p not in nodes and st.occ(c, p):
                    changes.append(vis.change('occ', p, c, False))
                    if not parent_owned:
                        report['nested_linked_occ'] += 1
            except Exception:
                continue
    return changes, report


def _body_snapshot_row(c):
    tok = c.get('token')
    if isinstance(tok, str) and tok:
        return [c['path'], c['name'], not c['want'], tok]
    return [c['path'], c['name'], not c['want']]


def snapshot(design, changes, report):
    doc = design.parentDocument
    return {
        'schema': SCHEMA, 'doc': core.doc_name(doc), 'doc_id': core.doc_id(doc),
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'occ': [[c['path'], not c['want']] for c in changes if c['kind'] == 'occ'],
        'body': [_body_snapshot_row(c) for c in changes if c['kind'] == 'body'],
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


def _ensure_visible_ancestors(changes, occ_by_path):
    """For any pending write whose target currently differs from want and sits under a hidden
    ancestor not already being turned ON, temporarily turn that ancestor ON before the child
    write and back OFF afterwards so Fusion applies the child write reliably."""
    turning_on = {c['path'] for c in changes if c['kind'] == 'occ' and c['want']}
    turning_off = {c['path'] for c in changes if c['kind'] == 'occ' and not c['want']}
    temp = collections.OrderedDict()
    for c in changes:
        e = c['entity']
        try:
            needs_write = (e.isBodiesFolderLightBulbOn != c['want'] if c['kind'] == 'folder'
                           else e.isLightBulbOn != c['want'])
        except Exception:
            needs_write = False
        if not needs_write:
            continue
        path = c['path']
        if not path:
            continue
        occ = occ_by_path.get(path)
        if occ is None:
            continue
        anc = occ.assemblyContext if c['kind'] == 'occ' else occ
        while anc is not None:
            try:
                ap = anc.fullPathName
                if ap not in turning_on and not anc.isLightBulbOn:
                    temp.setdefault(ap, anc)
                anc = anc.assemblyContext
            except Exception:
                break
    extra = []
    for ap, anc in temp.items():
        extra.append(vis.change('occ', ap, anc, True))
        if ap not in turning_off:
            extra.append(vis.change('occ', ap, anc, False))
    return changes + extra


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
    token_cache = {}
    for row in snap.get('body', []):
        node, name, old = row[0], row[1], row[2]
        tok = row[3] if len(row) >= 4 else None
        holder = root if node == '' else by.get(node)
        b = None
        if holder is not None:
            if tok:
                by_tok = token_cache.get(node)
                if by_tok is None:
                    by_tok = {}
                    try:
                        for cand in holder.bRepBodies:
                            ctok = getattr(core.native(cand), 'entityToken', None)
                            if ctok:
                                by_tok[ctok] = cand
                    except Exception:
                        pass
                    token_cache[node] = by_tok
                b = by_tok.get(tok)
            if b is None:
                try:
                    b = holder.bRepBodies.itemByName(name)
                except Exception:
                    b = None
        if b is None:
            missing += 1
        else:
            changes.append(vis.change('body', node, b, old, name, token=tok))
    for node, old in snap.get('folder', []):
        comp = root if node == '' else (by[node].component if node in by else None)
        if comp is None:
            missing += 1
        else:
            changes.append(vis.change('folder', node, comp, old))
    return _ensure_visible_ancestors(changes, by), missing


def legacy_state(design):
    a = legacy_attribute(design)
    if not a:
        return None
    try:
        state = json.loads(a.value)
    except (ValueError, TypeError):
        return None
    if not isinstance(state, dict):
        return None
    for k in ('occ', 'body', 'folder'):
        if k in state and not isinstance(state[k], dict):
            return None
    return state


def legacy_changes(design, state):
    """Changes back to a legacy (v1, full visibility) snapshot, for values that differ now."""
    occ_s, body_s, folder_s = state.get('occ', {}), state.get('body', {}), state.get('folder', {})
    root = design.rootComponent
    changes, seen_comp, seen_body, errors = [], set(), set(), 0
    occ_by_path = {}

    def comp_changes(comp, path, bodies, prefix):
        ck = _comp_key(comp)
        if ck not in seen_comp:
            seen_comp.add(ck)
            if comp.name in folder_s and comp.isBodiesFolderLightBulbOn != folder_s[comp.name]:
                changes.append(vis.change('folder', path, comp, folder_s[comp.name]))
        for b in bodies:
            k = '{}|{}'.format(prefix, b.name)
            bk = core.body_key(b)
            if k in body_s and bk not in seen_body and b.isLightBulbOn != body_s[k]:
                seen_body.add(bk)
                changes.append(vis.change('body', path, b, body_s[k], b.name))

    comp_changes(root, '', list(root.bRepBodies), 'ROOT')
    broken = []
    for o in core.all_occurrences(root, broken):
        try:
            p = o.fullPathName
            occ_by_path[p] = o
            if p in occ_s and o.isLightBulbOn != occ_s[p]:
                changes.append(vis.change('occ', p, o, occ_s[p]))
            comp_changes(o.component, p, list(o.bRepBodies), p)
        except Exception:
            errors += 1
    return _ensure_visible_ancestors(changes, occ_by_path), errors + len(broken)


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
    cmd, handlers = ui.begin_command(args, on_destroy=sync)
    if cmd is None:
        return
    ui.auto_execute(cmd)
    ui.on(cmd.execute, ui.Event, execute, handlers)


def execute(_args):
    des = ui.need_design()
    if not des:
        return
    doc = des.parentDocument
    my_tab = core.tab_id(doc)
    with ui.busy_guard():
        before = core.modified_docs(ui.APP)
        mode = isolation_state(des)
        if mode == 'legacy':
            lines, isolated = _restore_legacy(des)
        elif mode == 'snapshot':
            snap = load_snapshot(doc)
            if snap is None:
                clear_snapshot(doc)
                lines, isolated = ['The saved isolation state could not be read and was discarded: {}'.format(
                    state_file(doc))], False
            else:
                lines, isolated = _restore(des, snap)
        else:
            lines, isolated = _isolate(des)
        after = core.modified_docs(ui.APP)
        dirty = sorted(name for tid, name in after.items() if tid not in before and tid != my_tab)
        if dirty:
            lines.append('Now also marked modified (unsaved): ' + ', '.join(dirty))
    ui.set_checked(COMMAND.id, isolated)
    vp = getattr(ui.APP, 'activeViewport', None)
    if vp:
        vp.refresh()
    log.palette(lines)


def _isolate(des):
    t = log.Timer('Isolate Prints')
    scan = core.Scan(des, ui.CFG, include_placeholders=False)
    t.lap('scan')
    changes, rep = plan_isolate(des, ui.CFG, scan.printed)
    t.lap('plan')
    if rep['targets'] == 0:
        if rep['skipped_hidden']:
            msg = ('Isolate: no visible printed bodies to isolate ({} hidden printed body instance(s) '
                   'skipped; visibility unchanged).').format(rep['skipped_hidden'])
        else:
            msg = 'Isolate: no printed bodies found; visibility unchanged.'
        lines = [msg]
        if scan.errors:
            lines.append(scan.error_text())
        lines.append(t.summary())
        return lines, False
    if not changes:
        return ['Isolate: nothing to change ({} printed body instance(s) found).'.format(len(scan.printed))], False
    save_snapshot(des.parentDocument, snapshot(des, changes, rep))
    t.lap('snapshot')
    try:
        writes, done = ui.run_changes(changes, 'Isolating')
    except Exception:
        clear_snapshot(des.parentDocument)
        raise
    t.lap('write')
    failed = [c for c in changes if c.get('failed')]
    if writes == 0:
        clear_snapshot(des.parentDocument)
        lines = ['Isolate: no visibility changes took effect ({} failed); snapshot discarded.'.format(len(failed))]
        if scan.errors:
            lines.append(scan.error_text())
        lines.append(t.summary())
        return lines, False
    lines = ['Isolated {} printed body instance(s): {} light bulb write(s) ({}).{}'.format(
        rep['targets'], writes, vis.counts(changes), '' if done else ' CANCELLED part-way; click again to restore.')]
    if failed:
        lines.append('{} light bulb write(s) failed to apply.'.format(len(failed)))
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
    failed = [c for c in changes if c.get('failed')]
    if failed:
        lines = ['Restore incomplete: {} write(s) succeeded, {} failed (snapshot kept; click again to retry).'.format(
            writes, len(failed))]
        if missing:
            lines.append('{} recorded item(s) no longer exist (renamed or deleted) and were skipped.'.format(missing))
        return lines + [t.summary()], True
    clear_snapshot(des.parentDocument)
    lines = ['Visibility restored: {} light bulb write(s) of {} recorded change(s).'.format(writes, len(changes))]
    if missing:
        lines.append('{} recorded item(s) no longer exist (renamed or deleted) and were skipped.'.format(missing))
    return lines + [t.summary()], False


def _restore_legacy(des):
    t = log.Timer('Restore legacy isolation')
    attr = legacy_attribute(des)
    state = legacy_state(des)
    t.lap('read attribute')
    if state is None:
        if attr:
            try:
                attr.deleteMe()
            except Exception:
                pass
        clear_snapshot(des.parentDocument)
        return ['The old in-design isolation attribute could not be read and was discarded.', t.summary()], False
    changes, errors = legacy_changes(des, state)
    t.lap('compare')
    writes, done = ui.run_changes(changes, 'Restoring')
    t.lap('write')
    if not done:
        return ['Restore CANCELLED part-way ({} write(s)); the old snapshot is kept, click again to finish.'.format(
            writes), t.summary()], True
    failed = [c for c in changes if c.get('failed')]
    if failed:
        lines = ['Restore from old snapshot incomplete: {} write(s) succeeded, {} failed '
                 '(old snapshot kept; click again to retry).'.format(writes, len(failed))]
        if errors:
            lines.append('{} item(s) could not be read and were skipped.'.format(errors))
        return lines + [t.summary()], True
    attr.deleteMe()
    clear_snapshot(des.parentDocument)
    lines = ['Visibility restored from the old in-design snapshot ({} write(s): {}); the snapshot attribute '
             'was removed from the design.'.format(writes, vis.counts(changes))]
    if errors:
        lines.append('{} item(s) could not be read and were skipped.'.format(errors))
    return lines + [t.summary()], False

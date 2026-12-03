"""Export Prints (3MF): one 3MF per unique printed body, optionally handed to a print utility in one go."""

import collections
import html
import os
import re
import shutil
import subprocess
import sys
import tempfile

import adsk.core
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
    'printPrep_export3mf', 'Export Prints (3MF)', False,
    'Export one 3MF per printed body to a folder you choose, optionally handing them all to your print utility.\n'
    'Writes files only; never saves the design.', True, None)

STATE_EXPORT_KEYS = ('last_folder', 'mesh_refinement', 'send_to_print_utility', 'print_utility')
GENERIC = re.compile(r'^Body\d+$')


def export_settings(cfg, state):
    """Last-used export values (state.json) over the defaults in config.json. A schema-1 config kept
    the last-used values itself, so they still act as the defaults until the first export."""
    ex = dict(cfg['export'])
    ex.update({k: v for k, v in state.get('export', {}).items() if k in STATE_EXPORT_KEYS})
    return ex


def safe(s):
    return re.sub(r'[^\w\- ()]+', '_', s).strip()


def export_items(design, scan):
    """One (occ, body proxy, filename stem, visible) per unique printed native body."""
    seen, used, out = set(), set(), []
    for occ, b in scan.printed:
        k = core.body_key(b)
        if k in seen:
            continue
        seen.add(k)
        comp = occ.component.name if occ else design.rootComponent.name
        stem = safe(comp if GENERIC.match(b.name) else '{} - {}'.format(comp, b.name))
        base, n = stem, 2
        while stem.lower() in used:
            stem = '{} {}'.format(base, n)
            n += 1
        used.add(stem.lower())
        out.append((occ, b, stem, bool(b.isVisible)))
    return out


def refinement(name):
    M = adsk.fusion.MeshRefinementSettings
    return {'Low': M.MeshRefinementLow, 'Medium': M.MeshRefinementMedium,
            'High': M.MeshRefinementHigh}.get(name, M.MeshRefinementHigh)


_utilities = []


def print_utilities(design, body):
    """From options on one body: options on the whole root assembly are needlessly expensive."""
    if not _utilities and body is not None:
        try:
            o = design.exportManager.createC3MFExportOptions(
                body, os.path.join(tempfile.gettempdir(), 'print_prep_probe.3mf'))
            _utilities[:] = list(o.availablePrintUtilities) if o else []
        except Exception:
            pass
    return list(_utilities)


def can_hand_off(util):
    return bool(util) and (sys.platform == 'darwin' or os.path.isfile(util))


def hand_off(util, files):
    """Open all files in the print utility with a single launch. Returns an error text or ''."""
    if not files:
        return ''
    try:
        if os.path.isfile(util) and not util.endswith('.app'):
            subprocess.Popen([util] + files, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return ''
        r = subprocess.run(['open', '-a', util] + files, capture_output=True, text=True, timeout=30)
        return '' if r.returncode == 0 else (r.stderr.strip() or 'open exited with {}'.format(r.returncode))
    except (OSError, subprocess.SubprocessError) as e:
        return str(e)


def _options(em, geom, path, mesh, util):
    o = em.createC3MFExportOptions(geom, path)
    if o is None:
        return None
    o.meshRefinement = refinement(mesh)
    if util:
        o.printUtility = util
        o.sendToPrintUtility = True
    return o


def _match(files, base, body_name):
    want = safe(body_name).lower()
    for f in files:
        rest = os.path.splitext(f)[0][len(base):].strip(' _-').lower()
        if rest == want or rest == body_name.lower():
            return f
    hits = [f for f in files if body_name.lower() in f.lower()]
    return hits[0] if len(hits) == 1 else None


def export_3mf(design, items, folder, mesh, send_util=None, progress=None):
    """Body first; fall back to the parent occurrence with isOneFilePerBody.
    send_util: let Fusion send each body file to that utility (used when a single hand-off isn't possible).
    Returns report lines, counts and the written paths."""
    em = design.exportManager
    cache = {}
    tmp_root = tempfile.mkdtemp(prefix='printprep3mf_')
    n = collections.Counter()
    lines, written = [], []
    try:
        for i, (occ, b, stem) in enumerate(items):
            if progress and progress(i, stem) is False:
                lines.append('  cancelled after {} of {}'.format(i, len(items)))
                n['cancelled'] = 1
                break
            path = os.path.join(folder, stem + '.3mf')
            how = None
            try:
                o = _options(em, b, path, mesh, send_util)
                if o and em.execute(o) and os.path.exists(path):
                    how = 'body'
            except Exception:
                pass
            if not how:
                ok = cache.get(core.path_of(occ))
                if ok is None:
                    d = tempfile.mkdtemp(dir=tmp_root)
                    base = 'occ'
                    try:
                        o = _options(em, occ or design.rootComponent, os.path.join(d, base + '.3mf'), mesh, None)
                        o.isOneFilePerBody = True
                        em.execute(o)
                    except Exception as e:
                        lines.append('  occurrence export failed for {}: {}'.format(stem, e))
                    ok = (d, base, sorted(os.listdir(d)))
                    cache[core.path_of(occ)] = ok
                d, base, files = ok
                f = _match(files, base, b.name)
                if f:
                    shutil.copyfile(os.path.join(d, f), path)
                    how = 'occurrence'
            n[how or 'failed'] += 1
            if how:
                written.append(path)
            lines.append('  [{}] {}'.format(how or 'FAILED', stem))
    finally:
        shutil.rmtree(tmp_root, ignore_errors=True)
    return lines, n, written


# ---------------------------------------------------------------- command

def created(args):
    cmd = ui.new_command(args)
    if ui.busy(cmd):
        return
    des = ui.need_design()
    if not des:
        ui.auto_execute(cmd)
        return
    cmd.isExecutedWhenPreEmpted = False
    ex = export_settings(ui.CFG, ui.ST)
    t = log.Timer('Export dialog')
    scan = core.Scan(des, ui.CFG)
    items = export_items(des, scan)
    utils = print_utilities(des, items[0][1] if items else None)
    t.lap('scan')
    log.info(t.summary())
    n_vis = sum(1 for it in items if it[3])
    inputs = cmd.commandInputs
    inputs.addTextBoxCommandInput('pp_info', 'Bodies', '{} unique printed bodies ({} visible).<br>Last folder: {}'.format(
        len(items), n_vis, html.escape(ex['last_folder'] or '(none)')), 2, True)
    inputs.addBoolValueInput('pp_visible', 'Only visible bodies', True, '', True)
    mesh = inputs.addDropDownCommandInput('pp_mesh', 'Mesh refinement',
                                          adsk.core.DropDownStyles.TextListDropDownStyle)
    for m in ('Low', 'Medium', 'High'):
        mesh.listItems.add(m, m == ex['mesh_refinement'])
    send = inputs.addBoolValueInput('pp_send', 'Send to print utility', True, '',
                                    bool(utils) and ex['send_to_print_utility'])
    send.isEnabled = bool(utils)
    send.tooltip = 'After all files are written, they are handed to the print utility in one go.'
    util = inputs.addDropDownCommandInput('pp_util', 'Print utility', adsk.core.DropDownStyles.TextListDropDownStyle)
    for u in utils:
        util.listItems.add(u, u == ex['print_utility'])
    if utils and not util.selectedItem:
        util.listItems.item(0).isSelected = True
    util.isEnabled = send.value

    def changed(a):
        if a.input.id == 'pp_send':
            util.isEnabled = a.input.value
    ui.on(cmd.inputChanged, ui.Changed, changed)
    ui.on(cmd.execute, ui.Event, lambda a: execute(a, items))


def execute(args, items):
    inputs = args.command.commandInputs
    des = ui.active_design()
    ex = export_settings(ui.CFG, ui.ST)
    dlg = ui.UI.createFolderDialog()
    dlg.title = 'Folder for printed 3MF files'
    if ex['last_folder'] and os.path.isdir(ex['last_folder']):
        dlg.initialDirectory = ex['last_folder']
    if dlg.showDialog() != adsk.core.DialogResults.DialogOK:
        return
    folder = dlg.folder
    send = inputs.itemById('pp_send').value
    util_in = inputs.itemById('pp_util')
    util = util_in.selectedItem.name if send and util_in.selectedItem else None
    mesh_name = inputs.itemById('pp_mesh').selectedItem.name
    ui.ST.setdefault('export', {}).update({'last_folder': folder, 'mesh_refinement': mesh_name,
                                           'send_to_print_utility': send})
    if util:
        ui.ST['export']['print_utility'] = util
    core.save_json(core.data_dir('state.json'), ui.ST)

    visible_only = inputs.itemById('pp_visible').value
    todo = [(o, b, s) for o, b, s, v in items if b.isValid and (v or not visible_only)]
    single = bool(util) and can_hand_off(util)
    t = log.Timer('Export Prints (3MF)')
    ui.STATE['busy'] = True
    prog = ui.progress_dialog('Exporting', len(todo))
    try:
        lines, n, files = export_3mf(des, todo, folder, mesh_name, None if single or not util else util,
                                     ui.ticker(prog, 'Exporting'))
    finally:
        prog.hide()
        ui.STATE['busy'] = False
    t.lap('export')
    head = ['{} file(s) to {}'.format(n['body'] + n['occurrence'], folder),
            '{} via body geometry, {} via occurrence fallback (isOneFilePerBody), {} failed{}'.format(
                n['body'], n['occurrence'], n['failed'], ', cancelled' if n['cancelled'] else '')]
    if util and single and files and not n['cancelled']:
        err = hand_off(util, files)
        head.append('Handed {} file(s) to {} in one go.'.format(len(files), util) if not err
                    else 'Could not open the files in {}: {}'.format(util, err))
    elif util and not single:
        head.append('Each body file was sent to {} by Fusion (single hand-off needs macOS or an executable '
                    'path).'.format(util))
        if n['occurrence']:
            head.append('Occurrence-fallback files were not sent to {}.'.format(util))
    t.lap('hand-off')
    head.append(t.summary())
    log.palette(head + lines)
    ui.UI.messageBox('\n'.join(head + [''] + lines[:40] + (['...'] if len(lines) > 40 else [])), ui.TITLE)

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
VALID_MESH = ('Low', 'Medium', 'High')
GENERIC = re.compile(r'^Body\d+$')
_WIN_RESERVED = frozenset(
    {'CON', 'PRN', 'AUX', 'NUL'}
    | {'COM{}'.format(i) for i in range(1, 10)}
    | {'LPT{}'.format(i) for i in range(1, 10)}
)
MAX_STEM = 120


def export_settings(cfg, state):
    """Last-used export values (state.json) over the defaults in config.json. A schema-1 config kept
    the last-used values itself, so they still act as the defaults until the first export."""
    defaults = core.DEFAULTS['export']
    ex = dict(defaults)
    cfg_ex = cfg.get('export') if isinstance(cfg, dict) else None
    if isinstance(cfg_ex, dict):
        ex.update(cfg_ex)
    st_ex = state.get('export') if isinstance(state, dict) else None
    if isinstance(st_ex, dict):
        ex.update({k: v for k, v in st_ex.items() if k in STATE_EXPORT_KEYS})
    if not isinstance(ex.get('last_folder'), str):
        ex['last_folder'] = defaults['last_folder']
    if ex.get('mesh_refinement') not in VALID_MESH:
        ex['mesh_refinement'] = defaults['mesh_refinement']
    if not isinstance(ex.get('send_to_print_utility'), bool):
        ex['send_to_print_utility'] = defaults['send_to_print_utility']
    if not isinstance(ex.get('print_utility'), str):
        ex['print_utility'] = defaults['print_utility']
    return ex


def safe(s):
    cleaned = re.sub(r'[^\w\- ()]+', '_', str(s or '')).strip(' .')
    if not cleaned or not cleaned.strip(' _-'):
        cleaned = 'body'
    if len(cleaned) > MAX_STEM:
        cleaned = cleaned[:MAX_STEM].rstrip(' .') or 'body'
    if cleaned.upper() in _WIN_RESERVED:
        cleaned = cleaned + '_'
    return cleaned


def export_groups(design, scan):
    """One (preferred occ, preferred body proxy, filename stem, visible, all proxies) per unique
    printed native body. Prefers a visible proxy so a hidden earlier instance never omits a visible body."""
    grouped = collections.OrderedDict()
    for occ, b in scan.printed:
        k = core.body_key(b)
        grouped.setdefault(k, []).append((occ, b))
    used, out = set(), []
    for proxies in grouped.values():
        chosen = None
        for o, p in proxies:
            if bool(p.isVisible):
                chosen = (o, p)
                break
        visible = chosen is not None
        occ, b = chosen if visible else proxies[0]
        comp = occ.component.name if occ else design.rootComponent.name
        stem = safe(comp if GENERIC.match(b.name) else '{} - {}'.format(comp, b.name))
        base, n = stem, 2
        while stem.lower() in used:
            stem = '{} {}'.format(base, n)
            n += 1
        used.add(stem.lower())
        out.append((occ, b, stem, visible, proxies))
    return out


def export_items(design, scan):
    """One (occ, body proxy, filename stem, visible) per unique printed native body."""
    return [(o, b, s, v) for o, b, s, v, _ in export_groups(design, scan)]


def refinement(name):
    M = adsk.fusion.MeshRefinementSettings
    return {'Low': M.MeshRefinementLow, 'Medium': M.MeshRefinementMedium,
            'High': M.MeshRefinementHigh}.get(name, M.MeshRefinementHigh)


_utilities = []


def print_utilities(design, candidates=None):
    """Probe available print utilities from up to the first 3 candidate bodies/occurrences, falling
    back to rootComponent. Stops immediately once createC3MFExportOptions returns a non-None options
    object (availablePrintUtilities is app-wide). Never caches an empty list permanently."""
    if _utilities:
        return list(_utilities)
    probes = []
    if candidates is not None:
        if isinstance(candidates, (list, tuple)):
            for c in candidates:
                if len(probes) >= 3:
                    break
                if isinstance(c, (list, tuple)) and len(c) >= 2:
                    if c[1] is not None:
                        probes.append(c[1])
                    if len(probes) < 3 and c[0] is not None:
                        probes.append(c[0])
                elif c is not None:
                    probes.append(c)
        else:
            probes.append(candidates)
    if design is not None and getattr(design, 'rootComponent', None) is not None:
        probes.append(design.rootComponent)
    tmp = os.path.join(tempfile.gettempdir(), 'print_prep_probe.3mf')
    for geom in probes:
        if geom is None:
            continue
        try:
            o = design.exportManager.createC3MFExportOptions(geom, tmp)
        except Exception:
            continue
        if o is None:
            continue
        try:
            found = list(o.availablePrintUtilities)
        except Exception:
            found = []
        if found:
            _utilities[:] = found
        return found
    return []


def can_hand_off(util):
    if not util:
        return False
    if sys.platform == 'darwin':
        return util.strip().lower() != 'custom'
    return os.path.isfile(util)


def _argv_chunks(util, files, limit=28000):
    batch, size = [], len(util) + 4
    for f in files:
        need = len(f) + 3
        if batch and size + need > limit:
            yield batch
            batch, size = [], len(util) + 4
        batch.append(f)
        size += need
    if batch:
        yield batch


def hand_off(util, files):
    """Open all files in the print utility with a single launch (chunking argv on Windows if very long).
    Uses a non-blocking launch with a brief check on macOS so Fusion's UI thread never stalls.
    Returns an error text or ''."""
    if not files:
        return ''
    try:
        if os.path.isfile(util) and not util.endswith('.app'):
            chunks = list(_argv_chunks(util, files)) if sys.platform == 'win32' else [list(files)]
            for chunk in chunks:
                subprocess.Popen([util] + chunk, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return ''
        proc = subprocess.Popen(['open', '-a', util] + list(files),
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        try:
            _, err = proc.communicate(timeout=2.0)
        except subprocess.TimeoutExpired:
            # LaunchServices is still handing off to the slicer; let it finish without freezing Fusion.
            if proc.stderr is not None:
                try:
                    proc.stderr.close()
                except OSError:
                    pass
            return ''
        return '' if proc.returncode == 0 else ((err or '').strip() or 'open exited with {}'.format(proc.returncode))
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


def _match(files, base, body_name, single_body=False):
    mf_files = [f for f in files if f.lower().endswith('.3mf')]
    if not mf_files:
        return None
    bare = base + '.3mf'
    if single_body and len(mf_files) == 1 and mf_files[0].lower() == bare.lower():
        return mf_files[0]
    wants = {w for w in (safe(body_name).lower(), (body_name or '').strip().lower()) if w}
    if not wants:
        return None
    base_low = base.lower()
    suffix_hits = []
    for f in mf_files:
        stem = os.path.splitext(f)[0]
        rest = stem[len(base):] if stem.lower().startswith(base_low) else stem
        rest = rest.strip(' _-').lower()
        if not rest:
            continue
        if rest in wants:
            return f
        if any(rest.endswith(sep + w) for w in wants for sep in ('_', '-', ' ')):
            suffix_hits.append(f)
    return suffix_hits[0] if len(suffix_hits) == 1 else None


def _is_single_body_occ(design, occ):
    try:
        return (occ.bRepBodies.count if occ is not None else design.rootComponent.bRepBodies.count) == 1
    except Exception:
        return False


def export_3mf(design, items, folder, mesh, send_util=None, progress=None):
    """Body first (into a fresh temp file, verified non-empty, then copied to folder); fall back to
    the parent occurrence with isOneFilePerBody.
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
            copy_err = None
            if send_util:
                backup_path = None
                tmp_dir = tempfile.mkdtemp(dir=tmp_root)
                if os.path.exists(path):
                    try:
                        backup_path = os.path.join(tmp_dir, 'backup.3mf')
                        shutil.copyfile(path, backup_path)
                        os.remove(path)
                    except OSError as e:
                        copy_err = str(e)
                        backup_path = None
                if not copy_err:
                    try:
                        o = _options(em, b, path, mesh, send_util)
                        if o and em.execute(o) and os.path.isfile(path) and os.path.getsize(path) > 0:
                            how = 'body'
                    except Exception:
                        pass
                    if not how:
                        if os.path.isfile(path):
                            try:
                                os.remove(path)
                            except OSError:
                                pass
                        if backup_path and os.path.isfile(backup_path):
                            try:
                                shutil.copyfile(backup_path, path)
                            except OSError:
                                pass
            else:
                try:
                    tmp_dir = tempfile.mkdtemp(dir=tmp_root)
                    tmp_path = os.path.join(tmp_dir, stem + '.3mf')
                    o = _options(em, b, tmp_path, mesh, None)
                    if o and em.execute(o) and os.path.isfile(tmp_path) and os.path.getsize(tmp_path) > 0:
                        try:
                            shutil.copyfile(tmp_path, path)
                            how = 'body'
                        except OSError as e:
                            copy_err = str(e)
                except Exception:
                    pass
            if not how and not copy_err:
                ok = cache.get(core.path_of(occ))
                if ok is None:
                    d = tempfile.mkdtemp(dir=tmp_root)
                    base = 'occ'
                    try:
                        o = _options(em, occ or design.rootComponent, os.path.join(d, base + '.3mf'), mesh, None)
                        if o:
                            o.isOneFilePerBody = True
                            em.execute(o)
                    except Exception as e:
                        lines.append('  occurrence export failed for {}: {}'.format(stem, e))
                    ok = (d, base, sorted(os.listdir(d)))
                    cache[core.path_of(occ)] = ok
                d, base, files = ok
                f = _match(files, base, b.name, single_body=_is_single_body_occ(design, occ))
                if f:
                    src = os.path.join(d, f)
                    if os.path.isfile(src) and os.path.getsize(src) > 0:
                        try:
                            shutil.copyfile(src, path)
                            how = 'occurrence'
                        except OSError as e:
                            copy_err = str(e)
            n[how or 'failed'] += 1
            if how:
                written.append(path)
                lines.append('  [{}] {}'.format(how, stem))
            elif copy_err:
                lines.append('  [FAILED] {}: {}'.format(stem, copy_err))
            else:
                lines.append('  [FAILED] {}'.format(stem))
    finally:
        shutil.rmtree(tmp_root, ignore_errors=True)
    return lines, n, written


def _folder_writable(folder):
    try:
        with tempfile.NamedTemporaryFile(dir=folder, prefix='.pp_write_test_', delete=True):
            return True, ''
    except OSError as e:
        return False, str(e)


# ---------------------------------------------------------------- command

def created(args):
    cmd, handlers = ui.begin_command(args)
    if cmd is None:
        return
    des = ui.need_design()
    if not des:
        ui.auto_execute(cmd)
        return
    cmd.isExecutedWhenPreEmpted = False
    ex = export_settings(ui.CFG, ui.ST)
    t = log.Timer('Export dialog')
    scan = core.Scan(des, ui.CFG, include_placeholders=False)
    groups = export_groups(des, scan)
    utils = print_utilities(des, groups)
    t.lap('scan')
    log.info(t.summary())
    n_vis = sum(1 for it in groups if it[3])
    info_lines = [
        '{} unique printed bodies ({} visible).'.format(len(groups), n_vis),
        'Last folder: {}'.format(ex['last_folder'] or '(none)'),
    ]
    if scan.errors:
        info_lines.append(scan.error_text())
    inputs = cmd.commandInputs
    inputs.addTextBoxCommandInput('pp_info', 'Bodies',
                                  '<br>'.join(html.escape(s) for s in info_lines),
                                  3 if scan.errors else 2, True)
    inputs.addBoolValueInput('pp_visible', 'Only visible bodies', True, '', True)
    mesh = inputs.addDropDownCommandInput('pp_mesh', 'Mesh refinement',
                                          adsk.core.DropDownStyles.TextListDropDownStyle)
    for m in VALID_MESH:
        mesh.listItems.add(m, m == ex['mesh_refinement'])
    if not mesh.selectedItem:
        mesh.listItems.item(len(VALID_MESH) - 1).isSelected = True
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

    expected_doc_id = core.doc_id(des.parentDocument)
    expected_tab_id = core.tab_id(des.parentDocument)
    ui.on(cmd.inputChanged, ui.Changed, changed, handlers)
    ui.on(cmd.execute, ui.Event, lambda a: execute(a, groups, expected_doc_id, expected_tab_id), handlers)


def _select_todo(items, visible_only):
    todo = []
    for it in items:
        if len(it) >= 5:
            _o, _b, stem, _v, proxies = it[:5]
            valid = [(po, pb) for po, pb in proxies if pb.isValid]
            if not valid:
                continue
            vis_proxies = [(po, pb) for po, pb in valid if pb.isVisible]
            if visible_only and not vis_proxies:
                continue
            chosen_o, chosen_b = vis_proxies[0] if vis_proxies else valid[0]
            todo.append((chosen_o, chosen_b, stem))
        else:
            o, b, stem, v = it
            if b.isValid and ((b.isVisible if hasattr(b, 'isVisible') else v) or not visible_only):
                todo.append((o, b, stem))
    return todo


def execute(args, items, expected_doc_id=None, expected_tab_id=None):
    inputs = args.command.commandInputs
    des = ui.active_design()
    if not des:
        ui.UI.messageBox('The active document changed before export started; please re-run Export Prints (3MF).',
                         ui.TITLE)
        return
    doc = des.parentDocument
    if (expected_tab_id and core.tab_id(doc) != expected_tab_id) or (
            expected_doc_id and not expected_tab_id and core.doc_id(doc) != expected_doc_id):
        ui.UI.messageBox('The active document changed before export started; please re-run Export Prints (3MF).',
                         ui.TITLE)
        return
    visible_only = inputs.itemById('pp_visible').value
    todo = _select_todo(items, visible_only)
    if not todo:
        ui.UI.messageBox('No matching printed bodies to export.', ui.TITLE)
        return
    ex = export_settings(ui.CFG, ui.ST)
    dlg = ui.UI.createFolderDialog()
    dlg.title = 'Folder for printed 3MF files'
    if ex['last_folder'] and os.path.isdir(ex['last_folder']):
        dlg.initialDirectory = ex['last_folder']
    if dlg.showDialog() != adsk.core.DialogResults.DialogOK:
        return
    folder = dlg.folder
    ok_write, write_err = _folder_writable(folder)
    if not ok_write:
        ui.UI.messageBox('Cannot write to folder {}:\n{}'.format(folder, write_err), ui.TITLE)
        return
    send = inputs.itemById('pp_send').value
    util_in = inputs.itemById('pp_util')
    util = util_in.selectedItem.name if send and util_in.selectedItem else None
    mesh_in = inputs.itemById('pp_mesh')
    mesh_name = mesh_in.selectedItem.name if mesh_in.selectedItem else 'High'
    ui.ST.setdefault('export', {}).update({'last_folder': folder, 'mesh_refinement': mesh_name,
                                           'send_to_print_utility': send})
    if util:
        ui.ST['export']['print_utility'] = util
    try:
        core.save_json(core.data_dir('state.json'), ui.ST)
    except OSError as e:
        log.warning('failed to save export settings: {}'.format(e))

    single = bool(util) and can_hand_off(util)
    t = log.Timer('Export Prints (3MF)')
    with ui.busy_guard():
        prog = ui.progress_dialog('Exporting', len(todo))
        try:
            lines, n, files = export_3mf(des, todo, folder, mesh_name, None if single or not util else util,
                                         ui.ticker(prog, 'Exporting'))
        finally:
            ui.safe_hide(prog)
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

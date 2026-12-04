"""Print Prep Tools add-in entry point: builds the toolbar panel from the features enabled in config.json."""

import importlib
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
try:
    from . import pp_log as log
    from . import pp_core as core
    from . import pp_visibility as vis
    from . import pp_ui as ui
    from . import feature_isolate, feature_placeholders, feature_paint_white, feature_export_3mf, \
        feature_mirror_check
    from . import pp_selftest as selftest
except ImportError:
    sys.path.insert(0, HERE)
    import pp_log as log
    import pp_core as core
    import pp_visibility as vis
    import pp_ui as ui
    import feature_isolate
    import feature_placeholders
    import feature_paint_white
    import feature_export_3mf
    import feature_mirror_check
    import pp_selftest as selftest

CFG_PATH = os.path.join(HERE, 'config.json')
WS_ID = 'FusionSolidEnvironment'
TAB_ID = 'SolidTab'
PANEL_ID = 'printPrep_panel'
FALLBACK_PANEL_ID = 'SolidScriptsAddinsPanel'

# Panel order: view toggles | print prep | checks. Keys are the switches under "features" in config.json.
FEATURES = [
    ('isolate_prints', feature_isolate),
    ('placeholders', feature_placeholders),
    ('paint_white', feature_paint_white),
    ('export_3mf', feature_export_3mf),
    ('mirror_check', feature_mirror_check),
]
MODULES = [log, core, vis, ui] + [m for _, m in FEATURES] + [selftest]

HANDLERS = []
EVENTS = []
STATE = {'panel': None, 'own_panel': False, 'features': []}


def enabled_features():
    on = ui.CFG.get('features', {})
    out = [m for key, m in FEATURES if on.get(key, True)]
    return out + ([selftest] if ui.CFG.get('dev') else [])


def sync_checks(_args=None):
    for m in STATE['features']:
        if m.COMMAND.toggle:
            try:
                m.sync()
            except Exception:
                log.warning('sync failed for {}'.format(m.COMMAND.id))


def get_panel():
    ws = ui.UI.workspaces.itemById(WS_ID)
    if ws is None:
        return None, False
    try:
        tab = ws.toolbarTabs.itemById(TAB_ID)
        if tab is None:
            return ws.toolbarPanels.itemById(FALLBACK_PANEL_ID), False
        panels = tab.toolbarPanels
        panel = panels.itemById(PANEL_ID)
        if not panel:
            try:
                panel = panels.add(PANEL_ID, ui.TITLE, FALLBACK_PANEL_ID, True)
            except Exception:
                panel = panels.add(PANEL_ID, ui.TITLE)
        return panel, True
    except Exception:
        try:
            return ws.toolbarPanels.itemById(FALLBACK_PANEL_ID), False
        except Exception:
            return None, False


def add_command(panel, c, created):
    if panel:
        stale = panel.controls.itemById(c.id)
        if stale:
            stale.deleteMe()
    defs = ui.UI.commandDefinitions
    old = defs.itemById(c.id)
    if old:
        old.deleteMe()
    folder = ui.icon_folder(c.id, False) if c.toggle else ui.icon_folder(c.id)
    d = defs.addButtonDefinition(c.id, c.name, c.tooltip, folder if os.path.isdir(folder) else '')
    clip = os.path.join(ui.icon_folder(c.id), 'toolclip.png')
    if os.path.exists(clip):
        d.toolClipFilename = clip
    ui.on(d.commandCreated, ui.Created, created, HANDLERS)
    if panel:
        if c.separator and not panel.controls.itemById(c.separator):
            panel.controls.addSeparator(c.separator)
        ctl = panel.controls.addCommand(d)
        ctl.isPromoted = c.promoted
        ctl.isPromotedByDefault = c.promoted


def run(_context):
    try:
        for m in MODULES:
            importlib.reload(m)
        log.setup()
        try:
            migrated = core.migrate_legacy_data()
            if migrated:
                log.info('copied settings and isolation snapshots from ' + migrated)
        except OSError as e:
            log.warning('legacy data migration failed: {}'.format(e))
        ui.CFG.clear()
        ui.CFG.update(core.load_config(CFG_PATH))
        ui.ST.clear()
        ui.ST.update(core.load_state(core.data_dir('state.json')))
        STATE['features'] = enabled_features()
        log.info('started; config schema {}, features {}'.format(
            ui.CFG.get('schema'), ', '.join(m.COMMAND.name for m in STATE['features'])))
        panel, own = get_panel()
        if panel is None:
            raise RuntimeError('Fusion Solid workspace toolbar panel not found')
        STATE.update(panel=panel, own_panel=own)
        for m in STATE['features']:
            add_command(panel, m.COMMAND, m.created)
            if hasattr(m, 'start'):
                m.start()
        h = ui.on(ui.APP.documentActivated, ui.DocEvent, sync_checks, HANDLERS)
        EVENTS.append((ui.APP.documentActivated, h))
        if ui.APP.isStartupComplete:
            sync_checks()
        else:
            h = ui.on(ui.APP.startupCompleted, ui.AppEvent, sync_checks, HANDLERS)
            EVENTS.append((ui.APP.startupCompleted, h))
    except Exception:
        ui.fail()
        stop(None)


def stop(_context):
    try:
        for ev, h in list(EVENTS):
            try:
                ev.remove(h)
            except Exception:
                pass
        EVENTS.clear()
        panel = STATE['panel']
        for m in [m for _, m in FEATURES] + [selftest]:
            if hasattr(m, 'stop'):
                try:
                    m.stop()
                except Exception:
                    log.warning('stop failed for {}'.format(m.COMMAND.id))
            for ctl_id in (m.COMMAND.id, m.COMMAND.separator):
                if panel and ctl_id:
                    try:
                        ctl = panel.controls.itemById(ctl_id)
                        if ctl:
                            ctl.deleteMe()
                    except Exception:
                        pass
            try:
                d = ui.UI.commandDefinitions.itemById(m.COMMAND.id)
                if d:
                    d.deleteMe()
            except Exception:
                pass
        if panel and STATE['own_panel']:
            try:
                if panel.controls.count == 0:
                    panel.deleteMe()
            except Exception:
                pass
        log.info('stopped')
    except Exception:
        ui.fail()
    finally:
        STATE.update(panel=None, own_panel=False, features=[])
        HANDLERS.clear()
        ui.CMD_HANDLERS.clear()
        ui.STATE['busy'] = False
        try:
            log.shutdown()
        except Exception:
            pass

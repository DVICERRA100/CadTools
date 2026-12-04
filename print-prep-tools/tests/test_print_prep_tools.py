"""Pure-python tests for the Print Prep Tools logic (no Fusion needed):

    python3 -m unittest discover -s tests -v
"""

import ast
import builtins
import contextlib
import glob
import json
import logging
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'PrintPrepTools'))

import fake_adsk as F  # noqa: E402  (installs the fake adsk modules)
import pp_log as log  # noqa: E402
import pp_core as core  # noqa: E402
import pp_visibility as vis  # noqa: E402
import pp_ui as ui  # noqa: E402
import feature_isolate as iso  # noqa: E402
import feature_placeholders as ph  # noqa: E402
import feature_export_3mf as exp  # noqa: E402
import feature_paint_white as pw  # noqa: E402
import feature_mirror_check as mir  # noqa: E402
import pp_selftest as st  # noqa: E402
import PrintPrepTools as app_entry  # noqa: E402

PA6 = 'PA6-CF Bambu 50% 6-wall'
PA12 = 'Nylon CF PA12 - 50% Infill'
CFG = core.load_config('/nonexistent/config.json')


def make_v4():
    """Home design with an owned printed part, two linked PCBs, a linked leg and a placeholder part."""
    home, pcb, legd = F.Doc('Cricket Prototype V4'), F.Doc('SCOUT_PCB'), F.Doc('Linkage Mockup V2')
    d = F.FakeDesign(home, root_bodies=[('Frame', 'Aluminum 6061')])
    root = d.rootComponent
    root.add(F.Component('Bracket', home, [('Bracket', PA6), ('Insert', 'Brass')]))
    board = F.Component('SCOUT_PCB', pcb, [('Board', 'FR4'), ('FOV', 'Massless Optical Reference')])
    board.add(F.Component('Connector', pcb, [('Housing', 'Nylon 6')]), 3)
    root.add(board, 2)
    leg = F.Component('Linkage Mockup V2', legd)
    leg.add(F.Component('Femur', legd, [('Femur', PA6)]))
    leg.add(F.Component('Knee', legd, [('Knee', PA12), ('Bearing', 'Steel')]))
    leg.add(F.Component('Screw', legd, [('Screw', 'Steel')]), 4)
    root.add(leg)
    root.add(F.Component('Camera FOV', home, [('FOV cone', 'Massless Optical Reference')]))
    return d.build(), home, pcb, legd


def legacy_isolate(d, cfg):
    """The v1.0 algorithm: full snapshot into a design attribute, then every light bulb written."""
    def key(o, b):
        return '{}|{}'.format(o.fullPathName if o else 'ROOT', b.name)
    comps = [d.rootComponent] + [o.component for o in d.all]
    state = {'occ': {o.fullPathName: o.isLightBulbOn for o in d.all},
             'body': {key(o, b): b.isLightBulbOn for o, b in core.instances(d)},
             'folder': {c.name: c.isBodiesFolderLightBulbOn for c in comps}}
    d.attributes.add(iso.LEGACY_ATTR_GROUP, iso.LEGACY_ATTR_NAME, json.dumps(state))
    targets = [(o, b) for o, b in core.instances(d) if core.is_printed(b, cfg) and b.isLightBulbOn]
    keep = {a.fullPathName for o, _ in targets for a in core.ancestors(o)}
    tk = {key(o, b) for o, b in targets}
    for o in d.all:
        if o.isLightBulbOn != (o.fullPathName in keep):
            o.isLightBulbOn = o.fullPathName in keep
    for o, b in core.instances(d):
        if b.isLightBulbOn != (key(o, b) in tk):
            b.isLightBulbOn = key(o, b) in tk


class IsolateTest(unittest.TestCase):
    def setUp(self):
        self.d, self.home, self.pcb, self.legd = make_v4()
        self.before = F.visibility(self.d)

    def isolate(self, cfg=CFG):
        scan = core.Scan(self.d, cfg)
        changes, rep = iso.plan_isolate(self.d, cfg, scan.printed)
        vis.apply(changes)
        return changes, rep

    def test_hides_whole_occurrences_and_keeps_linked_docs_clean(self):
        changes, rep = self.isolate()
        hidden = {p for p, o in self.d.by_path().items() if not o._on}
        self.assertEqual(hidden, {'SCOUT_PCB:1', 'SCOUT_PCB:2', 'Camera FOV:1'}
                         | {'Linkage Mockup V2:1+Screw:{}'.format(i) for i in range(1, 5)})
        self.assertFalse(self.pcb.isModified)
        self.assertFalse(self.legd.isModified)
        self.assertEqual(rep['targets'], 3)
        self.assertEqual(rep['mixed_linked'], ['Linkage Mockup V2:1+Knee:1'])
        self.assertEqual(rep['nested_linked_occ'], 4)
        root = self.d.rootComponent
        self.assertFalse(root._folder, 'no printed body in the root: one bodies-folder write hides them all')
        self.assertTrue(root.bRepBodies.itemByName('Frame')._on)
        bracket = self.d.by_path()['Bracket:1'].component
        self.assertTrue(bracket.bRepBodies.itemByName('Bracket')._on)
        self.assertFalse(bracket.bRepBodies.itemByName('Insert')._on)
        self.assertEqual(len(changes), 9)

    def test_linked_bodies_only_when_allowed(self):
        cfg = dict(CFG, isolate_linked_bodies=True)
        _, rep = self.isolate(cfg)
        knee = self.d.by_path()['Linkage Mockup V2:1+Knee:1'].component
        self.assertFalse(knee.bRepBodies.itemByName('Bearing')._on)
        self.assertTrue(self.legd.isModified)
        self.assertEqual(rep['mixed_linked'], [])

    def test_restore_from_json_snapshot_is_exact_and_idempotent(self):
        changes, rep = self.isolate()
        snap = json.loads(json.dumps(iso.snapshot(self.d, changes, rep)))
        rc, missing = iso.restore_changes(self.d, snap)
        self.assertEqual(missing, 0)
        writes, done = vis.apply(rc)
        self.assertTrue(done)
        self.assertEqual(writes, len(changes))
        self.assertEqual(F.visibility(self.d), self.before)
        self.assertEqual(vis.apply(iso.restore_changes(self.d, snap)[0])[0], 0)

    def test_hidden_parent_is_turned_on_first_and_off_last(self):
        leg = self.d.by_path()['Linkage Mockup V2:1']
        leg._on = False
        before = F.visibility(self.d)
        changes, rep = self.isolate()
        by = self.d.by_path()
        self.assertTrue(leg._on)
        self.assertFalse(by['Linkage Mockup V2:1+Screw:1']._on)
        rc, _ = iso.restore_changes(self.d, json.loads(json.dumps(iso.snapshot(self.d, changes, rep))))
        vis.apply(rc)
        self.assertEqual(F.visibility(self.d), before)

    def test_naive_child_first_order_would_fail(self):
        leg = self.d.by_path()['Linkage Mockup V2:1']
        leg._on = False
        changes, _ = iso.plan_isolate(self.d, CFG, core.Scan(self.d, CFG).printed)
        for c in sorted((c for c in changes if c['kind'] == 'occ'), key=lambda c: -c['path'].count('+')):
            c['entity'].isLightBulbOn = c['want']
        self.assertTrue(self.d.by_path()['Linkage Mockup V2:1+Screw:1']._on)

    def test_cancel_stops_and_restore_still_works(self):
        scan = core.Scan(self.d, CFG)
        changes, rep = iso.plan_isolate(self.d, CFG, scan.printed)
        writes, done = vis.apply(changes, progress=lambda i, n: i < 1, every=1)
        self.assertFalse(done)
        self.assertEqual(writes, 1)
        vis.apply(iso.restore_changes(self.d, iso.snapshot(self.d, changes, rep))[0])
        self.assertEqual(F.visibility(self.d), self.before)

    def test_legacy_snapshot_restores_and_reports_dirty_linked_docs(self):
        legacy_isolate(self.d, CFG)
        self.assertTrue(self.pcb.isModified, 'v1.0 isolate writes body light bulbs in linked components')
        self.assertEqual(iso.isolation_state(self.d), 'legacy')
        changes, errors = iso.legacy_changes(self.d, iso.legacy_state(self.d))
        self.assertEqual(errors, 0)
        vis.apply(changes)
        self.assertEqual(F.visibility(self.d), self.before)

    def test_legacy_reader_plans_against_pre_isolation_state(self):
        legacy_isolate(self.d, CFG)
        reader = iso.Legacy(iso.legacy_state(self.d))
        changes, rep = iso.plan_isolate(self.d, CFG, core.Scan(self.d, CFG).printed, reader)
        self.assertEqual(rep['targets'], 3)
        self.assertEqual(len(changes), 9)


class PlaceholderTest(unittest.TestCase):
    def test_toggle_uses_occurrence_when_possible(self):
        d, home, pcb, _ = make_v4()
        scan = core.Scan(d, CFG)
        self.assertEqual(len(scan.placeholders), 3)
        show, changes, left = ph.plan_placeholders(d, CFG, scan.placeholders)
        self.assertFalse(show)
        vis.apply(changes)
        self.assertFalse(d.by_path()['Camera FOV:1']._on)
        self.assertEqual(left, ['SCOUT_PCB:1'])
        self.assertFalse(pcb.isModified)
        show, changes, _ = ph.plan_placeholders(d, CFG, core.Scan(d, CFG).placeholders)
        self.assertTrue(show)
        vis.apply(changes)
        self.assertTrue(d.by_path()['Camera FOV:1']._on)


class ScanTest(unittest.TestCase):
    def test_broken_occurrences_are_skipped(self):
        d, *_ = make_v4()
        d.by_path()['SCOUT_PCB:1+Connector:1'].component.broken = True
        scan = core.Scan(d, CFG)
        self.assertEqual(len(scan.errors), 6)
        self.assertEqual(len(scan.printed), 3)
        self.assertIn('6 item(s)', scan.error_text())

    def test_ordered(self):
        c = vis.change
        seq = vis.ordered([c('occ', 'A+B', None, False), c('occ', 'A', None, False), c('body', 'A', None, False),
                           c('occ', 'C+D', None, True), c('occ', 'C', None, True)])
        self.assertEqual([(x['kind'], x['path']) for x in seq],
                         [('occ', 'C'), ('occ', 'C+D'), ('body', 'A'), ('occ', 'A+B'), ('occ', 'A')])


class ExportAndMirrorTest(unittest.TestCase):
    def test_export_items_unique_bodies_and_stems(self):
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        part = F.Component('Hip/Bracket', home, [('Body1', PA6), ('Clip', PA12), ('Nut', 'Steel')])
        d.rootComponent.add(part, 2)
        d.build()
        items = exp.export_items(d, core.Scan(d, CFG))
        self.assertEqual([s for _, _, s, _ in items], ['Hip_Bracket', 'Hip_Bracket - Clip'])
        self.assertTrue(all(v for *_, v in items))

    def test_mirror_mass_once_per_unique_body_and_cancel(self):
        d, *_ = make_v4()
        leg = core.find_occ(d, 'Linkage Mockup V2:1')
        items, inst = mir.assembly_items(leg, ['(Mirror)'])
        self.assertEqual(len(items), 7)
        masses, done = mir.unique_masses([items, items])
        self.assertTrue(done)
        self.assertEqual(len(masses), 4)
        screw = leg.childOccurrences.itemByName('Screw:1').component.bRepBodies.item(0)
        self.assertEqual(screw.mass_calls, 1)
        stats = mir.assembly_stats(items, inst, masses)
        self.assertEqual(stats['Screw']['inst'], 4)
        self.assertAlmostEqual(stats['Screw']['mass'], 4 * 5.0)
        _, done = mir.unique_masses([items], progress=lambda i, n: i < 2)
        self.assertFalse(done)

    def test_mirror_report_needs_configured_occurrences(self):
        d, *_ = make_v4()
        lines, diffs, _ = mir.mirror_report(d, CFG)
        self.assertEqual(diffs, 1)
        self.assertIn('set "mirror"', lines[0])
        cfg = dict(CFG, mirror=dict(CFG['mirror'], leg='Linkage Mockup V2:1', mirror='Missing:1'))
        lines, _, _ = mir.mirror_report(d, cfg)
        self.assertEqual(lines, ['Mirror check: occurrence not found (ok / Missing:1)'])

    def test_hand_off_support(self):
        self.assertEqual(exp.can_hand_off('Bambu Studio'), sys.platform == 'darwin')
        self.assertFalse(exp.can_hand_off(''))
        self.assertEqual(exp.hand_off('Bambu Studio', []), '')


class ConfigStateTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self._data_dir = core.data_dir
        core.data_dir = lambda *p: os.path.join(self.tmp, *p)
        iso.MEMORY.clear()

    def tearDown(self):
        core.data_dir = self._data_dir
        iso.MEMORY.clear()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_schema1_config_values_act_as_defaults_until_state_exists(self):
        p = os.path.join(self.tmp, 'config.json')
        with open(p, 'w') as f:
            json.dump({'export': {'last_folder': '/old', 'send_to_print_utility': True}}, f)
        cfg = core.load_config(p)
        self.assertEqual(cfg['schema'], 1)
        self.assertFalse(cfg['isolate_linked_bodies'])
        sp = core.data_dir('state.json')
        st = core.load_state(sp)
        self.assertEqual(exp.export_settings(cfg, st)['last_folder'], '/old')
        st['export']['last_folder'] = '/new'
        core.save_json(sp, st)
        self.assertEqual(exp.export_settings(cfg, core.load_state(sp))['last_folder'], '/new')
        self.assertTrue(exp.export_settings(cfg, st)['send_to_print_utility'])

    def test_legacy_data_folder_is_copied_once(self):
        base = core._data_base
        core._data_base = lambda name: os.path.join(self.tmp, name)
        try:
            old = os.path.join(self.tmp, core.LEGACY_DATA_NAME, 'state')
            os.makedirs(old)
            core.save_json(os.path.join(old, 'doc.json'), {'occ': []})
            self.assertEqual(core.migrate_legacy_data(), os.path.join(self.tmp, core.LEGACY_DATA_NAME))
            self.assertTrue(os.path.exists(os.path.join(self.tmp, core.DATA_NAME, 'state', 'doc.json')))
            self.assertTrue(os.path.exists(os.path.join(old, 'doc.json')))
            self.assertEqual(core.migrate_legacy_data(), '')
        finally:
            core._data_base = base

    def test_snapshot_file_round_trip(self):
        d, *_ = make_v4()
        doc = d.parentDocument
        self.assertIsNone(iso.isolation_state(d))
        iso.save_snapshot(doc, {'schema': 1, 'occ': [['A', True]], 'body': [], 'folder': []})
        self.assertTrue(os.path.exists(iso.state_file(doc)))
        self.assertTrue(os.path.basename(iso.state_file(doc)).startswith('urn_test_'))
        iso.MEMORY.clear()
        self.assertEqual(iso.isolation_state(d), 'snapshot')
        self.assertEqual(iso.load_snapshot(doc)['occ'], [['A', True]])
        iso.clear_snapshot(doc)
        self.assertIsNone(iso.isolation_state(d))


class HardeningUiLifecycleTest(unittest.TestCase):
    def setUp(self):
        ui.STATE['busy'] = False
        ui.CMD_HANDLERS.clear()
        ui.UI.messages.clear()

    def tearDown(self):
        ui.STATE['busy'] = False
        ui.CMD_HANDLERS.clear()

    def test_begin_command_retains_active_handlers_when_busy_and_cleans_on_destroy(self):
        cmd1 = F.FakeCommand()
        c1, h1 = ui.begin_command(F.types.SimpleNamespace(command=cmd1))
        self.assertIs(c1, cmd1)
        ran = []
        ui.on(cmd1.execute, ui.Event, lambda _a: ran.append('cmd1'), h1)
        self.assertEqual(len(ui.CMD_HANDLERS), 1)

        with ui.busy_guard():
            cmd2 = F.FakeCommand()
            c2, h2 = ui.begin_command(F.types.SimpleNamespace(command=cmd2))
            self.assertIsNone(c2)
            self.assertIsNone(h2)
            self.assertTrue(cmd2.isAutoExecute)
            # Active command's handlers must NOT have been wiped
            self.assertEqual(len(ui.CMD_HANDLERS), 1)
            self.assertIn(h1, ui.CMD_HANDLERS.values())

        cmd1.execute.fire(F.types.SimpleNamespace(command=cmd1))
        self.assertEqual(ran, ['cmd1'])
        cmd1.destroy.fire(F.types.SimpleNamespace(command=cmd1))
        self.assertEqual(len(ui.CMD_HANDLERS), 0)

    def test_busy_guard_not_cleared_by_unrelated_handler_error(self):
        with ui.busy_guard():
            self.assertTrue(ui.STATE['busy'])
            h = ui.DocEvent(lambda _a: 1 / 0)
            with self.assertLogs('PrintPrepTools', level='ERROR'):
                h.notify(None)
            self.assertTrue(ui.STATE['busy'], 'unrelated handler failure must not clear busy lock')
        self.assertFalse(ui.STATE['busy'])

        try:
            with ui.busy_guard():
                self.assertTrue(ui.STATE['busy'])
                raise RuntimeError('boom')
        except RuntimeError:
            pass
        self.assertFalse(ui.STATE['busy'])

    def test_set_checked_requires_existing_folder(self):
        d = ui.UI.commandDefinitions.addButtonDefinition('fake_toggle', 'Fake', 'tip', '/initial')
        try:
            ui.set_checked('fake_toggle', True)
            self.assertEqual(d.resourceFolder, '/initial')
            real_id = 'printPrep_isolatePrinted'
            d2 = ui.UI.commandDefinitions.addButtonDefinition(real_id, 'Iso', 'tip', '')
            try:
                ui.set_checked(real_id, True)
                self.assertEqual(d2.resourceFolder, ui.icon_folder(real_id, True))
            finally:
                d2.deleteMe()
        finally:
            d.deleteMe()

    def test_fail_guards_empty_traceback_and_avoids_double_logging(self):
        orig_palette = log.palette
        seen = []
        log.palette = lambda lines, show=False, write_log=True: seen.append((list(lines), write_log))
        try:
            with self.assertLogs('PrintPrepTools', level='ERROR'):
                try:
                    raise ValueError('bad input')
                except ValueError:
                    ui.fail()
            self.assertTrue(seen)
            self.assertFalse(seen[-1][1], 'fail() should call log.palette with write_log=False')
            # Calling fail() with empty traceback should not crash
            orig_fmt = ui.traceback.format_exc
            ui.traceback.format_exc = lambda: ''
            try:
                with self.assertLogs('PrintPrepTools', level='ERROR'):
                    ui.fail()
            finally:
                ui.traceback.format_exc = orig_fmt
        finally:
            log.palette = orig_palette

    def test_stop_resilience_and_get_panel_missing_workspace(self):
        # get_panel guards ws is None
        orig_ws = ui.UI.workspaces
        ui.UI.workspaces = F.FList()
        try:
            self.assertEqual(app_entry.get_panel(), (None, False))
        finally:
            ui.UI.workspaces = orig_ws

        # add_command deletes stale control before recreating command definition
        panel = F.FakePanel('p1')
        stale = F.FakeControl('cmd_x', panel.controls)
        panel.controls.append(stale)
        app_entry.add_command(panel, ui.Command('cmd_x', 'X', False, 'tip', True, None), lambda _a: None)
        self.assertTrue(stale.deleted)
        self.assertIsNotNone(panel.controls.itemById('cmd_x'))

        # stop() continues even when feature stop / control / cmdDef / panel deleteMe raise
        class _BadPanel:
            class _BadCtls:
                count = 0

                def itemById(self, _cid):
                    raise RuntimeError('ctl boom')
            controls = _BadCtls()

            def deleteMe(self):
                raise RuntimeError('panel boom')

        app_entry.STATE.update(panel=_BadPanel(), own_panel=True, features=[])
        app_entry.HANDLERS.append('dummy')
        ui.CMD_HANDLERS['k'] = ['h']
        ui.STATE['busy'] = True
        app_entry.stop(None)
        self.assertEqual(app_entry.HANDLERS, [])
        self.assertEqual(ui.CMD_HANDLERS, {})
        self.assertFalse(ui.STATE['busy'])
        self.assertIsNone(app_entry.STATE['panel'])

        # sync_checks isolates failing feature sync()
        called = []
        good = F.types.SimpleNamespace(COMMAND=ui.Command('g', 'G', True, '', False, None),
                                       sync=lambda: called.append('good'))
        bad = F.types.SimpleNamespace(COMMAND=ui.Command('b', 'B', True, '', False, None),
                                      sync=lambda: 1 / 0)
        app_entry.STATE['features'] = [bad, good]
        with self.assertLogs('PrintPrepTools', level='WARNING'):
            app_entry.sync_checks()
        self.assertEqual(called, ['good'])
        app_entry.STATE['features'] = []


class CoreVisibilityLogHardeningTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_save_json_bare_filename_and_atomic_write(self):
        cwd = os.getcwd()
        os.chdir(self.tmp)
        try:
            core.save_json('bare.json', {'hello': 'world', 'u': 'µm'})
            self.assertEqual(core.load_json('bare.json'), {'hello': 'world', 'u': 'µm'})
        finally:
            os.chdir(cwd)

    def test_load_config_corrupt_and_invalid_types_fall_back_to_defaults(self):
        bad_json = os.path.join(self.tmp, 'bad.json')
        with open(bad_json, 'w', encoding='utf-8') as f:
            f.write('{not valid json')
        with self.assertLogs('PrintPrepTools', level='WARNING'):
            cfg = core.load_config(bad_json)
        self.assertEqual(cfg['printed_materials'], core.DEFAULTS['printed_materials'])

        list_top = os.path.join(self.tmp, 'list.json')
        with open(list_top, 'w', encoding='utf-8') as f:
            json.dump([1, 2, 3], f)
        with self.assertLogs('PrintPrepTools', level='WARNING'):
            self.assertEqual(core.load_config(list_top)['export'], core.DEFAULTS['export'])

        bad_types = os.path.join(self.tmp, 'types.json')
        with open(bad_types, 'w', encoding='utf-8') as f:
            json.dump({
                'printed_materials': 'PA6-CF',
                'features': 'yes',
                'placeholder': None,
                'mirror': {'mass_tolerance_g': 'not-a-num', 'strip': '(Mirror)'},
                'export': {'send_to_print_utility': 'true'},
                'dev': 'nope',
            }, f)
        with self.assertLogs('PrintPrepTools', level='WARNING'):
            cfg = core.load_config(bad_types)
        self.assertEqual(cfg['printed_materials'], core.DEFAULTS['printed_materials'])
        self.assertEqual(cfg['features'], core.DEFAULTS['features'])
        self.assertEqual(cfg['placeholder'], core.DEFAULTS['placeholder'])
        self.assertEqual(cfg['mirror']['mass_tolerance_g'], core.DEFAULTS['mirror']['mass_tolerance_g'])
        self.assertEqual(cfg['mirror']['strip'], core.DEFAULTS['mirror']['strip'])
        self.assertFalse(cfg['export']['send_to_print_utility'])
        self.assertFalse(cfg['dev'])

    def test_scan_invalid_regex_skipped_and_density_cache_per_scan(self):
        home = F.Doc('D')
        d = F.FakeDesign(home, root_bodies=[('Box', 'LowRho'), ('Keepout_1', 'Steel')])
        F.mat('LowRho', density=0.0)
        cfg = json.loads(json.dumps(CFG))
        cfg['placeholder']['name_patterns'] = ['[invalid(regex', '^Keepout_']
        with self.assertLogs('PrintPrepTools', level='WARNING'):
            scan1 = core.Scan(d, cfg)
        self.assertEqual(len(scan1.placeholders), 2)
        # Mutate density and verify a fresh Scan picks up the new value (no global cache)
        F.mat('LowRho', density=1.25)
        with self.assertLogs('PrintPrepTools', level='WARNING'):
            scan2 = core.Scan(d, cfg)
        self.assertEqual(len(scan2.placeholders), 1)
        self.assertEqual(scan2.placeholders[0][1].name, 'Keepout_1')

    def test_all_occurrences_fallback_logs_skipped_when_broken_is_none(self):
        class _BadKids:
            count = 1

            def item(self, _i):
                raise RuntimeError('broken child')

        class _BadRoot:
            occurrences = _BadKids()

            @property
            def allOccurrences(self):
                raise RuntimeError('allOccurrences exploded')

        with self.assertLogs('PrintPrepTools', level='WARNING') as cm:
            out = core.all_occurrences(_BadRoot(), broken=None)
        self.assertEqual(out, [])
        self.assertTrue(any('+#0' in m for m in cm.output), str(cm.output))

    def test_body_key_prevents_cross_doc_component_id_collision_and_uses_token(self):
        doc_a, doc_b = F.Doc('A', did='urn:a'), F.Doc('B', did='urn:b')
        ca = F.Component('Part', doc_a, [('Body1', PA6)], comp_id='shared-id')
        cb = F.Component('Part', doc_b, [('Body1', PA6)], comp_id='shared-id')
        self.assertNotEqual(core.body_key(ca.bRepBodies[0]), core.body_key(cb.bRepBodies[0]))
        ca.bRepBodies[0].entityToken = 'tok-1'
        self.assertEqual(core.body_key(ca.bRepBodies[0]), ('urn:a', 'tok-1'))

    def test_visibility_ordered_folders_and_failed_write_verification(self):
        c = vis.change
        seq = vis.ordered([
            c('folder', 'A', None, False),
            c('body', 'A', None, False),
            c('folder', 'A', None, True),
            c('occ', 'A', None, False),
            c('occ', 'A', None, True),
        ])
        self.assertEqual([(x['kind'], x['want']) for x in seq],
                         [('occ', True), ('folder', True), ('body', False), ('folder', False), ('occ', False)])

        d, *_ = make_v4()
        occ = d.by_path()['Bracket:1']
        occ.ignore_writes = True
        ch = [vis.change('occ', 'Bracket:1', occ, False)]
        writes, done = vis.apply(ch)
        self.assertTrue(done)
        self.assertEqual(writes, 0)
        self.assertTrue(ch[0].get('failed'))

    def test_log_setup_sets_propagate_false_even_on_oserror(self):
        log.shutdown()
        log._log.propagate = True
        orig = log.log_dir
        log.log_dir = lambda: '/dev/null/cannot_create_dir'
        try:
            log.setup()
            self.assertFalse(log._log.propagate)
        finally:
            log.log_dir = orig


class IsolateAndPlaceholderHardeningTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self._data_dir = core.data_dir
        core.data_dir = lambda *p: os.path.join(self.tmp, *p)
        iso.MEMORY.clear()
        ph.SHOWN.clear()

    def tearDown(self):
        core.data_dir = self._data_dir
        iso.MEMORY.clear()
        ph.SHOWN.clear()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_zero_target_isolate_makes_no_changes_and_no_snapshot(self):
        home = F.Doc('NoPrints')
        d = F.FakeDesign(home, root_bodies=[('Frame', 'Aluminum 6061')])
        d.rootComponent.add(F.Component('Bolt', home, [('Bolt', 'Steel')]))
        d.build()
        before = F.visibility(d)
        ui.CFG.clear()
        ui.CFG.update(CFG)
        lines, isolated = iso._isolate(d)
        self.assertFalse(isolated)
        self.assertIn('no printed bodies', lines[0].lower())
        self.assertEqual(F.visibility(d), before)
        self.assertIsNone(iso.isolation_state(d))

    def test_restore_under_hidden_ancestor_turns_ancestor_on_then_off(self):
        d, *_ = make_v4()
        scan = core.Scan(d, CFG)
        changes, rep = iso.plan_isolate(d, CFG, scan.printed)
        vis.apply(changes)
        snap = iso.snapshot(d, changes, rep)
        # User manually hides Linkage Mockup V2:1 after isolating
        leg = d.by_path()['Linkage Mockup V2:1']
        leg._on = False
        screw1 = d.by_path()['Linkage Mockup V2:1+Screw:1']
        self.assertFalse(screw1._on)
        rc, missing = iso.restore_changes(d, snap)
        self.assertEqual(missing, 0)
        writes, done = vis.apply(rc)
        self.assertTrue(done)
        self.assertGreater(writes, 0)
        self.assertTrue(screw1._on, 'child under manually hidden ancestor must be restored')
        self.assertFalse(leg._on, 'manually hidden ancestor must be turned back off afterwards')

    def test_failed_restore_keeps_snapshot(self):
        d, *_ = make_v4()
        scan = core.Scan(d, CFG)
        changes, rep = iso.plan_isolate(d, CFG, scan.printed)
        vis.apply(changes)
        snap = iso.snapshot(d, changes, rep)
        iso.save_snapshot(d.parentDocument, snap)
        d.by_path()['Camera FOV:1'].ignore_writes = True
        lines, still_isolated = iso._restore(d, snap)
        self.assertTrue(still_isolated)
        self.assertIn('failed', lines[0].lower())
        self.assertEqual(iso.isolation_state(d), 'snapshot', 'snapshot must be kept when restore writes fail')

    def test_corrupt_snapshot_and_mismatched_doc_id_and_unsaved_docs(self):
        doc1 = F.Doc('DocA', did='urn:test:A')
        d1 = F.FakeDesign(doc1).build()
        # Write mismatched doc_id snapshot directly
        core.save_json(iso.state_file(doc1), {'schema': 1, 'doc_id': 'urn:test:OTHER', 'occ': [], 'body': [], 'folder': []})
        self.assertIsNone(iso.load_snapshot(doc1))
        # Write corrupt structure
        core.save_json(iso.state_file(doc1), {'schema': 1, 'doc_id': 'urn:test:A', 'occ': 'not-a-list'})
        self.assertIsNone(iso.load_snapshot(doc1))
        # Legacy filename fallback still works
        os.remove(iso.state_file(doc1))
        core.save_json(iso._legacy_state_file(doc1), {
            'schema': 1, 'doc_id': 'urn:test:A', 'occ': [['X:1', True]], 'body': [], 'folder': []
        })
        self.assertEqual(iso.isolation_state(d1), 'snapshot')
        self.assertEqual(iso.load_snapshot(doc1)['occ'], [['X:1', True]])

        # Two unsaved documents named "Untitled" must not collide
        u1, u2 = F.Doc('Untitled', unsaved=True), F.Doc('Untitled', unsaved=True)
        du1, du2 = F.FakeDesign(u1).build(), F.FakeDesign(u2).build()
        iso.save_snapshot(u1, {'schema': 1, 'occ': [['A:1', True]], 'body': [], 'folder': []})
        self.assertEqual(iso.isolation_state(du1), 'snapshot')
        self.assertIsNone(iso.isolation_state(du2))
        self.assertFalse(os.path.exists(iso.state_file(u1)))

    def test_corrupt_legacy_attribute_handled_cleanly(self):
        d, *_ = make_v4()
        d.attributes.add(iso.LEGACY_ATTR_GROUP, iso.LEGACY_ATTR_NAME, '{bad json')
        self.assertIsNone(iso.legacy_state(d))
        lines, isolated = iso._restore_legacy(d)
        self.assertFalse(isolated)
        self.assertIn('could not be read', lines[0].lower())
        self.assertIsNone(iso.legacy_attribute(d))

    def test_placeholders_never_write_linked_bodies_and_enable_owned_ancestors_and_folder(self):
        home, ext = F.Doc('Home'), F.Doc('Linked')
        d = F.FakeDesign(home)
        # Linked component whose placeholder body is hidden
        linked_comp = F.Component('Sensor', ext, [('Body', 'Aluminum'), ('FOV', 'Massless Optical Reference')])
        linked_comp.bRepBodies.itemByName('FOV')._on = False
        ext.isModified = False
        d.rootComponent.add(linked_comp)
        # Owned component nested under a hidden sub-assembly with hidden Bodies folder and hidden body
        sub = F.Component('Sub', home)
        owned_ph = F.Component('KeepoutPart', home, [('Keepout_1', 'Steel'), ('Housing', 'Aluminum')])
        owned_ph._folder = False
        owned_ph.bRepBodies.itemByName('Keepout_1')._on = False
        sub.add(owned_ph)
        d.rootComponent.add(sub)
        d.build()
        d.by_path()['Sub:1']._on = False
        home.isModified = False

        scan = core.Scan(d, CFG)
        want, changes, linked_left = ph.plan_placeholders(d, CFG, scan.placeholders)
        self.assertTrue(want)
        vis.apply(changes)
        self.assertFalse(ext.isModified, 'linked source document must NEVER be modified when showing placeholders')
        self.assertFalse(linked_comp.bRepBodies.itemByName('FOV')._on)
        self.assertIn('Sensor:1', linked_left)
        self.assertTrue(d.by_path()['Sub:1']._on, 'hidden ancestor occurrence must turn ON')
        self.assertTrue(owned_ph._folder, 'hidden owned Bodies folder must turn ON')
        self.assertTrue(owned_ph.bRepBodies.itemByName('Keepout_1')._on)

    def test_zero_placeholders_short_circuit_keeps_toggle_off(self):
        home = F.Doc('Clean')
        d = F.FakeDesign(home, root_bodies=[('Frame', 'Aluminum 6061')]).build()
        ui.APP.activeProduct = d
        ui.CFG.clear()
        ui.CFG.update(CFG)
        ph.SHOWN[core.doc_id(home)] = True
        ph.execute(None)
        self.assertFalse(ph.SHOWN[core.doc_id(home)])

    def test_legacy_restore_under_hidden_ancestor(self):
        d, *_ = make_v4()
        legacy_isolate(d, CFG)
        leg = d.by_path()['Linkage Mockup V2:1']
        leg._on = False
        screw1 = d.by_path()['Linkage Mockup V2:1+Screw:1']
        self.assertFalse(screw1._on)
        changes, errors = iso.legacy_changes(d, iso.legacy_state(d))
        self.assertEqual(errors, 0)
        vis.apply(changes)
        self.assertTrue(screw1._on)
        self.assertTrue(leg._on, 'legacy snapshot recorded leg as ON, so it restores to ON')

    def test_cross_doc_same_comp_id_not_deduped_in_isolate_or_legacy(self):
        doc_a, doc_b = F.Doc('A', did='urn:A'), F.Doc('B', did='urn:B')
        d = F.FakeDesign(doc_a)
        ca = F.Component('PartA', doc_a, [('P', PA6), ('Other', 'Steel')], comp_id='DUP-ID')
        cb = F.Component('PartB', doc_b, [('P', PA6), ('Other', 'Steel')], comp_id='DUP-ID')
        d.rootComponent.add(ca)
        d.rootComponent.add(cb)
        d.build()
        cfg = dict(CFG, isolate_linked_bodies=True)
        changes, _ = iso.plan_isolate(d, cfg, core.Scan(d, cfg).printed)
        vis.apply(changes)
        self.assertFalse(ca.bRepBodies.itemByName('Other')._on)
        self.assertFalse(cb.bRepBodies.itemByName('Other')._on, 'same comp.id in different doc must not be skipped')

        # Also verify legacy_changes does not skip same comp.id / same body name across docs
        state = {
            'occ': {},
            'folder': {},
            'body': {'PartA:1|Other': True, 'PartB:1|Other': True},
        }
        lc, errors = iso.legacy_changes(d, state)
        self.assertEqual(errors, 0)
        vis.apply(lc)
        self.assertTrue(ca.bRepBodies.itemByName('Other')._on)
        self.assertTrue(cb.bRepBodies.itemByName('Other')._on)

    def test_save_snapshot_disk_error_does_not_poison_memory(self):
        doc = F.Doc('DiskFail', did='urn:fail')
        d = F.FakeDesign(doc).build()
        orig_save = core.save_json

        def boom(_p, _data):
            raise OSError('disk full')

        core.save_json = boom
        try:
            with self.assertRaises(OSError):
                iso.save_snapshot(doc, {'schema': 1, 'occ': [['X:1', True]], 'body': [], 'folder': []})
        finally:
            core.save_json = orig_save
        self.assertIsNone(iso.isolation_state(d))
        self.assertIsNone(iso.load_snapshot(doc))

    def test_unsaved_to_saved_doc_transition_finds_and_clears_snapshot(self):
        doc = F.Doc('Untitled', unsaved=True)
        d = F.FakeDesign(doc).build()
        iso.save_snapshot(doc, {'schema': 1, 'occ': [['A:1', True]], 'body': [], 'folder': []})
        self.assertEqual(iso.isolation_state(d), 'snapshot')
        # Simulate user saving the document so dataFile is now populated
        doc.dataFile = F.DataFile('urn:saved:123')
        self.assertEqual(iso.isolation_state(d), 'snapshot')
        snap = iso.load_snapshot(doc)
        self.assertIsNotNone(snap)
        self.assertEqual(snap['occ'], [['A:1', True]])
        self.assertEqual(snap['doc_id'], 'urn:saved:123')
        iso.clear_snapshot(doc)
        self.assertIsNone(iso.isolation_state(d))

    def test_placeholders_does_not_unhide_hidden_mixed_linked_occurrence_or_ancestors(self):
        home, ext = F.Doc('Home'), F.Doc('Linked')
        d = F.FakeDesign(home)
        wrapper = F.Component('Wrapper', home)
        mixed_linked = F.Component('Sensor', ext, [('Body', 'Aluminum'), ('FOV', 'Massless Optical Reference')])
        wrapper.add(mixed_linked)
        d.rootComponent.add(wrapper)
        owned_ph = F.Component('Camera FOV', home, [('FOV cone', 'Massless Optical Reference')])
        d.rootComponent.add(owned_ph)
        d.build()
        # Hide the owned placeholder AND the wrapper containing the mixed linked occurrence
        d.by_path()['Camera FOV:1']._on = False
        d.by_path()['Wrapper:1']._on = False
        d.by_path()['Wrapper:1+Sensor:1']._on = False
        ext.isModified = False

        want, changes, linked_left = ph.plan_placeholders(d, CFG, core.Scan(d, CFG).placeholders)
        self.assertTrue(want)
        vis.apply(changes)
        self.assertTrue(d.by_path()['Camera FOV:1']._on)
        self.assertFalse(d.by_path()['Wrapper:1']._on, 'ancestor of mixed linked occurrence must stay hidden')
        self.assertFalse(d.by_path()['Wrapper:1+Sensor:1']._on, 'mixed linked occurrence must stay hidden')
        self.assertFalse(ext.isModified)
        self.assertIn('Wrapper:1+Sensor:1', linked_left)


class ExportHardeningTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        exp._utilities.clear()

    def tearDown(self):
        exp._utilities.clear()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_dedup_prefers_visible_proxy_and_live_visibility(self):
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        part = F.Component('Bracket', home, [('Body1', PA6)])
        d.rootComponent.add(part, 2)
        d.build()
        # Hide first instance, keep second instance visible
        d.by_path()['Bracket:1']._on = False
        groups = exp.export_groups(d, core.Scan(d, CFG))
        self.assertEqual(len(groups), 1)
        self.assertTrue(groups[0][3], 'second visible proxy must keep body visible')
        self.assertEqual(groups[0][0].fullPathName, 'Bracket:2')
        self.assertEqual(len(exp._select_todo(groups, visible_only=True)), 1)
        # Now hide second instance too -> live visibility check skips it
        d.by_path()['Bracket:2']._on = False
        self.assertEqual(len(exp._select_todo(groups, visible_only=True)), 0)

    def test_stale_and_zero_byte_3mf_falls_back_to_occurrence(self):
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        part = F.Component('Clip', home, [('Clip', PA6)])
        d.rootComponent.add(part)
        d.build()
        # Pre-seed stale 3MF in destination folder
        stale = os.path.join(self.tmp, 'Clip - Clip.3mf')
        with open(stale, 'wb') as f:
            f.write(b'STALE')

        def handler(opts):
            if not opts.isOneFilePerBody:
                # Write 0-byte file on body export (must NOT be accepted!)
                with open(opts.filename, 'wb') as f:
                    pass
                return True
            d_out = os.path.dirname(opts.filename)
            with open(os.path.join(d_out, 'occ_Clip.3mf'), 'wb') as f:
                f.write(b'FRESH_OCC')
            return True

        d.exportManager = F.FakeExportManager(handler=handler)
        occ = d.by_path()['Clip:1']
        items = [(occ, occ.bRepBodies[0], 'Clip - Clip')]
        lines, counts, written = exp.export_3mf(d, items, self.tmp, 'High')
        self.assertEqual(counts['body'], 0)
        self.assertEqual(counts['occurrence'], 1)
        self.assertEqual(written, [stale])
        with open(stale, 'rb') as f:
            self.assertEqual(f.read(), b'FRESH_OCC')

    def test_copy_oserror_records_per_item_failure_without_aborting_batch(self):
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        p1 = F.Component('Bad', home, [('Body1', PA6)])
        p2 = F.Component('Good', home, [('Body1', PA6)])
        d.rootComponent.add(p1)
        d.rootComponent.add(p2)
        d.build()
        # Make destination path for Bad a directory so shutil.copyfile raises OSError
        os.mkdir(os.path.join(self.tmp, 'Bad.3mf'))
        o1, o2 = d.by_path()['Bad:1'], d.by_path()['Good:1']
        items = [(o1, o1.bRepBodies[0], 'Bad'), (o2, o2.bRepBodies[0], 'Good')]
        lines, counts, written = exp.export_3mf(d, items, self.tmp, 'High')
        self.assertEqual(counts['failed'], 1)
        self.assertEqual(counts['body'], 1)
        self.assertEqual(written, [os.path.join(self.tmp, 'Good.3mf')])

    def test_match_disambiguation(self):
        self.assertIsNone(exp._match(['occ_Body10.3mf'], 'occ', 'Body1'))
        self.assertIsNone(exp._match(['occ.3mf'], 'occ', 'c', single_body=False))
        self.assertEqual(exp._match(['occ.3mf'], 'occ', 'Body1', single_body=True), 'occ.3mf')
        self.assertEqual(exp._match(['occ_Comp_Body1.3mf', 'occ_Comp_Body10.3mf'], 'occ', 'Body1'),
                         'occ_Comp_Body1.3mf')
        self.assertEqual(exp._match(['occ_Body1.3mf', 'occ_Body10.3mf'], 'occ', 'Body1'), 'occ_Body1.3mf')

    def test_safe_handles_empty_reserved_and_long_names(self):
        self.assertEqual(exp.safe('   '), 'body')
        self.assertEqual(exp.safe('...'), 'body')
        self.assertEqual(exp.safe('CON'), 'CON_')
        self.assertEqual(exp.safe('com1'), 'com1_')
        self.assertEqual(exp.safe('NUL'), 'NUL_')
        self.assertEqual(len(exp.safe('A' * 300)), exp.MAX_STEM)

    def test_export_settings_coercion_and_custom_handoff_and_utilities(self):
        ex = exp.export_settings({'export': None}, {'export': {'mesh_refinement': 'Ultra', 'send_to_print_utility': 'yes'}})
        self.assertEqual(ex['mesh_refinement'], 'High')
        self.assertFalse(ex['send_to_print_utility'])
        self.assertFalse(exp.can_hand_off('Custom'))
        chunks = list(exp._argv_chunks('/bin/slicer', ['/path/' + 'x' * 1000 + '.3mf' for _ in range(40)], limit=5000))
        self.assertGreater(len(chunks), 5)

        # print_utilities probes fallback and doesn't cache empty list
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        d.exportManager = F.FakeExportManager(utilities=())
        self.assertEqual(exp.print_utilities(d, None), [])
        self.assertEqual(exp._utilities, [])
        d.exportManager = F.FakeExportManager(utilities=('Bambu Studio',))
        self.assertEqual(exp.print_utilities(d, None), ['Bambu Studio'])

    def test_export_3mf_send_util_uses_persistent_path_and_restores_stale_backup_on_failure(self):
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        part = F.Component('Clip', home, [('Clip', PA6)])
        d.rootComponent.add(part)
        d.build()
        occ = d.by_path()['Clip:1']
        dest = os.path.join(self.tmp, 'Clip - Clip.3mf')

        # 1) Body export succeeds with send_util -> persistent dest path is passed directly to Fusion
        with open(dest, 'wb') as f:
            f.write(b'STALE_OLD')
        seen_paths = []

        def ok_handler(opts):
            seen_paths.append(opts.filename)
            self.assertEqual(opts.filename, dest)
            self.assertFalse(os.path.exists(dest), 'stale dest must be removed before Fusion writes')
            with open(opts.filename, 'wb') as out:
                out.write(b'NEW_BODY')
            return True

        d.exportManager = F.FakeExportManager(handler=ok_handler)
        _, counts, written = exp.export_3mf(d, [(occ, occ.bRepBodies[0], 'Clip - Clip')],
                                            self.tmp, 'High', send_util='Bambu Studio')
        self.assertEqual(counts['body'], 1)
        self.assertEqual(written, [dest])
        self.assertEqual(seen_paths, [dest])
        with open(dest, 'rb') as f:
            self.assertEqual(f.read(), b'NEW_BODY')

        # 2) Body export writes 0 bytes & occurrence export fails -> stale backup is restored, no false positive
        with open(dest, 'wb') as f:
            f.write(b'STALE_KEEP')

        def fail_handler(opts):
            if not opts.isOneFilePerBody:
                with open(opts.filename, 'wb') as out:
                    pass
                return True
            return False

        d.exportManager = F.FakeExportManager(handler=fail_handler)
        _, counts2, written2 = exp.export_3mf(d, [(occ, occ.bRepBodies[0], 'Clip - Clip')],
                                              self.tmp, 'High', send_util='Bambu Studio')
        self.assertEqual(counts2['body'], 0)
        self.assertEqual(counts2['failed'], 1)
        self.assertEqual(written2, [])
        with open(dest, 'rb') as f:
            self.assertEqual(f.read(), b'STALE_KEEP')

    def test_print_utilities_stops_on_first_valid_options_and_caps_probes(self):
        home = F.Doc('V4')
        d = F.FakeDesign(home)
        for i in range(5):
            d.rootComponent.add(F.Component('P{}'.format(i), home, [('B', PA6)]))
        d.build()
        groups = exp.export_groups(d, core.Scan(d, CFG))

        probed = []

        class _CountingEM:
            def __init__(self, mode):
                self.mode = mode

            def createC3MFExportOptions(self, geom, path):
                probed.append(geom)
                if self.mode == 'empty_first':
                    return F.FakeExportOptions(geom, path, utilities=())
                return None

        # Stops immediately on first non-None options even if availablePrintUtilities is empty
        d.exportManager = _CountingEM('empty_first')
        self.assertEqual(exp.print_utilities(d, groups), [])
        self.assertEqual(len(probed), 1)
        self.assertIsNot(probed[0], d.rootComponent)

        # When every probe returns None, caps candidate probing at 3 + rootComponent (4 total)
        probed.clear()
        d.exportManager = _CountingEM('all_none')
        self.assertEqual(exp.print_utilities(d, groups), [])
        self.assertEqual(len(probed), 4)
        self.assertIs(probed[-1], d.rootComponent)


class PaintWhiteHardeningTest(unittest.TestCase):
    def setUp(self):
        app = F.Application.get()
        app.documents.clear()
        app.materialLibraries.clear()
        app.isOffLine = False
        ui.UI.messages.clear()

    def test_recovered_twin_exact_stem_and_version_suffix(self):
        app = F.Application.get()
        app.documents.append(F.Doc('Leg Bracket ~recovered'))
        self.assertIsNone(pw.recovered_twin(app, 'Leg'))
        rec = F.Doc('Leg ~recovered')
        app.documents.append(rec)
        self.assertIs(pw.recovered_twin(app, 'Leg v14'), rec)
        self.assertIs(pw.recovered_twin(app, 'Leg'), rec)

    def test_ensure_appearance_local_fallback_and_library_fallback(self):
        app = F.Application.get()
        doc_a, doc_b = F.Doc('A', did='urn:a'), F.Doc('B', did='urn:b')
        da = F.FakeDesign(doc_a)
        db = F.FakeDesign(doc_b)
        da.appearances.fail_cross_doc = True
        db.appearances.append(F.Appearance(CFG['appearance'], owner_doc=doc_b))
        app.documents.extend([doc_a, doc_b])
        app.materialLibraries.append(F.MaterialLibrary('Fusion Lib', [CFG['appearance']]))
        a, how = pw.ensure_appearance(app, da, CFG)
        self.assertEqual(a.name, CFG['appearance'])
        self.assertIn('library', how)

        # Local fallback preferred before external search
        doc_c = F.Doc('C', did='urn:c')
        dc = F.FakeDesign(doc_c)
        dc.appearances.append(F.Appearance(CFG['appearance_fallback'], owner_doc=doc_c))
        app.documents.clear()
        app.materialLibraries.clear()
        app.documents.append(doc_c)
        a2, how2 = pw.ensure_appearance(app, dc, CFG)
        self.assertEqual(a2.name, CFG['appearance'])
        self.assertIn('local fallback', how2)

    def test_ensure_appearance_addByCopy_returning_none_falls_through(self):
        app = F.Application.get()
        doc_a, doc_b = F.Doc('A', did='urn:a'), F.Doc('B', did='urn:b')
        da, db = F.FakeDesign(doc_a), F.FakeDesign(doc_b)
        db.appearances.append(F.Appearance(CFG['appearance'], owner_doc=doc_b))
        app.documents.extend([doc_a, doc_b])
        app.materialLibraries.append(F.MaterialLibrary('Fusion Lib', [CFG['appearance']]))

        orig_add = da.appearances.addByCopy

        def flaky_add(src, new_name):
            # Return None when copying from another open doc, succeed from material library
            if getattr(src, 'owner_doc', None) is not None:
                return None
            return orig_add(src, new_name)

        da.appearances.addByCopy = flaky_add
        a, how = pw.ensure_appearance(app, da, CFG)
        self.assertIsNotNone(a)
        self.assertEqual(a.name, CFG['appearance'])
        self.assertIn('library', how)

    def test_whiten_source_does_not_dirty_already_white_doc_and_apply_isolates_errors(self):
        app = F.Application.get()
        doc = F.Doc('LinkedPart', did='urn:lp')
        des = F.FakeDesign(doc, root_bodies=[('P1', PA6)])
        des.rootComponent.bRepBodies[0].appearance = F.Appearance(CFG['appearance'], owner_doc=doc)
        doc.isModified = False
        app.documents.append(doc)
        line = pw.whiten_source(app, 'urn:lp', 'LinkedPart', CFG)
        self.assertIn('0 changed, 1 already white', line)
        self.assertFalse(doc.isModified, 'already-white linked doc must NOT be dirtied by ensure_appearance()')

        # apply_white isolates per-body failure
        class _ReadOnlyBody:
            isValid = True
            name = 'Locked'

            @property
            def appearance(self):
                return None

            @appearance.setter
            def appearance(self, _v):
                raise RuntimeError('read-only')

        good_body = des.rootComponent.bRepBodies[0]
        n, failed = pw.apply_white([('P1', _ReadOnlyBody()), ('P2', good_body)], F.Appearance('W'))
        self.assertEqual(n, 1)
        self.assertEqual(len(failed), 1)

    def test_execute_allows_mid_timeline_when_local_change_empty(self):
        home = F.Doc('Home', did='urn:h')
        des = F.FakeDesign(home, root_bodies=[('Body1', PA6)]).build()
        des.timeline = F.FakeTimeline(count=10, marker=3)
        ui.APP.activeProduct = des
        ui.CFG.clear()
        ui.CFG.update(CFG)
        inputs = F.FList([
            F.types.SimpleNamespace(id='pp_end', value=True),
            F.types.SimpleNamespace(id='pp_linked', value=False),
        ])
        cmd = F.FakeCommand(inputs=inputs)
        plan = {'local': {'change': [], 'white': [('ROOT', des.rootComponent.bRepBodies[0])]},
                'linked': {}, 'overrides': [], 'errors': []}
        pw.execute(F.types.SimpleNamespace(command=cmd), plan, expected_doc_id='urn:h')
        self.assertTrue(ui.UI.messages)
        self.assertNotIn('timeline marker', ui.UI.messages[-1][1].lower())


class MirrorCheckHardeningTest(unittest.TestCase):
    def _make_pair(self, left_boxes, right_boxes, left_sub=False, right_sub=False):
        doc_l, doc_r = F.Doc('Left', did='urn:L'), F.Doc('Right', did='urn:R')
        home = F.Doc('Assy', did='urn:Assy')
        d = F.FakeDesign(home)

        def build_side(name, doc, spec, nested):
            top = F.Component(name, doc)
            parent = F.Component(name + ' Sub', doc) if nested else top
            if nested:
                top.add(parent)
            for cname, bodies in spec:
                c = F.Component(cname, doc, bodies)
                parent.add(c)
            d.rootComponent.add(top)

        build_side('Leg', doc_l, [(k, b) for k, b, _ in left_boxes], left_sub)
        build_side('Leg (Mirror)', doc_r, [(k, b) for k, b, _ in right_boxes], right_sub)
        d.build()
        by = d.by_path()
        left_occ = by['Leg:1']
        right_occ = by['Leg (Mirror):1']

        def apply_bbs(top, spec, nested):
            container = top.childOccurrences[0] if nested else top
            for occ, (_, _, bb) in zip(container.childOccurrences, spec):
                occ.boundingBox = F.BoundingBox3D(bb[0], bb[1])

        apply_bbs(left_occ, left_boxes, left_sub)
        apply_bbs(right_occ, right_boxes, right_sub)
        return d, left_occ, right_occ

    def test_nested_subassembly_bijective_l2_and_aabb_rotation_and_offset_plane(self):
        # Nested sub-assembly where centers match (-50,0,0) vs (50,0,0) BUT mirror bar is rotated 90 deg!
        # Coordinates in BoundingBox3D are in cm (1 cm = 10 mm).
        d, left, right = self._make_pair(
            [('Bar', [('B', PA6)], ((3.0, -0.5, -0.5), (7.0, 0.5, 0.5)))],
            [('Bar (Mirror)', [('B', PA6)], ((-5.5, -2.0, -0.5), (-4.5, 2.0, 0.5)))],
            left_sub=True, right_sub=True,
        )
        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Leg:1', mirror='Leg (Mirror):1')
        lines = mir.placement_report(left, right, cfg)
        self.assertTrue(any('orientation/extents' in l for l in lines),
                        'rotated bar with identical center must be flagged via reflected AABB: ' + str(lines))

        # Bijective 1-to-1 matching catches duplicate bolt when mirror has one bolt displaced
        d2, l2, r2 = self._make_pair(
            [('Bolt', [('B', 'Steel')], ((1.0, 0.0, 0.0), (2.0, 1.0, 1.0))),
             ('Bolt', [('B', 'Steel')], ((1.0, 0.0, 0.0), (2.0, 1.0, 1.0)))],
            [('Bolt (Mirror)', [('B', 'Steel')], ((-2.0, 0.0, 0.0), (-1.0, 1.0, 1.0))),
             ('Bolt (Mirror)', [('B', 'Steel')], ((-2.0, 5.0, 0.0), (-1.0, 6.0, 1.0)))],
        )
        lines2 = mir.placement_report(l2, r2, cfg)
        self.assertTrue(any('NOT MIRRORED: Bolt' in l for l in lines2), str(lines2))

        # Configurable offset mirror plane x = 10 mm (1.0 cm): part at x=[2,3] cm mirrors to x=[-1,0] cm
        d3, l3, r3 = self._make_pair(
            [('Arm', [('A', PA6)], ((2.0, 0.0, 0.0), (3.0, 1.0, 1.0)))],
            [('Arm (Mirror)', [('A', PA6)], ((-1.0, 0.0, 0.0), (0.0, 1.0, 1.0)))],
        )
        cfg_plane = json.loads(json.dumps(cfg))
        cfg_plane['mirror']['plane_normal'] = [1, 0, 0]
        cfg_plane['mirror']['plane_point'] = [10.0, 0.0, 0.0]
        self.assertEqual(mir.placement_report(l3, r3, cfg_plane), [])

    def test_cross_doc_component_id_collision_does_not_hide_mass_diff(self):
        doc_l, doc_r = F.Doc('Left', did='urn:L'), F.Doc('Right', did='urn:R')
        home = F.Doc('Assy', did='urn:A')
        d = F.FakeDesign(home)
        cl = F.Component('Link', doc_l, [('Body1', PA6)], comp_id='SAME-ID')
        cr = F.Component('Link (Mirror)', doc_r, [('Body1', PA6)], comp_id='SAME-ID')
        cl.bRepBodies[0].mass_kg = 0.010
        cr.bRepBodies[0].mass_kg = 0.025
        d.rootComponent.add(cl)
        d.rootComponent.add(cr)
        d.build()
        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Link:1', mirror='Link (Mirror):1')
        lines, diffs, _ = mir.mirror_report(d, cfg)
        self.assertGreater(diffs, 0)
        self.assertTrue(any('mass 10.000/25.000 g' in l for l in lines), str(lines))

    def test_moved_in_assembly_detects_in_place_rotation_and_rejects_self_comparison(self):
        home = F.Doc('Assy', did='urn:A')
        d = F.FakeDesign(home)
        top = F.Component('Leg', home)
        sub = F.Component('Sub', home)
        part = F.Component('Joint', home, [('J', 'Steel')])
        sub.add(part)
        top.add(sub)
        d.rootComponent.add(top)
        d.build()
        leg_occ = d.by_path()['Leg:1']
        sub_occ = leg_occ.childOccurrences[0]
        part_occ = sub_occ.childOccurrences[0]
        # Definition in sub has identity transform, instance rotated 15 deg in place
        def_occ = F.Occurrence(d, part, 'Joint:1', None)
        def_occ.transform2 = F.Matrix3D.identity()
        sub.occurrences.append(def_occ)
        part_occ.nativeObject = def_occ
        part_occ.transform2 = F.Matrix3D.rot_z(15.0)
        moved = mir._moved_in_assembly(leg_occ)
        self.assertEqual(len(moved), 1)
        self.assertAlmostEqual(moved[0][3], 15.0, places=3)

        # Self-comparison rejected
        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Leg:1', mirror='Leg:1')
        lines, diffs, _ = mir.mirror_report(d, cfg)
        self.assertEqual(diffs, 1)
        self.assertIn('same occurrence', lines[0])

    def test_non_solid_and_placeholder_excluded_from_mass(self):
        home = F.Doc('Assy', did='urn:A')
        d = F.FakeDesign(home)
        c1 = F.Component('Arm', home, [('Solid', PA6), ('FOV_cone', 'Massless Optical Reference')])
        surf = F.NativeBody(c1, 'Patch', PA6, is_solid=False, mass_kg=0.5)
        c1.bRepBodies.append(surf)
        c2 = F.Component('Arm (Mirror)', home, [('Solid', PA6), ('FOV_cone', 'Massless Optical Reference')])
        surf2 = F.NativeBody(c2, 'Patch', PA6, is_solid=False, mass_kg=0.5)
        c2.bRepBodies.append(surf2)
        d.rootComponent.add(c1)
        d.rootComponent.add(c2)
        d.build()
        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Arm:1', mirror='Arm (Mirror):1')
        lines, diffs, _ = mir.mirror_report(d, cfg)
        self.assertEqual(diffs, 0)
        self.assertTrue(any('Excluded from mass totals' in l for l in lines), str(lines))

    def test_printed_material_takes_precedence_over_placeholder_name_pattern(self):
        home = F.Doc('Assy', did='urn:A')
        d = F.FakeDesign(home)
        c1 = F.Component('Shroud', home, [('Camera_FOV_Shroud', PA6)])
        c1.bRepBodies[0].mass_kg = 0.012
        c2 = F.Component('Shroud (Mirror)', home, [('Camera_FOV_Shroud', PA6)])
        c2.bRepBodies[0].mass_kg = 0.012
        d.rootComponent.add(c1)
        d.rootComponent.add(c2)
        d.build()
        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Shroud:1', mirror='Shroud (Mirror):1')
        lines, diffs, info = mir.mirror_report(d, cfg)
        self.assertEqual(diffs, 0)
        self.assertEqual(info['unique'], 2)
        self.assertFalse(any('Excluded from mass totals' in l for l in lines), str(lines))
        self.assertTrue(any('12.000 / 12.000 g' in l for l in lines), str(lines))


class SelfTestHardeningTest(unittest.TestCase):
    def tearDown(self):
        st.stop()
        ui.STATE['busy'] = False

    def test_timers_cancelled_busy_released_and_do_check_safe_when_cleared(self):
        st.T.clear()
        st.do_check()  # Must not raise when T is empty
        st.T.update(stage='probe', lines=[], docs=[], owns_busy=True)
        ui.STATE['busy'] = True
        tm = st.later(60.0, 'check')
        self.assertEqual(len(st.TIMERS), 1)
        st.PROBE_HANDLERS.append('h')
        st.step(F.types.SimpleNamespace(additionalInfo='probe_timeout'))
        self.assertFalse(ui.STATE['busy'])
        self.assertEqual(st.TIMERS, [])
        self.assertEqual(st.PROBE_HANDLERS, [])
        tm.join(timeout=1.0)
        self.assertFalse(tm.is_alive())


def _find_undefined_globals(path):
    """Lightweight lexical-scope AST analyzer checking for undefined free/global names."""
    with open(path, encoding='utf-8') as f:
        tree = ast.parse(f.read(), filename=path)

    builtin_names = set(dir(builtins)) | {'__file__', '__name__', '__package__', '__doc__', '__spec__'}
    undefined = []

    def bound_in_target(target, out):
        if isinstance(target, ast.Name):
            out.add(target.id)
        elif isinstance(target, (ast.Tuple, ast.List)):
            for elt in target.elts:
                bound_in_target(elt, out)
        elif isinstance(target, ast.Starred):
            bound_in_target(target.value, out)

    def collect_scope_defs(stmts):
        defs = set()
        for node in stmts:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                defs.add(node.name)
            elif isinstance(node, ast.Import):
                for a in node.names:
                    defs.add(a.asname or a.name.split('.')[0])
            elif isinstance(node, ast.ImportFrom):
                for a in node.names:
                    if a.name != '*':
                        defs.add(a.asname or a.name)
            elif isinstance(node, ast.Assign):
                for t in node.targets:
                    bound_in_target(t, defs)
            elif isinstance(node, ast.AnnAssign):
                bound_in_target(node.target, defs)
            elif isinstance(node, ast.AugAssign):
                bound_in_target(node.target, defs)
            elif isinstance(node, (ast.For, ast.AsyncFor)):
                bound_in_target(node.target, defs)
                defs |= collect_scope_defs(node.body) | collect_scope_defs(node.orelse)
            elif isinstance(node, (ast.With, ast.AsyncWith)):
                for item in node.items:
                    if item.optional_vars is not None:
                        bound_in_target(item.optional_vars, defs)
                defs |= collect_scope_defs(node.body)
            elif isinstance(node, ast.If):
                defs |= collect_scope_defs(node.body) | collect_scope_defs(node.orelse)
            elif isinstance(node, ast.While):
                defs |= collect_scope_defs(node.body) | collect_scope_defs(node.orelse)
            elif isinstance(node, ast.Try):
                defs |= collect_scope_defs(node.body) | collect_scope_defs(node.orelse) | collect_scope_defs(node.finalbody)
                for h in node.handlers:
                    if h.name:
                        defs.add(h.name)
                    defs |= collect_scope_defs(h.body)
            elif hasattr(ast, 'TryStar') and isinstance(node, ast.TryStar):
                defs |= collect_scope_defs(node.body) | collect_scope_defs(node.orelse) | collect_scope_defs(node.finalbody)
                for h in node.handlers:
                    if h.name:
                        defs.add(h.name)
                    defs |= collect_scope_defs(h.body)
            elif isinstance(node, ast.NamedExpr):
                bound_in_target(node.target, defs)
        return defs

    def collect_walrus(node, out):
        for child in ast.walk(node):
            if isinstance(child, ast.NamedExpr):
                bound_in_target(child.target, out)

    def check_expr(node, env):
        if node is None:
            return
        if isinstance(node, ast.Name):
            if isinstance(node.ctx, ast.Load) and node.id not in env:
                undefined.append((node.lineno, node.id))
            return
        if isinstance(node, ast.Lambda):
            args = {a.arg for a in (list(node.args.posonlyargs) + list(node.args.args)
                                    + list(node.args.kwonlyargs))}
            if node.args.vararg:
                args.add(node.args.vararg.arg)
            if node.args.kwarg:
                args.add(node.args.kwarg.arg)
            for d in list(node.args.defaults) + [x for x in node.args.kw_defaults if x is not None]:
                check_expr(d, env)
            check_expr(node.body, env | args)
            return
        if isinstance(node, (ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)):
            cur = set(env)
            for gen in node.generators:
                check_expr(gen.iter, cur)
                bound_in_target(gen.target, cur)
                for cond in gen.ifs:
                    check_expr(cond, cur)
            if isinstance(node, ast.DictComp):
                check_expr(node.key, cur)
                check_expr(node.value, cur)
            else:
                check_expr(node.elt, cur)
            return
        if isinstance(node, ast.NamedExpr):
            check_expr(node.value, env)
            return
        for child in ast.iter_child_nodes(node):
            check_expr(child, env)

    def check_block(stmts, env):
        for node in stmts:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                for dec in node.decorator_list:
                    check_expr(dec, env)
                for d in list(node.args.defaults) + [x for x in node.args.kw_defaults if x is not None]:
                    check_expr(d, env)
                args = {a.arg for a in (list(node.args.posonlyargs) + list(node.args.args)
                                        + list(node.args.kwonlyargs))}
                if node.args.vararg:
                    args.add(node.args.vararg.arg)
                if node.args.kwarg:
                    args.add(node.args.kwarg.arg)
                local_defs = collect_scope_defs(node.body)
                for s in node.body:
                    collect_walrus(s, local_defs)
                check_block(node.body, env | args | local_defs)
            elif isinstance(node, ast.ClassDef):
                for dec in node.decorator_list:
                    check_expr(dec, env)
                for b in node.bases:
                    check_expr(b, env)
                for kw in node.keywords:
                    check_expr(kw.value, env)
                cls_defs = collect_scope_defs(node.body)
                check_block(node.body, env | cls_defs)
            elif isinstance(node, (ast.Import, ast.ImportFrom, ast.Global, ast.Nonlocal, ast.Pass, ast.Break, ast.Continue)):
                continue
            elif isinstance(node, ast.If):
                check_expr(node.test, env)
                check_block(node.body, env)
                check_block(node.orelse, env)
            elif isinstance(node, ast.While):
                check_expr(node.test, env)
                check_block(node.body, env)
                check_block(node.orelse, env)
            elif isinstance(node, (ast.For, ast.AsyncFor)):
                check_expr(node.iter, env)
                check_block(node.body, env)
                check_block(node.orelse, env)
            elif isinstance(node, (ast.With, ast.AsyncWith)):
                for item in node.items:
                    check_expr(item.context_expr, env)
                check_block(node.body, env)
            elif isinstance(node, ast.Try):
                check_block(node.body, env)
                for h in node.handlers:
                    check_expr(h.type, env)
                    h_env = env | ({h.name} if h.name else set())
                    check_block(h.body, h_env)
                check_block(node.orelse, env)
                check_block(node.finalbody, env)
            else:
                check_expr(node, env)

    mod_defs = collect_scope_defs(tree.body)
    for s in tree.body:
        collect_walrus(s, mod_defs)
    check_block(tree.body, builtin_names | mod_defs)
    return undefined


class OverhaulAuditTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self._data_dir = core.data_dir
        core.data_dir = lambda *p: os.path.join(self.tmp, *p)
        iso.MEMORY.clear()
        ph.SHOWN.clear()
        pw.EVENT.clear()
        ui.UI.messages.clear()
        app = F.Application.get()
        app.documents.clear()
        app.materialLibraries.clear()
        app.favoriteAppearances.clear()
        app.isOffLine = False
        F.reset_ipc()

    def tearDown(self):
        core.data_dir = self._data_dir
        iso.MEMORY.clear()
        ph.SHOWN.clear()
        pw.EVENT.clear()
        shutil.rmtree(self.tmp, ignore_errors=True)

    @contextlib.contextmanager
    def _assert_no_warnings(self):
        records = []

        class _Cap(logging.Handler):
            def emit(self, record):
                if record.levelno >= logging.WARNING:
                    records.append(record.getMessage())

        logger = logging.getLogger('PrintPrepTools')
        h = _Cap()
        logger.addHandler(h)
        try:
            yield
        finally:
            logger.removeHandler(h)
        self.assertEqual(records, [], 'Unexpected warnings: {}'.format(records))

    # ---- Static AST & shipped config.json checks ----

    def test_ast_no_undefined_globals_across_all_addon_modules(self):
        pkg_dir = os.path.join(os.path.dirname(HERE), 'PrintPrepTools')
        py_files = sorted(glob.glob(os.path.join(pkg_dir, '*.py')))
        self.assertGreaterEqual(len(py_files), 10)
        for p in py_files:
            undef = _find_undefined_globals(p)
            self.assertEqual(undef, [], 'Undefined names in {}: {}'.format(os.path.basename(p), undef))

    def test_shipped_config_json_loads_with_zero_warnings(self):
        cfg_path = os.path.join(os.path.dirname(HERE), 'PrintPrepTools', 'config.json')
        self.assertTrue(os.path.isfile(cfg_path))
        with self._assert_no_warnings():
            cfg = core.load_config(cfg_path)
        self.assertEqual(cfg['schema'], 3)
        self.assertTrue(cfg['printed_materials'])
        self.assertIsInstance(cfg['features'], dict)

    # ---- Finding 1: Top-down COTS-pruned & component-cached Scan ----

    def test_scan_caches_components_and_prunes_repeated_cots_subtrees(self):
        home, cots_doc = F.Doc('Robot'), F.Doc('COTS_Pack')
        d = F.FakeDesign(home)
        bolt = F.Component('M3_Bolt', cots_doc, [('BoltBody', 'Steel')])
        washer = F.Component('M3_Washer', cots_doc, [('WasherBody', 'Steel')])
        motor = F.Component('Motor_Assy', cots_doc, [('Stator', 'Copper')])
        motor.add(bolt, 6)
        motor.add(washer, 6)
        # 12 repeated motor sub-assemblies (12 * 13 = 156 COTS occurrences)
        d.rootComponent.add(motor, 12)
        # Plus 2 printed brackets
        bracket = F.Component('PrintedBracket', home, [('Body1', PA6)])
        d.rootComponent.add(bracket, 2)
        d.build()

        F.reset_ipc()
        scan = core.Scan(d, CFG, include_placeholders=False)
        self.assertEqual(len(scan.printed), 2)
        self.assertEqual(scan.placeholders, [])
        self.assertEqual(scan.count, 12 * 13 + 2)
        # Proxies created ONLY for the 2 matching printed occurrences, NEVER for the 156 COTS occurrences!
        self.assertEqual(F.IPC['occ_bRepBodies'], 2)
        # Material read once per unique component definition (4 definitions: Motor, Bolt, Washer, Bracket), not 158!
        self.assertEqual(F.IPC['material_reads'], 4)
        # Motor subtree walked ONCE on first instance, pruned in O(1) on the remaining 11 instances!
        self.assertLess(F.IPC['occ_childOccurrences'], 20)

    def test_scan_include_flags_skip_unused_work_and_fallback_without_occurrences(self):
        home = F.Doc('FlagTest')
        d = F.FakeDesign(home)
        d.rootComponent.add(F.Component('P', home, [('Camera_FOV_Shroud', PA6)]))
        d.rootComponent.add(F.Component('Ref', home, [('FOV_cone', 'Massless Optical Reference')]))
        d.build()

        bad_rx_cfg = json.loads(json.dumps(CFG))
        bad_rx_cfg['placeholder']['name_patterns'] = ['[invalid(regex']
        # include_placeholders=False must not even compile placeholder regexes (no warning logged)
        with self._assert_no_warnings():
            s_only_p = core.Scan(d, bad_rx_cfg, include_printed=True, include_placeholders=False)
        self.assertEqual(len(s_only_p.printed), 1)
        self.assertEqual(s_only_p.placeholders, [])

        # include_printed=False finds only real placeholders, keeps printed FOV shroud excluded, and avoids proxy for P
        F.reset_ipc()
        s_only_ph = core.Scan(d, CFG, include_printed=False, include_placeholders=True)
        self.assertEqual(s_only_ph.printed, [])
        self.assertEqual(len(s_only_ph.placeholders), 1)
        self.assertEqual(s_only_ph.placeholders[0][1].name, 'FOV_cone')
        self.assertEqual(F.IPC['occ_bRepBodies'], 1)

        # Graceful fallback when a mock root lacks .occurrences
        class _AllOnlyRoot:
            bRepBodies = F.FList()
            allOccurrences = d.rootComponent.allOccurrences

        mock_des = F.types.SimpleNamespace(rootComponent=_AllOnlyRoot())
        s_fb = core.Scan(mock_des, CFG)
        self.assertEqual(len(s_fb.printed), 1)
        self.assertEqual(len(s_fb.placeholders), 1)

    # ---- Finding 2: creationId tab-safety across Untitled tabs ----

    def test_two_untitled_tabs_never_collide_across_features(self):
        app = F.Application.get()
        u1 = F.Doc('Untitled', unsaved=True)
        u2 = F.Doc('Untitled', unsaved=True)
        d1 = F.FakeDesign(u1)
        d2 = F.FakeDesign(u2)
        d1.rootComponent.add(F.Component('Part1', u1, [('P1', PA6), ('FOV_1', 'Massless Optical Reference')]))
        d2.rootComponent.add(F.Component('Part2', u2, [('P2', PA6), ('FOV_2', 'Massless Optical Reference')]))
        d1.build()
        d2.build()
        app.documents.extend([u1, u2])

        self.assertNotEqual(core.tab_id(u1), core.tab_id(u2))
        self.assertNotEqual(core.doc_id(u1), core.doc_id(u2))

        # Owner distinguishes u1 vs u2 components
        own1 = vis.Owner(d1)
        self.assertTrue(own1.owned(d1.by_path()['Part1:1'].component))
        self.assertFalse(own1.owned(d2.by_path()['Part2:1'].component))

        # modified_docs() distinguishes two "Untitled" tabs
        u1.isModified = True
        u2.isModified = True
        mod = core.modified_docs(app)
        self.assertIn(core.tab_id(u1), mod)
        self.assertIn(core.tab_id(u2), mod)
        self.assertEqual(len(mod), 2)

        # Placeholders SHOWN state stays isolated per Untitled tab
        ui.CFG.clear()
        ui.CFG.update(CFG)
        u1.activate()
        ph.execute(None)  # hides u1's placeholder -> SHOWN[u1] = False
        ph.execute(None)  # shows u1's placeholder -> SHOWN[u1] = True
        self.assertTrue(ph.SHOWN.get(core.doc_id(u1)))
        self.assertNotIn(core.doc_id(u2), ph.SHOWN)

        # Paint White: find_appearance with skip_design=d1 still sees appearance in u2
        d2.appearances.append(F.Appearance(CFG['appearance'], owner_doc=u2))
        found, from_lib = pw.find_appearance(app, CFG['appearance'], skip_design=d1)
        self.assertIsNotNone(found)
        self.assertFalse(from_lib)

        # Paint White: switching from u1 to u2 before execute() is caught
        u2.activate()
        inputs_pw = F.FList([
            F.types.SimpleNamespace(id='pp_end', value=True),
            F.types.SimpleNamespace(id='pp_linked', value=False),
        ])
        pw.execute(F.types.SimpleNamespace(command=F.FakeCommand(inputs=inputs_pw)),
                   {'local': {'change': [], 'white': []}, 'linked': {}, 'overrides': [], 'errors': []},
                   expected_doc_id=core.doc_id(u1), expected_tab_id=core.tab_id(u1))
        self.assertIn('active document changed', ui.UI.messages[-1][1].lower())

        # Export 3MF: switching from u1 to u2 before execute() is caught
        ui.UI.messages.clear()
        inputs_ex = F.FList([F.types.SimpleNamespace(id='pp_visible', value=True)])
        exp.execute(F.types.SimpleNamespace(command=F.FakeCommand(inputs=inputs_ex)),
                    [], expected_doc_id=core.doc_id(u1), expected_tab_id=core.tab_id(u1))
        self.assertIn('active document changed', ui.UI.messages[-1][1].lower())

    # ---- Finding 3: structural_Density unit normalization ----

    def test_density_unit_normalization_to_g_cm3(self):
        cases = [
            ('Rho_kg_mm3', 1e-6, 'kg/mm^3', 1.0),
            ('Rho_kg_mm3_uni', 1.2e-6, ' kg / mm³ ', 1.2),
            ('Rho_kg_m3', 1200.0, 'kg/m^3', 1.2),
            ('Rho_kg_cm3', 0.0012, 'KG/CM3', 1.2),
            ('Rho_g_cm3', 1.25, 'g/cm^3', 1.25),
            ('Rho_g_mm3', 0.00125, 'g/mm^3', 1.25),
            ('Rho_g_m3', 1250000.0, 'g/m^3', 1.25),
            ('Rho_legacy_no_units', 0.85, '', 0.85),
        ]
        for name, raw, units, expected in cases:
            m = F.Material(name, density=raw, units=units)
            self.assertAlmostEqual(core.density(m), expected, places=6, msg=name)

        # Scan with max_density = 0.05 g/cm^3 excludes 1e-6 kg/mm^3 (1.0 g/cm^3) and includes 1e-8 kg/mm^3 (0.01 g/cm^3)
        home = F.Doc('DensityScan')
        F.mat('WaterLike', density=1e-6, units='kg/mm^3')
        F.mat('FoamLike', density=1e-8, units='kg/mm^3')
        d = F.FakeDesign(home, root_bodies=[('Heavy', 'WaterLike'), ('Light', 'FoamLike')]).build()
        cfg = json.loads(json.dumps(CFG))
        cfg['placeholder']['max_density'] = 0.05
        scan = core.Scan(d, cfg)
        self.assertEqual([b.name for _, b in scan.placeholders], ['Light'])

    # ---- Findings 4, 5, 11: Mirror Check live body-union AABB, native mass, spatial hash & 180-deg CoM ----

    def test_mirror_check_live_body_union_aabb_ignores_polluted_occ_and_placeholders(self):
        doc_l, doc_r = F.Doc('L', did='urn:ML'), F.Doc('R', did='urn:MR')
        home = F.Doc('Assy', did='urn:MA')
        d = F.FakeDesign(home)

        top_l = F.Component('Leg', doc_l)
        part_l = F.Component('Bracket', doc_l, [('SolidPart', PA6), ('FOV_cone', 'Massless Optical Reference')])
        ph_only_l = F.Component('KeepoutOnly', doc_l, [('Keepout_1', 'Massless Optical Reference')])
        top_l.add(part_l)
        top_l.add(ph_only_l)

        top_r = F.Component('Leg (Mirror)', doc_r)
        part_r = F.Component('Bracket (Mirror)', doc_r, [('SolidPart', PA6), ('FOV_cone', 'Massless Optical Reference')])
        ph_only_r = F.Component('KeepoutOnly (Mirror)', doc_r, [('Keepout_1', 'Massless Optical Reference')])
        top_r.add(part_r)
        top_r.add(ph_only_r)

        d.rootComponent.add(top_l)
        d.rootComponent.add(top_r)
        d.build()

        by = d.by_path()
        ol = by['Leg:1+Bracket:1']
        or_ = by['Leg (Mirror):1+Bracket (Mirror):1']
        # Pollute occ.boundingBox wildly (stale / asymmetric) and give placeholder body an asymmetric bbox!
        ol.boundingBox = F.BoundingBox3D((0, 0, 0), (99, 99, 99))
        or_.boundingBox = F.BoundingBox3D((-5, -5, -5), (5, 5, 5))
        ol.body_bounding_boxes['SolidPart'] = F.BoundingBox3D((2.0, 0.0, 0.0), (4.0, 1.0, 1.0))
        ol.body_bounding_boxes['FOV_cone'] = F.BoundingBox3D((0.0, 0.0, 0.0), (50.0, 50.0, 50.0))
        or_.body_bounding_boxes['SolidPart'] = F.BoundingBox3D((-4.0, 0.0, 0.0), (-2.0, 1.0, 1.0))
        or_.body_bounding_boxes['FOV_cone'] = F.BoundingBox3D((-1.0, 0.0, 0.0), (0.0, 1.0, 1.0))

        # Placeholder-only occurrence has wildly unmirrored boxes -> must be completely skipped!
        by['Leg:1+KeepoutOnly:1'].boundingBox = F.BoundingBox3D((10, 0, 0), (20, 1, 1))
        by['Leg (Mirror):1+KeepoutOnly (Mirror):1'].boundingBox = F.BoundingBox3D((80, 0, 0), (90, 1, 1))

        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Leg:1', mirror='Leg (Mirror):1')
        F.reset_ipc()
        lines, diffs, _ = mir.mirror_report(d, cfg)
        self.assertEqual(diffs, 0, str(lines))
        # Mass must have been computed on NativeBody directly, zero ProxyBody mass calls!
        self.assertEqual(F.IPC['proxy_mass_calls'], 0)
        self.assertGreater(F.IPC['native_mass_calls'], 0)

    def test_mirror_check_spatial_hash_and_180_deg_asymmetric_com_flip(self):
        # 1) Spatial-hash fast path with 120 mirrored bolts + 1 shifted bolt
        list_a = []
        list_b = []
        for i in range(120):
            x = float(i * 10 + 10)
            list_a.append(((x, 0.0, 0.0), (x - 2.0, -2.0, -2.0), (x + 2.0, 2.0, 2.0)))
            list_b.append(((-x, 0.0, 0.0), (-x - 2.0, -2.0, -2.0), (-x + 2.0, 2.0, 2.0)))
        list_a.append(((500.0, 0.0, 0.0), (498.0, -2.0, -2.0), (502.0, 2.0, 2.0)))
        list_b.append(((-500.0, 15.0, 0.0), (-502.0, 13.0, -2.0), (-498.0, 17.0, 2.0)))
        matched = mir._match_bijective(list_a, list_b, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), tol=0.5)
        self.assertEqual(len(matched), 121)
        self.assertAlmostEqual(max(c for c, _, _ in matched), 15.0, places=5)

        # 2) 180-deg flip of asymmetric L-bracket inside identical AABB caught via reflected CoM
        doc_l, doc_r, home = F.Doc('L2', did='urn:L2'), F.Doc('R2', did='urn:R2'), F.Doc('H2', did='urn:H2')
        d = F.FakeDesign(home)
        tl, tr = F.Component('Leg', doc_l), F.Component('Leg (Mirror)', doc_r)
        bl = F.Component('LBracket', doc_l)
        br = F.Component('LBracket (Mirror)', doc_r)
        # Identical mirrored AABBs [2,4]x[0,2]x[0,2] cm vs [-4,-2]x[0,2]x[0,2] cm,
        # but left CoM is near y=0.4 cm while right is flipped 180 deg so CoM is at y=1.6 cm!
        bl.bRepBodies.append(F.NativeBody(bl, 'B', PA6, mass_kg=0.05,
                                          bounding_box=F.BoundingBox3D((2, 0, 0), (4, 2, 2)),
                                          center_of_mass=(3.0, 0.4, 1.0)))
        br.bRepBodies.append(F.NativeBody(br, 'B', PA6, mass_kg=0.05,
                                          bounding_box=F.BoundingBox3D((-4, 0, 0), (-2, 2, 2)),
                                          center_of_mass=(-3.0, 1.6, 1.0)))
        tl.add(bl)
        tr.add(br)
        d.rootComponent.add(tl)
        d.rootComponent.add(tr)
        d.build()
        cfg = json.loads(json.dumps(CFG))
        cfg['mirror'].update(original='Leg:1', mirror='Leg (Mirror):1')
        lines, diffs, _ = mir.mirror_report(d, cfg)
        self.assertGreater(diffs, 0)
        self.assertTrue(any('orientation/CoM' in l for l in lines), str(lines))

    # ---- Findings 8 & 10: Isolate entityToken duplicate Solid1, schema-1 fallback, rollback ----

    def test_isolate_duplicate_solid1_entity_token_and_schema1_fallback_and_rollback(self):
        home = F.Doc('StepImport', did='urn:step')
        d = F.FakeDesign(home)
        comp = F.Component('ImportedPart', home)
        b_print = F.NativeBody(comp, 'Solid1', PA6, entity_token='tok-printed-1')
        b_steel = F.NativeBody(comp, 'Solid1', 'Steel', entity_token='tok-steel-2')
        comp.bRepBodies.extend([b_print, b_steel])
        d.rootComponent.add(comp)
        d.build()

        # Plan & apply isolate: ONLY tok-steel-2 hidden, tok-printed-1 stays visible!
        scan = core.Scan(d, CFG, include_placeholders=False)
        changes, rep = iso.plan_isolate(d, CFG, scan.printed)
        self.assertEqual(rep['targets'], 1)
        vis.apply(changes)
        self.assertTrue(b_print._on)
        self.assertFalse(b_steel._on)

        # Schema-2 snapshot stores entityToken and restores the exact hidden Solid1 (not the first Solid1!)
        snap = json.loads(json.dumps(iso.snapshot(d, changes, rep)))
        self.assertEqual(snap['schema'], 2)
        self.assertEqual(len(snap['body'][0]), 4)
        self.assertEqual(snap['body'][0][3], 'tok-steel-2')
        self.assertTrue(iso._valid_snapshot(snap, home))
        rc, missing = iso.restore_changes(d, snap)
        self.assertEqual(missing, 0)
        vis.apply(rc)
        self.assertTrue(b_print._on)
        self.assertTrue(b_steel._on)

        # Schema-1 snapshot (3-element body row without token) still validates & restores via itemByName
        b_print._on = False
        s1 = {'schema': 1, 'doc_id': 'urn:step', 'occ': [], 'body': [['ImportedPart:1', 'Solid1', True]], 'folder': []}
        self.assertTrue(iso._valid_snapshot(s1, home))
        rc1, miss1 = iso.restore_changes(d, s1)
        self.assertEqual(miss1, 0)
        vis.apply(rc1)
        self.assertTrue(b_print._on)

        # Rollback on exception inside run_changes()
        ui.CFG.clear()
        ui.CFG.update(CFG)
        orig_run = ui.run_changes
        ui.run_changes = lambda _c, _w: (_ for _ in ()).throw(RuntimeError('API exploded'))
        try:
            with self.assertRaises(RuntimeError):
                iso._isolate(d)
        finally:
            ui.run_changes = orig_run
        self.assertIsNone(iso.isolation_state(d), 'snapshot must be cleared if run_changes raises')

        # Rollback on zero writes (all writes fail)
        ui.run_changes = lambda ch, _w: (0, True)
        try:
            lines, isolated = iso._isolate(d)
        finally:
            ui.run_changes = orig_run
        self.assertFalse(isolated)
        self.assertIn('discarded', lines[0].lower())
        self.assertIsNone(iso.isolation_state(d), 'snapshot must be cleared when writes == 0')

    # ---- Findings 6, 7, 8, 9, 10: Paint White library cache + SWIG fix + local whiten_source + Placeholders + UI ----

    def test_paint_white_library_cache_swig_fix_local_whiten_and_home_tab_id(self):
        app = F.Application.get()
        # 1) SWIG fresh-proxy bug fix: library returns a new Appearance object every call, addByCopy fails
        doc_a = F.Doc('A', did='urn:pwa')
        da = F.FakeDesign(doc_a)
        app.documents.append(doc_a)
        app.materialLibraries.append(F.MaterialLibrary('Fusion Lib', [CFG['appearance']], fresh_proxies=True))
        calls = []

        def fail_add(_src, _name):
            calls.append(1)
            return None

        da.appearances.addByCopy = fail_add
        F.reset_ipc()
        with self.assertRaises(RuntimeError):
            pw.ensure_appearance(app, da, CFG)
        # Must NOT retry the same failing library appearance a second time!
        self.assertEqual(len(calls), 1)
        self.assertEqual(F.IPC['materialLibraries_scans'], 2)  # 1 for primary, 1 for fallback

        # 2) Shared lib_cache across a batch of 3 linked docs scans libraries at most ONCE
        app.documents.clear()
        app.materialLibraries.clear()
        app.favoriteAppearances.clear()
        app.materialLibraries.append(F.MaterialLibrary('Fusion Lib', [CFG['appearance']]))
        home = F.Doc('HomeAssy', did='urn:home')
        F.FakeDesign(home)
        other = F.Doc('OtherTab', did='urn:other')
        F.FakeDesign(other)
        nested_ext = F.Doc('NestedCOTS', did='urn:cots')
        nested_comp = F.Component('COTS', nested_ext, [('Fastener', 'Steel')])

        linked_docs = []
        for idx in range(3):
            ld = F.Doc('Src{}'.format(idx), did='urn:src:{}'.format(idx))
            ldes = F.FakeDesign(ld, root_bodies=[('Print{}'.format(idx), PA6)])
            ldes.rootComponent.add(nested_comp, 5)  # linked COTS inside linked source!
            ldes.build()
            ld.isModified = False
            linked_docs.append(ld)
        app.documents.extend([home, other] + linked_docs)
        # Simulate user switching to OtherTab between fireCustomEvent and linked_apply!
        other.activate()
        ui.CFG.clear()
        ui.CFG.update(CFG)
        F.reset_ipc()
        payload = json.dumps({
            'groups': [['urn:src:{}'.format(i), 'Src{}'.format(i)] for i in range(3)],
            'summary': ['Local: 0 changed'],
            'home_tab_id': core.tab_id(home),
        })
        pw.EVENT['pending'] = True
        pw.linked_apply(F.types.SimpleNamespace(additionalInfo=payload))
        self.assertNotIn('pending', pw.EVENT)
        # Libraries & favorites scanned ONCE total across all 3 linked source docs!
        self.assertEqual(F.IPC['materialLibraries_scans'], 1)
        self.assertEqual(F.IPC['favoriteAppearances_scans'], 1)
        # Local-only whiten_source never created any occurrence body proxies!
        self.assertEqual(F.IPC['occ_bRepBodies'], 0)
        # All 3 linked source docs were painted
        for i, ld in enumerate(linked_docs):
            self.assertEqual(ld.design.rootComponent.bRepBodies[0].appearance.name, CFG['appearance'])
        # Original home tab was reactivated (not OtherTab!)
        self.assertIs(app.activeDocument, home)

    def test_placeholders_zero_writes_does_not_flip_state_or_icon(self):
        home, ext = F.Doc('Home', did='urn:phh'), F.Doc('Linked', did='urn:phl')
        d = F.FakeDesign(home)
        # Only placeholder is inside a mixed linked component -> 0 writable changes!
        d.rootComponent.add(F.Component('Sensor', ext, [('Body', 'Aluminum'), ('FOV', 'Massless Optical Reference')]))
        d.build()
        ui.APP.activeProduct = d
        ui.CFG.clear()
        ui.CFG.update(CFG)
        did = core.doc_id(home)
        ph.SHOWN[did] = True
        ph.execute(None)
        self.assertTrue(ph.SHOWN[did], 'SHOWN must not flip when writes == 0')

    def test_export_hand_off_non_blocking_and_ui_safe_hide_and_throttled_ticker(self):
        # 1) hand_off returns '' without killing process on TimeoutExpired, and reports stderr on non-zero exit
        orig_popen = exp.subprocess.Popen

        class _SlowProc:
            def __init__(self, *_a, **_kw):
                self.returncode = None
                self.stderr = F.types.SimpleNamespace(closed=False, close=lambda: setattr(self.stderr, 'closed', True))

            def communicate(self, timeout=None):
                raise subprocess.TimeoutExpired(cmd='open', timeout=timeout)

        exp.subprocess.Popen = _SlowProc
        try:
            self.assertEqual(exp.hand_off('Bambu Studio', ['/tmp/a.3mf']), '')
        finally:
            exp.subprocess.Popen = orig_popen

        class _FailProc:
            returncode = 1
            stderr = None

            def __init__(self, *_a, **_kw):
                pass

            def communicate(self, timeout=None):
                return '', 'Unable to find application named BadApp'

        exp.subprocess.Popen = _FailProc
        try:
            self.assertIn('BadApp', exp.hand_off('BadApp', ['/tmp/a.3mf']))
        finally:
            exp.subprocess.Popen = orig_popen

        # 2) safe_hide never raises even if prog.hide() explodes
        bad_prog = F.types.SimpleNamespace(hide=lambda: (_ for _ in ()).throw(RuntimeError('hide boom')))
        ui.safe_hide(bad_prog)  # must not raise

        # 3) ticker throttles adsk.doEvents() via perf_counter
        prog = F.FakeProgressDialog()
        ev_calls = []
        orig_ev = F.adsk.doEvents
        orig_pc = ui.time.perf_counter
        t_now = [100.0]
        F.adsk.doEvents = lambda: ev_calls.append(t_now[0])
        ui.time.perf_counter = lambda: t_now[0]
        try:
            tk = ui.ticker(prog, 'Export', interval=0.15)
            tk(0, 'A')           # fires immediately
            t_now[0] = 100.05
            tk(1, 'B')           # throttled
            t_now[0] = 100.10
            tk(2, 'C')           # throttled
            t_now[0] = 100.20
            tk(3, 'D')           # fires again
            self.assertEqual(len(ev_calls), 2)
        finally:
            F.adsk.doEvents = orig_ev
            ui.time.perf_counter = orig_pc

        # 4) export_groups checks p.isVisible at most once per proxy
        home = F.Doc('VisCount', did='urn:vc')
        d = F.FakeDesign(home)
        part = F.Component('P', home, [('Body1', PA6)])
        d.rootComponent.add(part, 2)
        d.build()
        vis_reads = []
        scan = core.Scan(d, CFG, include_placeholders=False)

        class _CountingProxy:
            def __init__(self, inner):
                self._inner = inner
                self.name = inner.name
                self.nativeObject = inner.nativeObject
                self.parentComponent = inner.parentComponent
                self.entityToken = inner.entityToken

            @property
            def isVisible(self):
                vis_reads.append(self._inner.assemblyContext.fullPathName)
                return self._inner.isVisible

        d.by_path()['P:1']._on = False
        scan.printed = [(o, _CountingProxy(b)) for o, b in scan.printed]
        groups = exp.export_groups(d, scan)
        self.assertEqual(len(groups), 1)
        self.assertTrue(groups[0][3])
        self.assertEqual(vis_reads, ['P:1', 'P:2'], 'each proxy isVisible must be read at most once')


if __name__ == '__main__':
    unittest.main()

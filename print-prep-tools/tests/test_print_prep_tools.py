"""Pure-python tests for the Print Prep Tools logic (no Fusion needed):

    python3 -m unittest discover -s tests -v
"""

import json
import os
import shutil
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


if __name__ == '__main__':
    unittest.main()

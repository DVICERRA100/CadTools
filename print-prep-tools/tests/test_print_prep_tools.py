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
import pp_core as core  # noqa: E402
import pp_visibility as vis  # noqa: E402
import feature_isolate as iso  # noqa: E402
import feature_placeholders as ph  # noqa: E402
import feature_export_3mf as exp  # noqa: E402
import feature_mirror_check as mir  # noqa: E402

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
        self.assertIn('6 occurrence(s)', scan.error_text())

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


if __name__ == '__main__':
    unittest.main()

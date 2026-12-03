"""Shared logic: settings, documents, occurrences and the body scan every feature starts from."""

import json
import logging
import os
import re
import shutil
import sys

import adsk.core
import adsk.fusion

SCHEMA = 3
DATA_NAME = 'PrintPrepTools'
LEGACY_DATA_NAME = 'CricketTools'

DEFAULTS = {
    'schema': SCHEMA,
    'dev': False,
    'features': {'isolate_prints': True, 'placeholders': True, 'paint_white': True, 'export_3mf': True,
                 'mirror_check': True},
    'appearance': 'Printed - Flat White',
    'appearance_fallback': 'Plastic - Matte (White)',
    'printed_materials': ['PA6-CF Bambu 50% 6-wall', 'Nylon CF PA12 - 50% Infill'],
    'isolate_include_hidden': False,
    'isolate_linked_bodies': False,
    'placeholder': {'materials': ['Massless Optical Reference', 'Air'], 'max_density': 0.0,
                    'name_patterns': ['FOV', 'placeholder', '^Exclusion_', 'keepout']},
    'mirror': {'original': '', 'mirror': '', 'strip': ['(Mirror)'], 'mass_tolerance_g': 0.01,
               'placement_tolerance_mm': 0.5},
    'export': {'last_folder': '', 'mesh_refinement': 'High',
               'send_to_print_utility': False, 'print_utility': 'Bambu Studio'},
}


# ---------------------------------------------------------------- config / state

def _data_base(name):
    if sys.platform == 'darwin':
        return os.path.expanduser('~/Library/Application Support/' + name)
    return os.path.join(os.environ.get('APPDATA') or os.path.expanduser('~'), name)


def data_dir(*parts):
    return os.path.join(_data_base(DATA_NAME), *parts)


def migrate_legacy_data():
    """Copy the Cricket Tools data folder (export settings, isolation snapshots) on first run.
    The old folder is left in place. Returns the copied path or ''."""
    old, new = _data_base(LEGACY_DATA_NAME), _data_base(DATA_NAME)
    if os.path.isdir(new) or not os.path.isdir(old):
        return ''
    shutil.copytree(old, new)
    return old


def load_config(path):
    """config.json holds settings only and is never written by the add-in."""
    cfg = json.loads(json.dumps(DEFAULTS))
    cfg['schema'] = 1
    if os.path.exists(path):
        with open(path) as f:
            user = json.load(f)
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    return cfg


def load_json(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def save_json(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=2)
        f.write('\n')
    os.replace(tmp, path)


def load_state(path):
    state = load_json(path, {}) or {}
    state.setdefault('schema', 1)
    state.setdefault('export', {})
    return state


# ---------------------------------------------------------------- documents

def doc_name(doc):
    return doc.name.replace('\n', ' ').strip()


def doc_id(doc):
    return doc.dataFile.id if doc.dataFile else doc_name(doc)


def design_of(doc):
    return adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))


def modified_docs(app):
    out = set()
    for i in range(app.documents.count):
        try:
            d = app.documents.item(i)
            if d.isModified:
                out.add(doc_name(d))
        except Exception:
            pass
    return out


def at_timeline_end(design):
    if design.designType != adsk.fusion.DesignTypes.ParametricDesignType:
        return True
    tl = design.timeline
    return tl.markerPosition >= tl.count


# ---------------------------------------------------------------- occurrences

def all_occurrences(root, broken=None):
    """Every occurrence under root. allOccurrences itself raises (InternalValidationError : occ) on
    some assemblies with a broken occurrence; then the tree is walked level by level instead, and
    occurrences that can't be read are skipped and named in broken."""
    out = []
    try:
        occs = root.allOccurrences
        n = occs.count
    except Exception:
        occs = None
    if occs is not None:
        for i in range(n):
            try:
                out.append(occs.item(i))
            except Exception:
                if broken is not None:
                    broken.append('#{}'.format(i))
        return out

    def walk(kids, parent):
        try:
            n = kids.count
        except Exception:
            if broken is not None:
                broken.append(parent + '+*')
            return
        for i in range(n):
            try:
                o = kids.item(i)
                path = o.fullPathName
            except Exception:
                if broken is not None:
                    broken.append('{}+#{}'.format(parent, i))
                continue
            out.append(o)
            try:
                walk(o.childOccurrences, path)
            except Exception:
                if broken is not None:
                    broken.append(path + '+*')

    walk(root.occurrences, '')
    logging.getLogger(DATA_NAME).warning(
        'allOccurrences failed; walked the tree instead: %d occurrence(s), unreadable: %s',
        len(out), ', '.join(broken) if broken else 'none')
    return out


def find_occ(design, name):
    root = design.rootComponent
    try:
        o = root.occurrences.itemByName(name)
        if o:
            return o
    except Exception:
        pass
    for o in all_occurrences(root):
        try:
            if o.name == name:
                return o
        except Exception:
            pass
    return None


def ancestors(occ):
    while occ:
        yield occ
        occ = occ.assemblyContext


# ---------------------------------------------------------------- bodies

def instances(design, errors=None):
    """(occurrence or None, body proxy) for every body instance. Occurrences that can't be read
    (broken external references raise on access) are skipped and named in errors."""
    root = design.rootComponent
    for b in root.bRepBodies:
        yield None, b
    for occ in all_occurrences(root, errors):
        try:
            bodies = list(occ.bRepBodies)
        except Exception:
            if errors is not None:
                errors.append(path_of(occ))
            continue
        for b in bodies:
            yield occ, b


def native(body):
    return body.nativeObject or body


def body_key(body):
    nb = native(body)
    return nb.parentComponent.id, nb.name


def path_of(occ):
    return occ.fullPathName if occ else ''


def mat_name(body):
    return body.material.name if body.material else ''


def app_name(body):
    return body.appearance.name if body.appearance else ''


def is_printed(body, cfg):
    return mat_name(body) in cfg['printed_materials']


_density = {}


def density(material):
    if material is None:
        return None
    if material.name not in _density:
        try:
            p = adsk.core.FloatProperty.cast(material.materialProperties.itemById('structural_Density'))
            _density[material.name] = p.value
        except Exception:
            _density[material.name] = None
    return _density[material.name]


class Scan:
    """One pass over every body instance, shared by everything a command needs."""

    def __init__(self, design, cfg):
        self.design = design
        self.printed, self.placeholders, self.errors = [], [], []
        printed = set(cfg['printed_materials'])
        rule = cfg['placeholder']
        ph_mats = set(rule['materials'])
        pats = [re.compile(p, re.I) for p in rule['name_patterns']]
        max_rho = rule.get('max_density')
        self.count = 0
        for occ, b in instances(design, self.errors):
            self.count += 1
            try:
                m = b.material
                name = m.name if m else ''
                if name in printed:
                    self.printed.append((occ, b))
                elif (name in ph_mats or any(p.search(b.name) for p in pats)
                      or (max_rho is not None and m is not None and (density(m) is not None)
                          and density(m) <= max_rho)):
                    self.placeholders.append((occ, b))
            except Exception:
                self.errors.append(path_of(occ) + '|?')

    def error_text(self):
        if not self.errors:
            return ''
        names = ', '.join(str(e) for e in self.errors[:5]) + (', ...' if len(self.errors) > 5 else '')
        return '{} occurrence(s) could not be read (broken reference?) and were skipped: {}'.format(
            len(self.errors), names)
